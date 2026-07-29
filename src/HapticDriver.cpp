#include "HapticDriver.h"
#include "ml_api.h" // Your custom API header
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "SOFAHapticDevice.h"
#include <chrono>
#include <fstream>
#include <thread>

extern "C" {

// --- CONSTANTS ---
const char* HOST_NAME = "192.168.0.2";
const double DEVICE_RADIUS = 0.012; // 12mm workspace
const double MAX_FORCE = 8.0;       // Safety clamp (Newtons)
const double STIFFNESS_MAX = 4000.0; // Contact stiffness for force rendering (N/m)
const double DAMPING_TRANS = 30.0;   // Servo D-gain on loaded translational axes (Ns/m)
const double MAX_TORQUE = 1.0;       // Safety clamp (Nm); caps desrot offset at MAX_TORQUE/K_ROT
const double K_ROT = 50.0;           // Contact stiffness for torque rendering (Nm/rad)
const double D_ROT = 0.6;            // Servo D-gain on loaded rotational axes (Nms/rad, bunny's contact value)
const double P_ROT_FREE = 10.0;      // Free-space rotational servo (tracks the handle -> hold pose)
const double D_ROT_FREE = 0.40;      //   with light damping only

// --- SHARED MEMORY (Thread Safe) ---
std::atomic<double> g_posX(0), g_posY(0), g_posZ(0);
std::atomic<double> g_rotX(0), g_rotY(0), g_rotZ(0);
std::atomic<int>    g_btn1(0), g_btn2(0);
// --- ADDED VELOCITY ATOMICS ---
std::atomic<double> g_velX(0), g_velY(0), g_velZ(0);

// Commands
std::atomic<double> g_scale(1.0);

// Device State
ml_device_handle_t device_hdl;
ml_forces_t gravity = { 0, 0, 0, 0, 0, 0 };
bool g_running = false;

struct HapticLogEntry {
    double timestamp; // Relative time in seconds
    double rawForceNorm;
    double clampedForceNorm;
    double clampedTorqueNorm;
};

// Define the global buffer and a start timer
std::vector<HapticLogEntry> g_logBuffer;
std::chrono::time_point<std::chrono::high_resolution_clock> g_startTime;

// --- HELPER: Clamp Forces ---
double Clamp(double val, double max) {
    if (val > max) return max;
    if (val < -max) return -max;
    return val;
}

// --- BUTTON CALLBACK ---
int button_callback(ml_device_handle_t dev, ml_button_t butt) {
    g_btn1.store(butt.left);
    g_btn2.store(butt.right);
    return 0;
}

// --- FAULT CALLBACK ---
// A fault (overspeed, sensor out of range, coil overtemp/overcurrent) makes the
// controller shut down ALL forces -- the "flotor drops and feedback goes dead"
// failure mode. Print it loudly so the cause is visible in the runSofa console.
int fault_callback(ml_device_handle_t dev, ml_fault_t fault) {
    if (fault.value == 0) {
        printf("[HapticDriver] controller fault CLEARED\n");
    } else {
        printf("[HapticDriver] controller FAULT 0x%x:%s%s%s%s (all forces shut down)\n",
               fault.value,
               (fault.value & ML_FAULT_TYPE_SENSOR_OUT_OF_RANGE) ? " SENSOR_OUT_OF_RANGE" : "",
               (fault.value & ML_FAULT_TYPE_COIL_OVERTEMP)       ? " COIL_OVERTEMP" : "",
               (fault.value & ML_FAULT_TYPE_COIL_OVERCURRENT)    ? " COIL_OVERCURRENT" : "",
               (fault.value & ML_FAULT_TYPE_FLOTOR_OVERSPEED)    ? " FLOTOR_OVERSPEED" : "");
    }
    fflush(stdout);
    return 0;
}

int tick_callback(ml_device_handle_t dev, ml_position_t* pos_ptr) {
    if (!g_running) return 0;

    // 1. Persistence for Differentiation
    static double last_raw_x = 0, last_raw_y = 0, last_raw_z = 0;
    static bool first_tick = true;

    double raw_x = pos_ptr->values[0];
    double raw_y = pos_ptr->values[1];
    double raw_z = pos_ptr->values[2];
    double scale = g_scale.load();

    // Update global atomics for SOFA's handleEvent to see
    g_posX.store(raw_x * scale);
    g_posY.store(raw_y * scale);
    g_posZ.store(raw_z * scale);

    g_rotX.store(pos_ptr->values[3]);
    g_rotY.store(pos_ptr->values[4]);
    g_rotZ.store(pos_ptr->values[5]);

    // 2. Local Velocity Calculation & Filtering
    double vx = 0, vy = 0, vz = 0;
    if (!first_tick) {
        // Discrete differentiation (Delta_Pos * Frequency)
        double raw_vx = (raw_x - last_raw_x) * 1000.0;
        double raw_vy = (raw_y - last_raw_y) * 1000.0;
        double raw_vz = (raw_z - last_raw_z) * 1000.0;

        // Apply Deadband: Ignore micro-jitters below 10 micrometers
        const double deadband = 0.00001; 
        if (std::abs(raw_vx) < deadband) raw_vx = 0;
        if (std::abs(raw_vy) < deadband) raw_vy = 0;
        if (std::abs(raw_vz) < deadband) raw_vz = 0;

        // Low-Pass Filter: alpha=0.1 means 10% new sample, 90% history
        const double alpha = 0.1;
        vx = (raw_vx * alpha) + (g_velX.load() * (1.0 - alpha));
        vy = (raw_vy * alpha) + (g_velY.load() * (1.0 - alpha));
        vz = (raw_vz * alpha) + (g_velZ.load() * (1.0 - alpha));
        
        g_velX.store(vx);
        g_velY.store(vy);
        g_velZ.store(vz);
    }

    last_raw_x = raw_x; last_raw_y = raw_y; last_raw_z = raw_z;
    first_tick = false;

    // 3. REACH INTO SOFA AND COMPUTE THE LCP WRENCH (force + torque).
    // Raw device values in, device-unit N / Nm out: scale, positionOffset and
    // angleScale are applied inside computeHapticWrench (single convention).
    double fx = 0, fy = 0, fz = 0;
    double tx = 0, ty = 0, tz = 0;
    if (sofa::component::controller::SOFAHapticDevice::s_instance) {
        sofa::component::controller::SOFAHapticDevice::s_instance->computeHapticWrench(
            raw_x, raw_y, raw_z,
            pos_ptr->values[3], pos_ptr->values[4], pos_ptr->values[5],
            fx, fy, fz,
            tx, ty, tz
        );
    }

    double rawForceNorm = fx*fx + fy*fy + fz*fz;

    // 4. Safety clamps. No software damping: dissipation is the controller's own
    // servo D-gain, enabled below only on loaded axes (bunny does exactly this --
    // its only damping is the on-box D term, and only where a force exists).
    fx = Clamp(fx, MAX_FORCE);
    fy = Clamp(fy, MAX_FORCE);
    fz = Clamp(fz, MAX_FORCE);
    tx = Clamp(tx, MAX_TORQUE);
    ty = Clamp(ty, MAX_TORQUE);
    tz = Clamp(tz, MAX_TORQUE);

    double clampedForceNorm = fx*fx + fy*fy + fz*fz;
    double clampedTorqueNorm = tx*tx + ty*ty + tz*tz;

    double k = STIFFNESS_MAX;
    ml_position_t despos = {0};
    ml_gain_vec_t gains = {0};

    // Gravity Feed-forward
    for (int i=0; i<6; i++) gains.values[i].ff = gravity.values[i];

    // 5. Translational axes: per-axis contact gating (bunny pattern).
    // Free axes get p=0,d=0 -> the flotor floats fully transparent; loaded axes
    // get the stiff servo, and despos = pos + F/k renders the force. LCP force is
    // exactly 0 with no active constraints, so the epsilon separates free space.
    const double rawPos[3] = { raw_x, raw_y, raw_z };
    const double fAxis[3]  = { fx, fy, fz };
    for (int i = 0; i < 3; i++) {
        const bool loaded = std::abs(fAxis[i]) > 1e-9;
        gains.values[i].p = loaded ? k : 0.0;
        gains.values[i].d = loaded ? DAMPING_TRANS : 0.0;
        despos.values[i]  = rawPos[i] + (fAxis[i] / k);
    }

    // 6. Rotational axes: same despos trick for torque (bunny's balancef mechanism).
    // Free: despos tracks the handle -> no net spring torque, only damping, so the
    // tool HOLDS whatever orientation you leave it at. Loaded: stiff servo renders
    // tau via the desired-rotation offset (max offset = MAX_TORQUE/K_ROT = 0.02 rad,
    // well inside the flotor's rotational travel).
    const double rawRot[3] = { pos_ptr->values[3], pos_ptr->values[4], pos_ptr->values[5] };
    const double tAxis[3]  = { tx, ty, tz };
    for (int i = 0; i < 3; i++) {
        const bool loaded = std::abs(tAxis[i]) > 1e-9;
        gains.values[3+i].p = loaded ? K_ROT : P_ROT_FREE;
        gains.values[3+i].d = loaded ? D_ROT : D_ROT_FREE;
        despos.values[3+i]  = rawRot[i] + (tAxis[i] / gains.values[3+i].p);
    }

    auto currentTime = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = currentTime - g_startTime;

    // 2. Log the data at 1000xHz
    HapticLogEntry entry;
    entry.timestamp = elapsed.count();
    entry.rawForceNorm = rawForceNorm;
    entry.clampedForceNorm = clampedForceNorm;
    entry.clampedTorqueNorm = clampedTorqueNorm;

    g_logBuffer.push_back(entry);

    ml_SetGainVecAxes(dev, ML_GAINSET_TYPE_NORMAL, gains);
    ml_SetDesiredPosition(dev, despos);

    return 0;
}

// --- EXPORTED FUNCTIONS ---

int StartHaptics() {
    if (g_running) return 1;

    g_logBuffer.clear();
    g_logBuffer.reserve(100000); // Reserve 100 seconds of data at 1000Hz
    g_startTime = std::chrono::high_resolution_clock::now();

    // NOTE: g_running is only set after a successful takeoff, so a failed
    // connect/takeoff leaves the driver stopped and a retry actually retries.

    // 1. Connect
    if (ml_Connect(&device_hdl, (char*)HOST_NAME) != ML_STATUS_OK) {
        printf("Failed to connect to %s\n", HOST_NAME);
        return 0;
    }

    // 2. Takeoff
    ml_RegisterCallbackButtonPressed(device_hdl, button_callback);
    ml_RegisterCallbackFault(device_hdl, fault_callback);
    if (ml_Takeoff(device_hdl) != ML_STATUS_OK) {
        printf("Takeoff failed\n");
        ml_Disconnect(device_hdl);
        return 0;
    }

    // 3. Radius Constraint
    ml_SetBoundaryRadius(device_hdl, DEVICE_RADIUS);

    // 4. Gravity Calibration
    // NOTE: bunny subtracts 1 N from Z for "mass sensation", but it can afford to:
    // its flotor rests against stiff constrained walls. With contact-gated gains
    // (free space p=0, d=0) the feed-forward is the main thing holding the flotor,
    // so it must cancel gravity as exactly as possible (the constraint walls in 4c
    // are the backstop for the residual error).
    if (ml_FindGravity(device_hdl, &gravity) != ML_STATUS_OK) {
        printf("[HapticDriver] ml_FindGravity FAILED - no gravity ff; flotor will rest on the constraint walls\n");
        memset(&gravity, 0, sizeof(gravity));
    } else {
        printf("[HapticDriver] gravity ff: (%.3f %.3f %.3f | %.3f %.3f %.3f)\n",
               gravity.values[0], gravity.values[1], gravity.values[2],
               gravity.values[3], gravity.values[4], gravity.values[5]);
    }
    fflush(stdout);
    ml_SetGravity(device_hdl, gravity);
    ml_DefyGravity(device_hdl);

    // 4b. Boundary gainset: how the 12 mm sphere catches the flotor. The boundary
    // force is ADDED to the NORMAL gainset (see API), and with free-space gains at
    // zero this is the only backstop -- controller defaults are underdamped and
    // clatter. Values are bunny's constrained-wall gains (firm + heavily damped).
    // ff stays 0 here: gravity ff already lives in the NORMAL gainset.
    ml_gain_vec_t boundary_gains = {0};
    boundary_gains.values[0].p = 12500; boundary_gains.values[0].d = 58;
    boundary_gains.values[1].p = 12500; boundary_gains.values[1].d = 58;
    boundary_gains.values[2].p = 15000; boundary_gains.values[2].d = 60;
    boundary_gains.values[3].p = 50;    boundary_gains.values[3].d = 0.15;
    boundary_gains.values[4].p = 50;    boundary_gains.values[4].d = 0.15;
    boundary_gains.values[5].p = 15;    boundary_gains.values[5].d = 0.15;
    ml_SetGainVecAxes(device_hdl, ML_GAINSET_TYPE_BOUNDARY, boundary_gains);

    // 4c. Constraint walls (bunny's ACTUAL launch stabilizer). Gravity ff is
    // open-loop: FindGravity calibrates at the center pose, and the coil force
    // constants change as the flotor moves, so ff alone cannot hold it -- with
    // free-space gains at zero any drift runs away, the flotor falls out of
    // sensing range and force feedback dies. Bunny never relies on the ff: it
    // constrains ALL SIX axes to a box with stiff, heavily damped CONSTRAINED
    // gains and lets the flotor rest against those walls whenever it isn't held
    // (bunny.cpp:1544-1560). Do the same: +-10 mm translation (inside the 12 mm
    // sphere and the sensor range) and +-5 deg rotation (keeps the attitude near
    // nominal so levitation stays healthy even with hold-pose rotation).
    ml_gain_vec_t constrained_gains = {0};
    constrained_gains.values[0].p = 12500; constrained_gains.values[0].d = 58;
    constrained_gains.values[1].p = 12500; constrained_gains.values[1].d = 58;
    constrained_gains.values[2].p = 15000; constrained_gains.values[2].d = 60;
    constrained_gains.values[3].p = 50;    constrained_gains.values[3].d = 0.15;
    constrained_gains.values[4].p = 50;    constrained_gains.values[4].d = 0.15;
    constrained_gains.values[5].p = 15;    constrained_gains.values[5].d = 0.15;
    ml_SetGainVecAxes(device_hdl, ML_GAINSET_TYPE_CONSTRAINED, constrained_gains);

    const float TRANS_LIMIT = 0.010f;        // m, just inside boundary/sensor range
    const float ROT_LIMIT   = 0.0872664626f; // 5 deg, bunny's AXIS_SIZE
    for (int i = 0; i < 3; i++)
        ml_ConstrainAxis(device_hdl, (ml_axis_index_t)i, -TRANS_LIMIT, TRANS_LIMIT);
    for (int i = 3; i < 6; i++)
        ml_ConstrainAxis(device_hdl, (ml_axis_index_t)i, -ROT_LIMIT, ROT_LIMIT);

    // 5. Start Loop (g_running must be set before the tick is registered)
    g_running = true;
    ml_RegisterCallbackTick(device_hdl, tick_callback);

    // 6. Set Speed Limits (Safety)
    ml_velocities_t limits;
    for(int i=0; i<3; i++) limits.values[i] = 10.0f; // Trans
    for(int i=3; i<6; i++) limits.values[i] = 50.0f; // Rot
    ml_SetSpeedLimits(device_hdl, limits);

    return 1;
}

int StopHaptics() {
    if (!g_running) return 1;

    // 1. SIGNAL THREAD STOP
    g_running = false; 

    // 2. WAIT FOR LAST TICK
    // Ensures tick_callback isn't currently writing to g_logBuffer
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // 3. WRITE LOG TO DISK
    // Using a hardcoded path for SSH reliability
    std::ofstream outFile("haptic_log.csv");
    if (outFile.is_open()) {
        outFile << "Time,ForceNorm,clampedForceNorm,clampedTorqueNorm\n";
        for (const auto& e : g_logBuffer) {
            outFile << e.timestamp << "," << e.rawForceNorm << ","  << e.clampedForceNorm << "," << e.clampedTorqueNorm << "\n";
        }
        outFile.close();
        printf("Log saved: %zu entries.\n", g_logBuffer.size());
    } else {
        printf("Failed to open haptic_log.csv for writing.\n");
    }

    // 1. Stop the User Input
    ml_UnregisterCallbackButtonPressed(device_hdl);
    ml_UnregisterCallbackFault(device_hdl);

    // 2. SAFETY: Set "Holding Gains"
    // These values (from your working snippet) are tuned to hold the device 
    // steady in free space without vibration.
    ml_gain_vec_t safe_gains = {0};
    
    // X and Y: Moderate stiffness (2000), High damping (30) to stop oscillation
    safe_gains.values[0].p = 2000; safe_gains.values[0].d = 30;
    safe_gains.values[1].p = 2000; safe_gains.values[1].d = 30;
    
    // Z: High stiffness (8000) to fight gravity
    safe_gains.values[2].p = 8000; safe_gains.values[2].d = 30;
    
    // Orientation: Loose but damped
    for(int i=3; i<6; i++) {
        safe_gains.values[i].p = 30.0;
        safe_gains.values[i].d = 0.3;
    }
    
    // Feed-forward gravity (keep this or it drops)
    safe_gains.values[2].ff = gravity.values[2];

    // Apply these safe gains NOW
    ml_SetGainVecAxes(device_hdl, ML_GAINSET_TYPE_NORMAL, safe_gains);

    // 3. Unlock Constraints
    // Remove any "Virtual Walls" (Plane Mode) so the device is free to move to center
    for (int i=0; i<6; i++) {
        ml_UnlockAxis(device_hdl, (ml_axis_index_t)i);
    }

    // 4. Reset to Center (Hover)
    // Now that gains are safe and axes are unlocked, this will smoothly move to (0,0,0)
    ml_Takeoff(device_hdl);

    // 5. Cleanup
    ml_UnregisterCallbackTick(device_hdl);
    ml_Disconnect(device_hdl);
    
    return 1;
}

 int land() {

    if (!g_running) return 1;

    g_running = false;


    // Based on stopDemo() in bunny.cpp
    ml_UnregisterCallbackButtonPressed(device_hdl);
    

    // Soften gains before landing
    ml_gain_vec_t soft_gains = {0};
    for(int i=0; i<3; i++) { soft_gains.values[i].p = 100; soft_gains.values[i].d = 10; }
    ml_SetGainVecAxes(device_hdl, ML_GAINSET_TYPE_NORMAL, soft_gains);

    // Unlock any constraints
    for(int i=0; i<6; i++) ml_UnlockAxis(device_hdl, (ml_axis_index_t)i);

    ml_UnregisterCallbackTick(device_hdl);
    ml_Disconnect(device_hdl);

    return 1;

} 

void GetPosition(double* x, double* y, double* z) {
    *x = g_posX.load();
    *y = g_posY.load();
    *z = g_posZ.load();
}

void GetVelocity(double* vx, double* vy, double* vz) {
    *vx = g_velX.load();
    *vy = g_velY.load();
    *vz = g_velZ.load();
}

void GetOrientation(double* rx, double* ry, double* rz) {
    *rx = g_rotX.load();
    *ry = g_rotY.load();
    *rz = g_rotZ.load();
}

void GetButtonState(int* b1, int* b2) {
    *b1 = g_btn1.load();
    *b2 = g_btn2.load();
}

void SetScalingFactor(double scale) {
    g_scale.store(scale);
}

} // End extern C
