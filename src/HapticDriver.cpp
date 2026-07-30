#include "HapticDriver.h"
#include "ml_api.h" // Your custom API header
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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
const double STIFFNESS_MAX = 4000.0; // Max stiffness for force rendering

// --- SHARED MEMORY (Thread Safe) ---
std::atomic<double> g_posX(0), g_posY(0), g_posZ(0);
std::atomic<double> g_rotX(0), g_rotY(0), g_rotZ(0);
std::atomic<int>    g_btn1(0), g_btn2(0);
// --- ADDED VELOCITY ATOMICS ---
std::atomic<double> g_velX(0), g_velY(0), g_velZ(0);

// Commands
std::atomic<double> g_scale(1.0);
std::atomic<double> g_userDamping(0.01);

// Device State
ml_device_handle_t device_hdl;
ml_forces_t gravity = { 0, 0, 0, 0, 0, 0 };
bool g_running = false;

struct HapticLogEntry {
    double timestamp; // Relative time in seconds
    double rawForceNorm;
    double dampedForceNorm;
    double clampedForceNorm;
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

// --- HELPER: Dump the tick log to disk (normal shutdown AND fault exit) ---
static void DumpHapticLog() {
    // Using a hardcoded path for SSH reliability
    std::ofstream outFile("haptic_log.csv");
    if (outFile.is_open()) {
        outFile << "Time,ForceNorm,dampedForceNorm,clampedForceNorm\n";
        for (const auto& e : g_logBuffer) {
            outFile << e.timestamp << "," << e.rawForceNorm << ","  << e.dampedForceNorm << "," << e.clampedForceNorm << "\n";
        }
        outFile.close();
        printf("Log saved: %zu entries.\n", g_logBuffer.size());
    } else {
        printf("Failed to open haptic_log.csv for writing.\n");
    }
}

// --- BUTTON CALLBACK ---
int button_callback(ml_device_handle_t dev, ml_button_t butt) {
    g_btn1.store(butt.left);
    g_btn2.store(butt.right);
    return 0;
}

// --- FAULT CALLBACK ---
// A fault (overspeed, sensor out of range, coil overtemp/overcurrent) makes the
// controller shut down ALL forces. There is no useful session to continue after
// that -- the flotor is down and every force command is ignored -- so fail fast:
// dump the log and terminate instead of running as a zombie (user decision;
// bunny exits on fatal device errors the same way).
int fault_callback(ml_device_handle_t dev, ml_fault_t fault) {
    if (fault.value == 0) {
        printf("[HapticDriver] controller fault CLEARED\n");
        fflush(stdout);
        return 0;
    }

    g_running = false; // stop the tick body immediately

    printf("[HapticDriver] controller FAULT 0x%x:%s%s%s%s (all forces shut down)\n",
           fault.value,
           (fault.value & ML_FAULT_TYPE_SENSOR_OUT_OF_RANGE) ? " SENSOR_OUT_OF_RANGE" : "",
           (fault.value & ML_FAULT_TYPE_COIL_OVERTEMP)       ? " COIL_OVERTEMP" : "",
           (fault.value & ML_FAULT_TYPE_COIL_OVERCURRENT)    ? " COIL_OVERCURRENT" : "",
           (fault.value & ML_FAULT_TYPE_FLOTOR_OVERSPEED)    ? " FLOTOR_OVERSPEED" : "");
    printf("[HapticDriver] terminating - restart runSofa and re-launch the scene\n");
    DumpHapticLog();
    fflush(stdout);
    exit(1);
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

    // 3. REACH INTO SOFA AND COMPUTE LCP FORCE
    // (via the wrench path: scale, positionOffset and angleScale are applied
    // inside computeHapticWrench. Torques come back too but are NOT rendered --
    // device-side rendering is the original, proven always-on servo below.)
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

    // 4. Apply Local Damping (Viscous Friction)
    double damping_val = g_userDamping.load();

    double rawForceNorm = fx*fx + fy*fy + fz*fz;

    fx -= (vx * damping_val);
    fy -= (vy * damping_val);
    fz -= (vz * damping_val);

    double dampedForceNorm = fx*fx + fy*fy + fz*fz;

    // 5. Prepare Hardware Commands
    fx = Clamp(fx, MAX_FORCE);
    fy = Clamp(fy, MAX_FORCE);
    fz = Clamp(fz, MAX_FORCE);

    double clampedForceNorm = fx*fx + fy*fy + fz*fz;

    double k = STIFFNESS_MAX;
    ml_position_t despos = {0};
    ml_gain_vec_t gains = {0};

    // Gravity Feed-forward
    for (int i=0; i<6; i++) gains.values[i].ff = gravity.values[i];

    // Axis Gains (always-on servo: the P-term tracking lag + d=30 also carry the
    // 1 N mass bias and keep the flotor stable when released -- do NOT gate these
    // to zero in free space: gravity ff is open-loop and cannot hold the flotor)
    gains.values[0].p = k; gains.values[0].d = 30.0;
    gains.values[1].p = k; gains.values[1].d = 30.0;
    gains.values[2].p = k; gains.values[2].d = 30.0;

    // Offset position trick
    despos.values[0] = raw_x + (fx / k);
    despos.values[1] = raw_y + (fy / k);
    despos.values[2] = raw_z + (fz / k);

    // Orientation holding -- bunny touch-mode values (bunny.cpp:1369-1371):
    // tilt (axes 3,4) is held 5x stiffer than yaw because tilt excursions swing
    // the LED spots off the lat cells -> SENSOR_OUT_OF_RANGE fault -> all forces
    // cut. Yaw does not threaten sensing, so it stays soft.
    gains.values[3].p = 50.0; gains.values[3].d = 0.40;
    gains.values[4].p = 50.0; gains.values[4].d = 0.40;
    gains.values[5].p = 10.0; gains.values[5].d = 0.40;

    auto currentTime = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = currentTime - g_startTime;

    // 2. Log the data at 1000xHz
    HapticLogEntry entry;
    entry.timestamp = elapsed.count();
    entry.rawForceNorm = rawForceNorm;
    entry.dampedForceNorm = dampedForceNorm;
    entry.clampedForceNorm = clampedForceNorm;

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
    // In bunny.cpp, they subtract 1 from Z to add mass sensation. The always-on
    // p=4000/d=30 servo (tracking despos) carries this 1 N bias -- it is safe
    // ONLY because those gains are never zeroed.
    if (ml_FindGravity(device_hdl, &gravity) != ML_STATUS_OK) {
        printf("[HapticDriver] ml_FindGravity FAILED - gravity ff will be wrong\n");
    } else {
        printf("[HapticDriver] gravity ff: (%.3f %.3f %.3f | %.3f %.3f %.3f)\n",
               gravity.values[0], gravity.values[1], gravity.values[2],
               gravity.values[3], gravity.values[4], gravity.values[5]);
    }
    fflush(stdout);
    gravity.values[2] -= 1.0;
    ml_SetGravity(device_hdl, gravity);
    ml_DefyGravity(device_hdl);

    // 4b. Rotational travel guard. Hard-rotating the flotor past its
    // sensing/actuation envelope collapses levitation (SENSOR_OUT_OF_RANGE
    // fault -> all forces cut -> crash). Bunny constrains the rotational axes
    // to +-5 deg in normal operation (bunny.cpp:1557-1560); do the same.
    // NOTE: this is NOT the reverted translational-wall experiment -- inside
    // these limits the rotational axes always run the p=10 level-hold servo,
    // so there is no undamped side of the wall and no limit cycle; the wall
    // only adds a firm stop at the ends. Translational axes stay unconstrained.
    ml_gain_vec_t constrained_gains = {0};
    constrained_gains.values[3].p = 50; constrained_gains.values[3].d = 0.15;
    constrained_gains.values[4].p = 50; constrained_gains.values[4].d = 0.15;
    constrained_gains.values[5].p = 15; constrained_gains.values[5].d = 0.15;
    ml_SetGainVecAxes(device_hdl, ML_GAINSET_TYPE_CONSTRAINED, constrained_gains);

    // Limits are per-axis: hardware testing showed the toward/away tilt loses
    // optical sensing BEFORE a 5 deg wall can engage (side tilt clamped fine,
    // the other tilt faulted SENSOR_OUT_OF_RANGE) -- the sensing envelope is
    // anisotropic, so the tilt walls must sit inside it. Yaw keeps bunny's 5 deg.
    const float ROT_LIMIT_TILT = 0.0524f;      // 3 deg (axes 3,4)
    const float ROT_LIMIT_YAW  = 0.0872664626f; // 5 deg, bunny's AXIS_SIZE (axis 5)
    for (int i = 3; i < 6; i++) {
        const float lim = (i == 5) ? ROT_LIMIT_YAW : ROT_LIMIT_TILT;
        const int cres = ml_ConstrainAxis(device_hdl, (ml_axis_index_t)i, -lim, lim);
        if (cres != ML_STATUS_OK)
            printf("[HapticDriver] ml_ConstrainAxis(axis %d) FAILED (%d) - no travel guard on that axis!\n", i, cres);
    }

    // Read back and print the axis modes so a silently-missing constraint is
    // visible in the console (expect axes 3-5 = 2 (CONSTRAINED), 0-2 = 0 (NORMAL)).
    ml_axis_mode_vec_t modes;
    if (ml_GetAxisModes(device_hdl, &modes) == ML_STATUS_OK) {
        printf("[HapticDriver] axis modes: %d %d %d | %d %d %d (0=NORMAL 1=LOCKED 2=CONSTRAINED)\n",
               modes.axis_mode[0], modes.axis_mode[1], modes.axis_mode[2],
               modes.axis_mode[3], modes.axis_mode[4], modes.axis_mode[5]);
    } else {
        printf("[HapticDriver] ml_GetAxisModes FAILED\n");
    }
    fflush(stdout);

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
    DumpHapticLog();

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

void SetDamping(double damping) {
    g_userDamping.store(damping);
}

void SetScalingFactor(double scale) {
    g_scale.store(scale);
}

} // End extern C
