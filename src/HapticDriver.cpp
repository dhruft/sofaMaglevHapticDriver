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
#include <unistd.h>   // _exit: crash-free termination from the RPC callback thread

extern "C" {

// --- CONSTANTS ---
const char* HOST_NAME = "192.168.0.2";
const double DEVICE_RADIUS = 0.012;  // 12mm physical workspace (stator at ~12.2)
// Virtual boundary pulled 0.5mm inside the physical workspace: the boundary
// spring (see StartHaptics) reaches the 8 N force ceiling exactly at the
// 12.0mm kill radius, so no reachable pose ever needs the device to exceed
// MAX_FORCE. The usable workspace is +-11.5mm (x750 scale: +-8.6 SOFA
// units). (The 6mm diagnostic sphere used during the grinding bisection is
// retired -- the noise was the hold/wall chatter, not this wall; see the
// ARCHITECTURE.md grinding post-mortem.)
// S3 PRODUCTION CANDIDATE: wall at 10.0mm with the spring halved (p=8000,
// set in StartHaptics). The stability ladder mapped the buzz to TOTAL COIL
// DEMAND (wall force + hold torque) against a threshold that drops with
// absolute radius (center-calibrated actuation decoupling): at 11.5mm,
// 8 N + ~1 N.m tipped it; at 10.5mm it took a 10-14 N press-through (the
// controller-side spring has no 8 N clamp -- only our wrench is clamped);
// at 9mm it was never reached. 10.0mm + p=8000 lowers both the loop gain
// and the peak coil force for the same hand effort. Kill tiers unchanged
// (tier 1 deep+sliding, tier 2 absolute 12.3mm; the old 8N-at-12.0
// invariant is superseded by the two-tier design).
const double BOUNDARY_R = 0.010;
const double MAX_FORCE = 8.0;       // Safety clamp (Newtons)
const double STIFFNESS_MAX = 4000.0; // Max stiffness for force rendering

// HARD rotational limits (PERMANENT, hardware-derived). Enforced in TWO
// independent layers: the controller-side ml_ConstrainAxis walls (CONSTRAINED
// gainset) AND a per-tick software wall in tick_callback that (a) clamps
// every commanded desired rotation to its limit and (b) drives any measured
// excursion back with emergency gains. Beyond the optical sensing envelope no
// enforcement is physically possible (the controller goes blind ->
// SENSOR_OUT_OF_RANGE cuts all forces) -- the 50 Hz [rot] trace below is the
// flight recorder for that.
const double ROT_LIMIT_TILT = 0.0698132;  // 4 deg: tilt axes 3,4 (fwd/back, side)
const double ROT_LIMIT_YAW  = 0.1047198;  // 6 deg: yaw axis 5 (proven safe at 6.16)
const double RAD2DEG   = 57.29577951;
const double ROT_WALL_P = 300.0;     // emergency software-wall stiffness (Nm/rad)
const double ROT_WALL_D = 1.0;       //   and damping (Nms/rad)
// The wall gains blend in CONTINUOUSLY over this much excess past the limit
// (hold gains at the limit -> full wall gains at limit + ramp). A hard gain
// switch at the boundary chatters audibly at 1 kHz; the ramp cannot. Widened
// 0.5 -> 1.0 deg after the Run B chatter analysis for a gentler engagement.
const double ROT_WALL_RAMP = 0.0174533;   // rad (1.0 deg)

// Torque rendering: max commanded desired-rotation offset per axis. Caps the
// rendered torque at hold_p * MAX_ROT_OFFSET (0.87 Nm tilt @ p=50, 0.17 Nm
// yaw @ p=10) and bounds how far the wrench can push the rot target -- 1 deg
// against the 4 deg travel limit.
const double MAX_ROT_OFFSET = 0.0174533;  // rad (1.0 deg)

// The coupled tilt-vs-radius envelope is RETIRED. Its taper (4 deg at
// center shrinking toward the rim) was built on chatter-contaminated
// evidence, and its rim floor fought DELIBERATE rotation -- flight recorder:
// rotating at a barrier engaged the emergency wall (tilt 2.35 deg vs 1.5 deg
// allowance) at 12x baseline roughness = the rotate-into-wall buzz, while
// plain presses were clean. Rotation is a first-class input; limits are now
// FLAT: +-4 deg tilt / +-6 deg yaw everywhere. If the perimeter-mapping run
// ever shows real tilt+radius contact in the recorder, reintroduce a
// data-driven envelope -- never a guessed one.

// WORKSPACE KILL SWITCH -- device-preservation last resort, TWO TIERS.
// The BOUNDARY_R (11.5mm) spring at p=16000 is the working defense; the
// physical stator sits at ~12.2mm and STATIC contact there is benign (v1's
// flotor rested on it for months; grinding requires MOTION). So:
//  - Tier 1 (grind guard): deep (>KILL_RADIUS, where the wall has already
//    given its full 8 N) AND sliding (tangential speed > KILL_TAN_V),
//    sustained KILL_TICKS -- that is a grind in progress: dump + _exit(1).
//  - Tier 2 (absolute): deeper than any benign rest (KILL2_RADIUS,
//    observed static/jab max was 12.26mm) sustained KILL2_TICKS,
//    regardless of motion.
// A sustained static press (e.g. shoving straight down, where hand +
// gravity + the 1 N bias align) now just compresses the wall, touches the
// stator statically, and survives -- no more session deaths for pressing.
const double KILL_RADIUS  = 0.0120;  // m, 3D: tier-1 depth (wall fully compressed)
const int    KILL_TICKS   = 25;      // ms sustained for tier 1
const double KILL_TAN_V   = 0.005;   // m/s tangential speed = "sliding"
const double KILL2_RADIUS = 0.0123;  // m, 3D: tier-2 absolute depth
const int    KILL2_TICKS  = 50;      // ms sustained for tier 2

// --- SHARED MEMORY (Thread Safe) ---
std::atomic<double> g_posX(0), g_posY(0), g_posZ(0);
std::atomic<double> g_rotX(0), g_rotY(0), g_rotZ(0);
std::atomic<int>    g_btn1(0), g_btn2(0);
// --- ADDED VELOCITY ATOMICS ---
std::atomic<double> g_velX(0), g_velY(0), g_velZ(0);

// Commands
std::atomic<double> g_scale(1.0);
std::atomic<double> g_userDamping(0.01); // DEPRECATED: tick no longer applies it (bunny-style damping; servo d-blend + one-way wall damper instead)

// Device State
ml_device_handle_t device_hdl;
ml_forces_t gravity = { 0, 0, 0, 0, 0, 0 };
bool g_running = false;

// Full-rate flight recorder. The 50 Hz [rot] printf trace is blind above
// 25 Hz and to any transient shorter than 20ms -- every grinding hunt so far
// has been squinting through that keyhole. This logs the COMPLETE per-tick
// state at 1 kHz so a noise event can be reconstructed sample by sample.
// PROTOCOL: the moment you hear a bad sound, CLICK A FLOTOR BUTTON -- the
// btn column lands a timestamped marker right in the middle of the event.
struct HapticLogEntry {
    double timestamp;                 // Relative time in seconds
    double px, py, pz;                // flotor position (m)
    double rx, ry, rz;                // flotor rotation (rad)
    double fx, fy, fz;                // clamped rendered force (N)
    double tqx, tqy, tqz;             // wrench torques from the sim (N.m)
    double r3, rh;                    // 3D / horizontal radius (m)
    double tiltAllow;                 // tilt limit (rad; flat since taper retired)
    double dServo;                    // blended servo damping applied (N.s/m)
    double wallBand;                  // wall approach-band position 0..1
    double desR3, desR4, desR5;       // commanded rot targets (rad, post-clamp)
    double pRotT, pRotY;              // applied rot P gains: tilt(axis3), yaw(axis5)
    unsigned char wall;               // tilt wall engaged this tick
    unsigned char btn;                // button state: the "I heard it" marker
    double rawForceNorm;              // legacy force norms (squared)
    double dampedForceNorm;
    double clampedForceNorm;
};

// Ring buffer holding the LAST LOG_CAPACITY ticks (100 s). Fixed capacity,
// overwrite-oldest: unlike push_back-forever this never reallocates inside
// the 1 ms tick (the old RT hazard) and a long session keeps the most recent
// 100 s -- which is the part that contains the noise you just heard.
const size_t LOG_CAPACITY = 100000;
std::vector<HapticLogEntry> g_logBuffer;
size_t g_logWrite = 0;                // next slot to write once the ring is full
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
        outFile << "Time,Xmm,Ymm,Zmm,RXdeg,RYdeg,RZdeg,Fx,Fy,Fz,TqX,TqY,TqZ,R3mm,RHmm,AllowDeg,DServo,WallBand,DesRXdeg,DesRYdeg,DesRZdeg,PRotT,PRotY,Wall,Btn,ForceNorm,dampedForceNorm,clampedForceNorm\n";
        // Chronological order: if the ring wrapped, the oldest entry is at
        // g_logWrite; otherwise the buffer is already in order from 0.
        const size_t n = g_logBuffer.size();
        const size_t start = (n == LOG_CAPACITY) ? g_logWrite : 0;
        for (size_t k = 0; k < n; k++) {
            const auto& e = g_logBuffer[(start + k) % n];
            outFile << e.timestamp << ","
                    << e.px*1000.0 << "," << e.py*1000.0 << "," << e.pz*1000.0 << ","
                    << e.rx*RAD2DEG << "," << e.ry*RAD2DEG << "," << e.rz*RAD2DEG << ","
                    << e.fx << "," << e.fy << "," << e.fz << ","
                    << e.tqx << "," << e.tqy << "," << e.tqz << ","
                    << e.r3*1000.0 << "," << e.rh*1000.0 << ","
                    << e.tiltAllow*RAD2DEG << ","
                    << e.dServo << "," << e.wallBand << ","
                    << e.desR3*RAD2DEG << "," << e.desR4*RAD2DEG << "," << e.desR5*RAD2DEG << ","
                    << e.pRotT << "," << e.pRotY << ","
                    << (int)e.wall << "," << (int)e.btn << ","
                    << e.rawForceNorm << ","  << e.dampedForceNorm << "," << e.clampedForceNorm << "\n";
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
    // Attitude/position at (or just before) the fault, from the tick atomics --
    // read together with the trailing [rot] trace lines to pin down the cause.
    const double s = g_scale.load();
    printf("[HapticDriver] last pose: rot=(%+.2f %+.2f %+.2f) deg  pos=(%+.1f %+.1f %+.1f) mm\n",
           g_rotX.load()*RAD2DEG, g_rotY.load()*RAD2DEG, g_rotZ.load()*RAD2DEG,
           (s != 0.0 ? g_posX.load()/s : 0.0)*1000.0,
           (s != 0.0 ? g_posY.load()/s : 0.0)*1000.0,
           (s != 0.0 ? g_posZ.load()/s : 0.0)*1000.0);
    printf("[HapticDriver] terminating - restart runSofa and re-launch the scene\n");
    DumpHapticLog();
    fflush(stdout);
    // _exit, not exit: exiting from the library's callback thread with
    // exit() runs atexit handlers and static destructors while the SOFA/GL
    // threads are still live -- a teardown race that can segfault AFTER the
    // clean shutdown messages. Everything is already printed, flushed, and
    // dumped; terminate immediately.
    _exit(1);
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

    // 3. REACH INTO SOFA AND COMPUTE LCP WRENCH
    // (scale, positionOffset and angleScale are applied inside
    // computeHapticWrench. Forces render through the translational despos
    // trick; torques render through the rotational desrot trick below.)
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

    // 4. Software damping REMOVED (bunny-style free space). The old
    // f -= v*damping term (0.01 N.s/m) was negligible next to the servo
    // d-gain anyway; free-space viscosity is set by the servo damping below
    // (now blended 12 -> 30 with contact force, bunny's free/touch split).
    double rawForceNorm = fx*fx + fy*fy + fz*fz;

    // Wrench-only force magnitude for the servo damping blend, captured
    // BEFORE the wall damper adds its own force -- the blend must track sim
    // contact, not our damper's output.
    const double fWrench = sqrt(fx*fx + fy*fy + fz*fz);

    // 4b. SOFTWARE BOUNDARY DAMPER -- bidirectional, low-lag velocity,
    // ramped over an APPROACH BAND that starts INSIDE the wall. Two field
    // lessons baked in:
    //  - the damper velocity must be fast (dedicated radial finite
    //    difference, light alpha=0.5 filter: ~15 deg lag at the wall's
    //    30 Hz resonance; the alpha=0.1 pipeline is 60-85 deg late -- a
    //    damper in quadrature dissipates almost nothing);
    //  - the damping must exist on BOTH SIDES of the wall surface. With
    //    outside-only damping, walls without preload (lateral/top -- the
    //    gravity+1N bias only preloads the BOTTOM wall) let the flotor
    //    detach and re-impact every ring cycle, with the detached
    //    half-cycle flying undamped: a self-sustaining bounce, measured as
    //    the lateral-wall buzz and the post-jab park ring. The band
    //    [BOUNDARY_R - WALL_BAND_IN, BOUNDARY_R + WALL_BAND_OUT] damps the
    //    detached half-cycle too. Continuous everywhere; free space beyond
    //    0.3mm of the wall is untouched.
    // Force capped at WALL_DAMP_FMAX (feeds the despos offset).
    const double WALL_DAMP_C    = 60.0;    // N.s/m at full band strength
    const double WALL_BAND_IN   = 0.0003;  // m the band reaches INSIDE the wall
    const double WALL_BAND_OUT  = 0.0001;  // m outside the wall to full strength
    const double WALL_DAMP_FMAX = 4.0;     // N cap on the damper force
    const double rNow = sqrt(raw_x*raw_x + raw_y*raw_y + raw_z*raw_z);
    double wallBand = (rNow - (BOUNDARY_R - WALL_BAND_IN)) / (WALL_BAND_IN + WALL_BAND_OUT);
    if (wallBand < 0.0) wallBand = 0.0;
    if (wallBand > 1.0) wallBand = 1.0;
    {
        static bool   radFirst = true;
        static double lastRNow = 0.0, vradFast = 0.0;
        const double vradRaw = radFirst ? 0.0 : (rNow - lastRNow) * 1000.0;
        radFirst = false; lastRNow = rNow;
        vradFast = 0.5 * vradRaw + 0.5 * vradFast;   // light LPF, low lag at 30 Hz

        if (wallBand > 0.0 && rNow > 1e-9) {
            const double ux = raw_x/rNow, uy = raw_y/rNow, uz = raw_z/rNow;
            const double fd = -Clamp(WALL_DAMP_C * wallBand * vradFast, WALL_DAMP_FMAX);
            fx += fd*ux; fy += fd*uy; fz += fd*uz;
        }
    }

    double dampedForceNorm = fx*fx + fy*fy + fz*fz;

    // 5. Prepare Hardware Commands
    fx = Clamp(fx, MAX_FORCE);
    fy = Clamp(fy, MAX_FORCE);
    fz = Clamp(fz, MAX_FORCE);

    double clampedForceNorm = fx*fx + fy*fy + fz*fz;

    double k = STIFFNESS_MAX;
    ml_position_t despos = {0};
    ml_gain_vec_t gains = {0};

    // RUN D POST-MORTEM (both attempts crashed the flotor -- recorded so it
    // is never retried): with zero rotational stiffness the flotor CANNOT
    // park mid-air. The gravity ff balances the CoM tipping torque only at
    // the calibration attitude -- an unstable equilibrium; the crash log
    // shows the parked flotor tipping 0.5 -> 15 deg over ~2 s until sensing
    // died, forces cut, and it fell. v1 survived force-free rotations only
    // because its 12mm boundary let the released flotor rest ON the physical
    // bowl, mechanically cradled. Any config that parks on a virtual wall
    // MUST keep an active attitude hold.

    // Gravity Feed-forward -- ALL SIX axes, ALWAYS. The rotational entries
    // are the calibrated static torques balancing the CoM tipping moment.
    for (int i=0; i<6; i++) gains.values[i].ff = gravity.values[i];

    // Axis Gains -- always-on servo, bunny-style damping split. The P-term
    // stays k=4000 ALWAYS (its tracking lag + the d-gain carry the 1 N mass
    // bias and keep the flotor stable when released -- do NOT gate p to zero
    // in free space: gravity ff is open-loop and cannot hold the flotor).
    // Damping is blended CONTINUOUSLY from two signals (never mode-switched
    // -- a d-step is a chatter cliff, field note 9):
    //  - CONTACT: d 12 -> 30 with wrench force over DAMP_BLEND_F (bunny's
    //    free d=12 / touch d=30 split, bunny.cpp:935), dissipates the
    //    zero-order-hold energy of stiff contact;
    //  - WALL: d 12 -> 60 across the approach BAND (wallBand above --
    //    starts 0.3mm INSIDE the wall so the detached half-cycle of any
    //    ring is damped too; outside-only damping let unpreloaded walls
    //    bounce). This is the CRITICAL wall damping: it runs
    //    controller-side against the controller's own velocity -- ZERO
    //    phase lag at the wall's ~30 Hz natural frequency, which no
    //    software damper over RPC can match. (The wall spring force never
    //    appears in the wrench, so without this term the servo sat at
    //    free-space d=12 while parked on a 20000 N/m spring: zeta 0.07,
    //    the measured 30 Hz ring.)
    // Free space (>0.3mm from the wall) keeps d=12 (~16 N.s/m total drag,
    // the feel win).
    const double DAMP_FREE    = 12.0;   // N.s/m, bunny free-space value
    const double DAMP_CONTACT = 30.0;   // N.s/m, bunny touch-mode value
    const double DAMP_BLEND_F = 2.0;    // N of wrench force for full contact damping
    const double DAMP_WALL    = 60.0;   // N.s/m at the boundary wall (lag-free)
    double cBlend = fWrench / DAMP_BLEND_F;
    if (cBlend > 1.0) cBlend = 1.0;
    const double dContact = (DAMP_CONTACT - DAMP_FREE) * cBlend;
    const double dWall    = (DAMP_WALL    - DAMP_FREE) * wallBand;
    const double dServo   = DAMP_FREE + ((dContact > dWall) ? dContact : dWall);
    gains.values[0].p = k; gains.values[0].d = dServo;
    gains.values[1].p = k; gains.values[1].d = dServo;
    gains.values[2].p = k; gains.values[2].d = dServo;

    // Offset position trick
    despos.values[0] = raw_x + (fx / k);
    despos.values[1] = raw_y + (fy / k);
    despos.values[2] = raw_z + (fz / k);

    // Orientation holding -- RUN E, THE FIX CANDIDATE: bunny's touch-mode
    // stiff holds (bunny.cpp:1369-1371, exactly). The Run B flight recorder
    // showed the grinding moments are hard presses where hand torque tilts
    // the handle to 4-5 deg through the soft p=10 debug hold, and the p=300
    // wall then fights the hand (rotational vibration 10-13x baseline; the
    // translational force stream stays smooth even at 11 N). Bunny's design
    // answer: hold tilt STIFF (p=50) so hand torque only reaches ~1 deg
    // under load and the walls never engage. This exact hold config flew for
    // weeks in our earlier builds -- launch-stable (see post-mortem above:
    // mid-air parking requires an active attitude hold).
    gains.values[3].p = 50.0; gains.values[3].d = 0.40;
    gains.values[4].p = 50.0; gains.values[4].d = 0.40;
    gains.values[5].p = 10.0; gains.values[5].d = 0.40;

    // TORQUE RENDERING -- ENABLED after the two-stage bring-up:
    // 1. The original tau/angleScale mapping was orders of magnitude too
    //    large (2.4-8.4 N.m at 0.1 N contact -> clamp saturation -> the rot
    //    target slammed rail-to-rail -> grinding). Fixed in
    //    computeHapticWrench: tau_dev = tau_sim * torqueScale (energy-
    //    consistent base ~1e-5 at scale=750/angleScale=5).
    // 2. Log-only verification (rendering off): milli-N.m magnitudes
    //    tracking force cleanly (lever 1-6mm device-space), jitter mean
    //    59 uN.m, sign flips 1% of contact ticks at negligible amplitude.
    // Scene runs torqueScale=3e-4 (deliberate 30x feel gain over physical):
    // hard 8 N press ~0.15 N.m, session-max event 0.54 N.m -- inside the
    // 0.87 N.m tilt clamp ceiling. Lesson kept: bring up any new feedback
    // path LOG-ONLY first; a discontinuously moving target is as bad as
    // jumping gains.
    const bool TORQUE_RENDER = true;
    if (TORQUE_RENDER) {
        despos.values[3] = (float)Clamp(tx / gains.values[3].p, MAX_ROT_OFFSET);
        despos.values[4] = (float)Clamp(ty / gains.values[4].p, MAX_ROT_OFFSET);
        despos.values[5] = (float)Clamp(tz / gains.values[5].p, MAX_ROT_OFFSET);
    }

    // HARD ROTATIONAL LIMIT -- software layer, runs EVERY tick, independent of
    // whether the controller-side ml_ConstrainAxis walls took effect:
    //   (a) no commanded desired rotation may ever exceed its limit (clamped
    //       here unconditionally, so no code path can command past it), and
    //   (b) if the MEASURED rotation is beyond the limit, that axis switches to
    //       emergency pushback: stiff servo target pinned AT the limit. This
    //       total torque saturates at the coil current limits, which is
    //       everything the hardware has.
    // Limits are FLAT: +-ROT_LIMIT_TILT (4 deg) on axes 3/4, +-ROT_LIMIT_YAW
    // (6 deg) on axis 5, everywhere in the workspace (the coupled taper is
    // retired -- see the constants block). Enforcement is software-only
    // (ml_ConstrainAxis disarmed since the grinding bisection).
    const double rh = sqrt(raw_x*raw_x + raw_y*raw_y);
    // Tilt allowance is FLAT (taper retired, see constants block): rotation
    // keeps its full range at every position, so deliberate rotation at a
    // barrier stays well clear of the emergency wall.
    const double tiltAllow = ROT_LIMIT_TILT;
    // Workspace kill switch, TWO TIERS (see constants block): tier 1 =
    // deep AND sliding (a grind in progress); tier 2 = absolute depth.
    // Static presses -- even sustained, even touching the stator -- survive.
    const double r3 = sqrt(rh*rh + raw_z*raw_z);
    double vtan = 0.0;
    if (r3 > 1e-9) {
        const double ux = raw_x/r3, uy = raw_y/r3, uz = raw_z/r3;
        const double vr = vx*ux + vy*uy + vz*uz;
        double vt2 = (vx*vx + vy*vy + vz*vz) - vr*vr;
        vtan = (vt2 > 0.0) ? sqrt(vt2) : 0.0;
    }
    static int grindTicks = 0, deepTicks = 0;
    if (r3 > KILL_RADIUS && vtan > KILL_TAN_V) grindTicks++; else grindTicks = 0;
    if (r3 > KILL2_RADIUS)                     deepTicks++;  else deepTicks  = 0;
    if (grindTicks >= KILL_TICKS || deepTicks >= KILL2_TICKS) {
        g_running = false;
        printf("[HapticDriver] WORKSPACE LIMIT BREACH (%s): |p|=%.2fmm vtan=%.1fmm/s at pos=(%+.1f %+.1f %+.1f)mm -- "
               "%s. Terminating to protect the device.\n",
               (grindTicks >= KILL_TICKS) ? "tier 1: grinding" : "tier 2: absolute depth",
               r3*1000.0, vtan*1000.0,
               raw_x*1000.0, raw_y*1000.0, raw_z*1000.0,
               (grindTicks >= KILL_TICKS) ? "sliding while pressed through the boundary spring onto the stator"
                                          : "pressed deeper than any benign rest pose");
        DumpHapticLog();
        fflush(stdout);
        // Do NOT call ml_Land here: a blocking RPC from inside the
        // library's own callback thread segfaults its non-reentrant RPC
        // machinery (hardware-verified; same library where GetAxisModes
        // segfaults). And _exit, not exit: exit() from this thread runs
        // static destructors while SOFA/GL threads are live -- a
        // teardown race that segfaulted AFTER the BREACH message on a
        // fast bottom jab. The controller keeps levitating on its last
        // gains; the flotor rests against the boundary spring.
        _exit(1);
    }

    bool coupledWallOn = false;
    for (int i = 3; i < 6; i++) {
        const double lim = (i == 5) ? ROT_LIMIT_YAW : tiltAllow;
        if (despos.values[i] >  lim) despos.values[i] =  (float)lim;
        if (despos.values[i] < -lim) despos.values[i] = -(float)lim;

        const double rot = pos_ptr->values[i];
        const double excess = (rot > 0 ? rot : -rot) - lim;
        if (excess > 0) {
            // Blend hold gains -> wall gains over ROT_WALL_RAMP of excess so
            // the torque law is continuous (hard gain switches chatter). With
            // the p=50 holds this wall should essentially never engage --
            // hand torque saturates around 1 deg of tilt.
            double t = excess / ROT_WALL_RAMP;
            if (t > 1.0) t = 1.0;
            gains.values[i].p += (ROT_WALL_P - gains.values[i].p) * t;
            gains.values[i].d += (ROT_WALL_D - gains.values[i].d) * t;
            despos.values[i]  = (rot > 0) ? (float)lim : -(float)lim;
            if (i != 5) coupledWallOn = true;
        }
    }

    // Continuous attitude trace (every 20th tick = 50 Hz): the flight recorder
    // for faults AND stator contact. |xy| is the horizontal radius driving the
    // coupled envelope, allow the current tilt limit; a trailing '*' means a
    // tilt wall is engaged. If a grind/clank still happens, the last lines
    // give (|xy|, tilt, allow) at contact -- retune TILT_FREE_R / TILT_ZERO_R
    // from that data.
    static int rotTrace = 0;
    if ((++rotTrace % 20) == 0) {
        printf("[rot] r=(%+6.2f %+6.2f %+6.2f)deg  p=(%+6.1f %+6.1f %+6.1f)mm  |xy|=%4.1fmm  allow=%.1fdeg%s\n",
               pos_ptr->values[3]*RAD2DEG, pos_ptr->values[4]*RAD2DEG, pos_ptr->values[5]*RAD2DEG,
               raw_x*1000.0, raw_y*1000.0, raw_z*1000.0,
               rh*1000.0, tiltAllow*RAD2DEG, coupledWallOn ? " *" : "");
        fflush(stdout);
    }

    auto currentTime = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = currentTime - g_startTime;

    // 2. Flight recorder: full per-tick state into the ring (see struct docs)
    HapticLogEntry entry;
    entry.timestamp = elapsed.count();
    entry.px = raw_x; entry.py = raw_y; entry.pz = raw_z;
    entry.rx = pos_ptr->values[3]; entry.ry = pos_ptr->values[4]; entry.rz = pos_ptr->values[5];
    entry.fx = fx; entry.fy = fy; entry.fz = fz;
    entry.tqx = tx; entry.tqy = ty; entry.tqz = tz;
    entry.r3 = r3; entry.rh = rh;
    entry.tiltAllow = tiltAllow;
    entry.dServo = dServo;
    entry.wallBand = wallBand;
    entry.desR3 = despos.values[3]; entry.desR4 = despos.values[4]; entry.desR5 = despos.values[5];
    entry.pRotT = gains.values[3].p; entry.pRotY = gains.values[5].p;
    entry.wall = coupledWallOn ? 1 : 0;
    entry.btn = (unsigned char)((g_btn1.load() ? 1 : 0) | (g_btn2.load() ? 2 : 0));
    entry.rawForceNorm = rawForceNorm;
    entry.dampedForceNorm = dampedForceNorm;
    entry.clampedForceNorm = clampedForceNorm;

    if (g_logBuffer.size() < LOG_CAPACITY) {
        g_logBuffer.push_back(entry);
    } else {
        g_logBuffer[g_logWrite] = entry;
        g_logWrite = (g_logWrite + 1) % LOG_CAPACITY;
    }

    ml_SetGainVecAxes(dev, ML_GAINSET_TYPE_NORMAL, gains);
    ml_SetDesiredPosition(dev, despos);

    return 0;
}

// --- EXPORTED FUNCTIONS ---

int StartHaptics() {
    if (g_running) return 1;

    g_logBuffer.clear();
    g_logBuffer.reserve(LOG_CAPACITY); // 100 s ring; overwrites oldest when full
    g_logWrite = 0;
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

    // 3. Radius Constraint -- with an explicit stiff, damped BOUNDARY gainset.
    // The controller's default boundary gains are too weak/underdamped
    // (MLHI_API.md field note 7, now hardware-confirmed): the flotor pushed
    // 0.2-0.3mm THROUGH the 12mm virtual wall onto the physical stator
    // (r3=12.2-12.3 in rot_logs) -- grinding at launch/park and whenever the
    // tool is pressed to the workspace edge. BOUNDARY forces are additive
    // outside the sphere, and the NORMAL servo (p=4000/d=30) stays on inside,
    // so there is no undamped side of this wall and no limit cycle (unlike
    // the reverted CONSTRAINED-wall experiment, see the post-mortem in
    // ARCHITECTURE.md par.6).
    // The wall sits at BOUNDARY_R = 11.5mm, 0.7mm inside the metal.
    // p=16000 is chosen so the wall force hits the driver's 8 N ceiling
    // (MAX_FORCE) exactly at the 12.0mm kill radius: 0.5mm x 16 N/mm = 8 N.
    // The boundary therefore never exerts more than MAX_FORCE -- anyone
    // pushing harder than 8 N reaches 12.0mm and the kill switch ends the
    // session before the wall would need to exceed the force cap (and before
    // the ~12.2mm stator). The 1 N mass bias parks the flotor at ~11.56mm.
    // BOUNDARY DAMPING IS ZERO -- deliberately. The spring term is continuous
    // across the boundary (force grows from zero with penetration), but a
    // boundary d-term switches on discontinuously at the crossing: hand
    // tremor while pressing the wall crosses in/out at audio rates, and the
    // d=60 force steps were the measured edge-press grinding (flight
    // recorder: roughness spikes ON the wall at zero rendered force, tilt
    // wall inactive; steady parking on the wall is silent). The always-on
    // NORMAL servo d=30 provides continuous damping on BOTH sides of the
    // wall. Cost: landing/park is underdamped (zeta ~0.15) -- expect a soft
    // bounce or two on release, not noise. If that bounce ever matters, the
    // fix is a software one-way damper in the tick (ramped, penetrating
    // velocity only), NOT a boundary d-term.
    // p=8000 (halved from 16000, S3): the stability ladder showed the
    // rotate/press-at-wall oscillation follows total coil demand; halving
    // the wall spring halves the stiff-loop gain AND the force a given
    // penetration demands. Feel: 8 N at 1mm penetration (was 0.5mm) --
    // slightly deeper cushion, still firm. d stays 0 (pure spring;
    // damping lives in the approach band, see tick).
    ml_gain_vec_t boundary_gains = {0};
    for (int i = 0; i < 3; i++) {
        boundary_gains.values[i].p = 8000;
        boundary_gains.values[i].d = 0;
    }
    ml_SetGainVecAxes(device_hdl, ML_GAINSET_TYPE_BOUNDARY, boundary_gains);
    ml_SetBoundaryRadius(device_hdl, BOUNDARY_R);
    printf("[HapticDriver] boundary: %.1fmm sphere (production), gains p=%.0f d=%.0f\n",
           BOUNDARY_R * 1000.0, boundary_gains.values[0].p, boundary_gains.values[0].d);
    fflush(stdout);

    // 4. Gravity Calibration -- sanity-checked against known-good envelopes.
    // Observed good calibrations on this device: (0.132 0.904 4.961) and
    // (0.121 0.894 4.943). One bad run returned x=1.198 (10x normal, z low):
    // a phantom 1.2 N sideways push that dragged the parked flotor around the
    // stator bowl (continuous grinding). FindGravity is a physical wiggle --
    // if the flotor is touched or obstructed during it, the result is skewed.
    // Reject out-of-envelope calibrations and retry; never launch with one.
    // In bunny.cpp, they subtract 1 from Z to add mass sensation. The always-on
    // p=4000/d=30 servo (tracking despos) carries this 1 N bias -- it is safe
    // ONLY because those gains are never zeroed.
    const double GRAV_X_MAX = 0.5;                    // N (normal ~0.13)
    const double GRAV_Y_MAX = 1.3;                    // N (normal ~0.90, device-specific offset)
    const double GRAV_Z_MIN = 4.4, GRAV_Z_MAX = 5.4;  // N (normal ~4.95)
    bool gravity_ok = false;
    for (int attempt = 1; attempt <= 3 && !gravity_ok; attempt++) {
        if (ml_FindGravity(device_hdl, &gravity) != ML_STATUS_OK) {
            printf("[HapticDriver] ml_FindGravity FAILED (attempt %d)\n", attempt);
            continue;
        }
        printf("[HapticDriver] gravity ff (attempt %d): (%.3f %.3f %.3f | %.3f %.3f %.3f)\n",
               attempt,
               gravity.values[0], gravity.values[1], gravity.values[2],
               gravity.values[3], gravity.values[4], gravity.values[5]);
        if (fabs(gravity.values[0]) <= GRAV_X_MAX &&
            fabs(gravity.values[1]) <= GRAV_Y_MAX &&
            gravity.values[2] >= GRAV_Z_MIN && gravity.values[2] <= GRAV_Z_MAX) {
            gravity_ok = true;
        } else {
            printf("[HapticDriver] gravity calibration OUT OF ENVELOPE (expect |x|<=%.1f |y|<=%.1f z in [%.1f,%.1f]) - flotor disturbed? retrying...\n",
                   GRAV_X_MAX, GRAV_Y_MAX, GRAV_Z_MIN, GRAV_Z_MAX);
        }
        fflush(stdout);
    }
    if (!gravity_ok) {
        printf("[HapticDriver] gravity calibration failed 3 attempts - ABORTING launch. A bad calibration drags the flotor on the stator; keep hands off the handle during startup and reload the scene.\n");
        fflush(stdout);
        ml_Land(device_hdl);
        ml_Disconnect(device_hdl);
        return 0;
    }
    gravity.values[2] -= 1.0;
    ml_SetGravity(device_hdl, gravity);
    ml_DefyGravity(device_hdl);

    // 4b. Rotational travel guard: SOFTWARE-ONLY. The controller-side
    // constraint machinery (ml_ConstrainAxis + CONSTRAINED gainset) stays
    // disarmed since bisection Run A -- it was exonerated as the grinding
    // source, and keeping enforcement in our tick removes a controller
    // unknown (its mode arbitration cannot even be inspected:
    // ml_GetAxisModes segfaults in this client library's RPC serializer,
    // see seg_fault.txt). Rotational safety: tick software wall (despos
    // clamp + ramped emergency gains p=300, proven holding 6.16 deg on
    // hardware) + coupled tilt envelope + fail-fast fault handler +
    // workspace kill switch.
    printf("[HapticDriver] holds 50/50/10 d=0.4 (production); TORQUE RENDERING ON (desrot trick, offset cap 1.0 deg, scene torqueScale); software walls only, ramp 1.0 deg\n");
    printf("[HapticDriver] S3 PRODUCTION CANDIDATE: 10.0mm wall p=8000, coupled-loop stability probe; loop-state recorder columns; damping band %.1f..%.1fmm; FLAT rot limits; 2-tier kill (absolute=%.1fmm)\n",
           (BOUNDARY_R - 0.0003) * 1000.0, (BOUNDARY_R + 0.0001) * 1000.0, KILL2_RADIUS * 1000.0);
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

// DEPRECATED: the tick no longer applies user damping (bunny-style damping:
// servo d blends 12->30 with contact force; a software one-way damper covers
// the boundary). Kept so existing scenes with a damping attribute still load.
void SetDamping(double damping) {
    g_userDamping.store(damping);
}

void SetScalingFactor(double scale) {
    g_scale.store(scale);
}

} // End extern C
