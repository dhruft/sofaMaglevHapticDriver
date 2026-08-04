# MLHI API Reference (condensed)

Condensed from the *Magnetic Levitation Haptic Interface API 1.50* manual
(Doxygen, CMU Robotics Institute / Microdynamic Systems Laboratory), annotated
with **field notes** from running this driver against the real hardware.
Headers live in `include/ml_*.h`; the client library is `lib/libmlhi_api_linux.a`.

> **Golden rule (learned the hard way):** treat any `ml_` function that
> bunny.cpp does not exercise as suspect until proven on hardware — see
> [Field notes](#field-notes-hardware-truth) at the bottom.

---

## 1. System layout

Three parts: **MLHI head** (the levitated flotor + optical sensing + coils) ↔
**MLHI controller box** (QNX; runs the levitation servo, the PIDF controller,
and the RPC server; keeps the flotor stable even if the client is overwhelmed)
↔ **client PC** (Linux/Windows; this driver) over crossover Ethernet
(ours: `192.168.0.2`) or USB 2.0. All client calls are RPCs to the controller.

Apps can also run *on* the controller (`PROTOCOL_UDP` + `ADDRESS_SELF`), at the
cost of competing with the max-priority servo processes.

## 2. Coordinate system & units

Right-handed frames. Flotor frame **F** (origin at center of the hemispherical
flotor, attached to the handle) coincides with stator frame **S** at pose
`0,0,0,0,0,0`; the **y** axis of S points at the fiducial mark on the stator
housing. A user frame **U** could be set via `ml_SetFrame` — **but SetFrame /
GetFrame are Not Yet Implemented** in this API version.

**Rotation naming (manual §1.3):** positive roll φ about **y**, pitch θ about
**x**, yaw ψ about **z**. But the axis enum says index 3 = "X rotation" =
`ML_AXIS_PITCH`, index 4 = "Y rotation" = `ML_AXIS_ROLL` — while the position
docs list arrays as `[x, y, z, roll, pitch, yaw]`. The manual contradicts
itself about whether `values[3]` is roll-about-y or pitch-about-x — but the
question is **resolved on hardware** (field note 6): `values[3..5]` are
rotations about x/y/z respectively, exactly as bunny treats them.

Units (SI throughout): force N, torque N·m, length m, angle rad, time s,
temperature °C, potential V, current A. Gains: translational `P(N/m)
I(N/ms) D(Ns/m) F(N)`; rotational `P(Nm/rad) I(Nm/rads) D(Nms/rad) F(Nm)`.

## 3. Core concepts

### Gainsets (`ml_gainset_type_t`)
A gainset = PIDF params for all 6 axes. Four of them:

| Gainset | Applies when |
|---|---|
| `NORMAL` | ordinary PIDF control (what the tick rewrites every ms) |
| `LOCKED` | an axis locked via `ml_LockAxis` |
| `CONSTRAINED` | an axis is **outside** its `ml_ConstrainAxis` limits |
| `BOUNDARY` | flotor is **outside** the boundary sphere; these forces are **added** to NORMAL/LOCK forces |

### Axis modes (`ml_axis_mode_t`)
Per-axis: `NORMAL` (PID), `LOCKED`, `CONSTRAINED`, `BOUNDARY` (internal).

### Control levels are mutually exclusive
Position (`ml_SetDesiredPosition`), velocity (`ml_SetVelocity`), force
(`ml_SetForce*`), and raw current (`ml_SetCurrents`) commands **replace or
nullify each other**: issuing one switches the controller's management mode,
and the transitions "may not always result in stable operation". E.g. calling
`ml_SetForces` after position control bypasses the PIDF entirely. (The grasp
axis is independent of the six principal axes.)

### Connection modes
One client may hold **Command mode** (set + get) at a time; any number may
attach **Receive-Only** (get only). `ml_Connect(&hdl, addr)` returns the device
handle used as the first argument of every other call.

## 4. Function reference

Return convention: `ML_STATUS_OK (0)` on success;
`ML_STATUS_INVALID_DEVICE_HANDLE` for a bad handle;
`ML_STATUS_COMM_CONNECTION` on RPC failure. Setters generally guarantee
no-change-on-error. Only extra semantics are noted below.

### High level

| Function | Purpose / notes |
|---|---|
| `ml_Takeoff(hdl)` | Levitate from powered-down to pose `[0,0,0,0,0,0]` with default gains. **Blocks** until done. `ML_STATUS_FLOTOR_TAKEN_OFF` if already up. |
| `ml_Land(hdl)` | Gradually zero all gains on all 6 axes, landing the flotor. **Blocks.** |
| `ml_SetGainVecAxes(hdl, gainset, ml_gain_vec_t)` / `ml_GetGainVecAxes` | Set/get all 24 PIDF values of a gainset at once. (The tick calls the setter every 1 ms.) |
| `ml_SetGainVecAxis` / `ml_GetGainVecAxis` | One axis's 4 PIDF values in a gainset. |
| `ml_SetGainVecSingle` / `ml_GetGainVecSingle` | One gain component (P/I/D/FF) of one axis. |
| `ml_ResetGainVecAxes(hdl, gainset)` | Smoothly reset a gainset to system defaults over a few seconds. |
| `ml_SetGainVecGrasp` / `ml_GetGainVecGrasp` | **Not Yet Implemented.** |
| `ml_FindGravity(hdl, &gravity)` | Calibrates the anti-gravity feed-forward wrench. **Blocks and wiggles the flotor** — never call mid-simulation, and don't touch the flotor during it. Calibrated **at the center pose** (open-loop elsewhere — see field notes). |
| `ml_SetGravity(hdl, gravity)` | Store a gravity wrench (in the user frame). |
| `ml_GetGravity(hdl, &gravity)` | Read the stored gravity wrench. |
| `ml_DefyGravity(hdl)` | Copy the stored gravity wrench into the NORMAL gainset's FF terms. Proper sequence: Find → Set → Defy. |
| `ml_LockAxis(hdl, axis)` | Lock an axis at its current position (LOCKED gainset). |
| `ml_UnlockAxis(hdl, axis)` | Return an axis to NORMAL (undoes Lock **and** Constrain). |
| `ml_ConstrainAxis(hdl, axis, min, max)` | Virtual walls on one axis (m or rad). Outside the range the CONSTRAINED gainset pushes back; desired positions get **clipped** to the range; a flotor already outside is moved to the nearest bound. Re-call to adjust; `ml_UnlockAxis` to remove. |
| `ml_GetAxisModes(hdl, &modes)` | Read the 6 axis modes. ⚠ **SEGFAULTS in our client library** — see field notes. |
| `ml_SetBoundaryRadius(hdl, r)` / `ml_GetBoundaryRadius` | Spherical workspace bound (m). Outside it, BOUNDARY-gainset forces push back toward the surface, **additive** to NORMAL/LOCK. |
| `ml_SetFrame` / `ml_GetFrame` | User coordinate frame offset **from the default frame**. **Not Yet Implemented.** |

### Haptic interaction

| Function | Purpose / notes |
|---|---|
| `ml_GetActualPosition(hdl, &pos)` | Current pose `[x,y,z (m), rot3,rot4,rot5 (rad)]`. `pos.isOutOfRange` flags an illegal pose. |
| `ml_GetVelocity(hdl, &vel)` | Current 6-vector velocity (m/s, rad/s) from the controller's own kinematics. |
| `ml_SetForces(hdl, wrench)` / `ml_GetForces` | Apply/read the full 6-DOF wrench (N, N·m). Switches to force-control mode (see §3). |
| `ml_SetForceAxis` / `ml_GetForceAxis` | Single-axis force/torque. Same mode caveat. |
| `ml_GetButtonStatus(hdl, &btn)` | Handle buttons; `btn.left` / `btn.right`, non-zero = pressed. (Prefer the callback.) |
| `ml_SetServoFrequency(hdl, hz)` / `ml_GetServoFrequency` | Servo + tick-callback rate. Default **1000 Hz**, valid 100–10000. `ML_STATUS_DATA_TIME_OUT_OF_RANGE` outside that. ⚠ our tick's velocity estimate hardcodes 1 kHz — change both or neither. |

### Robotic (PIDF desired state)

| Function | Purpose / notes |
|---|---|
| `ml_SetDesiredPosition(hdl, pos)` | New PIDF target pose (the despos trick calls this every tick). May return `ML_STATUS_POS_OUT_OF_RANGE` outside the position boundaries; constrained axes clip instead. |
| `ml_GetDesiredPosition(hdl, &pos)` | Read the current target. |
| `ml_SetVelocity(hdl, vel)` | Command a desired 6-vector velocity. Mode-switch caveat (§3). |

### Callbacks

Register/unregister pairs; re-registering overwrites. First argument of every
callback is the device handle.

| Event | Register / payload |
|---|---|
| Tick (servo interval start) | `ml_RegisterCallbackTick(hdl, fn)` — `fn(hdl, ml_position_t*)` with the just-computed pose. Fires at the servo frequency. **This is the driver's 1 kHz loop.** |
| Button change | `ml_RegisterCallbackButtonPressed` — `fn(hdl, ml_button_t)`. |
| Fault change | `ml_RegisterCallbackFault` — `fn(hdl, ml_fault_t)` on ready→fault **and** fault→ready (value 0 = cleared). Default if unregistered: print + close the connection. |
| Boundary violation | `ml_RegisterCallbackFlotorBoundaryViolation` — `fn(hdl, ml_boundary_violation_t*)`: 7 ints, [0..5] per-axis constraint violation (−1 min / +1 max / 0), [6] sphere violation. |
| Coil overtemp | `ml_RegisterCallbackOvertemp` — `fn(hdl, ml_temps_t*)` with 6 estimated coil temps. Default if unregistered: **emergency shutdown**. |

### Miscellaneous

| Function | Purpose / notes |
|---|---|
| `ml_Connect(&hdl, addr)` / `ml_Disconnect(hdl)` | Open/close the RPC connection. |
| `ml_GetFault(hdl, &fault)` | Poll the fault bitmap (see §6). 0 = no fault. |
| `ml_ResetFault(hdl)` | Attempt fault → READY; succeeds only once all fault conditions are physically cleared. |
| `ml_GetTemp(hdl, &temps)` | Estimated temps of the 6 coils (°C). |
| `ml_GetVersion(hdl, cbuf, sbuf)` | Client + server API version strings. |
| `ml_Shutdown(hdl)` | **Reboots the controller box.** |

### Low level ("use at your own risk")

Direct hardware access; can command values harmful to the hardware.

| Function | Purpose / notes |
|---|---|
| `ml_SetCurrents(hdl, currents)` / `ml_GetCurrents` | Raw per-coil currents (A). Clipped to limits (returns `DATA_CURRENT_OUT_OF_RANGE` after writing clipped values). Mode-switch caveat (§3). |
| `ml_SetCurrentLimits` / `ml_GetCurrentLimits` | Per-coil current caps; all outputs (client or controller) are clipped to them. |
| `ml_SetGraspCurrent(Limit)` / `ml_GetGraspCurrent(Limit)` | Grasp-axis current + cap (independent 7th axis). |
| `ml_SetSpeedLimits(hdl, maxspeeds)` / `ml_GetSpeedLimits` | Per-axis speed caps. **Exceeding one shuts down all forces** and fires the fault callback (`FLOTOR_OVERSPEED`). Negative values → `DATA_SPEED_OUT_OF_RANGE`. |
| `ml_GetCellPosition(hdl, &a, &b, &c)` | Dewarped (x, y) of the LED spots on the three lat cells (m); `isValid` per cell. |
| `ml_GetRawCellData(hdl, &raw)` | 12 raw PSD voltages (±10 V). |
| `ml_SetLatCellOffset` / `ml_GetLatCellOffset` | Lat-cell calibration offsets `[x(m), y(m), t(rad)]` ×3 — only with a calibration fixture in place. |
| `ml_GetLatCellLimit(hdl, &limit)` | Max x/y range of the lat cells (m). |
| `ml_SetAuxDac(hdl, volts)` | Aux diagnostic output, clamped to ±10 V. |

## 5. Key types (ml_types.h)

| Type | Shape |
|---|---|
| `ml_position_t` | `float values[6]` = `[x,y,z, rot3,rot4,rot5]` + `int isOutOfRange` |
| `ml_gain_pid_t` | `p, i, d, ff` (all `ml_gain_t` = float) |
| `ml_gain_vec_t` | `ml_gain_pid_t values[6]` |
| `ml_float6_t` | `float values[6]` — aliased as `ml_forces_t`, `ml_velocities_t`, `ml_temps_t`, `ml_currents_t` |
| `ml_button_t` | `int left, right` (non-zero = pressed) |
| `ml_fault_t` | `unsigned int value` — bitmap of `ml_fault_type_t` |
| `ml_boundary_violation_t` | `int values[7]` |
| `ml_axis_mode_vec_t` | `enum ml_axis_mode_t axis_mode[6]` |
| `ml_sensor_t` / `ml_sensor_offset_t` / `ml_sensor_raw_data_t` | lat-cell readouts / offsets / 12 raw voltages |
| `ml_device_handle_t` | opaque `ml_device_t*` from `ml_Connect` |

Axis indices: 0=X, 1=Y, 2=Z, 3=X_ROT(`PITCH`), 4=Y_ROT(`ROLL`), 5=Z_ROT(`YAW`),
6=`GRASP`. (Note the pitch/roll naming clash with §2.)

Fault bits: `SENSOR_OUT_OF_RANGE=1`, `COIL_OVERTEMP=2`,
`COIL_OVERCURRENT=4` (~2 A avg over 1 min), `FLOTOR_OVERSPEED=8`.

## 6. Constants & status codes

`ml_constants.h`: `ML_NUM_AXES/COILS=6`, current range ±3.5 A, coil temp range
0–250 °C, servo 100/**1000**/10000 Hz (min/default/max).

`ml_error.h` (subset): `OK=0`, `DATA_GAIN_OUT_OF_RANGE=0x1`,
`DATA_AXIS_INVALID=0x4`, `DATA_POS_OUT_OF_RANGE=0x5`,
`DATA_FORCE_OUT_OF_RANGE=0x6`, `DATA_CURRENT_OUT_OF_RANGE=0x7`,
`DATA_TIME_OUT_OF_RANGE=0x8`, `INVALID_DEVICE_HANDLE=0x9`,
`DATA_SPEED_OUT_OF_RANGE=0xa`, `NULL_POINTER=0xf`, `COMM_CONNECTION=0x10`,
`MEMORY_EXHAUSTED=0x60`, `THREAD_ERROR=0x61`, `FLOTOR_LANDED=0x100`,
`FLOTOR_TAKEN_OFF=0x200`, `FLOTOR_OFFLINE=0x300`, `FLOTOR_OVERHEAT=0x400`.

## 7. Field notes (hardware truth)

Empirical findings on **our** device + the shipped `libmlhi_api_linux.a` that
override or extend the manual. Cross-reference: `ARCHITECTURE.md` §6/§10/§12.

1. **`ml_GetAxisModes` segfaults the client.** Crashes inside the library's own
   RPC argument serializer (`serialize_int` ← `dealwith_function_argument_in` ←
   `invoke_remote_function`, see `seg_fault.txt`). Never call it; verify
   constraints via the checked `ml_ConstrainAxis` return codes instead.
2. **Not Yet Implemented** (per the manual's own Todo list): `ml_SetFrame`,
   `ml_GetFrame`, `ml_SetGainVecGrasp`, `ml_GetGainVecGrasp`, and
   `ml_SetDesiredPosition`'s boundary validation.
3. **Gravity feed-forward is open-loop.** `ml_FindGravity` calibrates at the
   center pose; coil force constants change with flotor position, so FF alone
   cannot hover the flotor — something closed-loop (always-on servo, or walls
   to rest on) must hold it. A deliberate FF deficit (bunny's `z − 1 N` mass
   bias) is only safe with the always-on servo carrying it.
4. **A fault cuts ALL forces** and the flotor drops dead until
   `ml_ResetFault` + re-takeoff (this driver instead fails fast: log dump +
   `exit(1)`). `SENSOR_OUT_OF_RANGE` is the one we hit in practice — from tilt.
5. **"Grinding" is usually CONTROL CHATTER, not metal — check the servo
   before blaming the stator.** A weeks-long hunt attributed a grinding
   sound to mechanical stator contact; a bisection at a 6 mm workspace
   (nowhere near metal) proved the sound was the rotational emergency wall
   fighting hand torque let through by a too-soft attitude hold (see
   `ARCHITECTURE.md` §6 grinding post-mortem). The only *confirmed* metal
   contact was translational: pushing 0.2–0.3 mm through a weak default
   boundary wall to ~12.2 mm. The tilt-vs-radius coupled envelope (tilt
   allowance 4° → 1.5° over horizontal radius) remained briefly in the
   driver as insurance — gap-clearance physics is real — but its original
   supporting observations are contaminated by chatter; a perimeter-mapping
   run with the quiet build will re-derive the true mechanical envelope.
6. **Rotation index mapping — hardware-confirmed, the enum is correct:**
   `values[3]` = forward/back (toward/away) tilt (X_ROT), `values[4]` =
   side-to-side tilt (Y_ROT), `values[5]` = clockwise/counterclockwise twist
   about vertical (Z_ROT).
7. **Boundary/constrained gainsets matter — defaults confirmed too weak.**
   Their forces are what catch a falling or over-rotated flotor, and the
   controller defaults let the flotor push 0.2–0.3 mm *through* the 12 mm
   virtual boundary onto the physical stator (~12.2 mm; measured r3=12.2–12.3
   while "parked") — grinding at launch, at rest, and on every press to the
   workspace edge. Configure `ML_GAINSET_TYPE_BOUNDARY` explicitly (driver:
   p=8000, d=0 translational, radius 10.0 mm — chosen from the coil-demand
   stability ladder, see note 15; the 1 N bias parks the flotor at ~10.1 mm,
   far off the metal). Safe with an
   always-on NORMAL servo inside the wall; boundary forces are additive.
8. **The released flotor parks at the bottom of the workspace.** With the
   tracking-servo rendering scheme nothing anchors position in free space, so
   the 1 N mass bias sinks the flotor ~12 mm straight down onto the stator
   whenever the handle is let go — that is its *normal rest pose*, physically
   in contact. Any software guard must leave that pose force-free: a
   zero-tilt wall keyed to 3D radius hammered torque into the resting flotor
   from the moment the scene opened (continuous horrible noise, untouched).
   Key guards to horizontal radius instead.
8b. **Boundary damping terms chatter under a pressing hand — and the safe
   replacement has two requirements.** The BOUNDARY spring force is
   continuous across the crossing (grows from zero), but a boundary d-term
   switches on discontinuously: hand tremor crosses in/out at audio rates,
   stepping d=60 × tremor velocity = the measured edge-press grinding. Run
   the boundary as a pure spring, and re-supply damping SAFELY:
   (1) ramp the NORMAL-gainset d with penetration (controller-side = zero
   phase lag; a pure spring wall with only free-space servo damping rings
   at its ~30 Hz natural frequency — measured ±0.19 mm RMS, felt as
   bounce+buzz); (2) any software damper must use a LOW-LAG velocity — the
   α=0.1 haptics pipeline is ~60–85° late at 30 Hz, and a damper ~90° late
   is a spring, past 90° an exciter. Bidirectional is fine once the force
   ramps from zero at the surface; the sin was step-engagement, not
   direction. THIRD lesson (the preload asymmetry): damping only OUTSIDE
   the wall is not enough — walls the gravity/bias preload does NOT press
   the flotor into (lateral/top; only the bottom wall is preloaded) let it
   detach and re-impact every ring cycle, the detached half-cycle flying
   undamped: a self-sustaining bounce (measured: lateral buzz, 31 Hz park
   ring). Damp a BAND spanning the surface (~0.3 mm inside to ~0.1 mm
   outside), not just the outside.
9. **Hard gain switches chatter audibly.** Discontinuously swapping an axis's
   NORMAL gains at a threshold (p=10 ↔ p=300 at a wall boundary) buzzes at
   1 kHz. Blend gains continuously over a small band (the driver ramps over
   0.5° of excess) so the torque law has no step.
10. **`ml_FindGravity` results must be sanity-checked.** The calibration is a
    physical wiggle; if the flotor is touched or obstructed during it, the
    returned ff is silently skewed. This device's known-good envelope:
    x≈0.13 N, y≈0.90 N (real device-specific offset), z≈4.95 N. One bad run
    returned x=1.198 N (10×) — a phantom sideways force that dragged the
    parked flotor around the stator bowl for the whole session. The driver
    validates against the envelope, retries up to 3×, and aborts launch
    rather than run on a bad calibration. Keep hands off the handle during
    startup.
13. **Terminating from the RPC callback thread requires `_exit`.** Two
    hardware-verified crash modes when ending the process from inside the
    tick/fault callback: (a) any blocking RPC (e.g. `ml_Land`) reenters the
    client library's non-reentrant machinery → segfault; (b) plain `exit()`
    runs atexit handlers and static destructors while SOFA/GL threads are
    live → teardown race, segfault after the shutdown messages. Print,
    fflush, dump the log, then `_exit(1)`.
14b. **The controller-side boundary spring is NOT covered by your force
    clamp.** `MAX_FORCE`-style clamps only bound the wrench the driver
    renders; the BOUNDARY gainset delivers p × penetration without limit —
    a hard press through the wall demanded 10–14 N of coil force in
    testing. Budget coil demand with the spring constant, not the clamp.
15. **Coil-demand stability boundary: don't run high wall force + high hold
    torque far off-center.** The actuation matrix's axis-decoupling is
    calibrated at the center pose and degrades toward the rim; two
    individually-stable stiff loops (translational wall + attitude hold
    under load) cross-couple into a sustained oscillation when TOTAL coil
    demand exceeds a radius-dependent threshold. Measured ladder (identical
    rotate-and-hold protocol): 11.5 mm wall tipped at 8 N + ~1 N·m;
    10.5 mm needed a 10–14 N press-through; 9.0 mm never tipped.
    Production: 10.0 mm wall with p=8000 (half gain, half force per mm) —
    validated quiet at max effort. Bunny's ±5 mm cube kept it in the good
    region all along.
14. **Grinding requires motion — kill on sliding, not on pressing.** Static
    contact with the stator (~12.2 mm) is benign: v1's released flotor
    rested there for months. A workspace kill switch keyed on depth alone
    ends sessions for ergonomically easy sustained presses (straight down:
    hand + gravity + bias aligned). Gate the grind tier on tangential
    speed (deep AND sliding); keep a deeper absolute tier as the backstop.
11. **A flotor parked mid-air (on a virtual wall) MUST keep an active
    rotational hold.** The rotational gravity ff entries balance the CoM
    tipping torque only at the calibration attitude — an unstable
    equilibrium. With zero rotational stiffness the parked flotor tips
    0.5→15° over ~2 s, exits sensing, all forces cut, and it falls
    (hardware-verified, twice). A flotor resting on the physical bowl (12 mm
    boundary, à la v1/bunny idle) is mechanically cradled and survives
    force-free rotations; a mid-air park does not. Also: always apply the
    ff on all six axes — the rotational entries are anti-tipping torques,
    not optional extras.
12. **Attitude holds must be stiff enough that emergency walls never engage
    in normal handling.** Hand torque during a hard press is ~0.5–1 Nm: at
    hold p=10 that's 4–5° of tilt (into the walls → chatter = "grinding");
    at bunny's touch-mode p=50 it's ~1° (walls untouched, quiet). If a wall
    engages during normal use, stiffen the hold — don't tune the wall.
