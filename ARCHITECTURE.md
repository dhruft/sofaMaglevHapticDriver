# MAGLEV ↔ SOFA Haptic Architecture

How the HapticDriver plugin connects the MAGLEV (MLHI) magnetic levitation haptic
device to a SOFA simulation, and how two loops running at very different rates
produce stable, crisp force feedback.

---

## 1. Big Picture

Two loops, two rates, never waiting on each other:

```
 HUMAN HAND
     │ moves flotor
     ▼
┌────────────────────────┐  Ethernet/RPC   ┌─────────────────────────────────────────┐
│  MAGLEV controller box │ ──────────────► │  CLIENT MACHINE                         │
│  (192.168.0.2)         │                 │                                         │
│  - levitates flotor    │   tick @ 1kHz   │  ┌───────────────────────────────────┐  │
│  - optical pos sensing │ ──────────────► │  │ HAPTIC THREAD (1000 Hz)           │  │
│  - runs PD servo       │                 │  │ tick_callback():                  │  │
│                        │ ◄────────────── │  │  pos → atomics → mini-LCP-solve   │  │
│                        │  gains + despos │  │  → force → despos trick           │  │
└────────────────────────┘                 │  └───────▲───────────────┬───────────┘  │
                                           │   atomics│(pos)          │ constraint   │
                                           │          │               │ problem      │
                                           │  ┌───────┴───────────────▼───────────┐  │
                                           │  │ SOFA THREAD (~100 Hz, dt=0.01)    │  │
                                           │  │  AnimateBegin: read pos → ghost   │  │
                                           │  │  free motion + collision + LCP    │  │
                                           │  │  AnimateEnd: publish LCP snapshot │  │
                                           │  └───────────────────────────────────┘  │
                                           └─────────────────────────────────────────┘
```

| Loop | Rate | Why |
|---|---|---|
| MAGLEV servo tick | **1000 Hz** (`ML_SERVO_INTERVAL_DEFAULT`, configurable 100 Hz–10 kHz) | Haptic stability/transparency needs ~1 kHz; anything slower feels mushy or buzzes |
| SOFA simulation | **~100 Hz** (`dt=0.01` in the scene) | FEM + collision + constraint solving is expensive |

So **~10 haptic ticks happen per SOFA step**. The entire architecture exists to
hide that mismatch. The velocity estimate in `tick_callback` hardcodes the
1 kHz assumption (`Δpos × 1000.0`) — if `ml_SetServoFrequency` is ever used,
that must change too.

---

## 2. Components & Roles

| Piece | File | Role |
|---|---|---|
| MLHI API | `include/ml_*.h`, `lib/libmlhi_api_linux.a` | RPC client to the controller box; delivers the 1 kHz tick callback — condensed reference + hardware field notes in `MLHI_API.md` |
| C driver core | `src/HapticDriver.cpp` | `tick_callback` (the 1 kHz loop), lifecycle, atomics, safety |
| SOFA component | `src/SOFAHapticDevice.{h,cpp}` | Scene-graph object: exposes `position` Data, bridges tick thread → `LCPForceFeedback` |
| SOFA haptics | `Sofa/Component/Haptics/.../LCPForceFeedback.{h,inl,cpp}` | Multirate bridge: snapshots the contact LCP, re-solves it at 1 kHz |
| Scene | `scenes/Inverse3_Demo-03_DeformableSphere.scn` | God-object setup: ghost MO + spring-coupled instrument |

---

## 3. Data Crossing Between Threads

Two one-way channels; neither thread ever blocks on the other.

### Device → SOFA: atomics
Every tick stores pose into `std::atomic<double>` globals (`g_posX/Y/Z`,
`g_rotX/Y/Z`, `g_velX/Y/Z`, buttons). Once per SOFA step, on
`AnimateBeginEvent`, `SOFAHapticDevice::handleEvent` samples the latest values
and writes them into `d_position`. Intermediate ticks are simply dropped —
SOFA only needs the current pose.

### SOFA → Device: a constraint problem, **not** a force
On `AnimateEndEvent` (after the constraint solve), `LCPForceFeedback::handleEvent`
snapshots into a **triple buffer** (`mCP[3]`, `mConstraints[3]`, `mVal[3]`):

1. the solved LCP problem (matrices, compliance, tolerances),
2. the contact constraint Jacobian **J**,
3. the instrument's free-motion position the Jacobian was built around.

The haptic thread flips to the newest buffer at the start of each force
computation; `lockConstraintProblem` prevents SOFA from recycling a buffer the
haptic thread still reads. (Note: the buffer-id handoff relies on plain
`unsigned char` writes — the `// TODO: memory barrier` comments in
`LCPForceFeedback.inl` are a known SOFA wart.)

**Why not just send a force?** A force sampled at 100 Hz and held constant
feels like a staircase: pushing 5 mm into a wall between frames produces no
force increase until the next frame, leaks energy, and goes unstable at high
stiffness.

---

## 4. The 1 kHz Tick Pipeline (`tick_callback`)

Every millisecond, on the RPC callback thread:

1. **Read pose** — raw flotor position (±12 mm workspace) and rotation
   (values[3..5], small angles about x/y/z), multiply position by `scale`
   (750 in the scene → ±9 SOFA units), store atomics.
2. **Estimate velocity** — finite difference `Δpos × 1000`, then:
   - *deadband* 10 µm (differentiation amplifies sensor noise ×1000),
   - *low-pass filter* α = 0.1 (~10 ms time constant).
3. **Compute wrench** — `s_instance->computeHapticWrench(raw pos, raw rot)` →
   `LCPForceFeedback<Rigid3>::computeWrench`, the mini-solve (§5). Scale,
   `positionOffset` and `angleScale` are applied *inside* this call — the single
   place the device↔SOFA mapping lives (the offset used to be skipped here, a
   latent 1 kHz force error whenever `positionOffset ≠ 0`). Reciprocity too:
   `f /= scale`; torques map through the scene-tunable `torqueScale` (sim
   torques carry a sim-length dimension — dividing by `angleScale` was the
   grinding-scale bug, see §6). **Torques render via the desrot trick** (§6).
4. **Damping (bunny-style, three-signal blend)** — the old software
   `f -= v · damping` term is removed. The servo d-gain blends continuously:
   **12 (free) → 30 (contact**, wrench force over 2 N — bunny's free/touch
   split**) → 60 (on the wall**, boundary penetration over 0.4 mm**)**. The
   wall term is the critical one and runs controller-side — zero phase lag
   at the wall's ~30 Hz natural frequency (the wall spring force never
   appears in the wrench, so without it the servo sat at free-space d=12 on
   a 20000 N/m spring: ζ=0.07, a measured 30 Hz ring). Both wall terms act
   over an **approach band spanning the surface** (0.3 mm inside → 0.1 mm
   outside): outside-only damping let *unpreloaded* walls bounce — gravity
   + the 1 N bias preload only the bottom wall, so lateral/top presses
   detached and re-impacted every ring cycle with the detached half-cycle
   undamped (the measured lateral buzz and post-jab park ring). A
   **bidirectional software band damper** (c=60, capped 4 N) assists, fed
   by a dedicated fast radial velocity (α=0.5, ~15° lag at 30 Hz) — the
   heavy α=0.1 pipeline is ~60–85° late at 30 Hz, which turned the first
   (one-way) damper into a near-quadrature no-op.
5. **Clamp** — ±8 N per axis (`MAX_FORCE`).
6. **Render via position servo** (§6) — send gains + desired position.
7. **Log** — timestamped force norms appended to an in-memory buffer, dumped
   to `haptic_log.csv` on shutdown.

---

## 5. The Multirate Trick: Re-solving the LCP at 1 kHz

`LCPForceFeedback::doComputeForce`, called from the tick with the *live* device
position:

```
dx = (device pose now) − (instrument free-motion pose from last SOFA step)
     // 6-DOF: with derivRotations=true the angular displacement (quaternion
     // difference → rotation vector) is part of dx, so twisting the hand
     // shifts violations too
violations += J · dx          // "how deep are last frame's contacts, given my hand NOW?"
solveTimed(tol, maxIt=100, timeout=0.8 ms)   // re-solve the contact LCP
W = Jᵀ λ · forceCoef          // contact impulses → full wrench (force + torque)
```

- Contact **geometry** (J) is frozen for one SOFA step (~10 ms), but the contact
  **force** is recomputed against the live hand position every 1 ms → walls feel
  stiff and immediate, not sampled-and-held.
- `solverTimeout = 0.8 ms` hard-caps the solve to fit the 1 ms tick budget.
- Because both the instrument and the FEM sphere contribute
  `LinearSolverConstraintCorrection`, the LCP's compliance includes the
  deformable body — pressing the sphere feels soft, the rigid floor feels hard.
  `FrictionContactConstraint` puts friction cones in the same LCP, so tangential
  friction is felt too.
- **Residual artifact:** contacts that didn't exist at the last collision
  detection aren't in J — a brand-new contact is felt one SOFA step late.

---

## 6. Force Rendering on the Hardware: the Desired-Position Trick

The MLHI API has a direct `ml_SetForces`, but the driver deliberately renders
through the controller's own **PD position servo** instead:

```
k = 4000 N/m, d = 30            (translation axes, ALWAYS ON)
desired_position = actual_position + F / k      →  servo produces  k·(despos − pos) ≈ F
```

Why this beats raw force commands:
- **Network robustness** — the PD law runs *on the controller box*. A late RPC
  tick means the flotor keeps rendering the last spring target instead of going limp.
- **Bounded failure** — max offset is 8 N / 4000 = **2 mm**, so a stale command
  can never fling the flotor across its 12 mm workspace.

Rotation axes hold the handle level — **bunny's touch-mode 50/50/10 (d=0.4),
production setting, hardware-verified quiet**. The stiffness is not a feel
preference, it is chatter prevention: a stiff tilt hold keeps hand torque
under hard presses at ~1° of tilt, so the emergency walls below never engage.
A soft hold (the retired p=10 debug config) lets the same hand torque carry
the handle to 4–5°, where the p=300 wall fights the hand at audio rates —
that WAS the "grinding" noise (see the grinding post-mortem below). Stiff
tilt holds also keep the LED spots on the lat cells (tilting far enough off
→ `SENSOR_OUT_OF_RANGE` → the controller cuts **all** forces).

**Axis mapping (hardware-confirmed, matches the enum):** `values[3]` =
forward/back (toward/away) tilt about x, `values[4]` = side-to-side tilt
about y, `values[5]` = clockwise/counterclockwise twist (yaw) about vertical.

A **software-only rotational travel guard** backs the hold up (limits: **±4°
tilt** (`ROT_LIMIT_TILT`, axes 3/4), **±6° yaw** (`ROT_LIMIT_YAW`)): a
per-tick wall that unconditionally clamps every commanded desired rotation to
its limit and, if the *measured* rotation exceeds it, blends that axis's
gains continuously (over `ROT_WALL_RAMP` = 1°) up to emergency values (p=300)
with the servo target pinned at the limit — total torque saturates at the
coil current limits. The controller-side machinery (`ml_ConstrainAxis` +
CONSTRAINED gainset) is **deliberately disarmed**: the grinding bisection
exonerated it as the noise source, but keeping enforcement in our tick
removes a controller unknown — its gainset arbitration cannot even be
inspected (`ml_GetAxisModes` segfaults inside this client library's own RPC
serializer — see §12), and a sparse CONSTRAINED vector (we only filled the
rotational axes; bunny fills all six, `bunny.cpp:1544`) is a standing
foot-gun. A 50 Hz `[rot]` attitude/position trace runs continuously as a
flight recorder, and the fault handler prints the last pose.

**Coupled pose envelope: RETIRED (history kept).** Rotation limits are FLAT
— ±4° tilt / ±6° yaw everywhere in the workspace. The envelope's taper
(4° at center shrinking toward the rim, later floored at 1.5°) was built on
chatter-contaminated evidence (the "grinding at the rim while tilted"
events were hold/wall chatter; the only *confirmed* metal contact was
translational at ~12.2 mm through a weak wall), and each version of it
violated the walls-never-fight-the-hand rule in a new way: the zero-at-rim
version engaged on sensor noise; the 1.5°-floor version fought *deliberate
rotation* (flight recorder: rotating at a barrier, tilt 2.35° vs 1.5°
allowance, 92 wall ticks at 12× baseline roughness = the rotate-into-wall
buzz — while plain presses were clean at baseline). Rotation is a
first-class input; a limit sized for incidental tilt cannot bound it. If
the perimeter-mapping run ever shows real tilt+radius contact in the
recorder, reintroduce a data-driven envelope — never a guessed one.

Hardware-taught details of the rotational wall (still current):

- **Wall gains blend in continuously** (hold gains at the limit → full
  p=300/d=1.0 over `ROT_WALL_RAMP` = 1° of excess). A hard gain switch at
  the boundary chatters audibly at 1 kHz; a continuous torque law cannot.
  (The ramp softens engagement — but the real chatter prevention is
  keeping walls out of reach of normal handling entirely: the stiff hold
  bounds incidental tilt at ~1°, and the flat 4° limit leaves deliberate
  rotation ~1.5° of margin.)
- (Historical, from the retired envelope era: any guard must leave the
  released flotor's rest pose force-free — the 3D-radius version of the
  taper hammered torque into the parked flotor at scene-open.)

The `[rot]` trace prints `|xy|` and the live `allow` limit plus a `*` when a
tilt wall is engaged, so any remaining contact event yields the exact
(radius, tilt, allowance) triple for retuning. Escalation lever if leveling
alone is not enough: also push the *position* inward when tilted (a radial
despos clamp through the k=4000 servo) — not implemented in v1.

Every axis carries the calibrated gravity feed-forward
(`ml_FindGravity`, with `gravity.z − 1.0` to give the tool ~1 N of perceived
mass).

**Torque rendering (rotational force feedback) — LIVE.** The wrench torques
render via the rotational desired-position trick: rot target = `τ/p` instead
of 0, so servo torque = `τ − p·rot` — hold-to-level with the contact torque
superimposed. Gains stay constant (no cliff); offsets cap at
`MAX_ROT_OFFSET` (1° ⇒ 0.87 N·m tilt / 0.17 N·m yaw ceiling) and the
travel-guard clamps still apply. Free space: τ=0 ⇒ identical to the
verified-quiet build.

Scaling (the part that originally ground): sim torques carry a sim-LENGTH
dimension, so the first mapping (`τ/angleScale`) was orders of magnitude too
large — 2.4–8.4 N·m at 0.1 N of contact, saturating the offset cap so every
contact-solution sign-flicker slammed the target rail-to-rail (*a
discontinuously moving target is as bad as jumping gains*). The
energy-consistent mapping (device work = sim work / scale² ⇒ `τ_dev = τ_sim
· angleScale / scale²` ≈ 1e-5 at scale=750/angleScale=5) is exposed as the
scene-tunable `torqueScale` Data. Log-only verification measured milli-N·m
magnitudes tracking force cleanly (jitter 59 µN·m mean, sign flips 1% at
negligible amplitude); the scene then runs `torqueScale="3e-4"` — a
deliberate 30× feel gain over physical: hard 8 N press ≈ 0.15 N·m,
session-max event 0.54 N·m, inside the clamp ceiling. **Standing rule bought
here: bring up any new feedback path LOG-ONLY first** — verify magnitudes
and smoothness in the `TqX/Y/Z` CSV columns before rendering.

**Fault policy: fail fast.** On any controller fault the driver stops the tick,
prints the decoded fault, dumps `haptic_log.csv`, and `exit(1)`s — a faulted
controller ignores all force commands, so continuing would only run a zombie
session (this is also bunny's policy for fatal device errors). The same policy
guards the workspace itself: if the flotor's 3D radius exceeds `KILL_RADIUS`
(12.0 mm) for `KILL_TICKS` (10 ms) — only possible by pressing the full 8 N
(the wall's force ceiling by construction) through the boundary spring, with
the stator 0.2 mm away — the driver prints the breach pose, dumps the log,
lands the flotor, and exits rather than let it grind on the metal. The
persistence window filters sensor blips and the damped landing overshoot;
the parked-on-boundary depth (~10.1 mm under the 1 N bias) sits far below
the threshold.

### Post-mortem: the grinding noise (chatter, not metal)

For weeks a "grinding" sound was chased as mechanical stator contact. A
four-run bisection at a 6 mm test workspace (all suspects behind virtual
walls, far from any metal) found the truth. **Root cause: the soft p=10
debug attitude hold let ordinary hand torque tilt the handle to 4–5° during
any hard press — where the p=300 software emergency wall then fought the
hand at audio rates.** Rotation-dominant vibration, 10–13× baseline in the
flight recorder, while the translational force stream stayed smooth even at
11 N. Pressing anywhere (a wall, the skull) needs lateral force, which
always arrives with wrist torque — hence "grinding whenever I press,
worse the harder I push," misread as edge/metal contact.

The fix (hardware-verified quiet): **bunny's touch-mode holds 50/50/10** —
stiff enough that the same hand torque reaches only ~1° and the walls never
engage. This is why bunny never grinds, and why the noise "appeared when
rotations were added": the rotation era both armed the walls and (for
envelope probing) softened the holds that keep hands away from them.

Exonerated along the way, with evidence: the controller constraint machinery
(Run A — disarmed, still ground; kept disarmed anyway, see travel guard),
the stiff BOUNDARY gainset (Run B — default gains, still ground), the 6-DOF
wrench force path (force jitter 0.05–0.07 N at 11 N loads), mechanical
workspace limits (the 6 mm test itself), and a skewed gravity calibration
(a real but separate bug, fixed with the calibration envelope check). The
only confirmed metal contact in the whole saga: pushing 0.2–0.3 mm through
the weak default boundary wall to ~12.2 mm, fixed by the stiff boundary
gainset.

Two rules this bought, at the price of two hardware falls (Run D):

1. **A flotor parked mid-air on a virtual wall MUST keep an active attitude
   hold.** Gravity ff balances the CoM tipping torque only at the
   calibration attitude — an unstable equilibrium. Force-free rotations
   tipped the parked flotor 0.5→15° over ~2 s until sensing died, all
   forces cut, and it fell. (v1 got away with force-free rotations only
   because its 12 mm boundary let the released flotor rest ON the physical
   bowl, mechanically cradled.)
2. **Emergency walls are for emergencies.** If a wall engages during normal
   handling, the hold in front of it is too soft — fix the hold, don't tune
   the wall.

### The coil-demand stability boundary (the last buzz, and the real "corner" physics)

The final noise mechanism — a sustained buzz when rotating the handle while
pressed into the workspace wall, surviving every software-limit fix — turned
out to live in the plant itself. The evidence grid was decisive: rotation to
the stop at **center** = quiet; wall press **without** rotation = quiet;
wall + rotation held **static** = sustained oscillation with every software
wall disengaged and gains steady. Two individually-stable stiff loops — the
translational wall spring and the attitude hold (1–2 N·m static torque when
rotation is held) — **cross-couple through the maglev's actuation matrix,
whose axis-decoupling is calibrated at the center pose and degrades toward
the rim.**

A three-rung radius ladder (identical rotate-and-hold protocol, flight
recorder + loop-state columns) mapped the boundary:

| Wall radius | Rotate-and-hold at the wall |
|---|---|
| 11.5 mm (p=16000) | posRough 0.032 / rotRough 0.044, audible buzz — tipped by 8 N + ~1 N·m |
| 10.5 mm (p=16000) | onset only on a 10–14 N press-through (deeper penetration = more force: the controller-side spring has **no 8 N clamp**), more violent when it tipped |
| 9.0 mm (p=16000) | never reached threshold — quiet |

Unified model: **instability follows total coil demand (wall force + hold
torque) against a threshold that drops with absolute radius.** This is also
the third reason bunny's ±5 mm ConstrainAxis cube matters — it keeps the
coils in the well-conditioned region — and it retroactively explains the
early "corner vibration" episodes (10.5–11.6 mm with ~1° incidental tilt):
same coupling, milder.

**Production configuration (hardware-validated at max effort — presses,
rotation-and-hold, and both combined, at every wall: quiet):**
`BOUNDARY_R = 10.0 mm`, boundary `p = 8000` — smaller radius (better
conditioning) and half the spring (half the loop gain AND half the coil
force per mm of penetration). Feel: 8 N at 1 mm penetration — a slightly
deeper but still firm cushion; 2.2 mm of runway to the stator. The
perimeter-mapping idea from the retired mechanical-envelope era is
superseded by this stability map.

### Post-mortem: why the gains must stay always-on (failed gating experiment)

A bunny-style redesign was tried and reverted: contact-gated gains (free space
`p=0, d=0` for transparency), full gravity compensation, torque rendering via
desrot offsets, and constraint walls as the backstop. It failed on hardware in
three escalating ways, worth recording so it is not retried naively:

1. **1 N free-fall** — the inherited `gravity.z − 1.0` mass bias is carried by
   the always-on servo; with gains at zero the flotor free-fell on launch.
2. **Open-loop ff cannot hover** — `ml_FindGravity` calibrates at the center
   pose and coil force constants change with position, so even the *full* ff
   drifts away, exits sensing range, faults the controller (all forces cut).
3. **Wall limit-cycle** — adding bunny's stiff constraint walls
   (p=12500-15000, d=58-60) made the flotor *chatter violently* across the
   constraint boundary: gains switch discontinuously (NORMAL p=0 inside ↔
   CONSTRAINED p=12500 outside) with nothing damping the inside half of the
   cycle. Bunny survives this only because its −1 N bias **preloads the flotor
   into the bottom wall** (and a human is usually holding the handle).

The always-on tracking servo (despos = current pos each tick) is what actually
stabilizes this flotor when released: the P-term's one-tick lag plus d=30 act
as a ~34 N·s/m damper that carries the mass bias and calibration error. The
price is a small viscous feel in free space — that is the trade this hardware
wants. Any future transparency work must keep *some* closed-loop restoring
term in free space (e.g. gate `p` but keep `d`, or a slew-limited despos).

---

## 7. The Scene: God-Object Pattern

`Inverse3_Demo-03_DeformableSphere.scn` (adapted from the Haply demos — hence
the `HaplyMO` name):

```
Device.position ──datalink──► HaplyMO (ghost / HIP)
                                 │  RestShapeSpringsForceField  k = 2e6
                                 ▼
                          instrumentState (god object)
                          mass=1, collision models, LCPForceFeedback (forceCoef=0.21)
```

| God-object concept | In the scene |
|---|---|
| **HIP** — raw device pose, penetrates freely | `HaplyMO`: bare kinematic Rigid3 MO, no collision, no visual |
| **God object / proxy** — cannot penetrate, tracks the HIP | `instrumentState`: dynamic, collides, stopped by LCP contacts |
| **Coupling** — drags proxy toward HIP | `RestShapeSpringsForceField` (stiffness 2×10⁶) |

- The visual tool is rigid-mapped from the **instrument**, so it visibly stops
  at surfaces while the invisible ghost penetrates — textbook god-object display.
- Two force laws coexist: the *spring* governs what the simulation feels from
  your hand; the *LCP re-solve* governs what your hand feels from the
  simulation. `forceCoef` (0.21) and `scale` (750) calibrate between them.
- Departure from the classic algorithm: the proxy updates only at SOFA rate,
  and the rendered force is the re-solved contact force — **not** the
  proxy-spring stretch. Freshness between frames comes from re-evaluating
  constraint violations, not from moving a proxy.

**Force calibration chain:**
`constraint impulse → × forceCoef (0.21) → ÷ scale (750) → − v·damping (0.01) → clamp ±8 N → despos offset ≤ 2 mm @ k=4000`

---

## 8. Anti-Tunneling: the Swept-Ghost Proxy

Discrete proximity detection tests *poses*, never the path between them, while the
ghost teleports `v_hand × scale × dt` per step (7.5 units per 1 m/s of hand speed
at scale 750). Fast strokes cross the floor/skull entirely between two detection
samples — no constraint ever forms, the tool tunnels through. (Every existing
SOFA haptic plugin — Geomagic, Haply — has the same naive teleport; they just run
at ~25× lower motion scaling.)

**Mechanism** (in `SOFAHapticDevice::handleEvent`, before `d_position` is written):
the ghost is turned into a **god-object proxy** that cannot cross a static
surface. `applySweep` runs an iterative descent (≤3 passes):

1. Cast rays from the instrument's collision points (`sweepPoints` link, or
   auto-found by searching *down* from the ForceFeedback/instrument node) along
   the commanded displacement Δ = device − proxy.
2. Static obstacles (`simulated=0 moving=0`) use a cached `helper::TriangleOctreeRoot`
   built lazily on the first step; deformables use brute-force
   `geometry::Triangle::rayIntersection` **only if `sweepDeformable=true`**.
3. On the earliest hit: advance the proxy **to** the surface, then continue
   sweeping the tangential remainder (so a sideways slide can't tunnel into a
   *different* obstacle). No hit → take the full motion (free space is untouched).
4. Finally, sink the proxy a **bounded** `sweepPenetration` past the surface it
   ends up resting on.

Why this is correct where the earlier "gate" was not: the proxy is pinned at the
surface **every** frame the hand is inside, so the instrument never overshoots.
Sliding is preserved, and retraction is automatic (a receding Δ produces no hit).

**Why the proxy penetrates (friction).** An earlier version parked the proxy
`sweepMargin` *outside* the surface. That left the instrument at a **positive gap**,
so the LCP contact row never activated ⇒ normal force ≈ 0 ⇒ **Coulomb friction
`μ·N` ≈ 0** ⇒ the tool skated sideways on fast approaches. Letting the proxy sit
slightly *past* the surface activates the contact, giving the LCP a real normal
force, and SOFA's `FrictionContactConstraint` (μ = 0.8) then does stick/slip on
true contact normals — no friction math in the driver. The stiffness cancels:
spring gives `N = k·p` and tangential `k·s`, so it slips iff **`s > μ·p`**.
Only the *invisible ghost* penetrates — the LCP still holds the instrument at
`contactDistance`, so nothing visibly sinks; and because `p` is bounded, the
instrument's free motion stays near the surface and detection stays
well-conditioned (no return of tunneling). `sweepPenetration` is the single grip
knob (larger ⇒ more friction, but more overshoot and more stress on the k=2e6
spring); `0` reproduces the old frictionless glide. `sweepMargin` is legacy/unused.

**One-sided (front-face) blocking** (`frontFaceOnly`, default on): a hit only
blocks when the motion opposes the surface's outward normal (`dot(Δ̂, n) < 0`).
This is essential on concave meshes (skull/teeth): with two-sided blocking a tool
that ends up inside gets *trapped* (every escape ray hits an inner wall) and
*ratchets deeper* (grazing back-faces of pockets clamp it). One-sided makes
"inside" a free zone — the tool always follows the hand back out. It assumes
consistent outward mesh winding; toggle off (→ two-sided) if a mesh leaks.

Deformables are **not** clamped by default: pinning the proxy at a soft surface
would stop the tool pressing in and kill the dent — so `sweepDeformable` defaults
off, preserving normal contact dynamics. Fast stabs into deformables are the one
remaining tunneling case (opt-in to guard them).

Data: `enableSweep` (live A/B toggle), `sweepDeformable`, `sweepMargin`,
`sweepHitCount`. The 1 kHz thread is untouched: it keeps using the raw device
position, so with the proxy pinned at the wall and the hand deep past it, the LCP
violation shift renders a strong wall force. Diagnostics use `printf` (not
`msg_info`, which SOFA mutes unless `printLog=true`) — the startup line reports
`origins=K`, which exposes a missing `sweepPoints` link (K=1 ⇒ ghost fallback).

---

## 9. Velocity Look-Ahead (Predictive Contacts)

Optional (`lookAhead`, default **off**), complementary to the proxy: the proxy
fixes tool *position*; this fixes LCP *contents* — pre-loading contacts for
surfaces you're about to hit so force ramps in smoothly instead of appearing on
arrival.

The mechanism is nearly free because of how SOFA already works: a proximity pair
within `alarmDistance` but not yet touching becomes a constraint **row that is
inert (clamped to zero force)** until its gap goes negative; the gap is recomputed
each solve from free positions, and the 1 kHz `J·dx` shift (§5) drives it negative
as the tool closes in. So **contacts inside `alarmDistance` are already predictive
constraints** — the only lever needed is `alarmDistance` itself.

Each `AnimateBegin` (before collision detection), `updateLookAhead` sets
`alarmDistance = base + min(lookAheadMax, lookAheadGain × per-frame device motion)`
on the scene's `Intersection` component (read fresh every step, so it takes effect
immediately; `contactDistance` is left fixed so the "solid" threshold doesn't move).
Fast motion widens the pre-load band; at rest it returns to the scene value.

Caveats: it's **isotropic** — a fast tool also spawns trailing/side contacts
(inert, but each adds 1 row, or 3 with friction, to the LCP the 0.8 ms haptic
solve must handle), hence the hard `lookAheadMax` cap. At `scale=750` a full frame
of motion is ~2 units, so the cap makes this *partial* look-ahead. Most impactful
for deformables/grazing (where the proxy doesn't pin). Data: `lookAhead`,
`lookAheadGain`, `lookAheadMax`, `currentAlarm` (read-only). A direction-weighted
(anisotropic) version is the documented upgrade path if the isotropic bloat bites.

---

## 10. Lifecycle

**Start** (`SOFAHapticDevice::init` → `StartHaptics`):
connect → register button + fault callbacks (fail-fast: decoded fault → log
dump → `exit(1)`) → `ml_Takeoff` (levitate to center) → **BOUNDARY gainset
(p=8000, **d=0** translational) + boundary radius **10.0 mm** (the
production point from the stability ladder — see the coil-demand section in
§6; default gains once let the flotor push through onto the ~12.2 mm
stator, and stiffer/larger configs crossed the coil-demand stability
boundary; the parked flotor rests at ~10.1 mm) → gravity
calibration (`FindGravity`, **sanity-checked against the known-good
envelope** — |x|≤0.5 N, |y|≤1.3 N, z∈[4.4, 5.4] N, up to 3 attempts, launch
ABORTS on persistent failure: one bad run returned a phantom 1.2 N lateral
ff that dragged the parked flotor around the bowl — then z−1, `DefyGravity`)
→ (no controller-side rotation constraints — software-only guard, see §6) →
register 1 kHz tick → speed limits (10 m/s trans, 50 rad/s rot).

**Stop** (`cleanup`/destructor → `StopHaptics`):
`s_instance = nullptr` **first** (so an in-flight tick skips SOFA instead of
touching a dying object) → `g_running = false` → 10 ms grace → dump
`haptic_log.csv` → safe holding gains (X/Y p=2000, Z p=8000 + gravity ff) →
unlock axes → re-`Takeoff` to hover centered → unregister → disconnect.

---

## 11. Stability & Safety Summary

| Mechanism | Value | Purpose |
|---|---|---|
| Servo/tick rate | 1000 Hz | Haptic transparency and stability |
| LCP solve timeout | 0.8 ms | Fit the mini-solve inside the 1 ms tick |
| Velocity deadband | 10 µm | Kill differentiated sensor noise |
| Velocity LPF | α = 0.1 | Smooth damping term (~10 ms lag) |
| Damping (translation) | servo d = 12 free → 30 contact (2 N blend) → 60 in the wall approach band (9.7→10.1 mm) | Continuous three-signal blend, never mode-switched. Free space ~16 N·s/m drag (the feel win); contact dissipates ZOH energy; the wall term is controller-side = lag-free at the wall's 30 Hz resonance, and spans BOTH sides of the surface so unpreloaded walls can't bounce |
| Software band damper | c=60 N·s/m across the approach band, bidirectional, 4 N cap, fast velocity (α=0.5) | Continuity from the band ramp; bidirectional is safe (the old chatter was step-engagement). Must use low-lag velocity: a damper ~90° late is a spring, past 90° an exciter |
| Force clamp | ±8 N/axis | Hardware safety; caps despos offset at 2 mm |
| Rendering stiffness | k=4000 (always on) | The PD spring that realizes the force — and, with the d-gain, the flotor's stability when released (§6 post-mortem; p is never gated to zero) |
| Attitude hold | 50/50/10, d=0.4 (bunny touch-mode, PRODUCTION) | Chatter prevention (hand torque stays ~1°, walls never engage — §6 grinding post-mortem), keeps LED spots on the lat cells, and REQUIRED for the mid-air park (zero rotational stiffness = flotor tips over and falls) |
| Rotational travel guard | ±4° tilt, ±6° yaw, software-only | Per-tick wall: despos clamp + gains blended over 1° up to p=300 + 50 Hz `[rot]` trace. `ml_ConstrainAxis`/CONSTRAINED gainset deliberately disarmed (§6) |
| Coupled pose envelope | RETIRED — flat ±4° tilt / ±6° yaw everywhere | Every taper version ended up fighting the hand (sensor noise at 0°-rim; deliberate rotation at the 1.5° floor). Reintroduce only from perimeter-mapping data (§6) |
| Fault policy | log dump + `exit(1)` | A faulted controller ignores all forces — never run a zombie session |
| Boundary radius | **10.0 mm, BOUNDARY gainset p=8000/d=0 (production, ladder-validated)** | Pure-spring wall (a boundary d-term steps discontinuously — chatter; damping lives in the approach band). 10.0 mm + p=8000 keeps total coil demand under the stability boundary at max hand effort — see the coil-demand section (§6). 2.2 mm of runway to the ~12.2 mm stator |
| Gravity calibration check | \|x\|≤0.5, \|y\|≤1.3, z∈[4.4,5.4] N; 3 attempts, else abort | A skewed `FindGravity` (flotor disturbed mid-wiggle) once returned a phantom 1.2 N lateral push that dragged the parked flotor around the bowl |
| Workspace kill switch | Two tiers: >12.0 mm for 25 ms **AND sliding** (v_tan > 5 mm/s) = grinding; >12.3 mm for 50 ms absolute | Grinding requires motion — static presses (even touching the ~12.2 mm stator, v1's rest pose for months) survive; sliding while deep kills. Exit = log dump + `_exit(1)`: no ml_Land (callback-thread RPC segfault), no `exit()` (destructor race). Fault handler exits the same way |
| Speed limits | 10 m/s / 50 rad/s | Hardware safety net |
| Triple buffer | `mCP[3]` | Lock-free-ish LCP handoff between threads |
| 1 kHz flight recorder | `haptic_log.csv`: full pose, forces, radii, tilt allow, wall flag, **button marker** — last 100 s ring | The 50 Hz `[rot]` trace is blind above 25 Hz / under 20 ms. Noise-hunt protocol: **click a flotor button the instant you hear a bad sound**, exit, read the csv around the Btn≠0 rows |

---

## 12. Known Limitations / Sharp Edges

1. **Rotation range is small and spring-loaded.** The handle orientation
   (`angleScale`-scaled) drives the ghost quaternion, and wrench torques now
   render back (§6 torque rendering). Remaining caveats: the physical
   rotation range is only ±4–6° (sensing envelope) — `angleScale` provides
   the virtual range; the stiff 50/50/10 hold means the handle springs level
   when released and free rotation costs torque (a modal soft-rotation
   scheme — stiff when parked, soft+edge-damped when held — is the designed
   follow-up); the sweep proxy clamps only the *center* translation (fast
   spins of a long tool can tunnel the tip); and `createQuaterFromEuler`
   order error is a few % at ±5°×angleScale.
2. **Log buffer**: now a fixed-capacity ring (100 s, overwrite-oldest) — no
   reallocation inside the tick, and a long session keeps the newest 100 s.
   Remaining hazard: the 10 ms grace sleep in `StopHaptics` is only a
   probabilistic guard against a concurrent final tick.
3. **Hardcoded 1 kHz** in the velocity finite-difference (`× 1000.0`).
4. **New contacts arrive one SOFA step late** (~10 ms) — inherent to the
   frozen-Jacobian approach; fast pokes feel slightly soft on first touch.
   (Tunneling itself is fixed by the swept-ghost clamp, §8; residual v1 gaps:
   centerline *vertices* are swept, not edges; interior scene-starts aren't
   rescued; the plane-distance gate is slightly permissive near thin fins
   approached edge-on.)
5. **Dead Data fields**: `d_k`, `d_d`, `d_velocity`, `d_targetForce`,
   `d_button1` are declared but unused in the loop.
6. **Broken MLHI client-library functions.** `ml_GetAxisModes` segfaults in
   the library's own RPC argument serializer (`serialize_int` ←
   `dealwith_function_argument_in`, see `seg_fault.txt`) — never call it.
   `ml_GetFrame`/`ml_SetFrame`/grasp gains are documented "Not Yet
   Implemented". Treat any ml_ function bunny doesn't exercise as suspect
   until proven on hardware.
6. The `fastforcefeedback` branch (`FastLCPForceFeedback`,
   `FreeMotionMultiStepAnimationLoop`) is a WIP experiment at tightening this
   coupling further; `main` is what this document describes.

---

*One-sentence summary: the MAGLEV's 1 kHz tick reads the flotor's full pose,
re-solves SOFA's last-published contact LCP against the live hand, and renders
the resulting force as a ≤2 mm spring-target offset on the controller's own
always-on PD servo (which also keeps the flotor stable when released) — while
SOFA, ~10× slower, consumes the latest pose via atomics (rotation included),
drags a spring-coupled god-object instrument toward it, and publishes fresh
contact geometry via a triple buffer, so neither loop ever waits for the
other.*
