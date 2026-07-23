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
| MLHI API | `include/ml_*.h`, `lib/libmlhi_api_linux.a` | RPC client to the controller box; delivers the 1 kHz tick callback |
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

1. **Read pose** — raw flotor position (±12 mm workspace), multiply by `scale`
   (750 in the scene → ±9 SOFA units), store atomics.
2. **Estimate velocity** — finite difference `Δpos × 1000`, then:
   - *deadband* 10 µm (differentiation amplifies sensor noise ×1000),
   - *low-pass filter* α = 0.1 (~10 ms time constant).
3. **Compute force** — `s_instance->computeHapticForce(...)` →
   `LCPForceFeedback<Rigid3>::computeForce`, the mini-solve (§5).
4. **Scale reciprocity** — `f /= scale`. Positions are scaled up going in, so
   forces must be scaled down coming out; this makes perceived stiffness
   independent of the motion-scaling factor.
5. **Damping** — `f -= v · damping` (0.01 in the scene). Dissipates the energy
   the zero-order hold injects; this is what keeps stiff contact from buzzing.
6. **Clamp** — ±8 N per axis (`MAX_FORCE`).
7. **Render via position servo** (§6) — send gains + desired position.
8. **Log** — timestamped force norms appended to an in-memory buffer, dumped
   to `haptic_log.csv` on shutdown.

---

## 5. The Multirate Trick: Re-solving the LCP at 1 kHz

`LCPForceFeedback::doComputeForce`, called from the tick with the *live* device
position:

```
dx = (device position now) − (instrument free-motion position from last SOFA step)
violations += J · dx          // "how deep are last frame's contacts, given my hand NOW?"
solveTimed(tol, maxIt=100, timeout=0.8 ms)   // re-solve the contact LCP
F = Jᵀ λ · forceCoef          // map contact impulses back to a 3D force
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
k = 4000 N/m, d = 30            (translation axes)
desired_position = actual_position + F / k      →  servo produces  k·(despos − pos) ≈ F
```

Why this beats raw force commands:
- **Network robustness** — the PD law runs *on the controller box*. A late RPC
  tick means the flotor keeps rendering the last spring target instead of going limp.
- **Bounded failure** — max offset is 8 N / 4000 = **2 mm**, so a stale command
  can never fling the flotor across its 12 mm workspace.

Rotation axes get soft holding gains (p=10, d=0.4) to keep the handle level.
Every axis carries the calibrated gravity feed-forward (`ml_FindGravity`, with
`gravity.z − 1.0` to give the tool ~1 N of perceived mass).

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
connect → register button callback → `ml_Takeoff` (levitate to center) →
boundary radius 12 mm → gravity calibration (`FindGravity`, z−1, `DefyGravity`) →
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
| Viscous damping | `damping` (0.01) | Dissipate ZOH energy → no contact buzz |
| Force clamp | ±8 N/axis | Hardware safety; caps despos offset at 2 mm |
| Rendering stiffness | k=4000, d=30 | The PD spring that realizes the force |
| Boundary radius | 12 mm | Workspace constraint on the flotor |
| Speed limits | 10 m/s / 50 rad/s | Hardware safety net |
| Triple buffer | `mCP[3]` | Lock-free-ish LCP handoff between threads |

---

## 12. Known Limitations / Sharp Edges

1. **Translation-only haptics.** `handleEvent` reads orientation but never
   writes it into `d_position`, and `computeForce` is called with zero
   orientation. The scene's `angularStiffness=2e6` therefore pins the
   instrument to a **fixed identity orientation** — rotating the flotor does
   nothing virtually, and no torques are rendered. The hardware and tick data
   (`g_rotX/Y/Z`) already support 6-DOF; the gap is driver + scene plumbing.
2. **Log buffer is a real-time hazard.** `g_logBuffer.push_back` in the 1 kHz
   callback reallocates the whole vector once it outgrows the reserved 100k
   entries (~100 s of runtime) — a malloc inside a 1 ms tick. The 10 ms grace
   sleep in `StopHaptics` is also only a probabilistic guard against a
   concurrent final tick.
3. **Hardcoded 1 kHz** in the velocity finite-difference (`× 1000.0`).
4. **New contacts arrive one SOFA step late** (~10 ms) — inherent to the
   frozen-Jacobian approach; fast pokes feel slightly soft on first touch.
   (Tunneling itself is fixed by the swept-ghost clamp, §8; residual v1 gaps:
   centerline *vertices* are swept, not edges; interior scene-starts aren't
   rescued; the plane-distance gate is slightly permissive near thin fins
   approached edge-on.)
5. **Dead Data fields**: `d_k`, `d_d`, `d_velocity`, `d_targetForce`,
   `d_button1` are declared but unused in the loop.
6. The `fastforcefeedback` branch (`FastLCPForceFeedback`,
   `FreeMotionMultiStepAnimationLoop`) is a WIP experiment at tightening this
   coupling further; `main` is what this document describes.

---

*One-sentence summary: the MAGLEV's 1 kHz tick reads the flotor, re-solves
SOFA's last-published contact LCP against the live hand position, and renders
the resulting force as a ≤2 mm spring-target offset on the controller's own PD
servo — while SOFA, ~10× slower, consumes the latest pose via atomics, drags a
spring-coupled god-object instrument toward it, and publishes fresh contact
geometry via a triple buffer, so neither loop ever waits for the other.*
