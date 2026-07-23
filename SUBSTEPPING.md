# Substepped Animation Loop

`SubsteppedAnimationLoop` runs several smaller physics steps per frame instead of one
big one. `substeps="1"` is byte-for-byte the stock `FreeMotionAnimationLoop`.

## The problem it targets

Collision detection only ever tests **discrete poses**. Each surface is wrapped in a
capture band of thickness `alarmDistance`; the tool is only "seen" when a tested pose
lands inside that band. At `scale=750`, a 1 m/s hand moves **7.5 SOFA units per frame** —
far wider than the band — so one step can start outside a body and end deep inside it
with no tested pose in between. No contact is created, and nothing downstream (LCP,
friction) can respond to a contact that doesn't exist.

Smaller steps ⇒ smaller advances ⇒ detection actually sees the approach, and SOFA's
own contact + friction resolve it normally.

## The honest limit (read this before tuning)

It is tempting to assume "more substeps ⇒ finer detection". **That is only partly true**,
and the ceiling matters more than the knob.

Let `c` = wall-clock cost of one substep, `T0` = per-frame cost *outside* the loop
(rendering, GUI), `v` = hand speed, `s` = motion scale (750), `a` = alarmDistance.

A frame takes `T = T0 + N·c`, and the hand keeps moving the whole time, so:

```
advance per substep = v·s·(T0/N + c)      →  floor:  v·s·c
```

Two consequences:

1. **N only amortises `T0`.** Adding substeps divides the rendering overhead, nothing more.
2. **`v·s·c` is a hard floor.** No value of N gets below it. Physically obvious in
   hindsight: the machine can only produce a new tool pose every `c` seconds of *real*
   time, and your hand has already moved `v·s·c` by then. Subdividing *simulated* time
   cannot create more *real* time samples.

**So the whole thing hinges on one number: `c`.** The requirement is

```
c  ≤  a / (v·s)
```

| target speed | alarmDistance | max affordable `c` |
|---|---|---|
| 1 m/s | 0.2 | **0.27 ms** |
| 1 m/s | 0.5 | **0.67 ms** |
| 2 m/s | 0.5 | **0.33 ms** |
| 2 m/s | 1.0 | **0.67 ms** |

Lever: `c_max ∝ 1/s`, so **halving `scale` doubles the affordable substep cost** — the
cheapest knob available if the numbers come up short.

## Measure first

`reportTiming="true"` prints once per second:

```
[Substepped] substeps=8  frame=9.40 ms (106 FPS)  per-substep=1.175 ms
```

`per-substep` **is `c`**. Read it against the table above:

- **`c` ≲ 0.3 ms** → substepping can carry this on its own; raise `substeps` until the
  frame budget runs out, and the raycast guard can be retired.
- **`c` ≈ 0.5–1 ms** → works only for slower motion or a larger `alarmDistance`. Usable,
  but keep the raycast for fast strokes.
- **`c` ≫ 1 ms** → substepping cannot fix tunneling here, whatever N is. Reduce `scale`,
  cut per-step cost, or keep the geometric guard.

Measure in the **skull** scene first: its only simulated body is the instrument (one
6-DOF rigid), so `c` is near its best case. The deformable-sphere scene re-integrates
the FEM every substep and will be much more expensive.

## Using it

```xml
<SubsteppedAnimationLoop substeps="1" reportTiming="true"/>
```

| Data | Default | Meaning |
|---|---|---|
| `substeps` | 1 | Physics steps per frame. 1 = stock behaviour. |
| `reportTiming` | true | Print the frame/substep cost once per second. |

Each substep is a **complete ordinary physics step** at `dt/N` — free motion, detection,
constraint solve. Nothing is approximated; the finer timestep is also gentler on the
stiff (k=2e6) coupling spring.

Two useful side effects:
- The driver re-reads the device inside every substep (`AnimateBeginEvent` fires each
  time), so the tool follows the real hand path with **no added lag** and no interpolation.
- `LCPForceFeedback` republishes its constraint snapshot every substep, so the 1 kHz
  haptic loop gets constraints up to N× fresher.

## Trying it against the existing guard

The geometric guard (`enableSweep` on `SOFAHapticDevice`) is independent and still on.

| | `enableSweep` | `substeps` |
|---|---|---|
| Today's behaviour | true | 1 |
| Pure substepping | **false** | raise it |
| Both | true | raise it |

Turning `enableSweep` off while raising `substeps` is the clean A/B for whether
substepping alone is sufficient.

## What this does *not* address

The known open issue — fast glancing hits sliding along convex geometry — is a
*proxy* behaviour in `SOFAHapticDevice`, not an animation-loop one. Substepping should
reduce it (smaller advances leave a smaller residual to redirect), but with
`enableSweep=false` the proxy is out of the picture entirely and SOFA's friction handles
sliding directly. Worth testing both ways.
