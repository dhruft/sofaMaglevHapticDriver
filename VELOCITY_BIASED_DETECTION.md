# Velocity-Biased Detection

`VelocityBiasedDistance` is `LocalMinDistance` with one change: its detection
envelope also **reaches ahead along the direction the tool is travelling**.

Drop-in replacement — `alarmDistance` / `contactDistance` / `angleCone` keep their
usual meaning, and at rest it behaves exactly like stock `LocalMinDistance`.

## Why

Detection only ever tests **discrete poses**. At `scale=750` a 1 m/s hand moves
~7.5 SOFA units per frame — far wider than the contact band — so the tool can start
outside a body and finish deep inside it with nothing sampled in between. No contact
is created, and the LCP and friction can't respond to a contact that doesn't exist.

Reaching far enough *ahead* means one detection at the current pose already finds the
surface the tool is about to hit.

**The mechanism, which is the part worth understanding:**

1. A surface ahead is found and a contact enters the LCP with a large **positive** gap,
   so it is **inert** — no force, nothing felt.
2. Its violation is re-evaluated at the **free** position
   (`dot(Pfree−Qfree, n) − contactDistance`), which by then is past the surface —
   **negative**.
3. The solver sees a violated constraint and pushes the tool back.

That's standard speculative contact, assembled entirely from machinery SOFA already
has. No geometric proxy, no raycasting, no substepping.

## Why it must be directional

Covering a 7.5-unit advance with an **isotropic** alarm would pair the tool with every
triangle within 7.5 units *in every direction* — thousands of LCP rows, blowing both the
simulation solve and the 0.8 ms haptic budget.

So the envelope is anisotropic: **long forward, ordinary everywhere else.**

```
                    reachAhead
        tool  ────────────────────────►   (cone, half-angle coneAngle)
          ·  ← alarmDistance in every other direction
```

## How it works

Each override lets `LocalMinDistance` do all the closest-point maths, then discards the
contact it produced unless it is **either** near-field (`≤ alarmDistance`) **or** inside
the forward cone and within `reachAhead`.

`getAlarmDistance()` returns the *long* reach, because the broad phase, the BVH descent
and the parent's own alarm test all read it. Over-admitting there is cheap (AABB tests);
what matters is how few contacts survive the narrow-phase filter into the LCP.

Only four pairs are overridden — a Line+Point tool against Triangle+Line+Point obstacles,
and `LocalMinDistance` ignores Triangle–Line, so that is the complete set:
`Triangle–Point` (the dominant one), `Line–Line`, `Line–Point`, `Point–Point`.

**Obstacle↔obstacle pairs never get the long reach** (e.g. the deformable sphere against
the floor). Only contacts where exactly one side is the tool are eligible; everything
else gets the near-field envelope. Without this they'd inherit the long alarm and swamp
the LCP.

The driver (`SOFAHapticDevice`) pushes, once per frame before detection:
- the unit travel direction and how far the device moved (×1.5 for acceleration; the
  component clamps to `reachAheadMax`),
- the tool's collision models, so the filter knows which side of a contact is the tool.

## Settings

```xml
<VelocityBiasedDistance name="proximity" alarmDistance="0.2" contactDistance="0.05"
                        angleCone="0.0" reachAheadMax="8.0" coneAngle="30.0"
                        reportStats="true"/>
```

| Data | Default | Meaning |
|---|---|---|
| `alarmDistance` | — | Near-field envelope. Unchanged meaning. |
| `reachAheadMax` | 8.0 | Cap on forward reach (SOFA units). |
| `coneAngle` | 30° | Half-angle of the forward cone. **Narrower = fewer speculative contacts.** |
| `reportStats` | true | Print kept/dropped contact counts once per second. |

## Check this first

Before judging the feel, watch the stats line while moving fast:

```
[VelBias] reachAhead=3.42 (side 0.20)  contacts kept=37 dropped=812 over 100 frames
```

**`kept` is the number that matters** — it's what lands in the LCP.

- **kept in the tens** → budget is safe, carry on.
- **kept in the hundreds** → tighten `coneAngle` (try 15–20°) or lower `reachAheadMax`
  before anything else. This is what would blow the 0.8 ms haptic solve.
- **`reachAhead` stuck at 0** → the driver isn't pushing travel; check for
  `velocity-biased detection: ACTIVE` in the startup log.

Startup should print:
```
[HapticDriver] velocity-biased detection: ACTIVE
[HapticDriver] velocity-bias tool models: 2
```
`tool models: 0` means the filter can't tell which side of a contact is the tool and is
falling back to an `isSimulated()` guess — fix `sweepPoints` first.

## Relationship to the geometric guard

`SOFAHapticDevice`'s raycast/proxy layer (`enableSweep`) is independent and still there.

| | `enableSweep` | notes |
|---|---|---|
| Pure SOFA path | **false** | what this component is meant to prove |
| Both | true | belt and braces while evaluating |

If the pure path holds up, the whole geometric layer — octree raycasting, proxy descent,
tangential projection, penetration offset, front-face filtering — can be deleted, and
contact, sliding and friction go back to being SOFA's job.
