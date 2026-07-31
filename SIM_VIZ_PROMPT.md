# Handoff prompt — Pursuit City scripted-demo visualizer

Paste everything below the line into Claude design. It is a complete technical
spec: geometry, routes, timing, kinematics, and invariants. It deliberately says
nothing about how the thing should *look* — palette, chrome, typography, layout
polish are yours to decide.

---

## What you are building

A single self-contained HTML page that plays back a **71-second, fully
choreographed four-robot demo** on a printed floor mat, in 2-D top-down, from a
hard-coded script. It is a *playback of a deterministic timeline*, not a
simulation with agents that decide anything. There is no AI, no pathfinding, no
collision solver, no physics beyond "drive along a road at a speed" and "pivot in
place at a yaw rate."

Four robots: `COP1`, `COP2`, `ROB1`, `ROB2`. Two phases: **PATROL** (two cops run
laps for 40 s while two robbers sit parked in the bank) then **PURSUIT** (robbers
leave the bank; cops break off and close two traps).

Everything below is in **centimetres**, origin at the exact centre of the mat's
four-way junction, **+x east, +y north**. All numbers are `PROVISIONAL` — the mat
was tape-measured once, and several constants are explicitly marked
uncalibrated. The UI must say "provisional / reconstructed geometry" somewhere
visible. Do not present any derived number as measured.

---

## 1. The mat

Two rounded-rectangle lobes, one above the other, **sharing a horizontal spine**,
meeting at a **cusp** at each end. A vertical road crosses the spine at the hub.

Constants:

```
OUTER_W          = 90.0     # full width  (x from -45 to +45)
OUTER_H          = 61.0     # full height (y from -30.5 to +30.5)
CORNER_R         = 10.0     # rounded corner radius, all four outer corners
CORNER_ARC       = 15.708   # = pi/2 * CORNER_R
SPOKE_EC_STRAIGHT= 35.0     # spine half-length: hub out to where the fillet begins
FILLET_ARC       = 15.708   # each of the four cusp arcs (radius CORNER_R)
SPOKE_NC         = 30.5     # hub to N (= OUTER_H / 2)
```

Nodes (labels only; `E` and `W` are **not on any road** — see the cusp rule):

```
C = (0, 0)   N = (0, 30.5)   S = (0, -30.5)   E = (45, 0)   W = (-45, 0)
```

### Road segments — build these exactly

Every road is a centreline polyline. Flatten arcs at ~12 points per quarter arc.

**Top rail** — straight, `y = +30.5`, `x` from `-35` to `+35`.
**Bottom rail** — straight, `y = -30.5`, `x` from `-35` to `+35`.
**Right rail** — straight, `x = +45`, `y` from `-20.5` to `-10` and from `+10` to `+20.5` — **two disjoint pieces**.
**Left rail** — straight, `x = -45`, same two disjoint `y` ranges.
**Spine** — straight, `y = 0`, `x` from `-35` to `+35`. It does **not** reach `x = ±45`.
**Vertical road** — straight, `x = 0`, `y` from `-30.5` to `+30.5`.

**Four outer corner arcs**, radius 10, quarter turns:

```
NE corner  centre (35, 20.5)   (35, 30.5) -> (45, 20.5)
SE corner  centre (35,-20.5)   (45,-20.5) -> (35,-30.5)
NW corner  centre (-35, 20.5)  (-45, 20.5) -> (-35, 30.5)
SW corner  centre (-35,-20.5)  (-35,-30.5) -> (-45,-20.5)
```

**Four cusp fillet arcs**, radius 10, quarter turns, all four ending tangent to
the spine at a single point:

```
NE fillet  centre (35, 10)    (45, +10) -> (35, 0)
SE fillet  centre (35,-10)    (45, -10) -> (35, 0)
NW fillet  centre (-35, 10)   (-45,+10) -> (-35, 0)
SW fillet  centre (-35,-10)   (-45,-10) -> (-35, 0)
```

### THE CUSP RULE — load-bearing, do not "fix" it

**Nothing may be drawn between `(45, -10)` and `(45, +10)`, or between
`(-45, -10)` and `(-45, +10)`.** That rail segment does not exist on the printed
mat. A car coming south down the right rail *cannot continue south through E* —
it must curve west into the spine along the SE fillet. Same, mirrored, at W.

Consequence: **the outer rim is not a lap.** There is no closed circuit around
the outside. The two closed loops are the lobes:

```
upper lobe: cusp(35,0) -> NE fillet -> right rail -> NE corner -> top rail
            -> NW corner -> left rail -> NW fillet -> cusp(-35,0) -> spine -> back
lower lobe: the mirror, through the SE and SW fillets
```

Any route that drives straight through `E` or `W` is driving over bare navy and
is a bug. `E` and `W` may be drawn as labels sitting in open space; no robot ever
occupies one.

### The bank

A rectangle (building footprint) the two robbers start parked on, south-east of
the hub, inside the lower lobe:

```
BOX_W = 27.0   BOX_H = 12.0
west edge  x = +8.4    east edge  x = +35.4
south edge y = -20.0   north edge y = -8.0
```

(Derived: `WEST_GAP = 8.4` from the vertical road, `SOUTH_GAP = 10.5` from the
bottom rail at `y = -30.5`. `EAST_GAP` was taped at 8.5 but the derived clearance
to the right rail is ~9.6 — treat the box's east edge as provisional and say so.)

### The four signs — exactly four, none at the hub

Props at the **outer corners**, not the junctions. Two red STOP, two green LIMIT,
two-fold rotational symmetry:

| corner | kind | colour | faces | confronts |
|---|---|---|---|---|
| top-right | LIMIT | green | west | COP1 running east along the top rail |
| bottom-right | STOP | red | north | COP1 running south down the right rail |
| bottom-left | LIMIT | green | east | COP2 running west along the bottom rail |
| top-left | STOP | red | south | COP2 running north up the left rail |

```
STOP_LINE_CM = 6.0     # bar comes to rest this far before the fillet tangent point
STOP_HOLD_MS = 2000
SLOW_ZONE_CM = 25.0    # length of long straight driven at V_SLOW after a green sign
```

**Do not put a sign at the hub.** An older config field
(`stop_sign.SIGN_APPROACHES = ['N>C','S>C']`) does; it is superseded and drawing
it is the clutter this replaces.

---

## 2. The robots

```
LEN = 11.0  WID = 10.0   (body, cm)
BAR_AHEAD_OF_AXIS = 5.5   # sensor bar ahead of the wheel axis
REAR_BEHIND_AXIS  = 5.5   # rear edge behind the wheel axis
```

Draw the body as an 11 × 10 rectangle centred on the **wheel axis**, nose along
heading. The script's start poses are given for the **sensor bar** for cops
(because that is what an operator aligns by eye) and for the **wheel axis** for
robbers (aligned against the yellow box edge instead).

### Start poses

```
COP1  bar (0, +12.5)   heading  90  (nose NORTH)
COP2  bar (0, -12.5)   heading 270  (nose SOUTH)
ROB1  axis (13.4, -11.5)  heading 270  (nose SOUTH, parked on the bank)
ROB2  axis (30.4, -11.5)  heading 270  (nose SOUTH, parked on the bank)
```

The cops start **back to back straddling the hub** with 3 cm of clear air between
their rear edges, and drive apart. That is deliberate and reproducible by hand;
keep it.

### Speeds and turning

```
V_STOP = 0    V_SLOW = 8    V_CRUISE = 14    V_FAST = 20      (cm/s)
motor percent -> speed:  0 -> 0 | 27 -> 8 | 40 -> 14 | 55 -> 20
PIVOT_RATE_DPS   = 100.0    # yaw rate while pivoting in place
TURN_90_MS       = 900      # = 90000 / PIVOT_RATE_DPS
UTURN_MS         = 1800
JUNCTION_BRAKE_MS= 120      # settle before every pivot
CREEP_CM         = 5.5      # junction creep distance (= BAR_AHEAD_OF_AXIS)
```

---

## 3. The timeline — the source of truth

One clock, shared by all four robots, zeroed on a single GO broadcast.

```
TOTAL_MS = 71000    DT_MS = 50 (20 fps)    n_frames = 1421
BREAKOUT_MS = 40000   COP_REACT_MS = 5000
TRAP1_MS = 52300      TRAP2_MS = 63100
CAPTURE_RADIUS_CM = 30.0
CIRCUIT_MS = 27500    CIRCUITS_BEFORE_BREAKOUT = 2
```

**`t_ms` for frame `i` is `i * DT_MS`, COMPUTED, never accumulated.**
`t += dt` drifts (100 steps at 0.2 sums to 19.999999999999996) and every timing
claim in this demo rests on that clock being exact. Same rule for segment start
times: sum the integer `ms` durations, don't accumulate floats.

### Segment kinds

| kind | meaning |
|---|---|
| `hold` | motors off. Position frozen, heading frozen, `v = 0`. |
| `follow` | line-follow forward along the current road at the speed for `arg` (motor percent). |
| `creep` | crawl forward a fixed geometric distance over the segment's duration. |
| `pivot` | rotate in place. `arg = +1` right (clockwise, heading decreasing), `-1` left. `v = 0`, position frozen, **heading sweeps linearly** over the duration. |
| `done` | finished/captured. Frozen forever, rendered as out of play. |

`creep` distance: `CREEP_CM = 5.5` for junction creeps (it walks the wheel axis
onto the junction centre so the pivot happens about the right point);
`bank.EXIT_RUN = 19.0` for the two bank-exit creeps (`B1`). Speed is
distance / duration — constant within the segment.

### Route resolution — how a `follow`/`creep` knows where to go

This is fully deterministic; there is **no** route table to author:

1. A robot is always on a road, travelling in a known direction. `follow` and
   `creep` advance it along that road's centreline.
2. Where a road ends in a **curve with only one continuation** (outer corner arc,
   cusp fillet), the robot follows it. Its heading changes continuously — this is
   line-following a curve, **not** a pivot, and it costs no extra time.
3. Where a road ends at a genuine junction (the hub `C`, the tees at `N` and `S`),
   the direction taken is decided by the `pivot` segment that follows. **If there
   is no pivot, the robot goes straight through.**
4. Two exceptions you must handle explicitly, because a cusp has two outgoing
   fillets: a robot arriving at a cusp *along the spine* has a choice of the two
   fillets. Resolve it by the direction the robot was last committed to (the lobe
   it is on), and expose the resolution in the debug panel so a wrong choice is
   visible rather than silent.

Heading must be a genuine output. **A renderer that draws a robot facing along
its road at every instant cannot show a turn, and roughly 11 s of this 71 s demo
is a robot standing still turning.**

---

## 4. The routes, in words

Derive positions by integrating the segment table below along the graph. These
prose descriptions are the check on your integration, not a second source.

**COP1 — the UPPER lobe, clockwise, always.**
From the hub, north up the vertical road to `N`; creep, pivot right onto the top
rail heading east; east along the top rail (green LIMIT sign: cruise → slow);
NE corner arc down onto the right rail; south down the right rail to the red STOP
line, hold 2 s; **NE fillet curves it west into the spine** (no pivot — it is a
curve); west along the spine to the hub; settle, yield, creep, pivot right (west →
north); north up the vertical road to `N`; creep, pivot right onto the rim. Lap.

**COP2 — the LOWER lobe, clockwise, always.** Exact 180° mirror.
Yield at the hub while COP1 pulls out; south to `S`; pivot right onto the bottom
rail heading west; west along the bottom rail (green LIMIT); SW corner arc up
onto the left rail; north up the left rail to the red STOP line, hold 2 s; SW
fillet curves it east into the spine; east along the spine to the hub; settle,
yield 4 s, creep, pivot right (east → south); down to `S`; pivot right onto the
rim. Lap.

The 2 s / 4 s hub yields are the M5 four-way transaction: both cops arrive at the
hub down opposite ends of the spine, COP1 goes first, COP2 waits, **and they
leave by different roads** (COP1 north, COP2 south). `CIRCUIT_MS` is a fixed
27.5 s period and COP1 absorbs the 3 s difference in a sync hold, so the two stay
in phase and the hub meet happens on every lap. Make that meet legible.

**ROB1 / ROB2 — parked on the bank for the first 40 s**, motors off. Then both
creep south off the building onto the bottom rail (`B1`, 19 cm). ROB1 pivots
**right → west** and runs; ROB2 waits 3 s for ROB1 to clear, pivots **left → east**
and runs. They leave together and their routes never cross on the way out.

**Pursuit.** At `BREAKOUT_MS + COP_REACT_MS = 45 s` both cops abandon their laps
at the next leg boundary (48.6 s, standing at the hub). COP1 creeps into the
junction and pivots **left — against the patrol direction** — then runs at
`V_FAST`. COP2 runs at `V_FAST` without pivoting. Trap 1 closes on ROB1 at
`TRAP1_MS`; trap 2 closes on ROB2 at `TRAP2_MS`. From those instants the robber's
segment kind becomes `done` and it is out of play; the cops `hold`.

---

## 5. The segment table — copy verbatim

`t` is derived (running sum) and given only as a cross-check. `arg` is motor
percent for `follow`/`creep`, and pivot direction for `pivot`.

### COP1

```
 id     t_ms    ms   kind    arg   label
 01        0  2250  follow   27   S1 north up the spoke from the hub to N
 02     2250  1088  creep    27   S2a creep axis onto the top rail
 03     3338   120  hold      0   S2b settle
 04     3458   900  pivot    +1   S2b pivot right onto the top rail
 05     4358  2000  hold      0   S3 sync hold at the rail
 06     6358   714  follow   40   L1 A1 runup cruise
 07     7072  3125  follow   27   L1 A2 green zone slow
 08    10197  1122  follow   40   L1 A3 corner arc
 09    11319   721  follow   40   L1 A4 approach stop line
 10    12040  2000  hold      0   L1 A5 red sign hold
 11    14040  2714  follow   27   L1 A6 fillet curve into spine
 12    16754  4375  follow   27   L1 A7 spine to hub
 13    21129   300  hold      0   L1 A8 hub settle
 14    21429  2000  hold      0   L1 A9 hub yield
 15    23429  1088  creep    27   L1 A10a creep axis onto hub
 16    24517   120  hold      0   L1 A10b settle
 17    24637   900  pivot    +1   L1 A10b pivot right out of hub
 18    25537  3812  follow   27   L1 A11 spoke out to rim
 19    29349  1088  creep    27   L1 A12a creep axis onto rim
 20    30437   120  hold      0   L1 A12b settle
 21    30557   900  pivot    +1   L1 A12b pivot right onto rim
 22    31457  2401  hold      0   L1 A13 sync hold
 23    33858   714  follow   40   L2 A1 runup cruise
 24    34572  3125  follow   27   L2 A2 green zone slow
 25    37697  1122  follow   40   L2 A3 corner arc
 26    38819   721  follow   40   L2 A4 approach stop line
 27    39540  2000  hold      0   L2 A5 red sign hold
 28    41540  2714  follow   27   L2 A6 fillet curve into spine
 29    44254  4375  follow   27   L2 A7 spine to hub  [BREAK OFF]
 30    48629   675  creep    55   P1 creep to junction
 31    49304   120  hold      0   P1 settle
 32    49424   900  pivot    -1   P1 pivot LEFT, against patrol
 33    50324  1976  follow   55   P2 run to trap 1
 34    52300  1500  hold      0   P3 hold trap 1
 35    53800  1800  pivot    +1   P4 u-turn toward the hub
 36    55600  7500  follow   55   P5 cut through hub to trap 2
 37    63100  7900  hold      0   P6 hold trap 2
```

### COP2

```
 id     t_ms    ms   kind    arg   label
 01        0  2000  hold      0   S0 give way at the hub
 02     2000  2250  follow   27   S1 south down the spoke from the hub to S
 03     4250  1088  creep    27   S2a creep axis onto the bottom rail
 04     5338   120  hold      0   S2b settle
 05     5458   900  pivot    +1   S2b pivot right onto the bottom rail
 06     6358   714  follow   40   L1 A1 runup cruise
 07     7072  3125  follow   27   L1 A2 green zone slow
 08    10197  1122  follow   40   L1 A3 corner arc
 09    11319   721  follow   40   L1 A4 approach stop line
 10    12040  2000  hold      0   L1 A5 red sign hold
 11    14040  2714  follow   27   L1 A6 fillet curve into spine
 12    16754  4375  follow   27   L1 A7 spine to hub
 13    21129   300  hold      0   L1 A8 hub settle
 14    21429  4000  hold      0   L1 A9 hub yield
 15    25429  1088  creep    27   L1 A10a creep axis onto hub
 16    26517   120  hold      0   L1 A10b settle
 17    26637   900  pivot    +1   L1 A10b pivot right out of hub
 18    27537  3812  follow   27   L1 A11 spoke out to rim
 19    31349  1088  creep    27   L1 A12a creep axis onto rim
 20    32437   120  hold      0   L1 A12b settle
 21    32557   900  pivot    +1   L1 A12b pivot right onto rim
 22    33457   401  hold      0   L1 A13 sync hold
 23    33858   714  follow   40   L2 A1 runup cruise
 24    34572  3125  follow   27   L2 A2 green zone slow
 25    37697  1122  follow   40   L2 A3 corner arc
 26    38819   721  follow   40   L2 A4 approach stop line
 27    39540  2000  hold      0   L2 A5 red sign hold
 28    41540  2714  follow   27   L2 A6 fillet curve into spine
 29    44254  4375  follow   27   L2 A7 spine to hub  [BREAK OFF]
 30    48629  3671  follow   55   P2 close from behind to trap 1
 31    52300  1500  hold      0   P3 hold trap 1
 32    53800  9300  follow   55   P5 follow the rim to trap 2
 33    63100  7900  hold      0   P6 hold trap 2
```

### ROB1

```
 01        0 40000  hold      0   B0 parked in the bank
 02    40000  2088  creep    27   B1 south off the bank onto the line (19.0 cm)
 03    42088   120  hold      0   B2 settle
 04    42208  1000  pivot    +1   B2 pivot right/WEST out of the bank
 05    43208  9092  follow   55   B3 run
 06    52300 18700  done      0   B4 captured, stay put
```

### ROB2

```
 01        0 40000  hold      0   B0 parked in the bank
 02    40000  2088  creep    27   B1 south off the bank onto the line (19.0 cm)
 03    42088  3000  hold      0   B1b ROB2 pivot clearance hold
 04    45088  1000  pivot    -1   B2 pivot left/EAST out of the bank
 05    46088 17012  follow   55   B3 run
 06    63100  7900  done      0   B4 captured, stay put
```

---

## 6. Known inconsistency — surface it, do not paper over it

The repo's notes claim trap 1 closes at the **top-left** corner and trap 2 at the
**bottom-right** corner. Those notes predate a change to the cops' start poses
and have **not** been re-verified against the segment table above. Integrating
the table may well put the robots somewhere else at `TRAP1_MS` / `TRAP2_MS`.

Therefore:

- **The integrated positions are the truth.** Never draw a capture at a corner
  the integration does not put the robots at.
- Compute and display the **actual cop↔robber separation at `TRAP1_MS` and
  `TRAP2_MS`**, in cm, against `CAPTURE_RADIUS_CM = 30`. If the separation
  exceeds 30 cm, the visualization must say so plainly ("scripted capture at
  t=52.3 s: nearest cop 84 cm away — choreography does not close") rather than
  animating an arrest that is not happening. That readout is one of the most
  useful things this tool can produce.
- Likewise flag any leg that would drive a robot off the end of a road, past the
  mat boundary, or across a cusp. Report it; don't clamp it silently.

---

## 7. Hard invariants — a build that breaks any of these is wrong

1. **Nothing is drawn between a cop and a robber.** No sight line, no cone, no
   ring, no tether, no "targeting" affordance. There was one, and it read as one
   car seeing another. The cops' camera looks at stop signs and nothing else; all
   robot-to-robot awareness is radio. This is a correctness rule about what the
   demo claims, not a style preference.
2. **Nothing is drawn across a cusp** — no rail between `(±45, -10)` and
   `(±45, +10)`, and the spine never reaches `x = ±45`.
3. **Heading sweeps through every pivot**, linearly at `PIVOT_RATE_DPS`. Position
   is frozen during a pivot; `v = 0`.
4. **`t_ms = frame_index * DT_MS`**, computed. Never accumulated.
5. **No robot moves further between two frames than `V_FAST * DT_MS` allows**
   (= 1.0 cm at 20 cm/s and 50 ms). Assert it; report a violation on screen.
6. **The drawn road matches the driven route.** A cop's heading sweeps through
   ~90° at the cusp *while line-following the fillet*. If your road art and your
   motion disagree, the robot visibly leaves the road it is following.
7. Exactly **four signs**, none at the hub. Exactly **four robots**, always
   rendered, always in role order `COP1, COP2, ROB1, ROB2`.
8. Every physical number on screen carries its provenance where there is room —
   several are explicitly uncalibrated (`PIVOT_RATE_DPS`, the bank's east gap,
   `FILLET_ARC`'s radius). Say "assumed" or "provisional", never "measured".

---

## 8. Functional requirements

- Play / pause / restart. Scrub to any `t_ms`. Playback rate at least 0.25×, 1×,
  2×; stepping one 50 ms frame at a time.
- A timeline showing the phase boundaries and the named beats: `SETUP` (0–6.4 s),
  `PATROL` lap 1 and lap 2, `BREAKOUT` at 40 s, `BREAK OFF` at 48.6 s,
  `TRAP 1` at 52.3 s, `TRAP 2` at 63.1 s, end at 71 s.
- Per-robot readout: current segment id and label, kind, commanded speed (cm/s),
  heading (deg), position (cm), and — for the cops — which lobe and which sign it
  is currently obeying.
- A live distance matrix or at minimum the nearest-cop distance for each robber,
  with the 30 cm capture threshold marked.
- Optional trails/path overlay per robot, toggleable, off by default (a permanent
  trail turns into a picture of the whole mat and stops being informative).
- Self-check panel that runs the invariants in §7 (5, and the off-road/cusp
  checks in §6) over all 1421 frames on load and reports pass/fail per check with
  the offending frame index. A gate nobody has seen fail is not evidence — make
  it possible to see this one fail.
- Everything inline in one file: no CDN scripts, no external stylesheets, no
  remote fonts or images, no network calls at all.
- Responsive; the mat must fit without the page scrolling horizontally.

## 9. Non-goals

No RL, no pathfinding, no agent decision logic, no collision resolution, no
sensor modelling, no line-following error, no wheel slip, no radio packet loss.
The demo is choreographed; anything that would let a robot deviate from the
segment table is out of scope and would misrepresent what the robots run.
