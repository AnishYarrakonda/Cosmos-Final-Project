# Pursuit City — specification

What the system does, why each rule is the way it is, and which numbers are still guesses.

Status: 2026-07-26. **The demo was rebuilt as a two-mode show on this date** — indefinite
patrol with live traffic rules, ended by an operator button that ARMS (not launches) the
robbers. §1 below is current. Sections after it describe mechanisms that survived the
rebuild (usable road, the pincer, capture, radio staleness) and are still authoritative
for those; where a number disagrees with `config/mat_config.json` or `docs/bringup.md`
§6, the config and the bring-up doc win — they are regenerated, this prose is not.
2026-07-25: reinforcement learning was removed and replaced with explicit rules; see
"History" at the end for what was measured and why.

---

## 1. The demo

Four robots on a taped city mat, refereed by a fifth micro:bit. Two modes, and the edges
between them are the OPERATOR's — patrol has no lap quota and no timeout.

| event | cops | robbers |
|---|---|---|
| SETUP | placed on marked start roads, identity set on buttons; all units HELLO until the base answers | parked **on the bank building**, off the road |
| **A on the base** → PATROL | work the city indefinitely: outer laps alternating with circuits through the hub, spokes rotating between visits. Stop at every red sign (~1 s), first-to-stop crosses first, gap held behind the partner | held, silent, untargetable |
| **A again** → PURSUIT | pursue, **ignore red signs** (sirens) | ARMED — still parked, watching the radio |
| **one way out of the bank has `BREAKOUT_CLEAR_IN` of usable road, `BREAKOUT_STREAK` decisions running** (or patience expires) | — | both pull off the building together, facing the clearer way, and split at the first junction |
| first capture (median ~60 s) | — | one stops, dark, stays on the track as an obstacle |
| second capture (median ~8 s later) | — | — |
| — | all-stop | — |

**B on the base toggles HALT/RESUME at any time** — every robot freezes in place with its
radio alive and resumes where it stood. A+B anywhere is the terminal kill.

**Nothing is being chased until the operator says so**, and the graded traffic behaviour
(M1 laps, M2 gap keeping, M3 stop-sign braking, M5 intersection right-of-way) is
demonstrated live, repeatedly, during however long the patrol runs.

Five things about this shape are load-bearing, and each replaced a measured failure:

- **The button arms; `robber_breakout` decides.** The instant launch kept firing with a
  patrol car ~9 in from the bank — 4.5 in of usable road — and the first robber out was
  arrested within seconds, every run. The gate asks for `BREAKOUT_CLEAR_IN` of **usable
  road** out of the bank, holds for a streak of clear decisions (one clear frame is one
  packet, not a gap in traffic), and is bounded by `BREAKOUT_PATIENCE_S` so the show can
  never stall. It asks about the BANK rather than about itself, so both robbers get the
  same answer on the same decision and leave together — asked per robot they left twelve
  seconds apart every run, and the second walked out into the cops that took the first.
- **Right-of-way is first-to-stop-goes-first, over the radio.** Every position broadcast
  carries a wait token — time stopped at a sign line, in `WAIT_TOK_MS` steps — and the
  longer wait crosses first, ties to the lower id. A rival in the junction with token 0
  is CROSSING: wait for it. A rival in the box WITH a token is merely queued: compare
  tokens, do not wait — treating a queued rival as an occupant deadlocked every four-way
  meet, both cops holding for each other until the pursuit button rescued them.
- **The cop circuits are synchronised on purpose** (`PATROL_OFFSET_JUNCTIONS` equals the
  lap): the pair dives for the hub on the same junction count and meets at the four-way
  stop from opposite spokes, once per circuit, live — 400/400 rehearsal runs produce the
  meet. The two leave by **different** roads (the exit rotation skips a spoke the partner
  occupies) and rejoin the loop **clockwise**, always, so patrol never manufactures a
  head-on.
- **The stop is armed by position, confirmed by camera.** `at_sign_line` (the robot's own
  estimate, against the baked `SIGN_AT_NODE` list) starts the stop; the HuskyLens
  confirms the red and will refine braking distance once its block-width API is captured
  and calibrated. A dead camera costs the visible reaction, not the traffic law.
- **The split is one decision, at the first junction.** ROB_1 turns in through the
  intersection, ROB_2 keeps to the rim, so the pincer has to be taken apart and used twice.
  It expires the moment they leave the bank arc: left on, it is a standing preference for
  the middle of the mat, which is the most dangerous ground there is — everything is within
  ~30 in of the hub and the capture radius is 18.

**The HuskyLens is used for the stop sign and nothing else.** It runs COLOR_RECOGNITION
and answers one question — is there red in front of me. It never sees another robot, and
during PURSUIT it is not consulted at all. It does not need to be: all four vehicles
broadcast their own road and position at 5 Hz on a shared radio group, so every unit
already knows where the other three are, without line of sight and without caring that a
building is in the way.

## 2. The one structural decision

`robot/rules.py` is the only decision logic in the project, written in the restricted
MakeCode dialect (which is also valid CPython) and **imported directly by the simulator**.

The alternative — a Python model of the policy plus a hand-transliterated robot version —
was what the project had before, and it is the arrangement in which a simulator can report
97% for a policy the robot does not run. There is now no second copy to drift from.

The cost is that `rules.py` cannot import anything, so the topology tables are baked in as
flat literals by `sim/gen_rules.py`. **A config edit does not reach the robot until
`gen_rules` runs**; `run_all.sh` runs it, and `gen_rules --check` fails if it is stale.

## 3. Topology

Five nodes, eight edges. Outer loop N→E→S→W→N crossed by a centre cross through hub C.

```
            N
     .------+------.
    /       |       \
   |        |        |
W--+--------C--------+--E
   |        |        |
    \       |       /
     `------+------'
            S
```

A position is `(de, frac)`: which directed edge, and how far along it. 16 directed edges,
`reverse(de) = de ^ 1`.

Geodesic distance is computed from a precomputed 5×5 node-distance matrix plus the two
along-edge offsets — four endpoint pairings, plus the direct along-road distance when both
positions share a road. That is why it runs on a micro:bit: no graph search at runtime.

`sim/test_rules.py` checks `rules.geodesic` against `sim/mat.py`'s independent
implementation over 4000 random pairs, to 1e-9.

## 4. Localization — how a robot knows where it is

```
boot     : operator declares the starting road on the buttons
junction : my_de = TRANSITION[my_de][turn]; my_frac = 0     <-- HARD RESET
between  : my_frac = elapsed_ms * nominal_speed / road_length
lost     : no junction within LOST_EDGE_FACTOR x nominal -> crawl, show "?"
```

Junctions are absolute landmarks arriving every 2–6 seconds, so error cannot accumulate
past one road. Missing a junction is the single failure mode, which is why it is announced
rather than absorbed.

**There is deliberately no encoder anywhere in this.** The Maqueen extension exposes no
cumulative tick count; the nearest thing, `read_real_time_speed`, is a *rate*. A previous
version differenced it and divided by a ticks-per-inch constant — computing an acceleration
and calling it a distance. The dependency was removed rather than repaired.

## 5. Capture

A robber is caught when **both cops are simultaneously within 18 in (46 cm)** geodesic, and
stay there for **0.5 s**.

- Evaluated **only** by the base station, from broadcast positions. No robot declares its
  own capture, so no two units can disagree about who is still in play.
- The 0.5 s hold is a debounce. The radio is unacknowledged; one corrupted packet must not
  be able to end a robber's run.
- 18 in rather than the 14 in used before hardware entered the picture: the extra 4 in
  absorbs position error in the broadcast estimates.
- Must stay above `COLLISION_DIST` (5.32 in, derived from the robot footprint) or the
  collision-avoid layer would halt a cop before it could ever satisfy the test. `config.py`
  errors if it does not.

## 6. Decision rules

### Target selection
Both cops chase the robber minimising the **sum** of both cops' distances. Both compute it
independently from the same broadcast world model and agree without negotiating. If each
cop chased its own nearest robber they would split up, and a capture needs two cops on one
robber — the demo would never end.

### Cop
At each junction, score every legal turn by the resulting distance to the aim point, take
the argmin.

**The aim point is not the robber.** Both teams move at the same speed, so a cop driving at
where the robber *is* can never close on one running laps — a failing run measured the gap
frozen at 26.0 in for two full minutes until the clock ran out. Cop 2 therefore aims
`COP_2_LEAD_IN` = 20 in **up the road ahead** of the robber, which flips its shortest route
to the other side of the loop and produces a head-on interception. Cop 1 aims at the robber
and tails it.

Swept over 150 runs under the current opening: both-caught sits at 98–98.7% for leads of
14, 18, 20 and 34 in, and dips at 28. 20 sits on the plateau. (An earlier sweep, before the
patrol lap ended at the hub, put the plateau at 14–23 in with a collapse to 49% at 90 in —
aim that far ahead and the cop stops reacting to the robber at all.)

Both leads drop to zero inside the capture radius, where the aim point has to be the robber
itself or the pair never satisfy the radius test together.

**Separation.** Cop 2 refuses cop 1's approach road when the two of them are within
`COP_BUNCH_IN` = 24 in. Two cops running identical logic from a symmetric start converge to
the same point and jam each other; measured without this, the pair spent 49.6% of the
pursuit within 6 in of one another and both robbers fell 0.4 s apart. Cop 2 reproduces cop
1's decision locally from its broadcast position — the rule is deterministic and the inputs
are shared, so this costs no extra messages.

**Cops never command STOP.** With equal speeds, a stopped cop has left the chase.

### Robber
At each junction, take the turn maximising distance from the nearest cop, with three
corrections that matter more than the raw score:

1. A road with a cop already within `ROBBER_AVOID_IN` = 24 in down it is refused outright —
   that is driving into the closing jaw.
2. U-turns carry a 6 in penalty. Flipping direction is often optimal against a single
   pursuer, and a robber doing it at every junction looks broken rather than clever.
3. When the two robbers are within 18 in of each other they refuse each other's road, so
   one capture does not hand the cops the second robber standing beside the first.

### Stop signs
Detected with the HuskyLens in **COLOR_RECOGNITION** mode; red is taught on the device as
id 1. `is_appear()` returns a boolean with no distance, so the stop is gated on red-in-view
**and** the ultrasonic being under `STOP_SIGN_DIST_CM`, with a lockout so the same sign does
not re-trigger as the robot pulls away.

Cops obey during PATROL and everyone — cops and robbers alike — ignores signs during
PURSUIT: the cops have sirens on and a getaway car does not queue at a four-way stop.
(Robbers have no camera at all; they are only ever on the road during the pursuit.) The
old idea that robbers obeying a rule the cops ignore is what ends an equal-speed chase
was never measured — the simulator never modelled it — so the chase is closed by the
interception lead and the pincer instead, which are.

The signed junctions ARE known to the code: `config → stop_sign → SIGN_NODES` is the
hand-placed scenery list, baked into `SIGN_AT_NODE`, and it is what arms the stop when
the camera cannot. Edit it to match the posts on the day and re-run `gen_rules`.

## 7. Robustness

**Radio staleness.** Any robot not heard from for `STALE_S` = 2 s is dropped from every
world model and from the capture test. Without it, a unit that browns out leaves a ghost
frozen at its last position — and a ghost inside the capture radius would let the base
declare a capture that never physically happened.

**Blocked lanes.** A captured robber stays on the track as a physical obstacle. A cop that
finds something not moving in front of it for `BLOCKED_UTURN_S` = 2 s marks that road
barred for `REROUTE_HOLD_S` = 6 s, U-turns, and routes around.

Barring the road is the part that matters. A U-turn alone sends the robot straight back into
the same obstacle: measured at 76 U-turns in a single run, with a second chase that never
happened.

**Contacts are resolved in the ROAD's frame.** `env._push_back` moves a robot away from the
body it is touching, in canonical edge coordinates. Reducing `s` instead — "backwards along
my own direction of travel" — is monotone in `s`, and `s` is direction-relative, so it is not
monotone in space: after a U-turn the obstacle is behind and backwards points at it. Measured,
a cop stopped against a corpse was shoved ten inches *through* it in one decision with its
speed at zero, sat blocked on the far side, U-turned and came back, on a four-second cycle for
the rest of the episode. Separation is also capped at `V_FAST × DT` per substep (a robot
crossing onto an occupied road creates four inches of overlap with no warning), and a robot
already driving clear of something behind it is not pushed at all — a dead robber cannot
shove anybody. The invariant, tested: no robot moves further in one decision than it could
have driven.

**Traffic vs. blockage.** Something ahead only counts as a blockage once it is moving slower
than `BLOCKED_SPEED_IN_S` = 1.0 in/s. Queueing behind a partner that is still driving is
ordinary traffic. When that distinction was missing, the two cops triggered each other's
escape U-turn in lockstep at the same junction and neither ever left.

**Kill switch.** A+B on any unit, or on the base station, broadcasts an all-stop.

**Turning is a manoeuvre, not a table lookup.** A differential-drive car on a single line
cannot round a corner: the two roads cross at ninety degrees and there is no curve to
follow. At every crossing it slows over the last `BAND_LEAD_IN` to read the blue band, and
if the turn it has chosen needs a pivot it must be *stopped* at the node — so it brakes at
`sqrt(2·a·d)`, settles `JUNCTION_BRAKE_MS`, and swings at `PIVOT_RATE_DPS`. A quarter turn
is 570 ms of going nowhere, a U-turn 1.02 s.

None of that is a decision and none of it is in `rules.py`: the policy says "right", and the
vehicle layer says what "right" costs. `drive.take_junction` performs exactly those pauses
and `sim/env.py` charges exactly that time, so a turn costs the same in the rehearsal as it
does on the mat.

Two failures this fixed, and the second is the serious one:

- The simulator teleported robots round corners at full speed and snapped the sprite from
  one bearing to the next. Every measurement in the project was optimistic by roughly half a
  second per turn, on a chase that turns constantly — and a pivot was literally undrawable,
  so nobody could see the cars turning.
- **`drive.take_junction` never executed the turn at all.** It updated `my_de`, re-anchored
  the position estimate and returned; the line follower then carried straight on. A cop that
  had decided to turn in at the intersection would have driven past it while broadcasting a
  position on the spoke, and every position it sent from then on would have been wrong.
  Nothing in the simulator could have caught that, because the simulator was not modelling
  the turn either.

One rate, not several times: `UTURN_PIVOT_MS` and `TURN_90_MS` are both derived from
`PIVOT_RATE_DPS`, because 90° and 180° are the same car swinging for different lengths of
time and two independently-editable constants could disagree about that.

## 8. Results

400 randomised runs, both the cop start positions and the parked robbers jittered to reflect
hand placement, split across two independent seed families because separately they disagree
by about a point — a spread worth reporting rather than choosing between:

| | |
|---|---|
| at least one caught | 100.0% |
| both robbers caught | **100.0%** |
| scripted opening, to the robbery | median 30 s |
| first capture | median 44 s, worst 78 s |
| second capture | median 53 s, worst 115 s |
| gap between captures | median 9.8 s |
| time spent standing still turning | 12 s per run, over 18 pivots |

The gap is bought deliberately. `ROBBER_SCATTER_IN` at 18 in takes the two robbers **0.4 s
apart**, which reads as a single event rather than two chases; at 30 in they separate. Flat
from 30 to 60 in, so a plateau and not a tuned spike.

**Robber placement is jittered for a reason that is worth stating.** The timeline is
event-driven and therefore self-synchronising: patrol ends when *both* cops have lapped,
inbound when *both* are back on the loop. A cop placed a few inches off its mark is absorbed
by those barriers long before anything is chased, so with only cop jitter all 400 runs came
out within a few tenths of each other, and the "three scenarios chosen by measurement" in
the player were three copies of the same episode. Where the robbers were parked is the one
initial condition that survives to the chase, because it is where the chase starts.

The last row is what a turn costs. Junction pivots used to be instantaneous and free; see
§7. Every decision in every one of those runs came out of `robot/rules.py` — the file that
gets pasted into MakeCode.

**Not modelled:** line-following error, wheel slip, radio packet loss. These are the reasons
the mat will not reproduce this exactly. Inventing noise magnitudes for them would make the
output look more rigorous than the evidence behind it.

## 9. What is still a guess

Geometry is reconstructed from the project guide and cross-checked against a photograph of
the mat. **Nobody has put a tape measure on it.** The 4.02 in corner radius is derived from
the configured arc length, not observed.

Uncalibrated, in `config/mat_config.json`:

- `robot_tuning.LINE_TAPE_VALUE` — which thresholded bit means *over the tape*. Junction
  detection and line following are both built on it and both fail silently if it is
  inverted, which it may well be: the sensors are designed for a black line on a white
  floor and this mat is white roads on navy. Hold B at power-on for the self-test.
  (This replaces `BLUE_RAW_LO`/`BLUE_RAW_HI`, which were described here as load-bearing
  and were in fact read by nothing at all.)
- `robot_tuning.SPEED_PCT` — motor percent → in/s. Affects lap timing, not capture rate
  (both teams move at the same speed).
- `turning.PIVOT_RATE_DPS` — degrees per second in a pivot. Command a pivot, time a full
  360, divide. Now load-bearing: it sets what every turn costs, a run spends 12 s turning,
  and unlike `SPEED_PCT` this one is *not* symmetric between the teams in its effects — it
  changes how much ground is lost at each junction relative to a straight-through rival.
- `turning.BANK_EXIT_MS`, `robot_tuning.KP`, `robot_tuning.STOP_SIGN_DIST_CM`.
- Robot footprint is the DFRobot datasheet figure, not the built robot with its bracket.

Vendor API spellings in `robot/hal.py` are MakeCode's presumed snake_case conversion of real
TypeScript functions. See `robot/CHROME_PROMPT.md`.

## 10. History

Two approaches were measured and discarded. Both are recorded because the numbers are the
argument for what replaced them.

**Geometric cornering** (capture = a cop ahead AND a cop behind on the robber's road):
22% capture / 15% both-caught, and it did not respond to *any* tuning — identical numbers
from a 6 in pin range up to a whole 28 in arc. That flatness was the diagnostic: the binding
constraint was topological, not a matter of closing distance. One-step lookahead with
perfect information scored 23%, so there was no headroom for anything to find.

**Tabular Q-learning** (5184 states × 16 actions, potential-based shaping, heuristic
initialisation): reached 88.5% after two real bugs were fixed — simultaneous self-play was
non-stationary and unstable, and a negative shaping potential leaked a per-step payment that
made training get *worse* the longer it ran (95% at 4k episodes decaying to 87% at 12k). The
analytic prior it was seeded from scored 97.8%, and the learned table generalised worse
(66.7% against robbers it had not trained against).

Removed on 2026-07-25 in favour of explicit rules, which measure 100% and — more to the
point — can be read, argued with, and fixed in the twenty minutes before a demo.
