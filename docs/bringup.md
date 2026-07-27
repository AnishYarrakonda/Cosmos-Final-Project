# Bring-up — getting Pursuit City off the simulator and onto the mat

Everything here is about the gap between `plots/player.html` and four robots on a vinyl
mat. It is written pessimistically on purpose: the simulator is a rehearsal, and a
rehearsal is only worth what you know about the ways it differs from the night.

Read §2 before believing any number on the player page. If you have one lab session,
§4.0–§4.8 in order IS the session; steps marked SKIPPABLE are the ones to drop under
time pressure, in the order they appear.

---

## 1. What the robot code actually does

Three programs, built by `python3 robot/build.py` into `robot/build/{cop,robber,base}.py`,
each one a single file you paste into the MakeCode Python view.

| | cop | robber | base |
|---|---|---|---|
| line following | yes, hand-rolled, 5 sensors | yes | — |
| junction detection | yes, from the same 5 sensors | yes | — |
| HuskyLens | **yes — stop signs only, all of PATROL** | **no, none at all** | — |
| distance sensor | e-stop + blocked lane (see §4.6 — V3 caveat) | same | — |
| radio | broadcasts position + wait token 5 Hz | same, once on the road | hears everyone, owns phase + capture |
| decisions | `rules.py` | `rules.py` | phase + capture rule |

**The show:** SETUP (robots placed, HELLOs counted) → **A on the base** → PATROL (laps
alternating with circuits through the hub, stop signs obeyed, first-to-stop-first at
junctions, gap held behind the partner) → **A again** → PURSUIT (signs waived, robbers
armed and choosing their own moment to leave the bank). **B toggles HALT/RESUME** —
everything freezes in place with its radio alive and carries on where it left off.
**A+B on the base or any robot is the terminal kill.**

**Line following is real code, not a placeholder.** `follow_line()` in `robot/drive.py`
takes the five thresholded sensor bits, computes a weighted centroid, and applies
proportional steering with gain `KP`. `hal_read_line()` normalises the bits so `1` always
means *this sensor is over the tape* — see §4.1, because that sign is the single most
dangerous unmeasured number in the project.

**Junction detection is all five sensors on tape at once.** That is what a crossing looks
like from underneath. What makes it work is a physical requirement on the mat — §3.1.

**The HuskyLens does exactly one thing.** `COLOR_RECOGNITION`, learned id 1, asked
`is_appear()` — "is there red in the picture". Only the cops carry it, only during
`PATROL`, on the approach to a junction the config says is signed. The STOP itself is
armed by the robot's own position estimate (`at_sign_line`); the camera confirms the sign
(amber lights) and, once the block-width API is captured and calibrated, refines the
braking distance. A dead camera costs the visible reaction and nothing else. It is never
pointed at another robot: every unit broadcasts its own road and fraction five times a
second, so all four already know where the other three are, through buildings, without
line of sight.

**Nothing on a robot is red.** Not the caught robber, not a halted cop (white lights).
A camera taught that red means STOP SIGN will happily accept a red tail light, and the
robots that carry the camera are the ones driving up behind everything else. The only red
objects in the city are the signs.

---

## 2. What the simulator does NOT model

This is the honest list. Anything here is a way the mat can differ from the rehearsal.

**Not modelled at all:**

- **Line-following error.** The sim puts every robot exactly on the centreline. The real
  one weaves, and how much depends on `KP`, on speed, and on tape contrast. This is the
  biggest single unknown and there is no way to know it before you drive.
- **Wheel slip and battery droop.** `SPEEDS` are treated as exact. A robot on a flat
  battery is slower than one fresh off the charger, and the position estimate is
  time-based, so a slow robot believes it is further along than it is.
- **Radio packet loss.** Every broadcast arrives in the sim. On the mat, 20 packets/s
  across five units on one group will collide. `STALE_MS` (2 s) is the guard, the phase
  re-broadcast every second is the second, and the wait-token right-of-way is quantised
  coarsely enough (200 ms steps) to tolerate one lost packet; none of the three is
  exercised by the rehearsal.
- **The camera.** The sim's cops brake for signs because the geometry says so — an
  assumed IDEAL detector, deliberately not a noise model. A HuskyLens that never fires
  costs you the visible sign reaction and nothing else — the position-armed stop and
  `right_of_way_hold` still run.
- **Missed junctions.** The sim's robots always know which road they are on. The real
  ones re-anchor at crossings and dead-reckon in between; the `is_lost` crawl is the
  only response, and it has never been exercised against a real missed band.
- **The operator.** The sim presses the pursuit button on a plain clock
  (`PRESS_AFTER_S ± PRESS_JITTER_S`) with deliberately NO judgement about where the cops
  are — pressing at the worst moment must be safe, because the robbers gate their own
  breakout. On the mat a person presses A, whenever the show has patrolled long enough.
- **HALT/RESUME.** The freeze is robot-side code the sim never runs; test it on the mat
  (§4.3). Two known blind spots, both bounded: a HALT arriving mid-pivot lands after the
  ≤0.9 s pivot finishes, and a robot that missed the packet freezes on the 1 Hz
  re-broadcast, up to a second late.

**Modelled, and modelled at the right value:**

- **Body clearance.** Derived from `COLLISION_AVOID_CM`, one number, same in both worlds.
- **Turning.** Every turn is a timed pivot at `PIVOT_RATE_DPS`, charged identically in
  `sim/env.py` and `drive.py` — and a STRAIGHT crossing pays the settle in both too.
- **Corpses.** A captured robber closes its road and, if it is lying in a junction, the
  whole junction. A robber whose partner died on its join spot pulls out anyway and
  reroutes — the kerb wait is for live traffic only.
- **The four-way meet.** Cop circuits are synchronised on purpose
  (`PATROL_OFFSET_JUNCTIONS` = the lap), so both cops queue at the hub together roughly
  once per circuit and the wait-token rule arbitrates it live. 400/400 rehearsal runs
  produce the meet. The token race — two robots stopping within one 200 ms step of each
  other can briefly both believe they win — is real, rare (~0.1 frame/run), and backstopped
  by the contact layer; on the mat that reads as two cops nosing up and sorting themselves
  out, and the ultrasonic hold is the second net under it.

---

## 3. Mat prep — the physical work

### 3.1 Stub the four T-junctions. Do this first; nothing works without it.

The robot detects a junction when **all five sensors are over tape at once**. At the hub
that happens naturally: two roads cross. At the four places where a spoke meets the outer
loop, it does **not** — a robot driving round the loop sees the spoke join from one side,
three sensors light instead of five, and it goes straight past a junction it needed.

Nothing else re-anchors the position estimate. Miss those four and the robots dead-reckon
for the whole demo, and every position they broadcast is wrong by a growing amount.

**Fix:** run a short stub of tape across the loop on the *outside*, directly opposite each
spoke, so each T becomes a +. It needs to be at least as wide as the sensor bar (about
2 in of the same tape the roads are made of) and it must be the same colour as the roads.

Verify each one with the self-test in §4.1 before you drive anything.

### 3.2 Stop signs: posts at junctions, list them in the config

Signs stand at junctions, at the ROADSIDE. `config/mat_config.json → stop_sign →
SIGN_NODES` lists which junctions are signed (default: all five). **Edit that list to
match where the posts actually stand on the day**, then `python3 -m sim.gen_rules &&
python3 robot/build.py` and reflash — the robots' stop lines are baked from it.

Placement rules, per sign:

- visible to a forward-facing camera from a robot stopped ~8 in short of the junction,
  on **every** signed approach;
- **not** in the distance sensor's beam: anything in front of a robot inside
  `COLLISION_AVOID_CM` is an obstacle to stop for and, after two seconds, to turn round
  and drive away from. A sign standing in the road evicts everyone from the junction;
- red, and the only red things on the mat (see §1).

Learn the colour on the device: point the HuskyLens at a sign, press the learn button
once, and it becomes id 1. There is no way to do that from code.

### 3.3 Mark the start spots

- Cop 1 and cop 2 on their start roads, facing the way the loop runs (both clockwise).
- Both robbers **on the bank building**, off the road, noses pointing at the line.
- Tape a mark at each, so "de 0" means the same thing every run.

The robbers being off the road matters: a robot parked on a single-lane line-follow track
is a wall, and the patrol cops will drive into it.

### 3.4 Measure the mat and put the numbers in the config

`config/mat_config.json` → `geometry` is marked `PROVISIONAL — from project guide,
cross-checked against a photo`. Four arcs and four spokes, along the tape centreline, with
a tape measure — the tier-1 list in `docs/mat_graph_provisional.md` §4 is the priority
order. Then `python3 -m sim.gen_rules`, or the robots keep the old numbers.

---

## 4. Bring-up order

Each step has a pass criterion. Do not go on until it passes; each one is load-bearing for
the next. **The robots boot into SETUP and wait for the base**, so the base is flashed
and powered in every step from §4.3 on.

### 4.0 Batteries, then flashing — the boring gate everything sits behind

**Batteries:** fresh or freshly charged cells in all five units before calibrating
anything. Speeds are calibrated numbers and the position estimate is time-based, so a
calibration done at one battery voltage is wrong at another. Re-run §4.2 if the cells
change. Do not leave batteries charging unattended (course safety rules).

**Flashing, per unit:**

1. makecode.microbit.org → New Project (Python).
2. Add both extensions **by URL** (search will not find them — the extension for the V3
   robot is NAMED V2): the URLs are in the header of any file in `robot/build/`.
3. Open the Python view, select all, paste the whole of `robot/build/cop.py` (2 units),
   `robber.py` (2 units), or `base.py` (1 unit).
4. If the editor underlines a name or the download errors with *"name is not defined"*:
   that is a vendor spelling — §5 item 13. Fix it in `robot/hal.py` ONLY, rebuild,
   re-paste.
5. Download to the micro:bit (pair over WebUSB or drag the .hex to the MICROBIT drive).

The two cop units are byte-identical, as are the two robbers — identity is picked on the
buttons at boot (A cycles C1/C2 or R1/R2, B locks).

**The base is a BARE micro:bit.** No robot, no motor board — power it over its USB cable
(the operator's laptop is fine) or a micro:bit battery pack, and set it at the edge of the
mat. Its project still needs both extensions added (the pasted file names them), but the
program never touches the Maqueen API: it boots straight to `B`. If a base ever sits
flashing an X instead, it was built with the robot init in it — that is the vendor
`i2c_init()` polling forever for a robot board that is not there (fixed 2026-07-27:
`base_main` calls `hal_init_base`, radio only).

### 4.1 Sensor polarity — 5 minutes, and it decides the sign of everything

**Hold button B while powering on any robot.** The display shows five columns, one per
line sensor; a lit column means *this sensor reads as being over the tape*.

1. Sit the robot squarely on a road. **Expect: middle column lit, outer columns dark.**
   Exactly inverted? Set `robot_tuning.LINE_TAPE_VALUE` to the other value (0 or 1), rerun
   `python3 -m sim.gen_rules && python3 robot/build.py`, reflash.
   All five lit or all five dark whatever you do? The board's own threshold is wrong and no
   software change fixes it.
2. Push the robot slowly across each junction, all five approaches to the hub and all four
   T-junctions. **Expect: every column lights at once, briefly.** A T that does not is a T
   that needs the stub from §3.1.

Why this comes first: the Maqueen sensors are built for a **black line on a white floor**,
and this mat is **white roads on a navy field**. The same sensor over a road reports the
opposite bit. Get it backwards and nothing announces itself — the follower steers off the
road, `at_junction()` fires every time the line is lost, and `line_is_lost()` never fires
at all.

### 4.2 Motor percent to inches per second

Lay a metre of tape. Drive it at each of `SPEED_PCT` = 30 / 55 / 90 and time it.
Put what you measure into `dynamics.V_SLOW` / `V_CRUISE` / `V_FAST`, rerun `gen_rules`.

**Pass:** the three speeds are distinct and roughly 4 / 7 / 10 in/s. If the real spread is
much narrower, the chase changes character — the whole design rests on cops and robbers
being *equal* speed, and on a cop being able to ease off.

While you have a stopwatch out: command a pivot in place, time a full 360°, divide, and
put it in `turning.PIVOT_RATE_DPS`. **Pass:** within about 20% of 200 °/s. This sets what
*every* turn costs and a chase turns constantly.

### 4.3 Radio smoke test — one cop + the base, nothing driving

Power the base (shows `B`, then a count). Power one cop, pick its id.

**Pass, in order:**

1. the base's count goes to 1 within a second or two (the cop re-HELLOs once a second
   until it hears the base, so power order must not matter — try base-last too);
2. press A on the base → the cop starts driving (PATROL);
3. press B on the base → the cop freezes where it is, lights white, shows `H`; its
   position broadcasts continue (the base count display still updates);
4. press B again → it resumes from the same spot, same heading;
5. press A+B on the base → it stops for good, and only a power cycle revives it.

**Watch for:** a robot that ignores a phase change for more than a second. That is radio
loss beyond what the 1 Hz re-broadcast is absorbing — see §5 item 11.

### 4.4 HuskyLens: learn red, then see it fire

On a cop, camera connected. Learn the sign as id 1 (§3.2), under the venue's actual
lighting — colour recognition is lighting-sensitive, so re-learn it in the demo room.

**Pass:** with the cop held ~10 in from a sign, its lights go amber (the code's "sign
seen" tell). Nothing else in the room — clothing, chairs, another robot — should trigger
it. If it fires on other objects, the learned colour is too broad: re-learn closer, or
clear the area of red.

SKIPPABLE — **width→distance calibration** (only if the block-width API has been captured
into `hal.py`; until then the stop is position-armed and this does nothing): place a sign
at 6 / 12 / 18 / 24 in from the lens, read the reported pixel width at each, set
`robot_tuning.SIGN_CAL_K = mean(width × distance)`, then `gen_rules`, rebuild, reflash.

### 4.5 Distance sensor on the V3 — verify it exists

`hal.py` calls the V2 extension's `read_ultrasonic`. The Maqueen Plus **V3** ships a
matrix-laser ranger, and whether that call returns real distances on it has **never been
observed**. With a hand ~10 cm in front of the robot, watch the behaviour during §4.6's
drive: it should stop (orange lights) and, after 2 s, U-turn away.

**If it never reacts:** the sensor reads 0/nothing on V3. The code tolerates that
silently (`dist > 0` guards) — but the ultrasonic e-stop and the blocked-lane U-turn are
then DEAD. Record it, carry on, and rely on the two nets that still work: the radio-based
corpse avoidance, and the HALT button under your thumb. Capturing the V3 laser API and
wiring it into `hal_read_distance_cm` is the fix, after the demo if need be.

### 4.6 One cop, one patrol circuit

One cop + the base. Press A and watch a full cycle: a lap, then a circuit through the hub.

**Pass:** it follows the line; the nose visibly pivots at junctions; it STOPS at each
signed junction's line for about a second before crossing (green lights, amber if the
camera sees the sign); it turns into the hub after a full lap, crosses, rejoins the loop
clockwise, and starts another lap; the display never shows `?`. A `?` means `is_lost` —
it drove more than 2.5× a road length without finding a junction: missing stub, or
polarity.

### 4.7 Two cops: gap keeping and the four-way meet

Both cops + base, no robbers. Press A and let them patrol at least two full circuits.

**Pass:** the follower slows and holds behind the leader instead of climbing its bumper
(watch the loop); both cops arrive at the hub within a few seconds of each other on the
first circuit, BOTH stop at their lines, ONE crosses while the other visibly waits, and
they leave by different spokes. Next circuit, different spokes again.

**Watch for:** either cop U-turning out of a signed junction. The blocked-lane rule is
suppressed inside a signed junction's box during PATROL — if it still happens,
`COLLISION_AVOID_CM` is too large for this mat. Also watch for both cops moving in the
crossing at once: possible in a ~200 ms token-race window, should be rare, and the
ultrasonic (if alive, §4.5) is the net.

### 4.8 Robbers and the whole show

All five units. Identities set, base counts to 4, A to start the patrol.

1. **Bank exit coin flip** (first run only): press A again to raise the alarm with the
   cops far from the bank. **Pass:** each robber drives off the building, pivots, and
   drives *along* the road. **Fail:** it pivots the wrong way — flip
   `bank.BANK_EXIT_TURN_SIGN` to −1, `gen_rules`, rebuild, reflash. Time the drive-off
   and put it in `turning.BANK_EXIT_MS`.
2. **The breakout gate, both directions:** run it once pressing A while a cop is bearing
   down on the bank — the robbers must stay put until it passes (amber lights, no
   movement), then go. Run it once with the cops far away — they should leave within a
   second. If they always leave instantly, the gate is not seeing the cops: check the
   radio (§4.3).
3. **Full demo, 2–3 times:** patrol half a minute or more, HALT/RESUME once mid-patrol
   for the audience, then the alarm. **Pass:** both robbers taken, no collisions, no
   U-turn out of a signed junction, nothing shows `?` for more than a moment. Tune only
   what a failure points at: `BREAKOUT_CLEAR_IN` (robbers dying young → raise; robbers
   never leaving → check radio, then lower toward 20), `GAP_SLOW_IN`/`GAP_HOLD_IN`
   (bumper-riding → raise). Any config change: `gen_rules`, rebuild, reflash — all five.

---

## 5. Breaking points, ranked

Everything below was found by reading the code against the hardware, not by driving.
Items 1–9 are fixed in code; 10–14 cannot be, and are yours.

| # | what breaks | why | state |
|---|---|---|---|
| 1 | **Sensor polarity inverted** | Maqueen sensors expect a black line on white; this mat is white roads on navy | one config number + a self-test that measures it (§4.1) |
| 2 | **T-junctions never detected** | a spoke joining from one side lights three sensors, not five; nothing else re-anchors position | physical: stub the four Ts (§3.1) |
| 3 | **One crossing taken forty times** | a pivot turns the car without moving it *off* the crossing, so the next pass of the loop sees the same all-five | fixed: junction detection deaf until it has both driven clear and seen clear tape |
| 4 | **Position estimate jumps backwards** | it extrapolated `(now − entry) × current speed`, so the instant a cop was told to stop the product went to zero and it announced it had teleported to the start of the road | fixed: it integrates, at the speed actually commanded |
| 5 | **A stop is credited as driving** | same cause; a second at the stop line bought seven inches of road | fixed with 4 |
| 6 | **Robber joins the road sideways** | it parks nose-on to the tape and drove straight forward with no pivot, then handed to the line follower sitting across the line — which reads as a junction, so it turned at random | fixed: `join_from_bank` pivots, and the join is deaf to junctions |
| 7 | **A held-up robot cannot be arrested** | position broadcasts sat below the e-stop, so anything that stopped a robot silenced it; 2 s later `STALE_MS` dropped it out of the base station's capture test | fixed: position and broadcast run before any bail-out, and a HALTed robot keeps broadcasting too |
| 8 | **Cops U-turn out of the four-way stop** | a robot crossing a junction passes 8 in from one waiting at its line, inside the old 15 cm blocked-lane threshold | fixed twice: `COLLISION_AVOID_CM` 15 → 6 cm, and the blocked-lane rule is suppressed inside a signed junction's box during PATROL |
| 9 | **A red tail light is a stop sign** | `is_appear(red)` cannot tell a sign from a robot, and a captured robber sat in the road showing red | fixed: nothing on a robot is red — halted robots show WHITE |
| 10 | **Line-following error** | not modelled anywhere, and it interacts with everything | drive it and tune `KP` |
| 11 | **Radio collisions** | 20 packets/s, five units, no acknowledgements | `STALE_MS`, 1 Hz phase re-broadcast, coarse wait tokens; watch for a robot that stops responding to phase changes |
| 12 | **Battery droop** | speeds drift down through the demo, and position is time-based | charge everything (§4.0); run the demo early |
| 13 | **Vendor API spellings** | every Python name in `hal.py` is a *mechanical* camelCase→snake_case guess, never seen in the editor | drag one block of each kind in MakeCode, flip to Python, correct `hal.py` — see `robot/makecode_api_reference.py` and `robot/CHROME_PROMPT.md` |
| 14 | **Mat geometry** | arcs and spokes are reconstructed, not measured | tape measure, §3.4 |

**Item 13 has been mostly retired (2026-07-26).** Recovered from this browser's own
MakeCode workspace: on 7/24 a hal call test (`pursuit-verify`) and a full 21 KB
dialect program (`pursuit-patrol`) were saved from the Python editor with COMPLETE
TypeScript conversions — meaning every hal.py function spelling, the namespace
casing, and the enum-member rule (CamelCase → SCREAMING_SNAKE) resolved against the
real API metadata; `pursuit-verify` runs in the simulator. See the provenance header
of `robot/makecode_api_reference.py` for the observed list. What is still open:
the FULL cop/robber builds have never been compiled in-editor (the 7/24 pastes saved
without compiling), and `huskylens.reade_box`/`Content1` (sign-width ranging) is
confirmed in TS source but its Python spelling is inferred by the observed rule, not
sighted — eyeball both during §4.0 step 4 / §4.4. And whether `read_ultrasonic` does
anything at all on a V3 is a hardware question (§4.5).

---

## 6. What the numbers currently say

From `./run_all.sh`, 400 randomised runs, two-mode demo, judgement-free simulated press:

- both robbers taken: **99.8%** (399/400)
- stop-sign compliance during patrol: **100%** of signed crossings preceded by a served stop
- four-way-stop meet: **400/400** runs put both cops at the hub together, live
- breakout: median 0.4 s from arming to leaving, patience never fired, and the moment
  chosen had a median 10.7 in of raw cop distance — against a gate measured in USABLE
  road, so a cop right at the bank driving AWAY is a legal (and safe) go
- first capture median 60 s, second 67 s, worst 118 s; median 8 s between the two
  captures, so the audience sees two chases
- ~11 s per run spent standing still, pivoting

`COP_2_LEAD_IN` was re-swept under the new release regime (20/23/26/29/33/38 in, 150 runs
each): 150, 149, 150, 149, 147, 147 both-caught — still a plateau, 26 stays.

These are rehearsal numbers. §2 is the list of reasons the mat can disagree with them.
