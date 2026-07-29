# Pursuit City

Two cop robots chase two robber robots around a taped city mat. During patrol each cop
completes the full outer loop, periodically traverses the inner roads, follows the white
road, regulates its gap, and obeys the two opposing stop signs. When the operator starts
pursuit, both cops freeze for five seconds while both robbers immediately drive off the
bank, acquire the white road, pivot 90 degrees, and begin their pursuit policy.

Two halves:

- **`sim/`** — a rehearsal of the demo, in Python. Physics, collisions, radio staleness.
- **`robot/`** — the MakeCode Python that runs on five micro:bits.

## The one structural idea

**Policy is separate from robot skills, and the simulator runs the same policy adapter.**

`robot/rules.py` contains the deterministic fallback policy. `robot/policy.py` is the
stable adapter, and `robot/policy_table.py` is the only pursuit-policy data that a future
RL exporter replaces. A learned action chooses a junction turn and requested speed.
Line following, physical turns, odometry, bank acquisition, radio, traffic rules,
collision avoidance, and capture stay outside the learned table.

Everything else follows from that:

```
config/mat_config.json     every physical and tuning number, once
        |
        v  sim/gen_rules.py bakes the topology in as flat literals
robot/rules.py             THE decision logic  (MakeCode dialect, valid CPython)
robot/policy_table.py      replaceable strict/learned pursuit table
robot/policy.py            safe adapter; illegal/missing actions fall back to rules
    |                                    |
    v                                    v
sim/policy_runtime.py + env.py      robot/build.py  concatenates it
sim/measure.py  reports            -> robot/build/{cop,robber,base}.py
```

## Measured

**100% both robbers caught** over 400 randomised runs split across two independent seed
families (100% at least one), with hand-placement jitter on both the cop start positions and
the parked robbers. The robbery happens at a median 47 s — the lap, the turn in, the
four-way stop, and then however long the operator waits — and the two captures land at a
median 52 s and 74 s. About **100 s** end to end, worst case 125 s.

Two seed families because on their own they disagree by about a point, and quoting whichever
is flattering is not a measurement.

**The chase is where the work went.** Scored on distance to the nearest cop, a robber leaving
the bank drove head-on into a patrol car and was arrested 2.4 s after its wheels touched the
line, in every run. Roads are now scored on **usable road** — how far you actually get before
you meet somebody — which halves the distance to a car coming the other way, because at equal
speeds you meet in the middle. That, and making the safety threshold a gate rather than a
score term, took the chase from 6 s to 26 s.

**Turns are not free.** A car on a single line cannot round a corner — at
every crossing it halts, settles, and pivots in place. A typical run spends **18 s standing
still swinging the nose round**, across 22 pivots. The simulator used to teleport robots
round corners and rotate the sprite instantly; every number this project reported was
optimistic by roughly half a second per turn, on a chase that turns constantly.

**Nothing teleports.** Contacts are resolved in the road's frame, not in the robot's — pushing
a robot "backwards along its own direction of travel" is away from the obstacle only while the
obstacle is ahead, and after a U-turn it points straight at it. A cop stopped against a
captured robber was carried ten inches *through* the body in one decision with its speed
pinned at zero, then sat blocked on the far side, turned round and came back: a four-second
cycle for the rest of the run. The invariant now tested over 160 runs is that no robot ever
moves further in one decision than it could have driven — the maximum is exactly `V_FAST × TAU`.

**The simulated car now has the real one's bumper.** The rehearsal let two robots close to
0.6 in of gap while the robot's own ultrasonic held station at 15 cm — 5.9 in. Those were
two free numbers describing one physical clearance and they disagreed by a factor of ten, so
every result above had been measured on a car with a bumper the real one has not got. One
number now, derived from the other. It cost nothing, and it flattened a tuning knob that had
looked like a knife edge: `COP_2_LEAD_IN` takes both robbers at 22, 26, 31, 36 and 42 in,
where before it was 100% at 31 and 92% at 33. A sharp optimum that disappears when you fix
the model was never a feature of the mat.

Not modelled: line-following error, wheel slip, radio packet loss, and the camera. Those are
why the mat will not reproduce this exactly — `docs/bringup.md` §2 is the full list, and §5
ranks everything that can break.

## Run it

```sh
./run_all.sh          # validate -> test -> measure -> build -> render
./run_all.sh quick    # same, shorter measurement
```

Individually:

```sh
python3 sim/config.py         # validate the config, print a summary
python3 -m sim.gen_rules      # regenerate rules.py tables after a config edit
python3 -m sim.test_rules     # behaviour gate
python3 -m sim.measure        # the number
python3 robot/build.py        # build the three programs + dialect gate
python3 robot/test_robot.py   # static gate on the built programs
python3 sim/visualize.py      # plots/pursuit_demo.gif, at real speed
```

The checked-in configuration currently uses `POLICY_STRICT` for both teams. There is no
trained RL table in the robot builds and no on-robot training.

## The five micro:bits

| Program | Units | Role |
|---|---|---|
| `robot/build/cop.py` | 2 | Button A picks C1/C2 and the start road; B locks it in. |
| `robot/build/robber.py` | 2 | Button A picks R1/R2. Starts parked on the bank building. |
| `robot/build/base.py` | 1 | Referee and conductor. Owns the clock, the capture rule, the kill switch. |

The base station is the only thing that decides a capture, so the four robots can never
disagree about who is still in play. It re-broadcasts the phase every second because the
radio is unacknowledged and a robot that missed one packet would otherwise sit in the bank
for the rest of the demo.

## Running the demo

1. Place four robots on their marked start spots. Cops at N and S facing clockwise; both
   robbers against the bank building, noses pointing at the line.
2. Set each robot's identity (A cycles, B confirms). The base display counts them in — wait
   for 4.
3. Press A on the base station to start patrol.
4. Press A again to start pursuit: cops hold five seconds and robbers immediately acquire
   the road.
5. A+B on any unit stops everything.

Timeline, driven by **events** rather than a clock (with a timeout behind each, so a
missed junction cannot hang the demo):

| event | what happens |
|---|---|
| both cops finish lap 1 (~18 s) | each turns **right**, off the loop and onto the spoke into the middle |
| a cop reaches the stop line | red sign: slow, halt, hold 1 s. Cop 1 crosses; cop 2 waits until the junction is clear |
| both cops back out on the loop (~30 s) | the cops go to **HOLD** and lap the loop indefinitely |
| **somebody presses A on the base station** | both robbers pull off together, facing the clearer way; the chase is on |

Nothing is being chased during the first two rows. That is deliberate and it changed late:
the alarm used to go at the top of the inbound leg, so the four-way stop — the thing the
sign is there to demonstrate — played out as background to a chase already in progress.

The last row is a person, not a rule. The robbers used to judge the moment themselves and
kept choosing one with a patrol car alongside the bank — the cops rejoin the loop about 9 in
from the building, so there is no good moment to be found there by rule, and the first robber
was in handcuffs 2.4 s after its wheels touched the line. Somebody watching the whole mat can
see a fair moment; a car parked on one street cannot. The simulator has to press the button
somehow, so it models the operator (`RELEASE_CLEAR_IN`, in `sim/env.py` and deliberately not
in `rules.py`) — on the mat it is your thumb.

**Usable road, not distance.** Both teams move at the same speed, so a car coming the other
way down your road closes the gap from both ends and you meet in the middle: 25 in of road
is 12 in of road. A plain distance cannot express that, and it cannot tell a car about to
pass you from one that just did — swept from 12 to 34 in it changed nothing at all. The
directional version does both, and the robbers score every road that way for the rest of the
chase, not just this one.

At the first junction they **split**: one turns in through the intersection, the other keeps
to the rim, so the cops have to divide. About a third of runs — the rest of the time the
spoke is genuinely unsafe at that moment and both stay out, which is the right answer.

## Before it will work on the mat

**Read `docs/bringup.md` first.** It is the ordered procedure, with a pass criterion at
each step, and the ranked list of everything that can break.

One piece of physical work comes before any of it: the robot calls a junction when **all
five line sensors are over tape at once**, which is what a crossing looks like from
underneath. At the four places where a spoke meets the outer loop there is no crossing —
the spoke joins from one side and only three sensors light — so **each of those four Ts
needs a short stub of tape across the loop on the outside**, turning it into a +. Nothing
else re-anchors the position estimate; miss them and the robots dead-reckon the whole
demo.

Then four uncalibrated numbers in `config/mat_config.json`:

- **`robot_tuning.LINE_TAPE_VALUE`** — which sensor bit means *on the tape*. The Maqueen
  sensors are built for a black line on a white floor and this mat is white roads on navy,
  so the bit is probably inverted from the library's assumption. Hold **B** while powering
  on any robot for a live five-column readout that settles it in 20 seconds. Wrong, and
  nothing announces itself: the follower steers off the road, junction detection fires
  whenever the line is lost, and "line lost" never fires at all.
- **`robot_tuning.SPEED_PCT`** — motor percent to in/s. Drive 1 m of tape at each level and
  time it.
- **`turning.PIVOT_RATE_DPS`** — degrees per second in a pivot. Command a pivot, time a full
  360, divide. This one sets what *every* turn costs, and a chase turns constantly, so an
  error here scales straight into the lap time and the capture rate.
- **`bank.BANK_EXIT_TURN_SIGN`** — which way a robber swings off the building onto the
  road. A coin flip that depends only on how you parked it; watch one release and flip the
  sign if both robbers leave the wrong way.

`BLUE_RAW_LO` / `BLUE_RAW_HI` used to head this list as "the most important pair in the
project". **Nothing read them.** Junction detection has always used the thresholded bits
from all five sensors, never the raw analog value. They are deleted.

And confirm the vendor API spellings in `robot/hal.py` — see `robot/CHROME_PROMPT.md`.

## Docs

- `docs/bringup.md` — getting it onto the mat, and every way it can break
- `docs/pursuit_city_spec.md` — what the system does and why
- `docs/mat_graph_provisional.md` — the mat geometry, and how much of it is measured
- `robot/hal_contract.md` — the hardware boundary
