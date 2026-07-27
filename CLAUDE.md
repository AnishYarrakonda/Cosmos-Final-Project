# Pursuit City — Project Instructions

Read `docs/pursuit_city_spec.md` and `docs/mat_graph_provisional.md` before making design
decisions. Both are explicit that the mat geometry is **reconstructed and unmeasured** —
never state a derived number as if it were a measured one.

See also:
- @.claude/rules/global/conventions.md — coding conventions, concretely.
- @.claude/rules/global/architecture.md — module dependency order and ownership.

## The shape of the demo

Two modes and a button. The base station owns the phase; the operator owns the edges:

    SETUP    robots placed, ids picked on the buttons; base counts HELLOs, A starts patrol
    PATROL   the cops work the city INDEFINITELY -- outer laps alternating with circuits
             through the hub, obeying the red stop signs -- until the operator presses A.
             The robbers sit parked in the bank. This half demonstrates the graded traffic
             milestones: M1 laps, M2 gap keeping, M3 stop-sign braking, M5 intersections.
    PURSUIT  A pressed -> everyone told at once. Signs are waived (sirens); the robbers
             are ARMED and leave the bank at a moment of their own choosing.

Base buttons: **A advances** (SETUP -> PATROL -> PURSUIT), **B toggles HALT/RESUME**
(everything freezes in place, radio alive, and carries on -- the safety e-stop), **A+B is
the terminal all-stop**. NOTHING IS BEING CHASED UNTIL THE OPERATOR SAYS SO.

Five things here are load-bearing and each replaced a measured failure. Do not "simplify"
them away:

- **the button ARMS the robbers, it does not launch them.** `robber_breakout` gates the
  exit on USABLE road out of the bank (streak-debounced, patience-bounded). The instant
  launch kept firing with a patrol car ~9 in from the bank and the first robber out was
  arrested within seconds, every run. Both robbers ask about the BANK, not about "me",
  so they get the same answer on the same decision and leave together;
- **right-of-way is first-to-stop-goes-first**, arbitrated over the radio: every position
  broadcast carries a wait token (time stopped at a line, WAIT_TOK_MS units), longer wait
  wins, ties to the lower id. A rival INSIDE the junction with token 0 is crossing --
  wait; a rival in the box with a token is just queued -- compare, don't wait, or the
  four-way meet deadlocks (it did);
- **the two cops leave a hub meet by DIFFERENT roads** -- the exit rotation skips any
  spoke the partner occupies, and circuits stay synchronised (PATROL_OFFSET_JUNCTIONS =
  the lap) precisely so the four-way-stop meet happens live, every circuit;
- **patrol rejoins the loop CLOCKWISE**, always, so the pair circulates one way and the
  patrol never manufactures a head-on;
- turns cost time, and the audience can see them. See the next section.

## Robbers score USABLE ROAD, not distance

Both teams move at the same speed, so a car coming the other way down your road closes the
gap from both ends and you meet in the middle: `usable_road` halves it. A car ahead of you
going the same way is not a barrier at all. This is the difference between a chase and a
head-on collision, and scoring on plain distance produced the latter in every single run --
a robber left the bank into a patrol car 25 in up the road and was arrested 2.4 s later.

Two rules go with it, and both were bugs first:

- **`dist_ahead` measures from where the robot IS**, part-way along a road. `dist_after_turn`
  measures from a junction and is only correct when the robot is standing on one.
- **`ROBBER_AVOID_IN` is a GATE, not a score term.** robber_turn ranks the roads that pass
  it; if none do, it drops every preference and takes the most road available. As a large
  negative subtraction, every candidate carried the same huge penalty once things got bad,
  the ranking between them collapsed, and the leftover route preference chose -- measured, a
  cornered robber picked 11 inches of road over 23 and drove into the hub.

Preferences (scatter, the route split) may choose between survivable roads. They may never
choose which way to die. Anything added here goes inside the gate.

**The HuskyLens is for the stop sign and nothing else, and only the COPS carry one.**
COLOR_RECOGNITION, one question, "is there red in front of me" -- the red stop signs on
posts at junctions are the only sign that will ever exist on this mat (no speed limits,
ever; M4 is covered verbally). The camera confirms the sign during PATROL; the stop
itself is armed by the robot's own position (`at_sign_line`), so a dead camera costs the
visible reaction and nothing else. It never sees another robot and is not consulted
during PURSUIT. Robbers have no camera at all. All four vehicles broadcast position at
5 Hz on a shared radio group, so the camera has nothing to add. If you find yourself
reaching for it to locate a robot, the answer is already on the radio. The same applies
to the DRAWINGS: do not put a line, cone or ring between a cop and a robber. There was
one, and it read as one car seeing another.

## Turning is physics, not bookkeeping

A car on a single line cannot round a corner -- the roads cross at ninety degrees and there
is no curve to follow. At every crossing it slows over the last BAND_LEAD_IN, brakes to a
stop if the turn needs a pivot, settles JUNCTION_BRAKE_MS, then swings at PIVOT_RATE_DPS:
570 ms for a quarter turn, 1.02 s for a U-turn -- and straight-through crossings pay the
settle too, in the sim as on the robot. A run spends about 11 s standing still over ~15
pivots.

None of that is a decision, so none of it is in rules.py -- the policy says "right", the
vehicle layer says what "right" costs. It lives in `sim/env.py` (`_begin_pivot`,
`_approach_cap`, the manoeuvre branch of `_integrate`) and in `drive.take_junction`, and the
two must stay in step. Both come from `config/mat_config.json` -> `turning`, where
UTURN_PIVOT_MS and TURN_90_MS are DERIVED from one yaw rate, because a robot has one yaw
rate.

Two bugs this closed, and the second one would have sunk the demo: the simulator teleported
robots round corners (flattering every number by ~0.5 s per turn, and making a pivot
literally undrawable), and `drive.take_junction` never executed the turn at all -- it
re-anchored the position estimate and let the line follower carry straight on.

Heading is therefore a real output of the sim (`env.man` / `man_p` / `man_deg`,
`visualize.agent_pose`), not something a renderer re-derives from the road. Anything that
draws a robot facing along its road at every instant cannot show a turn.

## Contacts are resolved in the ROAD's frame, never in `s`

`env._push_back` moves a robot AWAY from the body it is touching, decided in the road's own
coordinates. It used to reduce `s` -- "backwards along my own direction of travel" -- on the
reasoning that backwards is monotone and cannot push a robot through what it just hit. It is
monotone in `s`, and `s` is direction-relative, so it is not monotone in space.

What that produced: a cop stopped against a captured robber waits BLOCKED_UTURN_S, turns
round, and is then shoved TOWARD the corpse, because backwards now points at it. Each shove
closes the gap, every smaller gap makes the next correction larger, and it accelerates
through the body and out the far side -- ten inches in one decision with its speed pinned at
zero. It sits blocked on that side, U-turns, and comes back. A four-second cycle for the rest
of the episode, with the cop flicking between the two sides of the corpse.

Three rules hold this together, and `test_nothing_ever_teleports` enforces the consequence:

- **Push away from the other body**, worked out in canonical edge coordinates, so separation
  can only ever increase whichever way either robot is facing.
- **Separating is moving, so it obeys the same speed limit** -- capped at `V_FAST * DT` per
  substep. A robot crossing ONTO a road that already has somebody near the junction creates
  four inches of overlap in a single substep with no contact beforehand to detect; resolved
  in full at once, that is a body jumping most of its own length in one frame.
- **A robot already driving clear of something behind it is not pushed at all.** A dead robber
  cannot shove anybody, and the shunt let a robot cover more ground in a decision than its own
  top speed allows.

The invariant: **no robot ever moves further in one decision than it could have driven.**
Measured over 160 runs the maximum is exactly `V_FAST * TAU`, hit but never exceeded.

`blocked_since` clears the moment nothing is touching, matching the robot main loops, which
clear `blocked_since_ms` on every pass where the ultrasonic is not reading close. Latched
until the next junction instead, one substep of contact armed a U-turn that fired two seconds
later with nothing in the way.

## The rule that outranks everything else

**`robot/rules.py` is the only decision logic in this project, and `sim/env.py` imports it.**

It is written in the restricted MakeCode dialect so it can be pasted onto a micro:bit, and
that dialect is also valid CPython, so the simulator measures the literal file that gets
flashed. There is no transliteration step.

Consequences, all of which are load-bearing:

- **Never add a decision rule to `sim/`.** If a cop or robber behaviour lives anywhere but
  `rules.py`, the simulator is measuring something the robot does not run — which is
  exactly the failure this arrangement exists to prevent.
- `rules.py` cannot `import`. Its topology tables are baked in as flat literals by
  `sim/gen_rules.py`, between the `# === BEGIN/END GENERATED TABLES ===` markers. Edit the
  generator, never the block.
- **A `config/mat_config.json` edit does not reach the robot until `python3 -m sim.gen_rules`
  runs.** `run_all.sh` runs it; `gen_rules --check` fails if the block is stale.

## `sim/` constraints

- **stdlib + numpy + matplotlib only.** No RL library, and as of 2026-07-25 no RL at all —
  `train.py`, `heuristic.py`, `state.py`, `export_policy.py` and the Q-tables were deleted
  in favour of explicit rules. Don't reintroduce them; `docs/pursuit_city_spec.md` §10
  records what they measured and why they went.
- **Every physical number comes from `config/mat_config.json`**, read through `sim/config.py`.
  No other file may hardcode a dimension, speed, timing, or threshold. New constants go in
  the JSON with an inline `_note`/`_units` in the existing style.
- **One runnable test per module**, as `python3 -m sim.test_<module>` and
  `python3 sim/test_<module>.py` (the latter needs the repo-root `sys.path.insert` at the
  top). Print per-check `PASS`/`FAIL` lines, a final `RESULT: PASS`/`RESULT: FAIL`, and a
  matching exit code.
- **`env.py` inlines the dynamics substep loop.** `sim/dynamics.py` says so in its own
  docstring (`SUBSTEP_SOURCE`): clamp `dv` → apply to `v` → advance `s` with the *updated*
  `v`. Change the order or the clamp bounds in one and you must change the other, or the two
  silently diverge on the reachable `(v, s)` trajectory.
- **Derive time from the decision counter, never accumulate it.** `self.t += TAU` drifts —
  after 100 steps at TAU=0.2 the sum is 19.999999999999996 and a phase boundary at 20.0
  fires a tick late. Every real-time claim in this project rests on that clock being exact.

## `robot/` constraints — MakeCode Python is a RESTRICTED dialect

Not available, at all: `import`, f-strings, comprehensions, generators, classes, dicts,
sets, **tuples**, default arguments, `*args`, `try`/`except`, `with`, `assert`, `lambda`,
`enumerate`, `zip`, `sorted`, `sum`, `any`, `all`, `float()`, `print()`, `float("inf")`,
**list repetition** (`[0.0] * 25` — build the list with a while loop and `append`),
**module-level empty lists** (`X = []` types as `any[]` in the editor and every read
errors — seed with one element, append the rest; function-LOCAL empty lists are fine),
and **returning a bare comparison** (`return x != -1` types as boolean and every `== 1`
caller becomes a type error — return 1 or 0 through an `if`). All three were found by
pasting a build into the real editor on 2026-07-27; the gate now bans each of them.

Write plain functions, flat lists, `while` loops, and constants. Return multiple values via
module-level globals (see `rules.PROJ_DE` / `PROJ_FRAC`), not tuple unpacking.

**Every function parameter MUST carry a MakeCode type annotation** — `x: number`,
`s: str`, `w_de: List[number]` — because the editor's converter types unannotated
parameters as `any`, and the first table indexed through one throws a wall of
"non-numeric indexer" errors (found by pasting, 2026-07-27; the gate enforces it now).
The annotation names are MakeCode's own; CPython evaluates annotations at def time, so
`rules.py` defines them (`number = float`, `List = list`) inside a marked SHIM block
that `build.py` strips from the flashed programs. Do not remove the shim, and do not
use `int`/`float` as annotation names — the editor only knows `number`, `str`, `bool`,
`List[...]`.

**This is enforced, not advisory.** `python3 robot/build.py` runs an AST-based dialect gate
over every source file and fails the build on any violation. Don't work around it.

### Hardware

**Every vendor call lives in `robot/hal.py` and nowhere else.** `robot/test_robot.py` fails
the build if a `maqueenPlusV2.*` / `huskylens.*` / `basic.*` / `input.*` call appears in any
function not named `hal_*`.

The vendor names in `hal.py` were read off the extensions' TypeScript source, so the
functions and parameters are real; the snake_case **spelling** is MakeCode's presumed
conversion and has not been observed in the editor. That is a known, contained risk — see
`robot/CHROME_PROMPT.md` for the capture procedure. **If you need an API that is not already
in `robot/makecode_api_reference.py`, stop and ask rather than inventing a plausible name.**

Two traps worth restating:
- The extension for a **V3** robot is called **V2**. Searching MakeCode for "Maqueen Plus
  V3" returns nothing. Add by URL.
- **There is no encoder tick count.** `read_real_time_speed` is a *rate*. Nothing reads the
  encoders now — position comes from junction landmarks plus elapsed time. Do not
  reintroduce an encoder dependency.

### Building

`robot/*.py` are sources. `robot/build/{cop,robber,base}.py` are the generated single-file
programs that actually get pasted into MakeCode. Never edit `robot/build/` — edit a source
and re-run `python3 robot/build.py`.

## The gates

`./run_all.sh` runs all of them in dependency order. Individually:

| Command | Checks |
|---|---|
| `python3 sim/config.py` | config validates; prints the derived summary |
| `python3 -m sim.gen_rules --check` | `rules.py` tables match config |
| `python3 -m sim.test_rules` | geodesic parity, corpse solidity, reroute recovery, staleness, capture debounce, patrol plan, right-of-way arbitration, gap keeping, breakout gate (incl. the 9-in regression), end-to-end capture rate |
| `python3 robot/build.py` | MakeCode dialect, over every source |
| `python3 robot/test_robot.py` | built programs parse; every name resolves; vendor calls confined to `hal_*` |
| `python3 robot/test_proto.py` | every radio packet round-trips in CPython -- the division-semantics gate |
| `python3 robot/test_drive.py` | drive.py on a fake robot: position, junctions, pivots |
| `python3 -m sim.measure` | the headline number, plus patrol compliance / meet / breakout metrics |

All three gates have been fault-injected to confirm they actually fail on a real bug. Keep
it that way — a gate nobody has seen fail is not evidence.

## Honesty rules

- Geometry is **reconstructed**, not measured. Say "assumed" or "provisional".
- `robot_tuning` values marked UNCALIBRATED are guesses. Don't quote a lap time as fact.
- The simulator does **not** model line-following error, wheel slip, or radio packet loss.
  Say so rather than inventing noise magnitudes that would make a number look better
  supported than it is.
