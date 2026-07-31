# Four-robot hard-coded pursuit demonstration

This folder is separate from the proven two-cop `build/hard` demo.

The controller uses the agreed mat orientation: northeast is the Baskin-logo
side and southwest is the HSL-logo side. Its route counts are based on the
measured 35 cm long sections, 12 cm short sections, 30.5 cm center cross, and
5*pi cm quarter-circle arcs. The empirical 500 ms movement block remains the
final authority because it already follows this physical mat successfully.

The opening north/south run uses six 500 ms blocks rather than the general
seven-block center-spoke count. From either axle start at 3 cm from center, the
forward sensor bar travels about `35 - 3 - 5.5 = 26.5 cm` to reach its fork.
This prevents the normal follower from entering the fork before the explicit
west-turn command begins.

`C2_OPENING_TRIM_STEPS` removes blocks from C2's opening run only. It is `0`,
so C2 mirrors C1 exactly.

It exists because of a failure worth understanding. Driving into the fork puts
all three sensors on not-white, and after `BLUE_CROSS_MS` the follower used to
stop following and **spin in place** to search, in whichever direction
`last_correction` happened to hold. A cop could therefore steal ten or fifteen
degrees of rotation at the end of the opening run, and its otherwise correct
90-degree `FACE_WEST` pivot then added a clean right angle to an
already-rotated robot.

At `1` the cure was worse: C2 stopped short of the fork and could not reacquire
the line during the `FACE_WEST` handoff. One block is 500 ms / ~4.4 cm, which
is coarser than this adjustment wants — 6 blocks is slightly long and 5 is
short. Trimming the route was never the real fix.

The real fix is in `follow_line()`. **The lost-line search now only spins when
the route has actually commanded a branch** (`ACTION_LEFT` / `ACTION_RIGHT`).
Under a plain `ACTION_FORWARD` there is no branch to find, so a spin cannot
help — it can only rotate the robot off the heading its next measured pivot
depends on. Forward now coasts straight across the gap instead.

That also removes the last identity-dependent behavior before the pivot. The
two cops search opposite ways (`last_correction` is `1` for C1 and `-1` for
C2), so at the fork C1's clockwise spin reacquired white almost immediately
while C2's counter-clockwise spin carried it away from the road — which is why
the symptom only ever appeared on C2: a small turn, a stop, and then a
`FACE_WEST` pivot that started from the wrong heading and landed short of west,
where C2's right-only phase-2 correction could not recover it. With the spin
gated, both cops behave identically on a lost line. The mirrored
`last_correction` values are kept only so the handedness stays correct if the
search is ever re-enabled.

The proven `(0, +3 cm)` lap remains the patrol route authority after that
opening handoff: ten forward blocks, eight rounded-curve blocks with two
steering biases and two forward blocks each, four final forward blocks, then
six blocks toward center. C1 mirrors the reference into the northwest loop
using left curve biases; C2 uses right biases around the southwest loop.
The reference route's preliminary weave and five right-bias entry blocks are
not copied because they select its original clockwise/right-hand entrance;
that would contradict this demonstration's straight-then-left C1 opening.

After the bank join, the robber routes use the measured 8.4/8.5 cm side gaps
as short sections. R1 travels west, curves right to head north around the
southwest loop, and R2 travels east, turns left to head north around the
northeast loop. R2 then uses left curve biases around that loop.

`curve_left()` and `curve_right()` are biased for the whole corner. They used
to run 360 ms of bias followed by 1000 ms of straight `FORWARD`, so about three
quarters of every corner was driven straight ahead — which walks a robber off
the outside of the bend and is why R1 went off the map after its first right.
The total duration is unchanged, so no route timing shifts. This is the same
defect, and the same fix, as the cops' west-loop curve sections.

## Flashing

Flash `robot.py` onto all four Maqueen robots. Add these MakeCode extensions
before pasting it:

- `https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20`
- `https://github.com/DFRobot/pxt-DFRobot_HuskyLens`

At boot, press A to select an identity and B to confirm:

| Display | Robot | Starting placement |
|---|---|---|
| `C1` | North cop | Axle at `(0, +3 cm)`, facing north |
| `C2` | South cop | Axle at `(0, -3 cm)`, facing south |
| `R1` | Westbound robber | West/left position in southeast bank, facing south |
| `R2` | Eastbound robber | East/right position in southeast bank, facing south |

Place R1 and R2 next to each other, not front-to-back. Align their drive axles
on the same east-west row 3.5 cm south of the bank's north edge, with enough
side clearance that their wheels do not touch. They launch simultaneously.
R1 turns right toward west; R2 turns left toward east.

Every robot first displays `C1`. Pressing A cycles `C1` -> `C2` -> `R1` ->
`R2` -> `C1`. Press B once to lock the displayed choice; a check mark appears
to confirm it. The robbers do not need a HuskyLens connected at runtime. The
extension is still required in the MakeCode project because the shared file
contains the cops' sign-recognition code.

Flash `laptop.py` onto the plain micro:bit connected to the laptop. It needs no
extensions. After all four robot identities have been confirmed:

- press A to start the entire demonstration;
- press B at any time to emergency-stop every robot.

The laptop micro:bit waits up to six seconds to hear all four identities. It
shows a check mark when all are online or `E` if a robot is absent or two
robots were given the same identity. `E` is not a crash: confirm all four
different identities, then press A on the laptop again. The demo deliberately
will not start a partial four-robot route.

## HuskyLens and signs

Use I2C Color Recognition and train:

- ID 1: red stop sign;
- ID 2: green speed-limit sign.

Only the cops use HuskyLens and obey these signs. They do so during stage 1
(patrol) only. As soon as both have completed their patrol loop and are staged
at the center, the laptop switches to pursuit mode and disables sign reactions;
the robbers never obey traffic signs.
There are no unconditional mid-lap patrol stops: a cop brakes only after
HuskyLens confirms a sufficiently large red ID 1 block. A green ID 2 block
reduces motor speed from 72 to 36 for five seconds, then normal speed resumes.
Every confirmed red stop-sign encounter holds that cop stopped for exactly
three seconds. Encounter order does not change the duration.

Place the signs at the yellow outside corners, facing an approaching robot:

| Corner | Sign |
|---|---|
| Northwest | Red stop |
| Northeast | Green speed |
| Southeast | Red stop |
| Southwest | Green speed |

## Controller stages

The laptop display shows the active stage number:

1. Both cops first drive forward to their respective north/south end, then C1
   and C2 receive one synchronized `FACE_WEST` command. C1 executes its local
   left pivot and C2 its local right pivot, so both physical headings become
   west at the same time. Each drives clear of the old cross before normal line
   following resumes. During this handoff C1 can only move straight or correct
   left, and C2 can only move straight or correct right. Neither can make the
   opposite correction. Both must confirm white under the middle sensor three
   times before either patrol loop starts. They then complete mirrored
   northwest/southwest patrol paths only as far as conservative upstream
   holding points. `WEST_SAFE_HOLD_SECTIONS` is how many of the four curve
   sections run before that hold. It was `0`, which stopped both cops mid-arc
   on the NW/SW corners, far short of the junction. It is the **coarse** knob:
   one section is about 1.6 s of real motion, against 0.54 s for one forward
   block, so it is the one to move first. At `3` both cops stopped past the
   first meeting point at the west intersection; it is now `2`.

   `WEST_HOLD_FORWARD_STEPS` is the **fine** adjustment — the straight
   westbound blocks before the curve begins, 500 ms each. Trimming it from `10`
   to `8` was barely visible precisely because two blocks are only about a
   tenth of the pre-hold travel. `C2_HOLD_TRIM_STEPS` takes one further block
   off C2 only, because C2 overshoots the meeting point more than C1 does.

   Because the released queue is a fixed length, every block the hold moves
   earlier is a block later that the cop reaches the junction, so
   `WEST_MERGE_BIAS_EXTRA_STEPS` has to rise with it. This barrier also absorbs
   any
   unequal stop-sign or speed-sign delay.

   A curve section is now biased for its entire length. It previously ran
   360 ms of bias followed by 1000 ms of straight `FORWARD`, so only about a
   quarter of each arc was steered and the rest fell back on the follower's own
   behavior. Section duration is unchanged.

   Once both are stopped, signs are disabled and C1 alone receives the last
   merge section plus the final approach. C2 receives only `STOP` for twelve
   seconds. It then receives the same mirrored approach. There is no
   simultaneous final approach to the west intersection.

   The west junction sits inside a blue box, and blue reads as not-white on all
   three sensors. After `BLUE_CROSS_MS` the robot picks its branch from the
   active steering command, or — with no command — from `last_correction`,
   which initializes to right and so always favored C2 and never C1. The final
   approach was plain `FORWARD`, so C1 crossed the box with nothing commanding
   left and under-turned every time. That approach is now biased toward each
   cop's own branch and held for `WEST_MERGE_BIAS_EXTRA_STEPS` extra blocks so
   the command is still in force while the robot is inside the box. No pivot is
   used at the west junction.

   After merging, each cop follows the line across the complete west-to-east
   middle road. Both cops previously left that horizontal too early, so the
   east end is now reached after `HORIZONTAL_EXTRA_STEPS` extra travel blocks.

   There is no 90-degree pivot at the east end any more. The measured pivot
   fought the curve each cop had already followed and left it unable to
   reacquire the line. The branch is now selected purely by steering bias,
   which is ordinary line following — the outer sensors still correct normally:

   - **C2 heads south.** Its right bias agrees with the road, so it gets
     `HORIZONTAL_EXTRA_STEPS` straight blocks and then
     `INTERSECTION_LEAN_STEPS` right-biased blocks.
   - **C1 heads north.** Its left bias opposes the road, so it cannot be given
     a straight approach: driving straight let the curve commit it south
     before any bias applied. C1's entire approach is therefore left-biased —
     `HORIZONTAL_EXTRA_STEPS + INTERSECTION_LEAN_STEPS + C1_NORTH_HOLD_STEPS`
     blocks — so the bias is in force before the branch, through it, and
     briefly on the far side while it settles onto the north road.

   Both then get an uninterrupted FORWARD block down their new side road, which
   carries each around its own oval and back to the west intersection, where
   they stop nose to nose on the limit line. `POST_INTERSECTION_STRAIGHT_MS` is
   **C1's** lap; C2's is that minus `C2_LAP_TRIM_MS`. Each 1000 ms is ~8.8 cm.

   C1's value is bracketed by two measured failures: at 17400 it stopped in the
   middle of the junction, and at 16200 it stopped short of the limit line,
   still on the arc coming down into the junction. The short case is the worse
   one, because it also breaks the *pursuit* turn — the approach and bias
   blocks get spent finishing the curve instead of crossing the blue box, so
   nothing is commanded at the branch and the cop drives straight through.
   16800 is the midpoint. C2's lap of 15600 is confirmed correct, so
   `C2_LAP_TRIM_MS` must move in lockstep whenever C1's lap changes, or C2
   moves too.
   `C2_LAP_TRIM_MS` is subtracted on top of that for C2 alone, because the two
   ovals are not the same length and one shared lap time cannot suit both.

   That is not a mirroring fault. Everything in this stage after C1 takes right
   of way is mirrored, and `C2_HOLD_TRIM_STEPS` already starts C2 one block
   *behind* C1. The single intentional asymmetry is the east-end approach —
   C1 gets `lean_left(9)` where C2 gets `forward(4)` + `lean_right(3)`, because
   C1's bias fights the road's southward curve and C2's agrees with it. That
   makes C1's queue 1000 ms longer, which is the opposite sign to the
   overshoot.

   No STOP and no blind rotation is added anywhere in this approach. Traffic
   signs remain disabled throughout this movement.

2. Patrol ends with both cops stopped **nose to nose at the west intersection**
   — C1 on the north side facing south, C2 on the south side facing north,
   having each completed a lap of their own oval. Everything then holds for
   `PURSUIT_HANDOFF_MS` (2 s) and pursuit begins.

   The robbers leave the bank on the first tick of that stage. They no longer
   wait out a cop delay first.

   The cops move on that same tick. Because they are nose to nose, FORWARD for
   either one drives it straight into the other, so C1's right of way is a
   collision constraint rather than choreography. C2 is held by
   `PURSUIT_YIELD_MS` until C1 is clear.

   Leaving the west junction is **line following for both cops**, not a pivot.
   Each rolls `PURSUIT_WEST_APPROACH_STEPS` straight off the limit line into
   the junction and then biases for `PURSUIT_WEST_TURN_BIAS_STEPS` — left for
   C1, right for C2, same count.

   C1 used to need extra blocks here, and then a pivot, and neither worked. The
   west node is a T, but **the outer loop runs straight through it from C1's
   heading**: C1 arrives down the northwest curve, and the southwest curve
   carries on south on the far side. C1's right sensor kept finding that road,
   the follower kept correcting right, and the correction cancelled the
   commanded left turn. No number of bias blocks wins that fight, which is why
   5 and then 7 both under-turned. Replacing it with `turn_left_90()` did win
   it, and produced the opposite complaint: C1 snapped round sharply instead of
   tracking the road.

   The fix is in the follower — `follow_line()` now suppresses the
   opposite-side correction while a turn is commanded — so the cause is gone
   and the compensation went with it. See **Line following** below.

   The older warning still stands for every bias-driven junction: **a bias that
   outlives its turn is as damaging as one that expires before it.**

   They then split to pincer **R2** in the southeast:

   - **C1** crosses the whole middle horizontal, turns **south** at the east
     intersection, and runs down the east side, blocking it. That turn reuses
     the exact blocks C2 already uses for the same right turn during patrol —
     `HORIZONTAL_EXTRA_STEPS` straight, then `INTERSECTION_LEAN_STEPS` of right
     lean, see `cop_take_east_curve()`. A sustained nine-block version steered
     far too hard and drove C1 off the road.
   - **C2** follows only as far as the **center cross**, then turns right onto
     the southbound spoke, runs to the south fork, turns left onto the
     eastbound south road, and runs east. It blocks the south road.

     `PURSUIT_C2_TO_ORIGIN_STEPS` is longer than `WEST_TO_CENTER_STEPS` because
     the biased blocks leaving the west junction cover much less ground than
     straight ones, so a plain half-horizontal count left C2 short of the
     center — and the pivot must fire with C2 sitting exactly on the crossing
     or there is no southbound branch to pick up.

     Coming out of that pivot C2 is **at the center facing south, which is
     precisely its pose at the start of the run**, so the leg down to the south
     fork is not a new measurement — it reuses `cop_drive_to_end()`, already
     calibrated to stop the sensor bar *at* the fork. A `CENTER_SPOKE_STEPS`
     count there was one block longer and carried C2 through the fork and off
     the track. The turn onto the south road is then the same measured
     intersection pivot the opening uses, in C1's left direction rather than
     C2's usual right; a bias under-turned there and left C2 going straight.

   **Which junctions can be taken with a bias, and which need a pivot**, is
   decided by whether the road ends there:

   ### Mirroring

   The two cops run the **same route in opposite directions**, separated only
   by right-of-way offsets that always favour C1. Anything else that differs
   between them is a bug until proven otherwise — that is how C2 ended up
   turning left at the east intersection.

   The three legitimate differences, and nothing else:

   | Difference | Why |
   |---|---|
   | `PATROL_YIELD_MS` / `PURSUIT_YIELD_MS` STOP on C2 | C1's right of way. Nose to nose at the west junction, FORWARD for either cop drives it into the other, so this is a collision constraint. |
   | `C2_HOLD_TRIM_STEPS` (one block) | C2 overruns the stage-1C holding point slightly further than C1. |
   | `C2_LAP_TRIM_MS` | The north and south ovals are not the same length, so one lap time cannot land both on the limit line. |

   `cop_take_east_curve()` was a fourth difference and should not have been.
   C1 got nine biased blocks from the start of the approach; C2 got four plain
   `FORWARD` blocks and then only three biased ones. Both cops now take the
   identical `branch_steps` approach, differing only in direction. Travel is
   almost unchanged — nine biased blocks cover about the same ground as four
   straight plus three biased — so `C2_LAP_TRIM_MS` did not move.

   ### Line following

   `follow_line()` is the authority for almost every turn in the run. Three
   changes make a commanded bias strong enough to be trusted with them:

   1. **A commanded turn suppresses the opposite-side correction.** Under
      `ACTION_LEFT` a right-sensor hit no longer steers right, and vice versa.
      Without this, any road continuing straight through a junction cancels the
      turn the route asked for. `run_face_west()` has always worked this way;
      the ordinary follower now matches it. Under a plain `FORWARD` or `SLOW`
      nothing is suppressed, so normal tracking is unchanged.
   2. **Both outer sensors white with a dark middle is a crossing, not a
      drift.** The bar is straddling a junction. The left-hand test used to win
      this case outright and jerk the robot hard left regardless of the
      command — one source of a cop turning sharply for no visible reason. It
      now holds the commanded course.
   The lost-line search **stays a spin in place** and must not be softened. It
   was briefly changed to a tight forward arc, on the theory that a spin is too
   sharp. But at every junction where the road *ends*, that spin **is** the
   turn — and the softened version cost C2 its right turn at the east end,
   where it under-turned onto the north branch and looked like it had turned
   left. The sharp cop turn that prompted the change was a hardcoded
   `turn_left_90()` pivot, not this.

   Together these mean **junctions are taken by line following**, and a pivot is
   reserved for the few places that genuinely need one — C2's right-then-left
   sequence at the origin and the south fork, which are the only pivots left in
   the pursuit stage.

   ### Bias or pivot

   - Where a road **ends** — the east end, the south intersection — all three
     sensors go blue and the commanded bias picks the branch. These use
     `PURSUIT_TURN_BIAS_STEPS`, the same block count as the proven patrol merge
     turn. At half that count the bias expired while the cop was still inside
     the blue box, the follower fell back to `last_correction`, and the cop left
     on an arbitrary road.

     Note that the test is **the approaching robot's own view**, not the shape
     of the junction on the mat. The west node is the worked example: C2 arrives
     up the southwest straight, its road ends at the node, and a bias works. C1
     arrives down the northwest curve, and from *that* heading the outer loop
     continues straight through, so the same node needs a pivot. One junction,
     two answers.
   - Where a road **continues** — the origin, a true four-way crossing — the
     middle sensor never loses white, so the follower keeps tracking straight
     through and simply overrides the bias. Only a measured pivot can select a
     branch there, so C2's southbound turn at the origin is `TURN_RIGHT_90`.

   A bias cannot turn a robot that can still see its line. That is the whole
   rule.

   Nothing is queued after any robot's final position, so each simply runs out
   of queue and the scheduler holds it at `ACTION_STOP`. Those standstills are
   the box.

   - **R2** leaves the bank and runs at reduced speed via `repeat_slow()` from
     the moment it clears the bank, not just on the climb — still full
     three-sensor line following, just about twice as many correction cycles
     per centimetre. Its queue **ends on the climb**, which is where C1 meets
     it head-on. Carrying on round the loop is what previously drove it
     straight past the trap.

     The southeast corner is **line followed, not pivoted**
     (`R2_SE_CORNER_STEPS`). It is a rounded 15.7 cm quarter arc, not a
     junction. The `turn_left_90()` that used to sit there fired on a fixed
     timer, so it turned wherever R2 happened to be — early, if it had not yet
     reached the bend — and then had to hunt for a line it had just rotated
     away from. The follower's outer-sensor corrections outrank any command and
     carry R2 round the arc unaided. Removing the pivot also removes an
     acknowledgement barrier that could stall R2 and with it the whole stage.
   - **R1** leaves with **no delay at all** (`ROBBER_ONE_RELEASE_DELAY_MS`),
     turns right out of the bank, and then keeps line following west for
     `ROBBER_ONE_RUN_MS` — one long FORWARD action, no corners. It used to wait
     and then stop after a few blocks, which parked it on the exact stretch of
     south road C2 turns onto at the fork and blocked C2 out of its turn. A
     robot that keeps moving cannot block a junction, and every version with a
     corner in it walked R1 off the mat.

   `ROBBER_RELEASE_DELAY_MS` holds both robbers in the bank so the cops get a
   head start. **It is set to 5000 and that is not enough.** C1 reaches its
   blocking position at ~15.5 s and C2 at ~21.1 s, while R2 reaches the
   southeast corner between ~10.5 s and ~14.5 s — the spread is because the
   bank join advances on its line acknowledgement and can finish well before
   `BANK_JOIN_MS`. Closing the box before R2 arrives needs roughly
   12000–15000.

   The whole pursuit is one stage, not two. The cops' approach is a single
   uninterrupted queue, so no barrier can strand them mid-road.

The current controller run ends after that pursuit. This deliberately
prevents the following sources of long or apparently random cop stops from
running:

- the old east-loop queue ending while the other cop was still moving;
- C1 waiting through the remainder of C2's delayed loop queue;
- the scheduler transition between the loop and robber breakout;
- the eight-second `BANK_JOIN_MS` stop previously queued for both cops;
- the later pursuit stages, whose center-start geometry no longer matches where
  patrol actually leaves the cops.

Note on the remaining pursuit builders: only their **cop** halves are stale.
Every one of them opens with `repeat_forward(COP_*, CENTER_SPOKE_STEPS)` and a
90-degree turn, which assumes a center start facing north/south. Their
**robber** halves are still correct, because the robbers really do start from
the bank exactly as those builders assume. Reuse the robber code; rewrite the
cop code from the west intersection.

Also note that a stage is a barrier: it ends only when the longest queue in it
finishes. Several later builders pair a 2–3 second cop queue with a
`robber_two_loop_chunk()` of roughly 16 seconds, which parks the cops for the
remainder. That is the mechanism behind the older "cops randomly stop"
reports, and it must be fixed by balancing queue lengths, not by adding delays.

One more failure mode worth knowing, since it is indistinguishable from a very
long pause: `step_finished()` returns `0` forever for a `requires_line_ack()`
action whose robot never reports `done == 1`. A single lost ack packet during a
bank join therefore froze all four robots permanently, with the stage number
still on the display. `BANK_ACK_GRACE_MS` now bounds that wait for the two bank
actions only. Every patrol barrier keeps its original unbounded wait, because
there the robot really must not proceed without the line.

The 18-second movement still retains emergency stop, radio-timeout stop, and
failed-line-reacquisition stop. Those are safety behavior, not choreographed
stops. During normal operation the entire block uses the proven line follower.

The robber breakout and pursuit builders remain in `laptop.py` for later route
work, but `run_demo()` does not currently call them.

Each robot repeats its targeted radio command every 100 ms and reports its
current action and state. A red-sign stop freezes only that cop's route clock.
A green speed limit advances its clock at half rate, matching the 72-to-36
motor-speed reduction. This prevents later hard-coded turns from firing early.

Every 90-degree intersection choice uses a dedicated measured pivot. Normal
line correction is suspended only during the in-place pivot because line
following cannot select a perpendicular branch by itself. Immediately after
the pivot, the three sensors guide a forward-only handoff. The controller will
not advance an intersection turn, U-turn, or bank join until the middle sensor
confirms white three times. If it cannot reacquire white, the robot stops at
that stage barrier. The opening west turn is its own synchronized controller
stage: there is no turn in either cop's queue until both initial straight
drives are complete.

`BLUE_CROSS_MS` is how long the follower keeps driving on its last course when
all three sensors read not-white, before giving up and spinning in place to
search. It was 260 ms — only about 2.3 cm of gap tolerance at speed 72 — so any
junction gap, blue box or crack wider than that put a robot into a search spin,
which is the one manoeuvre guaranteed to lose a line that was a centimetre
ahead. It is now 500 ms (~4.4 cm). Driving straight across a gap is almost
always better than rotating on it, and this is the single biggest lever on
"why do they keep losing the line".

`BANK_TURN_MS` is the pivot both robbers use to leave the bank — R1 right, R2
left. At 1220 ms it was ~90.4°, and both came out fractionally short and began
their run already off the line. 1300 ms is ~96°: slightly past square, which
the follower corrects back, whereas short of square it simply leaves the line.

All `FORWARD`, `LEFT`, `RIGHT`, and `SLOW` route blocks run through the proven
three-sensor white-line follower. `LEFT` and `RIGHT` are line-following biases,
not blind pivots. The only deliberate non-line-following travel is the final
straight escape after a robber has been captured, because that action is
supposed to leave the field.

## First physical test

The patrol portion is copied from the already successful route. The bank join
uses the line sensors rather than a fixed distance: each robber drives south,
confirms the white line, advances its axle over the line, pivots, and reacquires
the center sensor.

The new pursuit paths have not yet been measured on the physical mat. For the
first test, keep one hand over the laptop micro:bit's B button. Test stages with
the robots raised or with generous spacing before allowing the complete
four-robot run.

If a pursuit turn occurs early or late, tune only the grouped route constants
near the top of `laptop.py`:

- `CENTER_SPOKE_STEPS`
- `WEST_TO_CENTER_STEPS`
- `HORIZONTAL_EXTRA_STEPS`
- `INTERSECTION_LEAN_STEPS`
- `C1_NORTH_HOLD_STEPS`
- `LONG_SECTION_STEPS`
- `SHORT_SECTION_STEPS`
- `TURN_90_COMMAND_MS`
- `CURVE_BIAS_STEPS`
- `BANK_JOIN_MS`
- `WEST_SAFE_HOLD_SECTIONS`
- `WEST_HOLD_FORWARD_STEPS`
- `C2_HOLD_TRIM_STEPS`
- `WEST_TOTAL_SECTIONS_TO_MERGE`
- `WEST_RELEASE_APPROACH_STEPS`
- `WEST_MERGE_BIAS_EXTRA_STEPS`
- `PATROL_YIELD_MS`

The radio protocol, line follower, sign handling, sound, and emergency stop do
not need to change when these physical route counts are calibrated.
