# Four-robot hard-coded pursuit demonstration

This folder is separate from the proven two-cop `build/hard` demo.

The controller uses the agreed mat orientation: northeast is the Baskin-logo
side and southwest is the HSL-logo side. Its route counts are based on the
measured 35 cm long sections, 12 cm short sections, 30.5 cm center cross, and
5*pi cm quarter-circle arcs. The empirical 500 ms movement block remains the
final authority because it already follows this physical mat successfully.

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
   following resumes. During this handoff the robot moves forward, uses
   forward-only corrections, and requires three middle-sensor white readings;
   it cannot counter-pivot back toward its old heading. They then complete
   mirrored northwest/southwest loops and stop at the west-middle blue
   checkpoint. C1 enters the shared center line first; C2 yields, follows
   behind in line, then they turn north/south at center and stage back-to-back.
2. R1 and R2 launch together, find the white line, and turn west/east.
3. The cops deploy around R1 while R2 circles the northeast loop.
4. R1 stops in the capture zone while both cops close from opposite approaches.
5. R1 sounds for three seconds and drives straight off the west edge.
6. The first cop returns through the center.
7. The second cop follows through after the center has cleared.
8. The cops deploy around R2.
9. R2 stops in the capture zone while both cops close from opposite approaches.
10. R2 sounds for three seconds and drives straight off the east edge.

Each robot repeats its targeted radio command every 100 ms and reports its
current action and state. A red-sign stop freezes only that cop's route clock.
A green speed limit advances its clock at half rate, matching the 72-to-36
motor-speed reduction. This prevents later hard-coded turns from firing early.

Every 90-degree intersection choice uses a dedicated measured pivot. Normal
line correction is suspended during that pivot and for a short straight
cross-clearing movement. It resumes only after the robot has left the
perpendicular branch that previously caused it to turn back. The opening west
turn is its own synchronized controller stage: there is no turn in either
cop's queue until both initial straight drives are complete.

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
- `LONG_SECTION_STEPS`
- `SHORT_SECTION_STEPS`
- `TURN_90_COMMAND_MS`
- `CURVE_BIAS_STEPS`
- `BANK_JOIN_MS`
- `PATROL_YIELD_MS`

The radio protocol, line follower, sign handling, sound, and emergency stop do
not need to change when these physical route counts are calibrated.
