# Two-cop M1–M5 patrol setup

Both cop micro:bits run the same generated file:

`robot/build/patrol.py`

No base station is used. At startup, button A switches between `C1` and `C2`;
button B confirms.

## Placement

- C1: just after the TOP junction, pointing clockwise toward RIGHT.
- C2: just after the BOTTOM junction, pointing clockwise toward LEFT.

These are required odometry origins. Swapping positions or headings makes the
graph position wrong even though the line follower may continue moving.

## Tuning

Every speed, timing and threshold lives in one file:

`robot/patrol_config.py`

Edit it, run `python robot/build.py`, then repaste `robot/build/patrol.py`.
`robot/patrol_main.py` holds the logic and the measured mat topology; it has no
tunable numbers of its own.

## HuskyLens setup

Set Protocol Type to I2C and use Color Recognition. The camera runs one
algorithm at a time, so both signs are colours and are told apart by learned
ID. Teach:

- ID 1: red stop sign
- ID 2: speed-limit sign

Pick the ID 2 colour carefully. It must not be red (that is ID 1), not white
(that is the road), and **not blue** — the mat's blue grid marks are in the
camera's field of view and would arm the speed zone by accident. A saturated
green or orange works.

The camera must have stable 5 V power. Both cops use radio group 23.

## Required M3 calibration

The code estimates:

`sign distance in cm = SIGN_K_CM_PX / detected width in pixels`

Before grading:

1. Put the real red sign 15, 25, 35, and 45 cm from the camera.
2. Record its HuskyLens block width at each distance.
3. For every measurement calculate `width × distance`.
4. Average the four results.
5. Replace `SIGN_K_CM_PX` in `robot/patrol_config.py` with that average.
6. Put the cop's front bumper at the desired stop line and set
   `STOP_TARGET_CM` to the camera-to-sign distance in that pose.
7. Run `python robot/build.py` and reflash both cops.

The committed `SIGN_K_CM_PX = 813` is provisional. The braking controller is
implemented, but an uncalibrated constant cannot prove that the bumper stops in
the required physical zone.

## Milestone behavior

- M1: both cars are forced to complete all four outer junctions before an inner
  road is legal.
- M2: the gap to the car ahead comes from the **radio** first — both cops
  broadcast their graph position, which works around corners and through the
  cusps where the ultrasonic reads nothing — and the forward ultrasonic can
  only ever make that estimate smaller, so losing it degrades to radio-only
  rather than to a collision. The controller is proportional and centred on
  `GAP_TARGET_CM`: at exactly the target gap it commands the same speed as the
  car ahead, so the spacing holds instead of hunting. Below `GAP_STOP_CM` it
  stops outright, and `ESTOP_CM` is a hard stop on every track.
- M3: red ID 1 supplies sign distance. Current encoder speed and configured
  deceleration calculate `v²/(2a)` braking distance. Graph odometry is a safety
  fallback for the final stop line.
- M4: the map zone sets a base limit of 14 cm/s on the outer route and 8 cm/s
  on the inner spokes. A confirmed sighting of the ID 2 speed-limit sign then
  multiplies whichever applies by `SPEED_ZONE_LAMBDA` for `SPEED_ZONE_MS`.
  The timer runs from the **first** confirmed sighting, so re-seeing the sign
  cannot extend the zone; once it expires the sign cannot re-arm for
  `SPEED_ZONE_COOLDOWN_MS`, which is what stops the sign still sitting in
  frame from immediately re-triggering. `SPEED_ZONE_MIN_CM_S` floors the
  result so lambda can never command a speed below the motor dead band.
  Wheel-speed feedback closes the control loop on every track, and with
  `DEBUG_SPEED_SERIAL = 1` each odometry poll prints the commanded target
  against the measured encoder speed.
- M5: after M1, C1 enters the center from TOP and C2 from BOTTOM. Each stops for
  two seconds. Each broadcasts one fixed, mission-relative arrival timestamp;
  the earlier timestamp has priority and arrivals within 300 ms use lower cop
  ID as the deterministic tie-break. The first cop is forbidden from exiting
  onto the waiting cop's approach spoke. A crossing-intent message keeps the
  other cop stopped until the first cop has travelled 15 cm clear. Every yield
  is bounded by `MAX_YIELD_MS`, so a partner that stops transmitting
  mid-transaction cannot leave a cop parked in the junction.

The Four-Loop print is not geometrically identical to the abstract graph at
TOP and BOTTOM: continuing around the outer route is logically straight, but
the printed lobes meet in a cusp. `physical_turn_for()` therefore executes a
left pivot at those two clockwise cusp transactions while keeping the graph
state on the outer route.

## Test order

Test with wheels raised first, then one cop, then both:

1. Confirm C1/C2 selection and correct starting displays.
2. Wheels raised, hold the ID 2 sign in front of the camera. The display
   indicator lights, the serial log shows the target halve, and it clears
   itself after `SPEED_ZONE_MS`. Re-present the sign immediately — it must
   *not* re-arm until `SPEED_ZONE_COOLDOWN_MS` has passed. This proves M4
   without driving.
3. Verify one complete outer lap per cop separately.
4. Calibrate and test the red sign (M3), then confirm the ID 2 work has not
   disturbed it.
5. Post the ID 2 sign on an outer straight and watch one cop halve for T and
   restore.
6. Put one cop 35 cm behind the other and test M2 on an outer straight. It
   should settle at `GAP_TARGET_CM` rather than stop-and-go; raise
   `GAP_KP_CM_S_PER_CM` if it closes too slowly, lower it if it surges.
7. Run both from the specified origins and watch the center transaction.

Static validation:

```powershell
python robot/build.py --check
python robot/test_robot.py
python robot/test_patrol.py
```
