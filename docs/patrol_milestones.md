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

## HuskyLens setup

Set Protocol Type to I2C and use Color Recognition. Teach:

- ID 1: red stop sign

The real mat only needs its two ID 1 stop signs. For M4, entering an inner
spoke is an instructor-defined 8 cm/s marker and returning to the outer route
is an instructor-defined 14 cm/s marker. If physical speed signs are added
later, ID 2 can override to 8 cm/s and ID 3 can override to 14 cm/s.

The camera must have stable 5 V power. Both cops use radio group 23.

## Required M3 calibration

The code estimates:

`sign distance in cm = SIGN_K_CM_PX / detected width in pixels`

Before grading:

1. Put the real red sign 15, 25, 35, and 45 cm from the camera.
2. Record its HuskyLens block width at each distance.
3. For every measurement calculate `width × distance`.
4. Average the four results.
5. Replace `SIGN_K_CM_PX` in `robot/patrol_main.py` with that average.
6. Put the cop's front bumper at the desired stop line and set
   `STOP_TARGET_CM` to the camera-to-sign distance in that pose.
7. Run `python robot/build.py` and reflash both cops.

The committed `SIGN_K_CM_PX = 813` is provisional. The braking controller is
implemented, but an uncalibrated constant cannot prove that the bumper stops in
the required physical zone.

## Milestone behavior

- M1: both cars are forced to complete all four outer junctions before an inner
  road is legal.
- M2: the forward ultrasonic sensor holds at 30 cm and travels slowly through
  the 30–40 cm tolerance band. Encoder feedback regulates commanded speed.
- M3: red ID 1 supplies sign distance. Current encoder speed and configured
  deceleration calculate `v²/(2a)` braking distance. Graph odometry is a safety
  fallback for the final stop line.
- M4: graph-localized instructor markers enforce 14 cm/s on the outer route
  and 8 cm/s on inner spokes. Optional ID 2/3 signs override those defaults.
  Wheel-speed feedback closes the speed-control loop on every track.
- M5: after M1, C1 enters the center from TOP and C2 from BOTTOM. Each stops for
  two seconds. Each broadcasts one fixed, mission-relative arrival timestamp;
  the earlier timestamp has priority and arrivals within 300 ms use lower cop
  ID as the deterministic tie-break. The first cop is forbidden from exiting
  onto the waiting cop's approach spoke. A crossing-intent message keeps the
  other cop stopped until the first cop has travelled 15 cm clear.

The Four-Loop print is not geometrically identical to the abstract graph at
TOP and BOTTOM: continuing around the outer route is logically straight, but
the printed lobes meet in a cusp. `physical_turn_for()` therefore executes a
left pivot at those two clockwise cusp transactions while keeping the graph
state on the outer route.

## Test order

Test with wheels raised first, then one cop, then both:

1. Confirm C1/C2 selection and correct starting displays.
2. Verify one complete outer lap per cop separately.
3. Put one cop 35 cm behind the other and test M2 on an outer straight.
4. Calibrate and test each sign separately.
5. Run both from the specified origins and watch the center transaction.

Static validation:

```powershell
python robot/build.py --check
python robot/test_robot.py
python robot/test_patrol.py
```
