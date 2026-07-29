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

### The four switches

Anything that has never been seen working on this hardware can be turned off
from that file. Reach for these before reading code:

| Switch | At 0 |
|---|---|
| `ENABLE_TURNS` | No junction is ever detected. The car just follows the road. M2, M3 and M4 all still work; only the inner-track route and the centre transaction are given up. **This is the demo-day fallback.** |
| `ENABLE_ULTRASONIC` | The forward distance sensor is not consulted at all. Gap keeping falls back to radio-only, which is already the primary path. Try this first if a cop stalls with clear road ahead. |
| `USE_CAMERA_RANGING` | The car stops when the red block is at least `STOP_WIDTH_PX` wide, instead of on a calculated braking profile. Leave it at 0 until `SIGN_K_CM_PX` has been calibrated. |
| `DEBUG_SPEED_SERIAL` | No serial log. |

### Reading the mat

`WHITE_MIN = 3333` is the split between the white road and the mat's blue grid
marks, in raw analog line-sensor units. It is the same constant as
`config/mat_config.json` and `robot/rules.py`, and it is the **one number here
with a claim to having been measured**.

If the car cannot hold the line, re-measure this before touching anything else:
park a cop with a sensor over plain road and read the raw value, repeat over a
blue mark, and put the threshold between them.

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

## Where the car stops (M3)

There are two modes, and the simple one is the default.

**`USE_CAMERA_RANGING = 0` — one number, read off the screen.** The car stops
when the red block the HuskyLens draws is at least `STOP_WIDTH_PX` wide, and
begins slowing at `STOP_SLOW_WIDTH_PX`. To set them: park the cop with its front
bumper on the stop line, look at the HuskyLens screen, and read the width of the
box around the sign. That number is `STOP_WIDTH_PX`. Roughly half of it is a
sensible `STOP_SLOW_WIDTH_PX`. Lower either to react from further back.

**`USE_CAMERA_RANGING = 1` — the braking profile.** This estimates

`sign distance in cm = SIGN_K_CM_PX / detected width in pixels`

and brakes on `v²/(2a)` using the encoder speed. It needs calibration first:

1. Put the real red sign 15, 25, 35, and 45 cm from the camera.
2. Record its HuskyLens block width at each distance.
3. For every measurement calculate `width × distance`.
4. Average the four results.
5. Replace `SIGN_K_CM_PX` in `robot/patrol_config.py` with that average.
6. Put the cop's front bumper at the desired stop line and set
   `STOP_TARGET_CM` to the camera-to-sign distance in that pose.
7. Set `USE_CAMERA_RANGING = 1`, run `python robot/build.py`, reflash both cops.

The committed `SIGN_K_CM_PX = 813` is provisional. Do not switch ranging on
before step 5: an uncalibrated constant fed into a braking profile brakes at the
wrong distance and looks worse than stopping bluntly.

A sign arms exactly one stop. It cannot fire again until the camera has reported
`RED_CLEAR_FRAMES` consecutive frames with no red in view, which is what stops
the car serving the same sign twice while it is still sitting in front of it.

## Milestone behavior

- M1: the follower reads the five line sensors **raw** and calls anything above
  `WHITE_MIN` road — the thresholded sensor state cannot tell a blue grid mark
  from a black line, and this mat needs exactly that distinction. A short
  all-blue event is treated as a grid mark and driven straight through; a long
  one is a lost line and triggers an in-place search in the last known
  direction. With `ENABLE_TURNS = 1` both cars are also forced to complete all
  four outer junctions before an inner road is legal.
- M2: the gap to the car ahead comes from the **radio** first — both cops
  broadcast their graph position, which works around corners and through the
  cusps where the ultrasonic reads nothing — and the forward ultrasonic can
  only ever make that estimate smaller, so losing it degrades to radio-only
  rather than to a collision. The controller is proportional and centred on
  `GAP_TARGET_CM`: at exactly the target gap it commands the same speed as the
  car ahead, so the spacing holds instead of hunting. Below `GAP_STOP_CM` it
  stops outright, and `ESTOP_CM` is a hard stop on every track. A partner that
  was being heard and then goes quiet drops this cop to `RADIO_FAILSAFE_CM_S`
  rather than letting it run at the full posted limit while blind; a cop that
  has never heard a partner at all — a one-cop test — is unaffected.
- M3: a confirmed red ID 1 stops the car **anywhere on the track**, not only at
  the centre. See "Where the car stops" above for the two modes. On the two
  centre approaches graph odometry is a second chance if glare hides the sign
  during the final stretch, and only there does the hold become the two-cop
  right-of-way transaction below.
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

Each step isolates one failure. Do not skip ahead — step 2 is the one that
decides whether anything else is worth testing.

1. **Wheels raised.** Confirm C1/C2 selection and the starting displays.
2. **Wheels raised, ID 2 sign in front of the camera.** The display indicator
   lights, the serial log shows the target halve, and it clears itself after
   `SPEED_ZONE_MS`. Re-present the sign immediately — it must *not* re-arm
   until `SPEED_ZONE_COOLDOWN_MS` has passed. This proves M4 without driving.
3. **One cop on the mat, `ENABLE_TURNS = 0`.** One complete outer lap on line
   following alone. **If this fails, `WHITE_MIN` is wrong and nothing further
   down this list will work** — go back to "Reading the mat" above.
4. **Same cop, red sign on an outer straight.** It stops, holds two seconds,
   continues, and does not re-fire on the same sign. Tune `STOP_WIDTH_PX` if it
   stops short or long.
5. **Same cop, ID 2 sign on an outer straight.** It halves for T and restores.
6. **`ENABLE_TURNS = 1`, one cop, one junction.** Watch a single crossing: does
   it detect, pull the axle in, pivot, and reacquire the road? Tune
   `INTERSECTION_WHITE_COUNT` and `INTERSECTION_CENTER_MS` here, on one
   junction, before letting it loose on a lap.
7. **Two cops on the same outer straight, about 35 cm apart**, the leader as C1.
   The follower should settle at `GAP_TARGET_CM` rather than stop-and-go; raise
   `GAP_KP_CM_S_PER_CM` if it closes too slowly, lower it if it surges. Note
   that this is a *deliberate* setup — from the documented start positions the
   two cops are half a lap apart, far outside `GAP_SENSOR_MAX_CM`, so the gap
   controller never engages and both simply cruise.
8. **Two cops from the specified origins.** Watch the centre transaction: one
   crosses, one holds, and they leave by different spokes.

Static validation:

```powershell
python robot/build.py --check
python robot/test_robot.py
python robot/test_patrol.py
```
