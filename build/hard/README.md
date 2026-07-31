# Two-cop hard-coded M1-M5 demonstration

Flash `robot.py` onto both Maqueen robots. Add both extensions first:

- `https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20`
- `https://github.com/DFRobot/pxt-DFRobot_HuskyLens`

At boot, select the identity using A and confirm using B:

- `U`: axle center at `(0, +3 cm)`, nose pointing north.
- `D`: axle center at `(0, -3 cm)`, nose pointing south.

Flash `laptop.py` onto the plain micro:bit connected to the laptop. Press A
to start the complete demonstration. Press B to emergency-stop both cops.

## HuskyLens setup

Put HuskyLens in **I2C Color Recognition** mode and train:

- ID 1: red stop sign;
- ID 2: green speed-limit sign.

## Corner sign placement

Place every sign beside the white road on the four rounded outer corners of
the yellow perimeter, facing the direction from which a clockwise cop arrives:

| Corner | Sign | Robot action |
|---|---|---|
| Northwest | Red stop | Brake, then stop for 2 seconds |
| Northeast | Green speed | Cap speed at 36 for 5 seconds |
| Southeast | Red stop | Brake, then stop for 2 seconds |
| Southwest | Green speed | Cap speed at 36 for 5 seconds |

Keep the signs out of the line sensors' path and make each camera face the
sign head-on on the corner approach.

## What the demo does

1. Both cops follow the measured hard-coded lap using line following.
2. Red/green corner signs demonstrate stop braking and posted-speed control.
3. DN begins later, follows UP on the common outer route, and regulates its
   speed from radio odometry toward a 35 cm gap.
4. Both wait at the center approach. UP crosses first, clears the intersection,
   then DN crosses.

`DN_START_DELAY_STEPS` is the first calibration value to tune if DN is not
about 35 cm behind UP when they share the same outer route.
