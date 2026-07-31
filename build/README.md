# MakeCode programs

Every Python file in this folder is self-contained and can be pasted directly
into the MakeCode Python editor.

## Full five-micro:bit system

| File | Flash onto |
|---|---|
| `base.py` | The base-station micro:bit |
| `cop.py` | Both cop Maqueen robots |
| `robber.py` | Both robber Maqueen robots |

For the Maqueen programs, add these MakeCode extensions first:

- `https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20`
- `https://github.com/DFRobot/pxt-DFRobot_HuskyLens`

## Standalone testing

For the default `test.py` `CENTER_PATROL` start:

- Choose `UP`, place its drive-axle center 3 cm north of the exact center
  origin, and point its nose north/up.
- Choose `DN`, place its drive-axle center 3 cm south of the exact center
  origin, and point its nose south/down.
- Press B to confirm the displayed identity. Do not place either robot at an
  arbitrary point on the road: encoder odometry measures change from a known
  pose and cannot discover its absolute starting edge.

Line recovery and intersection turning use the earlier permissive patrol
behavior. If a robot needs to be repositioned manually, reset it at its marked
start so its odometry and physical position agree again.

| File | Purpose |
|---|---|
| `patrol.py` | Standalone cop patrol/line-following program |
| `test.py` | Latest two-cop M1-M5 and radio/odometry test |
| `test_home.py` | Button remote: A toggles UP; B toggles DN |
| `hard/robot.py` | Two-cop line, sign, gap, and traffic-rule controller |
| `hard/laptop.py` | Two-cop deterministic M1-M5 demo sender |
| `hard4/robot.py` | Shared four-robot patrol and pursuit vehicle program |
| `hard4/laptop.py` | Full four-robot hard-coded choreography controller |

`test_home.py` does not require the Maqueen or HuskyLens extensions. Its left
LED dot means UP is paused; its right LED dot means DN is paused. Commands are
repeated as explicit PAUSE or RESUME messages, so duplicate packets cannot
toggle a robot twice.
