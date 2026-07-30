# Measured RL environment

The laptop RL world is separate from the MakeCode build pipeline. It reads
`rl/config.json`; it does not import or rewrite anything in `build/`.

## What is represented

- two cops and two robbers;
- the five-junction, eight-road city graph;
- the measurements captured in `build/test.py`;
- continuous position in centimetres along every road;
- measured robot dimensions and per-robot speed variation;
- acceleration and braking at 0.01 s physics resolution;
- junction settling and timed differential-drive pivots;
- a full patrol phase, including outer laps, centre traversals, cop spacing,
  the two directional stop lines, and first-arrival right-of-way;
- the operator's transition from patrol to pursuit;
- the five-second cop hold, synchronized robber bank exit, and road acquisition;
- collision bodies, blocked-lane U-turns, captured robots remaining on the road;
- capture only when both cops remain within 30.48 cm for 0.5 s;
- seeded placement and motor variation.

Line-sensor error, wheel slip, radio dropout, and odometry noise are not enabled
by default because their real distributions have not been measured. Their
settings live in `rl/config.json` so measured distributions can be
added without changing the environment API.

## Open the live viewer

From the repository root on the laptop:

```powershell
python -m rl.gui
```

The window starts in patrol. It can be paused, reset to a chosen seed, sped up,
or switched immediately to pursuit. The built-in driver is a deliberately
simple scripted policy so the environment can be inspected before a learned
model exists.

The viewer uses the same directed-edge progress as the environment rather than
an independent animation path. Outer-road progress is split into the measured
35 cm straight, 12 cm straight, and two 5*pi cm quarter-arcs. Dynamics retain
encoder progress at the drive axle; the 10 cm × 11.5 cm robot/bracket sprite
and reported `(x, y)` are placed at the envelope center, 3.75 cm ahead of that
axle. Coordinates
remain relative to the center intersection `(0, 0)`.

For a display-free smoke run:

```powershell
python -m rl.gui --headless --steps 900 --seed 4
```

## Training API

```python
from rl.env import PursuitCityRLEnv

env = PursuitCityRLEnv(
    seed=7,
    train_patrol=False,       # True lets the policy control cops during patrol
    domain_randomization=True,
)
observations, info = env.reset()

while True:
    actions = {}
    for robot_id, observation in observations.items():
        mask = observation["action_mask"]
        legal = [action for action, allowed in enumerate(mask) if allowed]
        actions[robot_id] = legal[0] if legal else 0

    observations, rewards, terminated, truncated, info = env.step(actions)
    if terminated or truncated:
        break
```

Agents are integer IDs:

| ID | agent |
|---:|---|
| 0 | Cop 1 |
| 1 | Cop 2 |
| 2 | Robber 1 |
| 3 | Robber 2 |

An action is `turn * 4 + speed`.

| index | turn | speed |
|---:|---|---|
| 0 | left | stop |
| 1 | left | slow |
| 2 | left | cruise |
| 3 | left | fast |
| 4–7 | straight | stop through fast |
| 8–11 | right | stop through fast |
| 12–15 | U-turn | stop through fast |

The environment remembers the chosen turn until the next junction. Speed takes
effect immediately. Illegal actions fall back to a legal road and receive a
penalty; the action mask lets compatible trainers prevent them entirely.

Each observation is a dictionary containing:

- `vector`: fixed-size normalized numeric features;
- `action_mask`: 16 booleans;
- `phase`: `PATROL`, `PURSUIT`, or `DONE`;
- `agent`: display name.

The vector contains phase/time, observer identity, and for all four robots:
directed-road one-hot state, road fraction, speed, active/on-track/team flags,
maneuver state, and graph distance from the observer. It uses graph distances,
not screen coordinates.

Rewards are cooperative within each team. Cops receive pursuit-distance
progress and capture rewards. Robbers receive the inverse, survival reward, and
a small separation reward. Collisions and illegal actions are penalized
individually. Reward coefficients are configuration values rather than hidden
constants.

## Verification

```powershell
python -m rl.test_env
```

The gate checks the copied measurements, reset population, action masks, patrol
motion, pursuit transition, synchronized bank release, two-cop capture
condition, illegal-action fallback, and seeded determinism.
