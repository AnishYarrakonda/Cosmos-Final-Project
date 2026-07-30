# Cosmos Final Project — Pursuit City

This repository contains two intentionally separate deliverables:

```text
build/   self-contained programs pasted into MakeCode
rl/      laptop-only reinforcement-learning environment and live GUI
```

## Run the robots

The three primary programs are:

| File | Device |
|---|---|
| `build/base.py` | Base-station micro:bit |
| `build/cop.py` | Both cop Maqueen robots |
| `build/robber.py` | Both robber Maqueen robots |

Paste the entire appropriate file into MakeCode. See `build/README.md` for the
required extensions and standalone patrol/telemetry programs.

## Run the laptop environment

From the repository root:

```powershell
python -m rl.gui
```

The GUI currently uses the deterministic scripted baseline. It is ready for a
learned policy to replace `env.scripted_actions()` without changing the map,
physics, observation format, or viewer.

Verification:

```powershell
python -m rl.test_env
python -m rl.gui --headless --steps 900 --seed 4
```

The RL map uses the supplied physical measurements:

- origin: center intersection `(0, 0)`;
- vertical center spokes: 35 cm;
- horizontal center spokes: 30.5 cm;
- outer quadrant: 35 cm straight + 12 cm straight + two 5π cm curves;
- wheel diameter: 4.35 cm;
- wheel-center track: 9 cm (10 cm outside-to-outside);
- robot envelope: 10 cm wide by 11.5 cm long, including the 0.5 cm bracket;
- line-sensor row: 5.5 cm ahead of the drive axle.

See `rl/README.md` for the environment API and `rl/mat_reference.jpg` for the
annotated physical mat.
