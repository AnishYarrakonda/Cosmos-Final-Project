# Repository guide for coding assistants

Keep the two deliverables separate.

## `build/`

These are self-contained MakeCode Python programs. They are pasted directly
into micro:bit MakeCode and must stay within MakeCode's restricted Python
dialect: no imports, classes, dictionaries, comprehensions, lambdas,
exceptions, context managers, or f-strings.

Primary full-system files:

- `base.py`
- `cop.py`
- `robber.py`

Standalone hardware tests:

- `patrol.py`
- `test.py`
- `test_home.py`

Do not make an RL or desktop-Python dependency reachable from `build/`.

## `rl/`

This is ordinary laptop Python:

- `env.py` — continuous four-agent environment and measured track geometry
- `gui.py` — Tkinter live viewer
- `config.json` — physical and training constants
- `test_env.py` — fast correctness gate
- `mat_reference.jpg` — annotated physical mat

Run:

```powershell
python -m rl.test_env
python -m rl.gui
```

The authoritative simulated position is directed edge plus centimeters of
progress. `PursuitCityRLEnv.track_pose()` is the only conversion to `(x, y,
heading)` and must remain shared by the renderer and telemetry.

Changing the RL environment must never rewrite a MakeCode file automatically.
