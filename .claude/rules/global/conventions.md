# Coding conventions

## `sim/`

- **stdlib + numpy + matplotlib only.** No RL library (no `gym`, `stable-baselines`,
  `torch`, etc). Tabular Q-learning — a plain array/dict indexed by the integer state
  encoding from `docs/pursuit_city_spec.md` Part C3 — is implemented from scratch. This is
  deliberate, not an oversight: the state space is small (5184 states x 12 actions) by
  design, specifically so the resulting table can be flattened and exported to a
  micro:bit with no ML runtime. A framework would add a dependency for a problem that
  doesn't need one and can't consume a framework's output anyway.

- **Constants are CAPS, declared at the top of the file, sourced from `sim.config`.**
  Follow the pattern in `sim/dynamics.py`: `DT = config.DT`, `A_MAX = config.A_MAX`, etc.
  Don't restate a value that already exists in `config/mat_config.json` — import it.

- **Every physical/tuning number traces back to `config/mat_config.json`.** Arc and spoke
  lengths, speeds, accelerations, timing constants, reward magnitudes, bin edges, curriculum
  phases — all of it lives in the JSON, loaded and validated by `sim/config.py`. If a new
  module needs a new constant, add it to the JSON first (with `_note`/`_units` comments
  matching the existing style), expose it from `config.py`, then import it. Never write a
  bare number like `12.0` or `7.1` into a `sim/` module body — if you see one that isn't a
  pure index/loop-bound/array-size, it's a bug.

- **One runnable test per module**, named `test_<module>.py`, following
  `sim/test_dynamics.py`: print PASS/FAIL per check, print a final `RESULT: PASS` or
  `RESULT: FAIL`, and `sys.exit()` a matching code. Runnable both as
  `python3 -m sim.test_<module>` and `python3 sim/test_<module>.py` (the latter needs the
  repo-root `sys.path.insert` trick at the top, since `sim/mat.py` and friends do
  `from sim import config` and are not resolvable from inside `sim/` without it).

- **`env.py` inlines the dynamics substep loop** for speed rather than calling
  `dynamics.step_scalar` per substep in the hot training path. It must stay **numerically
  identical** to `sim/dynamics.py`'s `step_scalar` (same clamp order: clamp `dv`, apply to
  `v`, then advance `s` with the updated `v`). Any change to `dynamics.py`'s substep logic
  requires the identical change in `env.py`'s inlined copy in the same commit.

## `robot/` — MakeCode Python (restricted dialect)

MakeCode's Python target is not full Python. Do not use, anywhere under `robot/`:

- `import` of arbitrary modules
- f-strings
- list comprehensions
- classes
- dicts

Use simple functions, arrays, loops, and top-level constants only.

**Hardware access goes through the HAL placeholder block.** Never invent a MakeCode
function name that looks plausible. If the function you need isn't already listed in
`robot/makecode_api_reference.py`, stop and ask before writing code that calls it.

## Documentation honesty

Anything derived from `config/mat_config.json`'s geometry section is provisional until a
tape measure confirms it (see `docs/mat_graph_provisional.md`). Never phrase a derived or
assumed number as measured. When in doubt, say "assumed" or "provisional," not "is."
