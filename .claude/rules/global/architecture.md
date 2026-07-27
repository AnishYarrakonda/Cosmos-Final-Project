# Architecture — module ownership and dependency order

Rewritten 2026-07-25, when reinforcement learning was removed and every decision moved into
a single file shared by the simulator and the robots.

## Dependency order

```
config/mat_config.json
        |
   sim/config.py            validates and exposes it; nothing else reads the JSON
        |
    sim/mat.py              topology, all-pairs distances  (sim-side only)
        |
  sim/gen_rules.py          bakes topology + tuning into flat literals
        |
        v
  robot/rules.py  <-------------------------------------------.
   THE decision logic. MakeCode dialect; also valid CPython.   |
        |                                                      |
   +----+---------------------------+                          |
   |                                |                          |
sim/env.py                    robot/build.py                   |
 physics + timeline            concatenates sources            |
   |                                |                          |
sim/measure.py                robot/build/{cop,robber,base}.py -'
sim/visualize.py              -> pasted into MakeCode
sim/test_rules.py             robot/test_robot.py
```

The arrow back into `rules.py` is the point: the same bytes are measured and flashed.

`sim/mat.py` is **not** on the robot path. It exists so `gen_rules` has somewhere to compute
the Floyd–Warshall matrix, and so `test_rules` has an independent implementation of geodesic
distance to check `rules.geodesic` against. If those two ever disagree, one of them is wrong
and the test says which.

## Module ownership

### Config
- **`config/mat_config.json`** — every physical and tuning number, once. Sections:
  `geometry`, `layout`, `robot`, `bank`, `dynamics`, `junction`, `env`, `demo`, `capture`,
  `radio`, `render`, `measure`, `robot_tuning`.
- **`sim/config.py`** — loads it, derives (`TAU`, `SUBSTEPS`, `COLLISION_DIST`,
  `*_DECISIONS`), and validates. `validate()` owns every cross-field invariant: capture
  radius above `COLLISION_DIST`, `COP_EASE_IN` below the capture radius, patrol window
  shorter than the episode ceiling, `STALE_S` longer than the broadcast period,
  `SPEEDS[0] == 0`. Supports `PURSUIT_SECTION__KEY=value` env overrides — but note those do
  **not** reach `rules.py` without re-running `gen_rules`.

### The shared logic
- **`robot/rules.py`** — geodesic distance, turn scoring, target selection, cop and robber
  decisions, interception projection, the capture test, and time-based position estimation.
  Everything above the `# === END GENERATED TABLES ===` marker is generated; everything
  below is hand-written. **No behaviour may live anywhere else.**
- **`sim/gen_rules.py`** — regenerates the table block. Run after any config edit;
  `--check` fails if stale.

### Simulation
- **`sim/mat.py`** — nodes, edges, directed edges, departure/arrival bearings, the
  transition table, Floyd–Warshall, and an independent `geodesic_distance`. Sim-side only.
- **`sim/dynamics.py`** — the canonical forward-Euler substep. `env.py` inlines it for
  speed; the docstring (`SUBSTEP_SOURCE`) says so, and the two must be changed together.
- **`sim/junction.py`** — junction timing model.
- **`sim/env.py`** — the `Demo` class. Owns physics, contact resolution, the three-phase
  timeline, radio staleness, blocked-lane recovery, and the capture debounce. Owns **no**
  decisions: it calls into `rules.py` for every one.
- **`sim/measure.py`** — runs many demos and reports. The number quoted anywhere comes from
  here.
- **`sim/visualize.py`** — the mat drawing and a real-time animation. Owns the rounded-rect
  rim reconstruction, which is drawing-only and never enters a decision.

### Robot
- **`robot/hal.py`** — every vendor call, and nothing else. Enforced by `test_robot.py`.
- **`robot/proto.py`** — the radio packing. One number per message, decimal digit fields.
- **`robot/drive.py`** — line following, junction detection, position estimation, U-turns.
  Shared by cop and robber; the base station does not include it.
- **`robot/cop_main.py`, `robot/robber_main.py`, `robot/base_main.py`** — the three programs.
- **`robot/build.py`** — concatenates sources into `robot/build/`, running the dialect gate
  first. Concatenation order matters: `rules` (constants) → `proto` → `hal` → `drive` →
  main.
- **`robot/test_robot.py`** — static gate on the built programs.

## Invariants a change must not break

1. **No decision logic outside `robot/rules.py`.** The simulator's number is only meaningful
   because there is one implementation.
2. **`env.py`'s substep loop stays identical to `dynamics.step_scalar`** — clamp `dv`, apply
   to `v`, advance `s` with the updated `v`.
3. **Contacts are resolved by clamping position, never by zeroing velocity alone.** Velocity
   -only resolution combined with checking contacts less often than movement was the
   original corpse pass-through bug: a stopped robot re-accelerated in the gap and crept
   through the obstacle a fraction of an inch at a time.
4. **`_push_back` is strictly monotone in `s`.** An earlier version clamped into `[0, L]`,
   which could teleport an agent *forward* past the thing it had just hit.
5. **Simulation time is derived from the decision counter, never accumulated.**
6. **Vendor calls only inside `hal_*`.**
7. **`robot/build/` is generated.** Never edit it.

## Deleted, deliberately

`sim/train.py`, `sim/heuristic.py`, `sim/state.py`, `sim/export_policy.py`,
`sim/evaluate.py`, `sim/plot.py`, `sim/export_test_vectors.py`, `docs/test_vectors.md`,
`robot/policy_*.py`, `robot/*_chase*.py`, `robot/cop_patrol.py`,
`robot/verify_state_index.py`, and every `.npy` Q-table.

The state encoding (5184 states), the Q-tables, and the sim↔robot `state_index()` contract
existed to get a learned policy onto a micro:bit. With explicit rules there is no table to
index, so the whole contract is moot — the robot runs the same source the simulator does.
`docs/pursuit_city_spec.md` §10 records what the removed approaches actually measured.
