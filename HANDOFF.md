# HANDOFF — Scripted backup demo

## Read first
- `CLAUDE.md` — project rules. Non-negotiable ones: `robot/rules.py` is the only
  decision logic; `robot/` is a RESTRICTED MakeCode dialect (no imports, tuples,
  dicts, comprehensions, f-strings, default args, list repetition); every physical
  number lives in `config/mat_config.json`.
- `docs/mat_topology_v2.md` — THE SETTLED MAT SPEC. Supersedes everything.
- `docs/script_trace_schema.md` — the sim's output contract.

## CRITICAL FACTS
1. **`track.png` is NOT the printed mat.** Its N/E junctions are square tees.
   The real mat has filleted Y junctions. Do not derive geometry from it.
2. **`OUTER_W` = 90.0** (was 101.4, wrong by 11.4 cm — the old derivation added
   an arc LENGTH where an x-extent belongs). Confirmed by operator tape.
3. **E and W are CUSPS.** The rail between (±45,−10) and (±45,+10) DOES NOT
   EXIST. The rim is therefore NOT a closed lap — the mat is two lobes sharing
   the horizontal spine. Routes must be re-derived, not patched.
4. **Durations are now operator-tunable**, in `config → scripted_demo.segments`.
   `gen_script.py` READS them; it no longer computes them. `--reseed` recomputes
   from geometry and rewrites the config.

## CURRENT STATE — BUILD IS RED
`python3 -m sim.gen_script` raises:
  `scripted_demo.segments is missing or empty`
Fix: `python3 -m sim.gen_script --reseed`
The segment restructure was mid-flight when work stopped.

## DONE AND GATED (robot side — trust this)
- `robot/script_main.py` — one program, 4 roles. A cycles role (display 1-4),
  B locks + sends HELLO, then waits for base GO. Radio-synced clock.
- `robot/build/scripted.py` — pasteable into MakeCode.
- `robot/test_script.py` — 26 checks. Fault-injected and CONFIRMED to fail on:
  wrong pivot direction, RESUME not sliding clock origin, accumulated clock,
  blind pivots, missing pre-pivot settle, non-wrapping role picker, e-stop
  stopping the script clock.
- Known gap, documented in that file's docstring: a CREEP that steers does NOT
  fail the gate (fake mat always reads bar-centred). Checked at mat step 3.

## IN FLIGHT — VERIFY BEFORE TRUSTING
1. `sim/gen_script.py` + config `segments` block — numbered per-role segments,
   each with `ms` + a comment saying what changes if you raise/lower it.
   Must fail loudly if the 4 roles disagree on TOTAL_MS.
2. `sim/script_sim.py` — cusp topology, re-derived lobe routes, PLUS:
   - real 11x10 cm footprints, oriented by heading
   - ultrasonic e-stop vs other robots' BODIES (12 cm stop, 16 cm release)
   - hard non-interpenetration, separation capped at V_FAST*dt
   - clock does NOT stop during e-stop
3. `sim/script_player.py` + template — draw bodies at footprint, cusps.
4. `sim/test_script_sim.py` — oriented-rectangle overlap check (NOT circles),
   no agent in the deleted rail band, capture without overlap.

## ALSO PENDING
- Cops now start AT THE HUB back-to-back, 3.0 cm between body edges, COP1 nose
  NORTH, COP2 nose SOUTH. Config key for the gap may not exist yet.
- Robber bank exit MUST stay `kind: creep` (open-loop, no follower) — there is
  no line under the bar on the bank. Do not change it to `follow`.
- Pre-turn legs need more time; operator reports turning fires too early.

## PRE-EXISTING FAILURE — NOT CAUSED BY THIS WORK
`python3 -m sim.test_dynamics` fails: `arc time from rest: 5.34 s, expected
4.1-4.3`. Fails identically with config changes stashed. It is adaptive-stack
code. `run_all.sh` uses `set -e`, so it HALTS THERE and never reaches the new
scripted steps. Run the scripted gates directly until it is fixed.

## GATES
```bash
python3 sim/config.py
python3 -m sim.gen_script --check
python3 robot/build.py
python3 robot/test_robot.py
python3 robot/test_script.py
python3 sim/script_sim.py
python3 -m sim.test_script_sim
```

## HONESTY RULES
Geometry is reconstructed, not measured — say "assumed"/"provisional".
`robot_tuning` values marked UNCALIBRATED are guesses.
The sim models no line-following error, wheel slip, or radio loss.
