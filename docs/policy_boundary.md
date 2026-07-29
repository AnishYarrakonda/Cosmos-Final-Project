# Pursuit policy boundary

The checked-in robot programs run the deterministic strict policy. They do not contain a
trained RL policy and they never train on a micro:bit.

`robot/policy_table.py` is the replaceable policy data. For each team it contains:

- a mode: `POLICY_STRICT` or `POLICY_TABLE`;
- sparse integer state keys;
- one integer action per key.

An action is:

```text
action = turn * number_of_speeds + speed
```

The observation is produced by `policy_state_key()` in `robot/policy.py`: robot ID,
current directed road, current-road quartile, focus robot road/quartile, and partner road.
It uses graph-relative fractions rather than physical X/Y coordinates, so small mat
measurement errors do not change the table format.

A future laptop trainer must use that exact observation and action encoding. Its exporter
then changes only `robot/policy_table.py`; run `python robot/build.py` and paste the new
`robot/build/cop.py` and `robot/build/robber.py` into MakeCode. The base build does not
change.

The table is not trusted with low-level control. Missing entries, illegal turns, and roads
closed by safety logic fall back to the strict rules. Line following, sensor-based turn
completion, wheel-speed odometry, radio position updates, bank launch, stop-sign handling,
gap keeping, obstacle avoidance, and capture remain unchanged.

If a future experiment changes the observation fields or action meanings—not merely the
learned values—then `policy.py` and the trainer must change together. That is an interface
change, not a table replacement.
