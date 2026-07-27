"""Tests for sim.dynamics. Run with:

    python3 -m sim.test_dynamics
    python3 sim/test_dynamics.py
"""

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from sim import config
from sim import dynamics

FAILURES = []


def check(name, cond, detail=""):
    status = "PASS" if cond else "FAIL"
    print("  [%s] %s%s" % (status, name, ("  (%s)" % detail) if detail else ""))
    if not cond:
        FAILURES.append(name)
    assert cond, "%s failed: %s" % (name, detail)


def simulate_time_to_speed(v0, target, max_time=60.0):
    """Step with dynamics.step_scalar until v reaches target (within a hair of
    one substep's worth of acceleration), return elapsed time."""
    v, s = v0, 0.0
    t = 0.0
    eps = 1e-9
    max_steps = int(max_time / config.DT) + 10
    for _ in range(max_steps):
        if abs(v - target) <= eps:
            return t
        v, s = dynamics.step_scalar(v, s, target)
        t += config.DT
        if abs(v - target) <= eps:
            return t
    raise RuntimeError("never reached target speed within max_time")


def simulate_time_to_distance(v0, target, distance, max_time=120.0):
    """Step with dynamics.step_scalar (no crossing) until s >= distance,
    return elapsed time. Also returns the max speed observed."""
    v, s = v0, 0.0
    t = 0.0
    max_v = v0
    max_steps = int(max_time / config.DT) + 10
    for _ in range(max_steps):
        if s >= distance:
            return t, max_v
        v, s = dynamics.step_scalar(v, s, target)
        t += config.DT
        max_v = max(max_v, v)
        if s >= distance:
            return t, max_v
    raise RuntimeError("never reached target distance within max_time")


def main():
    print("Pursuit City dynamics tests")
    print("  DT=%.4f A_MAX=%.1f V_SLOW=%.2f V_CRUISE=%.2f V_FAST=%.2f"
          % (config.DT, config.A_MAX, config.V_SLOW, config.V_CRUISE, config.V_FAST))
    print()

    # 1. From rest with CRUISE target, reaches ~V_CRUISE in ~V_CRUISE/A_MAX seconds.
    expected_1 = config.V_CRUISE / config.A_MAX
    measured_1 = simulate_time_to_speed(0.0, config.V_CRUISE)
    print("1. 0->cruise time: measured %.4f s vs expected %.4f s (tol 0.02)"
          % (measured_1, expected_1))
    check("0->cruise time", abs(measured_1 - expected_1) <= 0.02,
          "measured=%.4f expected=%.4f" % (measured_1, expected_1))

    # 2. Steady-state (already at cruise) covers one arc in ~4.06 s.
    expected_2 = config.ARC_N_E / config.V_CRUISE
    measured_2, max_v_2 = simulate_time_to_distance(config.V_CRUISE, config.V_CRUISE, config.ARC_N_E)
    print("2. arc time @ steady cruise: measured %.4f s vs expected %.4f s (tol 0.15)"
          % (measured_2, expected_2))
    check("arc time steady-state", abs(measured_2 - expected_2) <= 0.15,
          "measured=%.4f expected=%.4f" % (measured_2, expected_2))

    # 2b. From rest, covering one arc should land between 4.1 and 4.3 s.
    measured_2b, _ = simulate_time_to_distance(0.0, config.V_CRUISE, config.ARC_N_E)
    print("2b. arc time from rest: measured %.4f s (expect in [4.1, 4.3])" % measured_2b)
    check("arc time from rest in range", 4.1 <= measured_2b <= 4.3, "measured=%.4f" % measured_2b)

    # 3. A full outer lap at cruise from cruise takes ~16.24 s.
    expected_3 = config.OUTER_PERIMETER / config.V_CRUISE
    measured_3, max_v_3 = simulate_time_to_distance(config.V_CRUISE, config.V_CRUISE, config.OUTER_PERIMETER)
    print("3. lap time @ cruise: measured %.4f s vs expected %.4f s (tol 0.3)"
          % (measured_3, expected_3))
    check("lap time", abs(measured_3 - expected_3) <= 0.3,
          "measured=%.4f expected=%.4f" % (measured_3, expected_3))

    # 4. Speed never exceeds target and never goes negative when target >= 0.
    # General invariant: v is monotonically bounded between its starting value
    # and the target (so an accelerating agent never overshoots the target,
    # and a decelerating agent never undershoots past it) -- and since every
    # v0/target here is >= 0, that bound also guarantees v never goes negative.
    print("4. bounds check (speed never exceeds target, never negative)")
    all_ok = True
    for v0 in (0.0, config.V_SLOW, config.V_CRUISE, config.V_FAST):
        for target in config.SPEEDS:
            lo, hi = min(v0, target), max(v0, target)
            v, s = v0, 0.0
            for _ in range(2000):
                v, s = dynamics.step_scalar(v, s, target)
                if v < lo - 1e-9 or v > hi + 1e-9 or v < -1e-9:
                    all_ok = False
    check("speed bounds respected", all_ok)

    # 5. Deceleration is symmetric: FAST -> SLOW takes (V_FAST - V_SLOW) / A_MAX.
    expected_5 = (config.V_FAST - config.V_SLOW) / config.A_MAX
    measured_5 = simulate_time_to_speed(config.V_FAST, config.V_SLOW)
    print("5. decel FAST->SLOW time: measured %.4f s vs expected %.4f s (tol 0.02)"
          % (measured_5, expected_5))
    check("decel symmetric", abs(measured_5 - expected_5) <= 0.02,
          "measured=%.4f expected=%.4f" % (measured_5, expected_5))

    # Sanity: analytic helpers agree with the constants used above.
    check("time_to_reach_speed matches", abs(dynamics.time_to_reach_speed(0.0, config.V_CRUISE) - expected_1) < 1e-9)
    check("distance_in_time matches arc (approx)",
          abs(dynamics.distance_in_time(config.V_CRUISE, config.V_CRUISE, expected_2) - config.ARC_N_E) < 1e-6)

    print()
    if FAILURES:
        print("RESULT: FAIL (%d failure(s): %s)" % (len(FAILURES), ", ".join(FAILURES)))
        return 1
    print("RESULT: PASS (all checks passed)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
