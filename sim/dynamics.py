"""Part B -- forward-Euler point-mass dynamics for one agent on one edge.

Physics model, exactly:

    dv = clamp(target_speed - v, -A_MAX*dt, +A_MAX*dt)
    v += dv
    s += v*dt
    if s >= edge_length: cross the node using the pending turn

Target speed is held constant between policy decisions (it only changes at a
TAU-second boundary); within a decision period the agent runs SUBSTEPS
substeps of DT each.

SUBSTEP_SOURCE: env.py inlines this exact loop (clamp -> v += dv -> s += v*dt)
in its hot step function for speed, rather than calling step_scalar per
substep. If you touch the order or the clamp bounds here, you MUST make the
identical change in env.py's inlined copy, or training and this module will
silently diverge on the reachable (v, s) trajectory.
"""

from sim import config

# --------------------------------------------------------------------------------------
# CONSTANTS  (all sourced from sim.config -- nothing here is a bare number)
# --------------------------------------------------------------------------------------

DT = config.DT
A_MAX = config.A_MAX
V_SLOW = config.V_SLOW
V_CRUISE = config.V_CRUISE
V_FAST = config.V_FAST
SPEEDS = config.SPEEDS
SUBSTEPS = config.SUBSTEPS
TAU = config.TAU


def step_scalar(v, s, target_speed, dt=DT):
    """One forward-Euler substep. No node crossing. Allocation-free hot path.

    Returns (v_new, s_new). Order matches SUBSTEP_SOURCE: clamp acceleration,
    apply to v, then advance s with the *updated* v (semi-implicit Euler).
    """
    max_dv = A_MAX * dt
    dv = target_speed - v
    if dv > max_dv:
        dv = max_dv
    elif dv < -max_dv:
        dv = -max_dv
    v = v + dv
    s = s + v * dt
    return v, s


def advance(v, s, target_speed, n_substeps, dt):
    """Run n_substeps identical substeps, no node crossing. Returns (v, s)."""
    for _ in range(n_substeps):
        v, s = step_scalar(v, s, target_speed, dt)
    return v, s


def time_to_reach_speed(v0, target):
    """Analytic time (s) for constant-target-speed Euler dynamics to close the
    gap from v0 to target, given the |dv| <= A_MAX*dt clamp. In the
    continuous-time limit this is just |target - v0| / A_MAX."""
    return abs(target - v0) / A_MAX


def distance_in_time(v0, target, t):
    """Analytic distance (in) covered in time t under constant-acceleration
    (A_MAX) approach to `target` followed by cruising at `target`.

    This is the continuous-time closed form -- useful as an expected value to
    compare a discrete substep simulation against (within a small tolerance
    driven by DT).
    """
    if t <= 0.0:
        return 0.0
    t_acc = time_to_reach_speed(v0, target)
    a = A_MAX if target >= v0 else -A_MAX
    if t <= t_acc:
        return v0 * t + 0.5 * a * t * t
    d_acc = v0 * t_acc + 0.5 * a * t_acc * t_acc
    return d_acc + target * (t - t_acc)
