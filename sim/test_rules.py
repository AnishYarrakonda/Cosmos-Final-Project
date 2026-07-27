"""Behavioural gate for robot/rules.py and the demo it drives.

These are the checks that would have caught the bugs this rebuild actually hit,
written as tests so they cannot come back:

  * a captured robber is SOLID -- the pass-through bug
  * a cop stuck behind one recovers instead of dying against it
  * a robot that stops broadcasting is dropped, not chased as a ghost
  * capture needs BOTH cops, and needs them for longer than one packet
  * a cop can close on an equal-speed evader running laps -- the stern chase
  * the robbers really are off the road during patrol
  * geodesic() agrees with the simulator's independent implementation

    python3 -m sim.test_rules
"""

import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if __package__ in (None, ""):
    sys.path.insert(0, _ROOT)
sys.path.insert(0, os.path.join(_ROOT, "robot"))

import random                                      # noqa: E402

import rules                                       # noqa: E402
from sim import config, mat                        # noqa: E402
from sim.env import Demo, COPS, ROBBERS, N_AGENTS  # noqa: E402
from sim import visualize                          # noqa: E402  -- pose maths only

FAILURES = []


def check(label, ok, detail=""):
    print("  %-62s %s%s" % (label, "PASS" if ok else "FAIL",
                            "" if ok else "   " + detail))
    if not ok:
        FAILURES.append(label)
    return ok


# --------------------------------------------------------------------------
# GEOMETRY -- rules.py against sim/mat.py, which was written independently
# --------------------------------------------------------------------------

def test_geodesic_matches_mat():
    """Two implementations, one from tables and one from the graph. If they
    disagree, the number the sim reports is not the number the robot computes."""
    rng = random.Random(config.SEED)
    worst = 0.0
    worst_at = None
    for _ in range(4000):
        de_a = rng.randrange(mat.N_DIRECTED)
        de_b = rng.randrange(mat.N_DIRECTED)
        fa = rng.random()
        fb = rng.random()
        want = mat.geodesic_distance(mat.pose_from_de(de_a, fa),
                                     mat.pose_from_de(de_b, fb))
        got = rules.geodesic(de_a, fa, de_b, fb)
        d = abs(want - got)
        if d > worst:
            worst = d
            worst_at = (de_a, round(fa, 3), de_b, round(fb, 3), want, got)
    check("rules.geodesic matches mat.geodesic_distance (4000 pairs)",
          worst < 1e-9, "worst %.2e at %r" % (worst, worst_at))


def test_tables_match_topology():
    bad = []
    for de in range(mat.N_DIRECTED):
        if abs(rules.DE_LEN[de] - mat.de_length(de)) > 1e-9:
            bad.append("DE_LEN[%d]" % de)
        if rules.DE_TAIL[de] != mat.de_tail(de):
            bad.append("DE_TAIL[%d]" % de)
        if rules.DE_HEAD[de] != mat.de_head(de):
            bad.append("DE_HEAD[%d]" % de)
        for t in range(mat.N_TURNS):
            if rules.TRANSITION_FLAT[de * 4 + t] != mat.TRANSITION[de][t]:
                bad.append("TRANSITION[%d][%d]" % (de, t))
    check("generated tables match the topology (run gen_rules if not)",
          not bad, str(bad[:4]))


def test_patrol_route_is_a_closed_loop():
    """A patrol that does not come back to where it started is not a patrol."""
    for start in (rules.COP_1_START_DE, rules.COP_2_START_DE):
        de = start
        seen = []
        for _ in range(12):
            seen.append(de)
            de = rules.turn_result(de, rules.PATROL_TURN[de])
            if de == start:
                break
        check("patrol from de %d returns to its start (%d roads)" % (start, len(seen)),
              de == start, "wandered to %d via %r" % (de, seen))


# --------------------------------------------------------------------------
# BODIES
# --------------------------------------------------------------------------

def test_captured_robber_is_solid():
    """The pass-through bug, as a test.

    A cop drives at a stationary captured robber for 40 simulated seconds. It
    must never end up on the far side of it. The original failure took 7.4 s,
    so the window here is generous by a factor of five.
    """
    d = Demo(seed=0, jitter=False)
    d.phase = rules.PHASE_PURSUIT
    for r in ROBBERS:
        d.on_track[r] = True

    cop = rules.ID_COP_1
    corpse = rules.ID_ROB_1
    edge = 0                       # N->E arc
    d.de[cop] = edge
    d.s[cop] = 2.0
    d.de[corpse] = edge
    d.s[corpse] = 14.0
    d.active[corpse] = False
    d.v[corpse] = 0.0
    # Park the other two well away so nothing else interferes.
    d.de[rules.ID_COP_2] = 4
    d.s[rules.ID_COP_2] = 5.0
    d.de[rules.ID_ROB_2] = 6
    d.s[rules.ID_ROB_2] = 5.0

    corpse_s0 = d.s[corpse]
    passed = False
    moved = 0.0
    for _ in range(int(40.0 * config.DECISION_HZ)):
        # Hold the cop pointed at the corpse whatever the rules would prefer.
        d.target_v[cop] = rules.SPEEDS[rules.SPD_FAST]
        d._integrate()
        if d.de[cop] == edge and d.s[cop] > d.s[corpse] + 0.5:
            passed = True
            break
        if d.de[cop] != edge:
            break               # it rerouted away; that is allowed, not a pass-through
        moved = max(moved, abs(d.s[corpse] - corpse_s0))
    check("a cop never drives through a captured robber (40 s)", not passed,
          "cop reached s=%.1f past corpse at %.1f" % (d.s[cop], d.s[corpse]))
    check("a captured robber is never shoved along the road", moved < 0.01,
          "corpse moved %.3f in" % moved)


def test_nothing_ever_teleports():
    """No robot may move further in one decision than it could have driven.

    The blunt version of "a captured robber is solid", and it catches what the
    targeted test could not. `_push_back` used to separate two bodies by reducing
    s -- backwards along the yielder's OWN direction of travel -- which is away
    from the obstacle only while the obstacle is ahead. After a U-turn it points
    straight at it, every shove closes the gap, and every smaller gap makes the
    next shove bigger: a cop stopped against a corpse turned round, was carried
    ten inches THROUGH the body in a single decision with its speed pinned at
    zero, sat blocked on the far side, turned round again, and came back. Four
    seconds a cycle, for the rest of the episode.

    The old test only ever drove the cop forwards, so it never saw it. This one
    watches every agent in every decision of a full run and compares the distance
    it actually moved along the road against the distance the fastest commandable
    speed allows. There is no direction in that comparison, which is the point.
    """
    budget = config.V_FAST * config.TAU + 1e-6
    worst = 0.0
    worst_at = None
    for seed in (88, 20260765, 3, 41):
        d = Demo(seed=seed)
        prev = [None] * N_AGENTS
        while not d.done():
            d.step()
            for i in range(N_AGENTS):
                edge = rules.DE_EDGE[d.de[i]]
                coord = rules.edge_coord(d.de[i], d.frac(i))
                if prev[i] is not None and prev[i][0] == edge:
                    moved = abs(coord - prev[i][1])
                    if moved > worst:
                        worst = moved
                        worst_at = (seed, i, round(d.t, 1))
                prev[i] = (edge, coord)
    check("no robot moves further in one decision than it can drive",
          worst <= budget,
          "%.2f in moved at %r, budget %.2f in" % (worst, worst_at, budget))
    print("      -> largest single-decision move %.2f in (one decision at V_FAST is %.2f)"
          % (worst, budget))

    # And the specific shape of it: a cop that gives up on a blocked road must
    # end up on the side it came from, not the far one.
    d = Demo(seed=0, jitter=False)
    d.phase = rules.PHASE_PURSUIT
    for r in ROBBERS:
        d.on_track[r] = True
    cop, corpse = rules.ID_COP_1, rules.ID_ROB_1
    d.de[cop] = 7                       # N->W
    d.s[cop] = 10.0
    d.de[corpse] = 6                    # W->N, i.e. the same road the other way
    d.s[corpse] = rules.DE_LEN[6] - 10.0 - config.COLLISION_DIST
    d.active[corpse] = False
    d.de[rules.ID_COP_2] = 4
    d.s[rules.ID_COP_2] = 5.0
    d.de[rules.ID_ROB_2] = 2
    d.s[rules.ID_ROB_2] = 10.0

    side0 = rules.edge_coord(d.de[cop], d.frac(cop)) - \
        rules.edge_coord(d.de[corpse], d.frac(corpse))
    crossed = False
    for _ in range(int(12.0 * config.DECISION_HZ)):
        d.step()
        if rules.DE_EDGE[d.de[cop]] != rules.DE_EDGE[d.de[corpse]]:
            break                       # got away down another road, which is the point
        side = rules.edge_coord(d.de[cop], d.frac(cop)) - \
            rules.edge_coord(d.de[corpse], d.frac(corpse))
        if side * side0 < 0.0:
            crossed = True
            break
    check("a cop that gives up on a blocked road stays on its own side of the body",
          not crossed, "it ended up on the far side of the corpse")


def test_blocked_cop_recovers():
    """Acceptance criterion: a cop blocked by a corpse must get moving again.

    This is the failure mode that most threatens the live demo -- the second
    chase never starting because a cop is parked nose-to-nose with the first
    robber it caught.
    """
    d = Demo(seed=0, jitter=False)
    d.phase = rules.PHASE_PURSUIT
    for r in ROBBERS:
        d.on_track[r] = True
    cop = rules.ID_COP_1
    corpse = rules.ID_ROB_1
    d.de[cop] = 0
    d.s[cop] = 8.0
    d.de[corpse] = 0
    d.s[corpse] = 12.0
    d.active[corpse] = False
    d.de[rules.ID_COP_2] = 4
    d.s[rules.ID_COP_2] = 5.0
    d.de[rules.ID_ROB_2] = 6
    d.s[rules.ID_ROB_2] = 10.0

    start_edge = rules.DE_EDGE[d.de[cop]]
    freed_at = None
    limit = config.BLOCKED_UTURN_S + 3.0
    for k in range(int(limit * config.DECISION_HZ)):
        d.step()
        if rules.DE_EDGE[d.de[cop]] != start_edge or d.v[cop] > 1.0:
            freed_at = k / config.DECISION_HZ
            break
    check("a cop blocked by a corpse is moving again within %.0f s" % limit,
          freed_at is not None, "still stuck after %.0f s" % limit)
    if freed_at is not None:
        print("      -> recovered after %.1f s (U-turn threshold is %.1f s)"
              % (freed_at, config.BLOCKED_UTURN_S))


# --------------------------------------------------------------------------
# RADIO
# --------------------------------------------------------------------------

def test_silent_robot_is_dropped():
    """Acceptance criterion: a unit that stops broadcasting must leave the
    world model, or the cops converge forever on a robber that is not there."""
    d = Demo(seed=1, jitter=False)
    d.phase = rules.PHASE_PURSUIT
    for r in ROBBERS:
        d.on_track[r] = True
    d.step()
    victim = rules.ID_ROB_1
    _, _, w_ok, _ = d.world()
    check("a robber that is broadcasting is a valid target", w_ok[victim] == 1)

    # Stop hearing from it, and stop the clock advancing its own last_heard.
    dropped_at = None
    for k in range(1, int((config.STALE_S + 2.0) * config.DECISION_HZ)):
        d.decision += 1
        _, _, w_ok, _ = d.world()
        if w_ok[victim] == 0:
            dropped_at = k / config.DECISION_HZ
            break
    check("a silent robber is dropped within STALE_S (%.1f s)" % config.STALE_S,
          dropped_at is not None and dropped_at <= config.STALE_S + config.TAU,
          "dropped at %r" % dropped_at)

    # ...and once dropped, nobody is chasing it.
    w_de, w_frac, w_ok, w_dead = d.world()
    w_ok[victim] = 0
    w_ok[rules.ID_ROB_2] = 0
    check("with no live robber, choose_target returns 'nobody'",
          rules.choose_target(w_de, w_frac, w_ok) == -1)


# --------------------------------------------------------------------------
# CAPTURE
# --------------------------------------------------------------------------

def _place(d, i, de, s):
    d.de[i] = de
    d.s[i] = s


def test_capture_needs_both_cops_and_a_hold():
    d = Demo(seed=0, jitter=False)
    d.phase = rules.PHASE_PURSUIT
    for r in ROBBERS:
        d.on_track[r] = True
    r = rules.ID_ROB_1
    _place(d, r, 0, 14.0)
    _place(d, rules.ID_ROB_2, 4, 14.0)

    # One cop in range, one far away -> no capture, ever.
    _place(d, rules.ID_COP_1, 0, 8.0)
    _place(d, rules.ID_COP_2, 4, 14.0)
    w_de, w_frac, w_ok, w_dead = d.world()
    near = rules.cops_within_radius(w_de, w_frac, w_ok, r)
    check("one cop inside the radius does NOT satisfy the capture test",
          rules.capture_test(w_de, w_frac, w_ok, r) == 0, "%d cops counted" % near)

    # Both cops in range -> the instantaneous test passes.
    _place(d, rules.ID_COP_2, 1, 8.0)
    w_de, w_frac, w_ok, w_dead = d.world()
    check("both cops inside the radius DO satisfy the capture test",
          rules.capture_test(w_de, w_frac, w_ok, r) == 1)

    # But one frame of it is not enough -- the debounce must bite.
    d.hold_count[r] = 0
    d._check_captures()
    survived_one = d.active[r]
    check("a single frame in range does not declare a capture (debounce)",
          survived_one and config.CAPTURE_HOLD_DECISIONS > 1,
          "hold is %d decisions" % config.CAPTURE_HOLD_DECISIONS)

    for _ in range(config.CAPTURE_HOLD_DECISIONS):
        d._check_captures()
    check("held for CAPTURE_HOLD_S, the capture fires", not d.active[r])


def test_capture_radius_clears_the_collision_layer():
    check("capture radius (%.1f in) exceeds COLLISION_DIST (%.2f in)"
          % (rules.CAPTURE_RADIUS_IN, config.COLLISION_DIST),
          rules.CAPTURE_RADIUS_IN > config.COLLISION_DIST,
          "cops would be halted before they could ever satisfy it")


# --------------------------------------------------------------------------
# PURSUIT
# --------------------------------------------------------------------------

def test_interception_closes_a_stern_chase():
    """The reason COP_2_LEAD_IN exists.

    Both teams move at the same speed, so a cop aiming at where the robber IS
    can never close on one running laps -- a failing run measured the gap
    frozen at 26.0 in for two solid minutes. Cop 2 aims AHEAD, which is what
    turns the tail chase into a head-on interception.

    The test asserts the mechanism directly: from a position where the robber
    is ahead on the loop, the lead must change cop 2's chosen road.
    """
    changed = 0
    tested = 0
    for de in range(mat.N_DIRECTED):
        w_de = [de, de, 0, 0]
        w_frac = [0.1, 0.1, 0.5, 0.5]
        w_ok = [1, 1, 1, 0]
        w_dead = [0, 0, 0, 0]
        # Put the robber a third of a lap ahead on the same loop.
        ahead = de
        for _ in range(2):
            ahead = rules.turn_result(ahead, rules.PATROL_TURN[ahead])
        w_de[rules.ID_ROB_1] = ahead
        w_frac[rules.ID_ROB_1] = 0.5
        tested += 1
        rules.COP_2_LEAD_IN = 0.0
        tail = rules.cop_turn(rules.ID_COP_2, w_de, w_frac, w_ok, w_dead, rules.ID_ROB_1,
                              rules.PHASE_PURSUIT, rules.new_bars())
        rules.COP_2_LEAD_IN = config.COP_2_LEAD_IN
        cut = rules.cop_turn(rules.ID_COP_2, w_de, w_frac, w_ok, w_dead, rules.ID_ROB_1,
                             rules.PHASE_PURSUIT, rules.new_bars())
        if tail != cut:
            changed += 1
    check("the interception lead changes cop 2's road somewhere", changed > 0,
          "lead had no effect in any of %d positions" % tested)
    print("      -> lead changes the chosen road in %d/%d start positions"
          % (changed, tested))


def test_signs_obeyed_in_patrol_only():
    """Cops brake for signs during PATROL; NOBODY cares about one in PURSUIT.

    The phase gate lives in sign_speed_cap (the caller applies its answer), so
    that is what gets swept: every distance band, every phase. Then the
    behavioural half: over a full demo, every signed junction a cop crossed
    during PATROL was preceded by a served stop -- 100% compliance, counted the
    way the graded milestone would count it.
    """
    check("PATROL and PURSUIT are distinct phase codes",
          rules.PHASE_PATROL != rules.PHASE_PURSUIT)

    dists = (0.0, 0.5 * rules.STOP_LINE_IN, rules.STOP_LINE_IN + 0.5,
             rules.STOP_SLOW_IN + 0.5, rules.SIGN_VIS_IN - 0.5,
             rules.SIGN_VIS_IN + 5.0, rules.BIG)
    patrol_caps = [rules.sign_speed_cap(rules.PHASE_PATROL, x) for x in dists]
    check("the approach band exists in PATROL: stop at the line, slow before it",
          patrol_caps[0] == rules.SPD_STOP and patrol_caps[1] == rules.SPD_STOP
          and patrol_caps[2] == rules.SPD_SLOW and patrol_caps[3] == rules.SPD_CRUISE
          and patrol_caps[5] == -1 and patrol_caps[6] == -1,
          "caps %r" % (patrol_caps,))
    for phase in (rules.PHASE_SETUP, rules.PHASE_PURSUIT, rules.PHASE_DONE):
        caps = [rules.sign_speed_cap(phase, x) for x in dists]
        check("no sign cap in phase %d, at any distance" % phase,
              all(c == -1 for c in caps), "caps %r" % (caps,))

    # Behavioural: full compliance during a real patrol.
    d = Demo(seed=11)
    crossings = 0
    served = 0
    prev_lockout = list(d.sign_lockout_until)
    prev_de = list(d.de)
    while not d.done():
        d.step()
        if d.phase != rules.PHASE_PATROL:
            break
        for c in COPS:
            if d.sign_lockout_until[c] != prev_lockout[c]:
                served += 1
                prev_lockout[c] = d.sign_lockout_until[c]
            if d.de[c] != prev_de[c]:
                if rules.SIGN_AT_NODE[rules.DE_HEAD[prev_de[c]]] == 1:
                    crossings += 1
                prev_de[c] = d.de[c]
    check("every signed crossing during patrol was a served stop (%d/%d)"
          % (served, crossings),
          crossings > 4 and served >= crossings,
          "served %d of %d crossings" % (served, crossings))


def test_robbers_hold_until_their_own_breakout():
    d = Demo(seed=2)
    check("robbers start off the track (on the bank building)",
          not d.on_track[rules.ID_ROB_1] and not d.on_track[rules.ID_ROB_2])
    _, _, w_ok, _ = d.world()
    check("an off-track robber is not a targetable robot",
          w_ok[rules.ID_ROB_1] == 0 and w_ok[rules.ID_ROB_2] == 0)

    # Run to the button press. The press ARMS the robbers; it must not launch
    # them -- the launch-on-press was the instant-death failure this replaced.
    while d.phase != rules.PHASE_PURSUIT and not d.done():
        d.step()
        if d.phase != rules.PHASE_PURSUIT:
            assert not d.released[rules.ID_ROB_1] and not d.released[rules.ID_ROB_2]
    check("the press arrives while the robbers are still parked",
          d.t_pursuit is not None
          and not d.on_track[rules.ID_ROB_1] and not d.on_track[rules.ID_ROB_2])

    # Run to the breakout and score the moment THEY chose.
    while d.t_alarm is None and not d.done():
        d.step()
    waited = d.t_alarm - d.t_pursuit
    check("the robbers left within their patience window (waited %.1f s)" % waited,
          0.0 <= waited <= config.BREAKOUT_PATIENCE_S + 1.0,
          "armed at %.1f, left at %.1f" % (d.t_pursuit, d.t_alarm))
    check("released is not the same as on the road (the bank exit takes time)",
          not d.on_track[rules.ID_ROB_1] and not d.on_track[rules.ID_ROB_2])
    check("and the two robbers commit together, on the same decision",
          d.released[rules.ID_ROB_1] and d.released[rules.ID_ROB_2])

    # Timed against the commit, not the press. Lower-bounded hard -- the swing
    # out of the building can never be quicker than the manoeuvre -- and
    # upper-bounded loosely, because a robber whose join spot has a car on it
    # holds at the kerb until the road is clear, which is correct and takes as
    # long as the car takes to pass.
    t_go = d.t_alarm
    while not d.on_track[rules.ID_ROB_1] and not d.done():
        d.step()
    took = d.t - t_go
    check("a robber reaches the line no sooner than BANK_EXIT_MS after committing",
          config.BANK_EXIT_S - 2.0 * config.TAU <= took <= config.BANK_EXIT_S + 6.0,
          "committed %.2f, on the line %.2f (%.2f s; manoeuvre is %.2f s)"
          % (t_go, d.t, took, config.BANK_EXIT_S))

    # And the turns are not free. A patrol lap crosses four junctions and each
    # one costs a settle and the acceleration back up to cruise; a lap timed
    # against the free-running perimeter alone would be about 1.6 s optimistic.
    roll = config.OUTER_PERIMETER / config.V_CRUISE
    check("a lap is charged for its four crossings",
          config.NOMINAL_LAP_S > roll + 4.0 * config.JUNCTION_BRAKE_S,
          "lap %.2f s vs %.2f s of pure rolling" % (config.NOMINAL_LAP_S, roll))


def test_breakout_gate_properties():
    """The gate itself, on hand-built worlds. The named regression is the 9-in
    moment: the old release fired with a patrol car ~9 in from the bank and the
    first robber out was arrested within seconds, every run."""
    def world(cop1_de, cop1_frac, cop2_de, cop2_frac):
        w_de = [cop1_de, cop2_de, rules.BANK_DE, rules.BANK_DE]
        w_frac = [cop1_frac, cop2_frac, rules.BANK_FRAC, rules.BANK_FRAC]
        w_ok = [1, 1, 0, 0]
        return w_de, w_frac, w_ok

    # THE 9-INCH REGRESSION. Oncoming patrol cars close on BOTH sides of the
    # bank -- one 9 in up the road one way, one 15 in the other -- so every
    # exit is a fraction of BREAKOUT_CLEAR_IN of usable road and then a police
    # car. This is the moment the old instant launch died in, and the gate
    # must refuse it.
    L = rules.DE_LEN[rules.BANK_DE]
    threat_a_frac = 1.0 - (rules.BANK_FRAC + 9.0 / L)   # oncoming, 9 in ahead
    threat_b_frac = rules.BANK_FRAC - 15.0 / L          # oncoming the other way
    w_de, w_frac, w_ok = world(rules.DE_REVERSE[rules.BANK_DE], threat_a_frac,
                               rules.BANK_DE, threat_b_frac)
    check("REGRESSION: oncoming cars both ways refuse the breakout",
          rules.robber_breakout_clear(w_de, w_frac, w_ok) == 0,
          "clear=%.1f in" % rules.bank_exit_clear_in(w_de, w_frac, w_ok))

    # One side threatened, the other genuinely open: GO, that way. Waiting out
    # a car you can simply drive away from is not caution, it is a stall.
    w_de, w_frac, w_ok = world(rules.DE_REVERSE[rules.BANK_DE], threat_a_frac, 7, 0.5)
    check("one open direction is enough to leave",
          rules.robber_breakout_clear(w_de, w_frac, w_ok) == 1,
          "clear=%.1f in" % rules.bank_exit_clear_in(w_de, w_frac, w_ok))

    # Both cops far away on the opposite side: plainly clear.
    w_de, w_frac, w_ok = world(6, 0.5, 7, 0.5)
    check("cops on the far side of the mat read as clear",
          rules.robber_breakout_clear(w_de, w_frac, w_ok) == 1,
          "clear=%.1f in" % rules.bank_exit_clear_in(w_de, w_frac, w_ok))

    # Streak hysteresis: one clear frame is one packet, not a gap in traffic.
    check("a single clear decision does not fire the breakout",
          rules.robber_breakout(1, 0) == 0)
    check("BREAKOUT_STREAK consecutive clears does",
          rules.robber_breakout(rules.BREAKOUT_STREAK, 0) == 1)
    check("patience always fires eventually",
          rules.robber_breakout(0, rules.BREAKOUT_PATIENCE_MS) == 1)

    # The gate asks about the BANK, not about any robber: same inputs, same
    # answer, which is what makes the pair leave together.
    a = rules.robber_breakout_clear(w_de, w_frac, w_ok)
    b = rules.robber_breakout_clear(w_de, w_frac, w_ok)
    check("identical worlds give identical answers for both robbers", a == b)


def test_right_of_way_arbitration():
    """First to stop goes first, tokens over the radio, ties to the lower id."""
    # Two cops at lines feeding the HUB from opposite spokes.
    de_a = -1
    de_b = -1
    for de in range(mat.N_DIRECTED):
        if rules.DE_HEAD[de] == rules.NODE_HUB:
            if de_a == -1:
                de_a = de
            elif rules.DE_EDGE[de] != rules.DE_EDGE[de_a]:
                de_b = de
                break
    line_frac_a = 1.0 - (rules.STOP_LINE_IN - 0.5) / rules.DE_LEN[de_a]
    line_frac_b = 1.0 - (rules.STOP_LINE_IN - 0.5) / rules.DE_LEN[de_b]

    def world(wait_a, wait_b):
        w_de = [de_a, de_b, 0, 0]
        w_frac = [line_frac_a, line_frac_b, 0.5, 0.5]
        w_ok = [1, 1, 0, 0]
        w_wait = [wait_a, wait_b, 0, 0]
        return w_de, w_frac, w_ok, w_wait

    #: A held_ms consistent with broadcasting token t: mid-way through the
    #: t-th token step, and past the mandatory hold for the comparison cases.
    def held_for(tok):
        return max(rules.STOP_HOLD_MS + 100, tok * rules.WAIT_TOK_MS + 100)

    w_de, w_frac, w_ok, w_wait = world(6, 8)
    check("the mandatory stop holds everyone, whatever the tokens",
          rules.right_of_way_hold(0, w_de, w_frac, w_ok, w_wait, 100) == 1)
    check("the robot that has waited longer goes",
          rules.right_of_way_hold(1, w_de, w_frac, w_ok, w_wait, held_for(8)) == 0)
    check("...and the one that has waited less holds",
          rules.right_of_way_hold(0, w_de, w_frac, w_ok, w_wait, held_for(6)) == 1)

    w_de, w_frac, w_ok, w_wait = world(7, 7)
    check("a tie breaks to the lower id: cop 1 goes",
          rules.right_of_way_hold(0, w_de, w_frac, w_ok, w_wait, held_for(7)) == 0)
    check("...and cop 2 waits",
          rules.right_of_way_hold(1, w_de, w_frac, w_ok, w_wait, held_for(7)) == 1)

    # A rival actually CROSSING (in the box, token 0) outranks every token.
    w_de, w_frac, w_ok, w_wait = world(9, 0)
    w_de[1] = rules.DE_REVERSE[de_b]      # crossing: just left the hub
    w_frac[1] = 0.05
    w_wait[1] = 0
    check("a rival crossing the junction holds even the longest waiter",
          rules.right_of_way_hold(0, w_de, w_frac, w_ok, w_wait, held_for(9)) == 1)

    # ...but a rival merely QUEUED at its own line (token > 0, inside the box
    # because the line IS the box edge) must NOT read as an occupant -- that
    # reading deadlocked every four-way meet, both cops holding for each other
    # until the pursuit button rescued them.
    w_de, w_frac, w_ok, w_wait = world(9, 3)
    check("a queued rival does not read as an occupant",
          rules.right_of_way_hold(0, w_de, w_frac, w_ok, w_wait, held_for(9)) == 0)

    # A silent rival cannot park anybody.
    w_de, w_frac, w_ok, w_wait = world(0, 9)
    w_ok[1] = 0
    check("a silent rival is not waited on",
          rules.right_of_way_hold(0, w_de, w_frac, w_ok, w_wait, held_for(0)) == 0)

    # Bounded progress: for every consistent pair of broadcast tokens with both
    # stops served and nobody in transit, exactly ONE of the two goes. Tokens
    # below wait_token(STOP_HOLD_MS) cannot coexist with a served stop, so the
    # sweep starts there.
    floor = rules.wait_token(rules.STOP_HOLD_MS)
    stuck = []
    both_go = []
    for ta in range(floor, 10):
        for tb in range(floor, 10):
            w_de, w_frac, w_ok, w_wait = world(ta, tb)
            ga = rules.right_of_way_hold(0, w_de, w_frac, w_ok, w_wait, held_for(ta))
            gb = rules.right_of_way_hold(1, w_de, w_frac, w_ok, w_wait, held_for(tb))
            if ga == 1 and gb == 1:
                stuck.append((ta, tb))
            if ga == 0 and gb == 0:
                both_go.append((ta, tb))
    check("no token pair deadlocks (both holding)", not stuck, str(stuck[:4]))
    check("no token pair lets both cross at once", not both_go, str(both_go[:4]))


def test_gap_keeping():
    """Patrol spacing: the follower yields, a silent partner casts no cap, and
    a head-on never produces a double STOP."""
    # Same road, same direction, cop 2 tailing cop 1 within the hold band.
    de = 0
    L = rules.DE_LEN[de]
    w_de = [de, de, 0, 0]
    w_frac = [0.7, 0.7 - (rules.GAP_HOLD_IN - 1.0) / L, 0, 0]
    w_ok = [1, 1, 0, 0]
    check("the follower STOPs inside GAP_HOLD_IN",
          rules.cop_gap_speed_cap(rules.ID_COP_2, w_de, w_frac, w_ok) == rules.SPD_STOP)
    check("the leader is not capped by somebody behind it",
          rules.cop_gap_speed_cap(rules.ID_COP_1, w_de, w_frac, w_ok) == -1)

    w_frac[1] = 0.7 - (rules.GAP_SLOW_IN - 1.0) / L
    check("the follower SLOWs inside GAP_SLOW_IN",
          rules.cop_gap_speed_cap(rules.ID_COP_2, w_de, w_frac, w_ok) == rules.SPD_SLOW)

    # Head-on: cop 2 coming the other way down the same road, close. Neither
    # side may STOP -- a double stop mid-road has nothing to un-park it.
    w_de[1] = rules.DE_REVERSE[de]
    w_frac[0] = 0.5
    w_frac[1] = 1.0 - (0.5 + (rules.GAP_HOLD_IN + 2.0) / L)
    cap_1 = rules.cop_gap_speed_cap(rules.ID_COP_1, w_de, w_frac, w_ok)
    cap_2 = rules.cop_gap_speed_cap(rules.ID_COP_2, w_de, w_frac, w_ok)
    check("a head-on meeting never double-STOPs",
          not (cap_1 == rules.SPD_STOP and cap_2 == rules.SPD_STOP),
          "caps %d/%d" % (cap_1, cap_2))

    w_ok[0] = 0
    check("a silent partner casts no cap at all",
          rules.cop_gap_speed_cap(rules.ID_COP_2, w_de, w_frac, w_ok) == -1)


def test_patrol_plan():
    """Laps alternate with circuits, spokes rotate, per-cop state is isolated,
    and the every-decision-call guard holds (the sim asks 5x per second; the
    robot asks once per junction; both must see the same plan)."""
    rules.patrol_plan_reset()
    w_ok = [1, 1, 0, 0]
    bars = rules.new_bars()

    def drive(me, start_de, junctions):
        """Walk the plan junction by junction; returns the roads entered."""
        de = start_de
        seen = []
        other = 1 - me
        for _ in range(junctions):
            w_de = [0, 0, 0, 0]
            w_frac = [0.0, 0.0, 0.5, 0.5]
            w_de[me] = de
            w_frac[me] = 0.9
            w_de[other] = 6           # parked far away, not occupying exits
            w_frac[other] = 0.5
            t = rules.patrol_plan_turn(me, w_de, w_frac, w_ok, bars)
            out = rules.turn_result(de, t)
            if out == -1:
                return seen, False
            de = out
            seen.append(de)
        return seen, True

    seen, legal = drive(0, rules.COP_1_START_DE, 40)
    check("every patrol-plan turn is legal over 40 junctions", legal)
    hub_entries = [de for de in seen if rules.DE_HEAD[de] == rules.NODE_HUB]
    check("the plan alternates laps with circuits (%d hub visits in 40)"
          % len(hub_entries),
          2 <= len(hub_entries) <= 10, "entries %r" % hub_entries)
    check("hub approaches vary across circuits (left/right too, not one spoke)",
          len(set(rules.DE_EDGE[de] for de in hub_entries)) >= 2,
          "always entered via %r" % hub_entries[:1])
    exits = [de for de in seen if rules.DE_TAIL[de] == rules.NODE_HUB]
    check("hub exits vary across circuits",
          len(set(rules.DE_EDGE[de] for de in exits)) >= 2,
          "always left via %r" % exits[:1])
    rejoins = 0
    for k in range(1, len(seen)):
        if rules.DE_TAIL[seen[k - 1]] == rules.NODE_HUB:
            if rules.DE_HEAD[seen[k]] != rules.NODE_HUB \
                    and rules.DE_TAIL[seen[k]] != rules.NODE_HUB:
                rejoins += 1
                if rules.DE_DIR[seen[k]] != 0:
                    check("every rejoin is clockwise", False,
                          "rejoined against the flow onto de %d" % seen[k])
                    break
    else:
        check("every rejoin is clockwise (%d rejoins)" % rejoins, rejoins >= 1)

    # Per-cop isolation: driving cop 2 must not disturb cop 1's counters.
    rules.patrol_plan_reset()
    before = (rules.PP_MODE[0], rules.PP_COUNT[0], rules.PP_ROT[0])
    drive(1, rules.COP_2_START_DE, 12)
    after = (rules.PP_MODE[0], rules.PP_COUNT[0], rules.PP_ROT[0])
    check("cop 2's driving leaves cop 1's plan state untouched", before == after,
          "%r -> %r" % (before, after))

    # The every-decision guard: asking five times about the same road advances
    # nothing -- exactly what the simulator does between junctions.
    rules.patrol_plan_reset()
    w_de = [rules.COP_1_START_DE, 6, 0, 0]
    w_frac = [0.5, 0.5, 0.5, 0.5]
    rules.patrol_plan_turn(0, w_de, w_frac, w_ok, bars)
    count_once = rules.PP_COUNT[0]
    for _ in range(5):
        rules.patrol_plan_turn(0, w_de, w_frac, w_ok, bars)
    check("repeated calls on the same road advance nothing",
          rules.PP_COUNT[0] == count_once,
          "count %d -> %d" % (count_once, rules.PP_COUNT[0]))
    rules.patrol_plan_reset()


def test_four_way_stop_meet():
    """The four-way stop, live during patrol: both cops at their lines, one
    crosses while the other holds, they leave by different roads, and nobody is
    ever moving through the crossing at the same time as the other.

    Each of these has been a real bug. Driving straight through put the two of
    them nose to nose on the spoke the other was waiting on; the synchronised
    circuits exist precisely so this transaction happens live in every show.
    """
    d = Demo(seed=5, jitter=False)
    saw_both_at_line = False
    saw_one_waiting = False
    conflict_frames = 0
    meet_exits = []
    was_at_hub_line = [False, False]
    while d.phase == rules.PHASE_PATROL and not d.done():
        d.step()
        w_de, w_frac, w_ok, w_dead = d.world()
        at = [1 if (rules.at_sign_line(w_de[c], w_frac[c]) == 1
                    and rules.DE_HEAD[w_de[c]] == rules.NODE_HUB) else 0
              for c in COPS]
        moving = [d.v[c] > config.BLOCKED_SPEED_IN_S for c in COPS]
        if at[0] == 1 and at[1] == 1:
            saw_both_at_line = True
        if at[0] + at[1] >= 1 and moving.count(True) == 1:
            saw_one_waiting = True
        # Two cops both MOVING inside the hub's box at NEAR-CONTACT range is
        # the failure. The wait-token protocol has a documented one-token race
        # window where both may briefly believe they win; what must never
        # happen is the pair actually meeting in the crossing -- the contact
        # layer is the backstop, so the bar is the collision distance.
        boxes = [rules.in_node_box(rules.NODE_HUB, w_de[c], w_frac[c]) for c in COPS]
        if all(boxes) and all(moving) \
                and d._body_gap(COPS[0], COPS[1]) < config.COLLISION_DIST + 0.2:
            conflict_frames += 1
        # Record each cop's exit road from a meet: the road it holds when it
        # leaves the hub after having queued at the line.
        for k, c in enumerate(COPS):
            if at[k] == 1:
                was_at_hub_line[k] = True
            if was_at_hub_line[k] and rules.DE_TAIL[d.de[c]] == rules.NODE_HUB:
                meet_exits.append((k, rules.DE_EDGE[d.de[c]]))
                was_at_hub_line[k] = False

    check("both cops queued at the four-way stop together, live, mid-patrol",
          saw_both_at_line)
    check("one cop crossed while the other held", saw_one_waiting)
    check("the pair never both moved through the crossing (%d conflict frames)"
          % conflict_frames, conflict_frames == 0)
    # At a meet the second cop out must not follow the first out of the same
    # road -- the occupied-exit skip in the rotation is what enforces it.
    pairs = {}
    for k, edge in meet_exits:
        pairs.setdefault(k, []).append(edge)
    if len(pairs) == 2 and pairs[0] and pairs[1]:
        check("the two cops left their meet by different roads",
              pairs[0][0] != pairs[1][0],
              "both left via edge %d" % pairs[0][0])


def test_no_capture_before_the_button():
    """A robber near a patrol car during the show's quiet half is a near miss.
    The base only arbitrates captures once the pursuit has been called."""
    bad = 0
    for seed in range(12):
        d = Demo(seed=seed)
        while not d.done():
            d.step()
            if d.phase != rules.PHASE_PURSUIT:
                if len(d.captures) > 0:
                    bad += 1
                    break
    check("nobody is captured before the pursuit broadcast", bad == 0,
          "%d run(s) declared a capture during PATROL" % bad)


def test_turns_cost_time_and_the_nose_moves():
    """Turning is a manoeuvre, not a table lookup.

    The simulator used to teleport a robot round every corner: arrive at full
    speed, reappear on the next road facing the new way. Everything the project
    measures -- lap time, whether an interception closes, how long a reroute
    costs -- was optimistic by roughly half a second per turn, on a chase that
    turns constantly. Four things have to hold, and each was false before.
    """
    d = Demo(seed=7)
    turning_frames = 0
    max_speed_while_turning = 0.0
    swept = []
    seen_deg = []

    prev = None
    while not d.done() and d.t < 60.0:
        d.step()
        d.record_frame()
        f = d.frames[-1]
        for i in range(len(f["man"])):
            if f["man"][i] == 1:
                turning_frames += 1
                if d.v[i] > max_speed_while_turning:
                    max_speed_while_turning = d.v[i]
                if f["man_deg"][i] not in swept:
                    swept.append(f["man_deg"][i])
        # Heading of cop 1, so the sweep can be checked against the geometry.
        seen_deg.append(visualize.agent_pose(f, rules.ID_COP_1)[2])
        prev = f

    check("robots are seen mid-turn at all", turning_frames > 0,
          "no frame caught a robot pivoting in %d decisions" % d.decision)
    check("a pivoting robot is not also driving", max_speed_while_turning == 0.0,
          "top speed while pivoting was %.3f in/s" % max_speed_while_turning)
    check("every sweep is a quarter turn, a half turn, or a straight settle",
          all(abs(s) < 1e-6 or abs(abs(s) - 90.0) < 1e-6
              or abs(abs(s) - 180.0) < 1e-6 for s in swept),
          "swept angles seen: %s" % swept)

    # The whole point of the manoeuvre state, and the thing that was actually
    # missing from the drawing: between two consecutive frames a turning robot's
    # heading changes by SOME intermediate amount, not by the whole 90 at once.
    partials = 0
    for k in range(1, len(seen_deg)):
        step = abs(visualize.wrap180(seen_deg[k] - seen_deg[k - 1]))
        if 1.0 < step < 80.0:
            partials += 1
    check("a turn is drawn as a sweep, not as a snap", partials > 0,
          "cop 1's heading never took an intermediate value through a turn")

    # And the cost lands where it should: env.pivot_s is what the vehicle spent
    # standing still, so it has to match the pivots it actually performed.
    r = Demo(seed=7).run()
    expect = (r["pivots"] * config.JUNCTION_BRAKE_S
              + 90.0 * config.PIVOT_S_PER_DEG * r["pivots"])
    check("time charged for turning is at least settle + a quarter turn each",
          r["pivots"] > 0 and r["pivot_s"] >= expect - 1e-6,
          "%d pivots, %.2f s charged, %.2f s is the floor"
          % (r["pivots"], r["pivot_s"], expect))


def test_robbers_react_to_the_cops():
    """The getaway, as four separate claims. Each was false at some point.

    The robbers are not scenery: every road they pick is scored against where
    the cops are, from their own position, in their own direction of travel.
    """
    n = 60
    together = 0
    split = 0
    ran_at_a_cop = 0
    runs = 0
    for s in range(n):
        d = Demo(seed=s)
        released_at = {}
        joined = set()
        first_turn = {}
        while not d.done():
            d.step()
            for r in ROBBERS:
                if d.released[r] and r not in released_at:
                    released_at[r] = d.decision
                if d.on_track[r] and r not in joined:
                    # The instant its wheels touch the line -- not the instant it
                    # was released, which is a second and a half earlier and says
                    # nothing about the road it is joining.
                    joined.add(r)
                    for other in range(N_AGENTS):
                        # LIVE traffic only: joining beside the wreck of a
                        # partner that died at the bank is deliberate -- the
                        # kerb must not wait forever on a body that will never
                        # move; the blocked-lane reroute takes it from there.
                        if other == r or not d.on_track[other] or not d.active[other]:
                            continue
                        if rules.geodesic(d.de[r], d.frac(r), d.de[other],
                                          d.frac(other)) < config.COLLISION_DIST:
                            ran_at_a_cop += 1
                if d.on_track[r] and r not in first_turn:
                    if rules.DE_EDGE[d.de[r]] != rules.DE_EDGE[rules.BANK_DE]:
                        first_turn[r] = rules.road_touches_hub(d.de[r])
        runs += 1
        if len(released_at) == 2:
            if released_at[rules.ID_ROB_1] == released_at[rules.ID_ROB_2]:
                together += 1
        if first_turn.get(rules.ID_ROB_1, 0) == 1:
            if first_turn.get(rules.ID_ROB_2, 1) == 0:
                split += 1

    check("both robbers leave the bank on the same decision", together == runs,
          "%d of %d runs staggered them" % (runs - together, runs))
    check("no robber ever joins the line nose-to-nose with a cop",
          ran_at_a_cop == 0,
          "%d robbers pulled out with a cop inside a body length" % ran_at_a_cop)
    # A floor, not a target. The split only happens when the spoke is genuinely
    # safe at that moment -- roughly a third of runs -- and forcing it the rest
    # of the time would be forcing a robber into a patrol car, which is the bug
    # this whole section exists to prevent.
    check("they take different junctions out of the bank often enough to show",
          split >= runs // 6,
          "only %d of %d runs split through the intersection" % (split, runs))
    print("      -> %d/%d runs sent ROB_1 through the middle and ROB_2 round the rim"
          % (split, runs))

    # The regression that motivated all of the above.
    #
    # ROBBER_AVOID_IN is a GATE. When no road passes it the robber must fall back
    # to "take the most road there is" and drop every preference. As a large
    # negative score term instead, every candidate carried the same huge penalty,
    # the ranking between them collapsed, and the leftover route preference
    # picked -- measured, a robber cornered with 11, 23 and 18 inches of road
    # available took the eleven, drove into the hub with both cops converging on
    # it, and was arrested 1.6 s later.
    #
    # Forced rather than staged: three roads leave a rim junction and there are
    # only two cops, so no arrangement of them boxes in every exit. Raising the
    # gate above every road is the same condition and tests the branch exactly.
    me = rules.ID_ROB_1
    w_de = [0] * N_AGENTS
    w_frac = [0.0] * N_AGENTS
    w_ok = [1] * N_AGENTS
    w_dead = [0] * N_AGENTS
    w_de[me] = 3                    # S->E, arriving at E
    w_frac[me] = 1.0
    w_de[rules.ID_ROB_2] = 1        # partner on the rim road, so scatter bites
    w_frac[rules.ID_ROB_2] = 0.1
    w_de[rules.ID_COP_1] = 15       # W->C, bearing down on the hub
    w_frac[rules.ID_COP_1] = 0.02
    w_de[rules.ID_COP_2] = 11       # S->C, also bearing down on the hub
    w_frac[rules.ID_COP_2] = 0.64

    rooms = []
    for t in range(rules.N_TURNS):
        out = rules.TRANSITION_FLAT[w_de[me] * rules.N_TURNS + t]
        rooms.append(None if out == -1
                     else rules.nearest_cop_ahead(out, 0.0, w_de, w_frac, w_ok))
    live = [r for r in rooms if r is not None]
    keep = rules.ROBBER_AVOID_IN
    rules.ROBBER_AVOID_IN = max(live) + 10.0        # nothing can pass the gate
    try:
        chosen = rules.robber_turn(me, w_de, w_frac, w_ok, w_dead, rules.PHASE_PURSUIT, rules.new_bars())
    finally:
        rules.ROBBER_AVOID_IN = keep
    # Pass 2 keeps only the U-turn penalty, so score the comparison the same way.
    def score(t):
        if rooms[t] is None:
            return -1e18
        return rooms[t] - (rules.ROBBER_UTURN_PENALTY_IN if t == rules.TURN_UTURN else 0.0)
    roomiest = max(range(rules.N_TURNS), key=score)
    check("cornered, a robber still takes the road with the most room",
          chosen == roomiest,
          "chose turn %d (%.1f in) over turn %d (%.1f in); rooms=%s"
          % (chosen, rooms[chosen] or -1, roomiest, rooms[roomiest] or -1,
             ["-" if r is None else round(r, 1) for r in rooms]))


def test_no_cop_ever_commands_stop():
    """With equal speeds, a stopped cop has left the chase. Sweep the whole
    reachable speed decision space and prove STOP never comes out."""
    bad = 0
    for de in range(mat.N_DIRECTED):
        for tf in (0.0, 0.5, 0.99):
            w_de = [de, (de + 4) % mat.N_DIRECTED, (de + 2) % mat.N_DIRECTED, 0]
            w_frac = [0.3, 0.6, tf, 0.5]
            w_ok = [1, 1, 1, 1]
            w_dead = [0, 0, 0, 0]
            for me in COPS:
                for phase in (rules.PHASE_PATROL, rules.PHASE_PURSUIT):
                    s = rules.cop_speed(me, w_de, w_frac, w_ok, w_dead, rules.ID_ROB_1, phase)
                    if s == rules.SPD_STOP:
                        bad += 1
    check("a cop never commands STOP", bad == 0, "%d states did" % bad)


# --------------------------------------------------------------------------
# END TO END
# --------------------------------------------------------------------------

def test_full_demo_capture_rate():
    n = 200
    both = 0
    firsts = []
    seconds = []
    for s in range(n):
        r = Demo(seed=s).run()
        if r["both"]:
            both += 1
            firsts.append(r["t_first"])
            seconds.append(r["t_second"])
    rate = 100.0 * both / n
    check("both robbers caught in >=95%% of %d demos" % n, rate >= 95.0,
          "%.1f%%" % rate)
    if firsts:
        firsts.sort()
        seconds.sort()
        print("      -> both caught %.1f%%   first %.1fs (median)   second %.1fs   "
              "worst %.1fs" % (rate, firsts[len(firsts) // 2],
                               seconds[len(seconds) // 2], seconds[-1]))


def test_captures_are_sequential():
    """The demo is 'catch one, then the other'. If both fall at the same
    instant the audience sees one event, not two."""
    gaps = []
    for s in range(120):
        r = Demo(seed=s).run()
        if r["both"]:
            gaps.append(r["t_second"] - r["t_first"])
    gaps.sort()
    med = gaps[len(gaps) // 2] if gaps else 0.0
    check("the two captures are visibly separate (median gap >= 3 s)", med >= 3.0,
          "median gap %.1f s" % med)
    print("      -> median %.1f s between the first and second capture" % med)


def main():
    print("Pursuit City rules gate\n")
    print("  config: %s" % config.CONFIG_PATH)
    print("  rules:  robot/rules.py (the file that gets flashed)\n")
    test_tables_match_topology()
    test_geodesic_matches_mat()
    test_patrol_route_is_a_closed_loop()
    print()
    test_captured_robber_is_solid()
    test_nothing_ever_teleports()
    test_blocked_cop_recovers()
    print()
    test_silent_robot_is_dropped()
    print()
    test_capture_needs_both_cops_and_a_hold()
    test_capture_radius_clears_the_collision_layer()
    print()
    test_interception_closes_a_stern_chase()
    test_signs_obeyed_in_patrol_only()
    test_robbers_hold_until_their_own_breakout()
    test_breakout_gate_properties()
    test_turns_cost_time_and_the_nose_moves()
    test_robbers_react_to_the_cops()
    test_no_cop_ever_commands_stop()
    print()
    test_patrol_plan()
    test_right_of_way_arbitration()
    test_gap_keeping()
    test_four_way_stop_meet()
    test_no_capture_before_the_button()
    print()
    test_full_demo_capture_rate()
    test_captures_are_sequential()

    print("\nRESULT: %s" % ("PASS" if not FAILURES else "FAIL"))
    for f in FAILURES:
        print("  failed: %s" % f)
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
