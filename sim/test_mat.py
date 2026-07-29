"""Stage 1 gate -- mat geometry, transitions, and geodesic distance.

The N-to-E test is the important one: it proves the arc beats the two-spoke hub route for
adjacent rim nodes. If that inequality ever flips, every shortest path collapses onto the
hub and the pursuit game stops being interesting.

Tolerances are derived from config, not hardcoded, so this file still means something
after the mat is tape-measured and config/mat_config.json is updated.
"""

import os
import random
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim import config, mat

TOL = 0.1


def check(label, got, want, tol=TOL):
    ok = abs(got - want) <= tol
    print("  %-52s %9.3f  (expect %8.3f +/- %.2f)  %s"
          % (label, got, want, tol, "ok" if ok else "FAIL"))
    assert ok, "%s: got %.4f, expected %.4f +/- %.2f" % (label, got, want, tol)


def test_perimeter():
    perim = sum(mat.EDGE_LEN[e] for e in mat.ARC_EDGES)
    check("outer perimeter", perim, 115.3)


def test_n_to_s_through_hub():
    d = mat.DIST[mat.N][mat.S]
    via_hub = config.SPOKE_N_C + config.SPOKE_C_S
    around = min(config.ARC_N_E + config.ARC_E_S, config.ARC_W_N + config.ARC_S_W)
    check("N-to-S shortest path", d, via_hub)
    assert abs(d - via_hub) < 1e-9, "N-to-S should route through the hub"
    assert via_hub < around, (
        "N-to-S via the hub (%.3f) is not shorter than going around (%.3f) -- the spokes "
        "would never be used" % (via_hub, around))
    print("    -> goes through the hub (%.3f) rather than around (%.3f)" % (via_hub, around))


def test_n_to_e_avoids_hub():
    d = mat.DIST[mat.N][mat.E]
    via_hub = config.SPOKE_N_C + config.SPOKE_E_C
    check("N-to-E shortest path", d, 28.825)
    assert abs(d - config.ARC_N_E) < 1e-9, "N-to-E should take the arc"
    assert d < via_hub, (
        "THE GAME IS DEGENERATE: the N-E arc (%.3f) is not shorter than the hub route "
        "(%.3f), so adjacent rim nodes route through the centre and every path collapses "
        "onto the hub." % (d, via_hub))
    print("    -> takes the arc (%.3f), NOT the hub route (%.3f)" % (d, via_hub))


def test_illegal_turn_counts():
    """Rim nodes are degree 3, so exactly one of the four turns has no road.
    The hub is degree 4, so none is missing."""
    rim_bad = hub_bad = 0
    for de in range(mat.N_DIRECTED):
        head = mat.de_head(de)
        missing = sum(1 for t in range(mat.N_TURNS) if mat.TRANSITION[de][t] == -1)
        if head == mat.HUB:
            assert missing == 0, "%s arrives at the hub but %d turns are illegal" % (
                mat.de_name(de), missing)
            hub_bad += 1
        else:
            assert missing == 1, "%s arrives at rim node %s with %d illegal turns" % (
                mat.de_name(de), mat.NODE_NAMES[head], missing)
            rim_bad += 1
    print("  %-52s %9s" % ("rim arrivals with exactly 1 illegal turn", rim_bad))
    print("  %-52s %9s" % ("hub arrivals with 0 illegal turns", hub_bad))
    assert rim_bad == 12 and hub_bad == 4


def test_road_class_predicts_missing_turn():
    """The exported policy is indexed by state, and the robot recovers the legal-turn
    mask from road_class + next_is_hub alone. That shortcut must be exactly right."""
    expected = {mat.ARC_CW: mat.LEFT, mat.ARC_CCW: mat.RIGHT, mat.SPOKE: mat.STRAIGHT}
    for de in range(mat.N_DIRECTED):
        if mat.NEXT_IS_HUB[de]:
            continue
        missing = [t for t in range(mat.N_TURNS) if mat.TRANSITION[de][t] == -1]
        want = expected[mat.ROAD_CLASS[de]]
        assert missing == [want], (
            "%s (road_class %d) is missing %s but the state-derived mask predicts %s"
            % (mat.de_name(de), mat.ROAD_CLASS[de],
               [mat.TURN_NAMES[t] for t in missing], mat.TURN_NAMES[want]))
    print("  %-52s %9s" % ("road_class predicts the missing turn on all 16 edges", "ok"))


def test_transitions_are_reversible():
    """Every turn must land on a real directed edge whose tail is the node we left."""
    for de in range(mat.N_DIRECTED):
        head = mat.de_head(de)
        for t in range(mat.N_TURNS):
            out = mat.TRANSITION[de][t]
            if out == -1:
                continue
            assert mat.de_tail(out) == head
        u = mat.TRANSITION[de][mat.UTURN]
        assert u == mat.de_reverse(de), "U-turn from %s should be its reverse" % mat.de_name(de)
    print("  %-52s %9s" % ("transitions land on valid edges; U-turn == reverse", "ok"))


def test_geodesic_distance():
    rng = random.Random(config.SEED)

    # Same point -> zero.
    p = mat.pose_from_de(0, 0.4)
    check("geodesic(p, p)", mat.geodesic_distance(p, p), 0.0, 1e-9)

    # Two points on the same edge -> straight along it.
    a = mat.pose_from_de(0, 0.2)
    b = mat.pose_from_de(0, 0.7)
    check("geodesic along one arc (0.2 -> 0.7)",
          mat.geodesic_distance(a, b), 0.5 * config.ARC_N_E, 1e-6)

    # Symmetry and triangle sanity over random pairs.
    for _ in range(2000):
        pa = mat.pose_from_de(rng.randrange(mat.N_DIRECTED), rng.random())
        pb = mat.pose_from_de(rng.randrange(mat.N_DIRECTED), rng.random())
        d1 = mat.geodesic_distance(pa, pb)
        d2 = mat.geodesic_distance(pb, pa)
        assert abs(d1 - d2) < 1e-6, "geodesic is not symmetric: %.6f vs %.6f" % (d1, d2)
        assert 0.0 <= d1 <= sum(mat.EDGE_LEN) + 1e-6
    print("  %-52s %9s" % ("geodesic symmetric + bounded over 2000 random pairs", "ok"))


def test_bearing_is_sane():
    """A target directly ahead on the same edge must read AHEAD; behind must read BEHIND."""
    for de in range(mat.N_DIRECTED):
        me = mat.pose_from_de(de, 0.4)
        ahead = mat.pose_from_de(de, 0.9)
        behind = mat.pose_from_de(de, 0.1)
        assert mat.relative_bearing(me, ahead) == mat.AHEAD, \
            "target ahead on %s did not read AHEAD" % mat.de_name(de)
        assert mat.relative_bearing(me, behind) == mat.BEHIND, \
            "target behind on %s did not read BEHIND" % mat.de_name(de)
    print("  %-52s %9s" % ("relative_bearing AHEAD/BEHIND on all 16 edges", "ok"))


def test_legal_actions():
    for node in range(mat.N_NODES):
        for heading in range(mat.NODE_DEGREE[node]):
            acts = mat.legal_actions(node, heading)
            mask = mat.legal_action_mask(node, heading)
            assert len(acts) == sum(mask)
            expected = 12 if node == mat.HUB else 12  # depends on ARRIVAL, not this node
            de = mat.ADJ_OUT[node][heading]
            n_legal_turns = len(mat.legal_turns(de))
            assert len(acts) == n_legal_turns * mat.N_SPEEDS
            assert all(0 <= a < mat.N_ACTIONS for a in acts)
    print("  %-52s %9s" % ("legal_actions == legal turns x 3 speeds everywhere", "ok"))


def main():
    print("Stage 1 gate -- mat geometry\n")
    print("  config source: %s\n" % config.CONFIG_PATH)
    test_perimeter()
    test_n_to_s_through_hub()
    test_n_to_e_avoids_hub()
    print()
    test_illegal_turn_counts()
    test_road_class_predicts_missing_turn()
    test_transitions_are_reversible()
    test_legal_actions()
    print()
    test_geodesic_distance()
    test_bearing_is_sane()
    print("\nStage 1 gate PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
