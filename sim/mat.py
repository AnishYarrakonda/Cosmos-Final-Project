"""Part A + Part D2 -- mat topology, transitions, and geodesic distance.

The mat's white lines form an outer rounded-rect loop crossed by a centre cross:

                    N
             .------+------.
            /       |       \\
           |        |        |
        W--+--------C--------+--E
           |        |        |
            \\       |       /
             `------+------'
                    S

    5 nodes:  N E S W on the loop, C the hub
    8 edges:  4 quarter-arcs of the loop, 4 spokes

All lengths come from sim.config (which reads config/mat_config.json). Nothing here
hardcodes a dimension.

Representation
--------------
edge id      0..7
direction    0 = u->v, 1 = v->u
directed edge (de)  = 2*edge + direction,  0..15,  reverse(de) = de ^ 1
pose         (node, heading, frac) where heading indexes ADJ_OUT[node]
             and frac in [0,1) is the fraction travelled along that edge

Turn resolution uses an explicit departure-bearing table rather than straight-line node
vectors: the arcs curve, so the straight line from N to E points south-east and would be
misclassified as STRAIGHT when it is physically a RIGHT turn. Every bearing here is an
exact multiple of 90 degrees, so turn classification is integer arithmetic -- no
floating-point tolerance anywhere in the topology.
"""

import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim import config

# --------------------------------------------------------------------------------------
# NODES
# --------------------------------------------------------------------------------------

N, E, S, W, C = 0, 1, 2, 3, 4
NODE_NAMES = ("N", "E", "S", "W", "C")
N_NODES = 5
HUB = C

# --------------------------------------------------------------------------------------
# EDGES
# --------------------------------------------------------------------------------------

#: (u, v) per edge id. Direction 0 traverses u->v.
#: Edges 0-3 are the loop arcs, taken CLOCKWISE in direction 0 (N->E->S->W->N).
#: Edges 4-7 are the spokes.
EDGES = (
    (N, E),   # 0  arc
    (E, S),   # 1  arc
    (S, W),   # 2  arc
    (W, N),   # 3  arc
    (N, C),   # 4  spoke, vertical
    (C, S),   # 5  spoke, vertical
    (E, C),   # 6  spoke, horizontal
    (C, W),   # 7  spoke, horizontal
)
N_EDGES = len(EDGES)
N_DIRECTED = 2 * N_EDGES

EDGE_LEN = config.EDGE_LENGTHS
ARC_EDGES = (0, 1, 2, 3)
SPOKE_EDGES = (4, 5, 6, 7)

# --------------------------------------------------------------------------------------
# ACTIONS  --  12 = 4 turns x 3 speeds
# --------------------------------------------------------------------------------------

LEFT, STRAIGHT, RIGHT, UTURN = 0, 1, 2, 3
TURN_NAMES = ("LEFT", "STRAIGHT", "RIGHT", "UTURN")
N_TURNS = 4

#: Speed half of an action. STOP is a real commandable speed, not a fallback: holding a
#: blocking position is how the interceptor cop builds the sandwich that the pin condition
#: requires. Indices are into config.SPEEDS, so STOP must stay index 0 there.
#: NB these shifted by one when STOP was added -- SLOW used to be 0.
STOP, SLOW, CRUISE, FAST = 0, 1, 2, 3
SPEED_NAMES = ("STOP", "SLOW", "CRUISE", "FAST")
N_SPEEDS = len(config.SPEEDS)

N_ACTIONS = N_TURNS * N_SPEEDS  # 16


def make_action(turn, speed):
    return turn * N_SPEEDS + speed


def action_turn(action):
    return action // N_SPEEDS


def action_speed(action):
    return action % N_SPEEDS


def action_name(action):
    return "%s@%s" % (TURN_NAMES[action_turn(action)], SPEED_NAMES[action_speed(action)])


# --------------------------------------------------------------------------------------
# DIRECTED EDGES AND BEARINGS
# --------------------------------------------------------------------------------------

def directed(edge, direction):
    return 2 * edge + direction


def de_edge(de):
    return de >> 1


def de_dir(de):
    return de & 1


def de_reverse(de):
    return de ^ 1


def de_tail(de):
    u, v = EDGES[de >> 1]
    return u if (de & 1) == 0 else v


def de_head(de):
    u, v = EDGES[de >> 1]
    return v if (de & 1) == 0 else u


def de_length(de):
    return EDGE_LEN[de >> 1]


def de_name(de):
    return "%s->%s" % (NODE_NAMES[de_tail(de)], NODE_NAMES[de_head(de)])


#: Compass bearing (degrees, 0=east, 90=north) at which each directed edge LEAVES its tail
#: node. For arcs this is the tangent at the node, not the chord to the far node.
DEPART_BEARING = (
    0,      # 0   N->E   leaves N heading east
    90,     # 1   E->N   leaves E heading north
    270,    # 2   E->S   leaves E heading south
    0,      # 3   S->E   leaves S heading east
    180,    # 4   S->W   leaves S heading west
    270,    # 5   W->S   leaves W heading south
    90,     # 6   W->N   leaves W heading north
    180,    # 7   N->W   leaves N heading west
    270,    # 8   N->C   leaves N heading south
    90,     # 9   C->N   leaves C heading north
    270,    # 10  C->S   leaves C heading south
    90,     # 11  S->C   leaves S heading north
    180,    # 12  E->C   leaves E heading west
    0,      # 13  C->E   leaves C heading east
    180,    # 14  C->W   leaves C heading west
    0,      # 15  W->C   leaves W heading east
)

#: Bearing at which each directed edge ARRIVES at its head node. Travelling de and
#: travelling its reverse are the same physical road walked backwards, so the arrival
#: bearing is the reverse edge's departure bearing turned around.
ARRIVE_BEARING = tuple(
    (DEPART_BEARING[de ^ 1] + 180) % 360 for de in range(N_DIRECTED)
)

#: Outgoing directed edges per node, ascending. A pose's `heading` indexes this list.
ADJ_OUT = tuple(
    tuple(de for de in range(N_DIRECTED) if de_tail(de) == n)
    for n in range(N_NODES)
)
NODE_DEGREE = tuple(len(a) for a in ADJ_OUT)

#: heading index of each directed edge within ADJ_OUT[tail]
DE_HEADING = tuple(ADJ_OUT[de_tail(de)].index(de) for de in range(N_DIRECTED))

_REL_TO_TURN = {0: STRAIGHT, 90: LEFT, 180: UTURN, 270: RIGHT}

# --------------------------------------------------------------------------------------
# TRANSITION TABLE
# --------------------------------------------------------------------------------------

def _build_transitions():
    table = []
    for de_in in range(N_DIRECTED):
        row = [-1] * N_TURNS
        head = de_head(de_in)
        arrive = ARRIVE_BEARING[de_in]
        for de_out in ADJ_OUT[head]:
            rel = (DEPART_BEARING[de_out] - arrive) % 360
            turn = _REL_TO_TURN[rel]          # KeyError here = non-orthogonal bearing table
            assert row[turn] == -1, (
                "two roads share the %s slot leaving %s" % (TURN_NAMES[turn], NODE_NAMES[head])
            )
            row[turn] = de_out
        table.append(tuple(row))
    return tuple(table)


#: TRANSITION[de_in][turn] -> de_out, or -1 if no road exists for that turn.
TRANSITION = _build_transitions()

#: ROAD_CLASS[de]: 0 = loop arc clockwise, 1 = loop arc counter-clockwise, 2 = spoke.
#: Chosen over an arc/short-spoke/long-spoke split because it makes the legal-turn mask
#: exactly recoverable from the encoded state alone -- see state.py.
ARC_CW, ARC_CCW, SPOKE = 0, 1, 2
ROAD_CLASS = tuple(
    (ARC_CW if de_dir(de) == 0 else ARC_CCW) if de_edge(de) in ARC_EDGES else SPOKE
    for de in range(N_DIRECTED)
)

#: NEXT_IS_HUB[de]: 1 if travelling de brings you to the hub.
NEXT_IS_HUB = tuple(1 if de_head(de) == HUB else 0 for de in range(N_DIRECTED))


def legal_turns(de):
    """Tuple of turn codes that have a road at the far end of directed edge `de`."""
    row = TRANSITION[de]
    return tuple(t for t in range(N_TURNS) if row[t] != -1)


def legal_turn_mask(de):
    """List of 4 bools."""
    row = TRANSITION[de]
    return [row[t] != -1 for t in range(N_TURNS)]


def legal_action_mask(node, heading):
    """List of N_ACTIONS bools -- the true mask, from topology. Speeds are always free.

    Loops over N_SPEEDS rather than unrolling three slots: the speed count changed from 3
    to 4 when STOP was added, and an unrolled version silently produced a mask that was
    correct for the turns and wrong for the speeds.
    """
    de = ADJ_OUT[node][heading]
    row = TRANSITION[de]
    mask = [False] * N_ACTIONS
    for t in range(N_TURNS):
        if row[t] != -1:
            base = t * N_SPEEDS
            for sp in range(N_SPEEDS):
                mask[base + sp] = True
    return mask


def legal_actions(node, heading):
    """Tuple of legal action ids for a pose on ADJ_OUT[node][heading]."""
    de = ADJ_OUT[node][heading]
    row = TRANSITION[de]
    out = []
    for t in range(N_TURNS):
        if row[t] != -1:
            base = t * N_SPEEDS
            out.extend(base + sp for sp in range(N_SPEEDS))
    return tuple(out)


def apply_turn(de, turn):
    """Directed edge entered by taking `turn` at the head of `de`; -1 if illegal."""
    return TRANSITION[de][turn]


def first_legal_turn(de):
    """Runtime guard: the fallback when a policy names a turn with no road."""
    row = TRANSITION[de]
    for t in range(N_TURNS):
        if row[t] != -1:
            return t
    raise AssertionError("dead end at %s" % de_name(de))


# --------------------------------------------------------------------------------------
# ALL-PAIRS SHORTEST PATHS  (Floyd-Warshall over 5 nodes)
# --------------------------------------------------------------------------------------

INF = float("inf")


def _floyd_warshall():
    d = [[INF] * N_NODES for _ in range(N_NODES)]
    nxt = [[-1] * N_NODES for _ in range(N_NODES)]
    for i in range(N_NODES):
        d[i][i] = 0.0
    for e, (u, v) in enumerate(EDGES):
        L = EDGE_LEN[e]
        if L < d[u][v]:
            d[u][v] = d[v][u] = L
            nxt[u][v] = directed(e, 0)
            nxt[v][u] = directed(e, 1)
    for k in range(N_NODES):
        for i in range(N_NODES):
            dik = d[i][k]
            if dik == INF:
                continue
            for j in range(N_NODES):
                alt = dik + d[k][j]
                if alt < d[i][j] - 1e-12:
                    d[i][j] = alt
                    nxt[i][j] = nxt[i][k]
    return tuple(tuple(r) for r in d), tuple(tuple(r) for r in nxt)


#: DIST[a][b] -- shortest node-to-node distance in inches. Exported to the robot as a
#: flat 25-element list.
DIST, NEXT_HOP = _floyd_warshall()


def shortest_path_flat():
    """DIST as a flat row-major list of 25 floats, for export to MakeCode."""
    return [DIST[i][j] for i in range(N_NODES) for j in range(N_NODES)]


# --------------------------------------------------------------------------------------
# POSES AND GEODESIC DISTANCE
# --------------------------------------------------------------------------------------

def pose_de(pose):
    """(node, heading, frac) -> directed edge."""
    return ADJ_OUT[pose[0]][pose[1]]


def pose_from_de(de, frac):
    return (de_tail(de), DE_HEADING[de], frac)


def pose_travelled(pose):
    """Inches travelled from the tail node."""
    return pose[2] * de_length(pose_de(pose))


def pose_remaining(pose):
    """Inches still to go before reaching the head node."""
    de = pose_de(pose)
    return (1.0 - pose[2]) * de_length(de)


def geodesic_distance(pose_a, pose_b):
    """Shortest distance along the road network between two poses, in inches.

    Both agents sit part-way along an edge, so the route must leave via one endpoint and
    enter via one endpoint. Five candidates: the four endpoint pairings, plus the direct
    along-edge distance when both are on the same road.
    """
    de_a = pose_de(pose_a)
    de_b = pose_de(pose_b)

    ta, ha = de_tail(de_a), de_head(de_a)
    tb, hb = de_tail(de_b), de_head(de_b)
    back_a = pose_travelled(pose_a)      # to tail of a
    fwd_a = pose_remaining(pose_a)       # to head of a
    back_b = pose_travelled(pose_b)
    fwd_b = pose_remaining(pose_b)

    best = min(
        fwd_a + DIST[ha][tb] + back_b,
        fwd_a + DIST[ha][hb] + fwd_b,
        back_a + DIST[ta][tb] + back_b,
        back_a + DIST[ta][hb] + fwd_b,
    )

    if de_edge(de_a) == de_edge(de_b):
        # Same physical road. Compare positions in the edge's own u->v frame.
        L = de_length(de_a)
        pa = back_a if de_dir(de_a) == 0 else L - back_a
        pb = back_b if de_dir(de_b) == 0 else L - back_b
        direct = abs(pa - pb)
        if direct < best:
            best = direct

    return best


def edge_coord(pose):
    """Position along the pose's edge measured in the canonical u->v frame."""
    de = pose_de(pose)
    L = de_length(de)
    t = pose_travelled(pose)
    return t if de_dir(de) == 0 else L - t


# --------------------------------------------------------------------------------------
# BEARING TO A TARGET  (precomputed -- this is on the hot path in training)
# --------------------------------------------------------------------------------------

AHEAD, BEAR_LEFT, BEAR_RIGHT, BEHIND = 0, 1, 2, 3
BEARING_NAMES = ("AHEAD", "LEFT", "RIGHT", "BEHIND")

_TURN_TO_BEARING = {STRAIGHT: AHEAD, LEFT: BEAR_LEFT, RIGHT: BEAR_RIGHT, UTURN: BEHIND}


def _build_best_turn():
    """BEST_TURN[de][target_node] -> the legal turn at head(de) starting the shortest
    route to target_node, ignoring how far along the edge you are."""
    table = []
    for de in range(N_DIRECTED):
        head = de_head(de)
        row = []
        for tgt in range(N_NODES):
            best_t, best_d = -1, INF
            for t in range(N_TURNS):
                out = TRANSITION[de][t]
                if out == -1:
                    continue
                # Committing to `out` costs its full length, then the node-to-node remainder.
                d = de_length(out) + DIST[de_head(out)][tgt]
                # Standing on `out` already counts as reaching its tail.
                d = min(d, DIST[head][tgt] if t != UTURN else d)
                if d < best_d - 1e-12:
                    best_d, best_t = d, t
            row.append(best_t)
        table.append(tuple(row))
    return tuple(table)


BEST_TURN = _build_best_turn()


def relative_bearing(pose, target_pose):
    """AHEAD / LEFT / RIGHT / BEHIND -- which way the target lies from `pose`.

    Uses only DIST and TRANSITION, so the micro:bit can reproduce it exactly from the
    exported 5x5 matrix. No coordinates involved.
    """
    de = pose_de(pose)
    fwd = pose_remaining(pose)
    back = pose_travelled(pose)
    head, tail = de_head(de), de_tail(de)

    # Target sharing our road needs no turn at all: it is simply in front of us or
    # behind us. Without this case the search below would route via the head node and
    # then pick the U-turn back down the same edge, reporting BEHIND for a target we
    # are already driving straight at.
    de_t = pose_de(target_pose)
    if de_edge(de_t) == de_edge(de):
        L = de_length(de)
        t_travelled = pose_travelled(target_pose)
        t_in_my_frame = t_travelled if de_dir(de_t) == de_dir(de) else L - t_travelled
        if t_in_my_frame > back + 1e-9:
            return AHEAD
        if t_in_my_frame < back - 1e-9:
            return BEHIND

    # Distance to the target if we press on, versus if we turn round.
    d_fwd = fwd + _dist_node_to_pose(head, target_pose)
    d_back = back + _dist_node_to_pose(tail, target_pose)

    if d_back + 1e-9 < d_fwd:
        return BEHIND

    # Pressing on: which turn at the upcoming node opens the shortest route?
    best_t, best_d = -1, INF
    for t in range(N_TURNS):
        out = TRANSITION[de][t]
        if out == -1:
            continue
        d = _dist_pose_via(out, target_pose)
        if d < best_d - 1e-12:
            best_d, best_t = d, t
    if best_t == -1:
        return AHEAD
    return _TURN_TO_BEARING[best_t]


def _dist_node_to_pose(node, target_pose):
    de_t = pose_de(target_pose)
    return min(
        DIST[node][de_tail(de_t)] + pose_travelled(target_pose),
        DIST[node][de_head(de_t)] + pose_remaining(target_pose),
    )


def _dist_pose_via(de_out, target_pose):
    """Distance to target once committed to leaving along de_out."""
    de_t = pose_de(target_pose)
    if de_edge(de_out) == de_edge(de_t):
        # Target is on the road we are about to enter.
        L = de_length(de_out)
        t_pos = pose_travelled(target_pose)
        pos_in_out_frame = t_pos if de_dir(de_out) == de_dir(de_t) else L - t_pos
        return pos_in_out_frame
    return min(
        DIST[de_head(de_out)][de_tail(de_t)] + pose_travelled(target_pose),
        DIST[de_head(de_out)][de_head(de_t)] + pose_remaining(target_pose),
    ) + de_length(de_out)


# --------------------------------------------------------------------------------------
# SUMMARY
# --------------------------------------------------------------------------------------

def describe():
    lines = []
    lines.append("Nodes: %s   (hub = %s)" % (", ".join(NODE_NAMES), NODE_NAMES[HUB]))
    lines.append("Edges:")
    for e, (u, v) in enumerate(EDGES):
        kind = "arc  " if e in ARC_EDGES else "spoke"
        lines.append("  %d  %s  %s-%s  %7.3f in" % (e, kind, NODE_NAMES[u], NODE_NAMES[v], EDGE_LEN[e]))
    lines.append("Outer perimeter: %.3f in" % sum(EDGE_LEN[e] for e in ARC_EDGES))
    lines.append("Node-to-node shortest paths (in):")
    lines.append("        " + "".join("%8s" % n for n in NODE_NAMES))
    for i in range(N_NODES):
        lines.append("  %-4s  " % NODE_NAMES[i] + "".join("%8.3f" % DIST[i][j] for j in range(N_NODES)))
    lines.append("Transitions (directed edge -> turn -> directed edge):")
    for de in range(N_DIRECTED):
        parts = []
        for t in range(N_TURNS):
            out = TRANSITION[de][t]
            parts.append("%-8s %-7s" % (TURN_NAMES[t], de_name(out) if out != -1 else "-"))
        lines.append("  %-7s  %s" % (de_name(de), " ".join(parts)))
    return "\n".join(lines)


if __name__ == "__main__":
    print(describe())
