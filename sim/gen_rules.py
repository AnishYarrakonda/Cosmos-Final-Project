"""Regenerate the table block inside robot/rules.py from config/mat_config.json.

robot/rules.py is the ONE implementation of every decision this project makes. It is
written in the restricted MakeCode dialect so it can be pasted onto a micro:bit, and
that dialect happens to be valid CPython, so the simulator imports the very same file.
There is no transliteration step and therefore no way for the sim and the robot to
disagree about what the rules are.

The cost of that arrangement is that rules.py cannot `import` anything -- MakeCode has
no module system -- so the topology tables have to be baked in as flat literals. This
script bakes them, rewriting only the region between the GENERATED markers and leaving
the hand-written logic below them untouched.

    python3 -m sim.gen_rules          # rewrite robot/rules.py in place
    python3 -m sim.gen_rules --check  # exit 1 if it is stale (for run_all.sh)
"""

import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sim import config, mat

BEGIN = "# === BEGIN GENERATED TABLES -- do not edit, run sim/gen_rules.py ==="
END = "# === END GENERATED TABLES ==="

RULES_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robot", "rules.py")


def _floats(values, per_line=8):
    """Format a float list as a MakeCode-safe literal: no comprehensions, no trailing
    commas that the dialect might choke on."""
    out = []
    for i in range(0, len(values), per_line):
        chunk = values[i:i + per_line]
        out.append("    " + ", ".join("%.4f" % v for v in chunk) + ",")
    return "\n".join(out)


def _ints(values, per_line=16):
    out = []
    for i in range(0, len(values), per_line):
        chunk = values[i:i + per_line]
        out.append("    " + ", ".join("%d" % v for v in chunk) + ",")
    return "\n".join(out)


def build_block():
    L = []
    A = L.append

    A(BEGIN)
    A("#")
    A("# Generated from %s" % os.path.basename(config.CONFIG_PATH))
    A("# Topology: %d nodes, %d edges, %d directed edges."
      % (mat.N_NODES, mat.N_EDGES, mat.N_DIRECTED))
    A("")

    A("N_NODES = %d" % mat.N_NODES)
    A("N_EDGES = %d" % mat.N_EDGES)
    A("N_DIRECTED = %d" % mat.N_DIRECTED)
    A("")

    A("# Turn codes. A turn is what you do AT THE FAR END of the edge you are on.")
    A("TURN_LEFT = %d" % mat.LEFT)
    A("TURN_STRAIGHT = %d" % mat.STRAIGHT)
    A("TURN_RIGHT = %d" % mat.RIGHT)
    A("TURN_UTURN = %d" % mat.UTURN)
    A("N_TURNS = %d" % mat.N_TURNS)
    A("")

    A("# Speed indices into SPEEDS / SPEED_PCT below.")
    A("SPD_STOP = 0")
    A("SPD_SLOW = 1")
    A("SPD_CRUISE = 2")
    A("SPD_FAST = 3")
    A("")

    A("# Phase codes, broadcast by the base station. Robots never decide these.")
    A("# MONOTONE ON PURPOSE: the radio is unacknowledged and unordered, so a robot")
    A("# rejects any phase lower than the one it already holds. Without that, one")
    A("# late-delivered PATROL packet drops a cop out of the chase.")
    A("# PATROL ends only when a person presses the button on the base; PURSUIT arms")
    A("# the robbers, who pick their own moment (robber_breakout). HALT is not a")
    A("# phase -- a monotone phase could never resume -- it travels as its own")
    A("# message type and sets a flag beside the phase.")
    A("PHASE_SETUP = 0")
    A("PHASE_PATROL = 1")
    A("PHASE_PURSUIT = 2")
    A("PHASE_DONE = 3")
    A("")

    A("# Role ids. Cops are 0 and 1, robbers 2 and 3, base 4.")
    A("ID_COP_1 = 0")
    A("ID_COP_2 = 1")
    A("ID_ROB_1 = 2")
    A("ID_ROB_2 = 3")
    A("ID_BASE = 4")
    A("N_ROBOTS = 4")
    A("")

    A("# Edge lengths in inches, indexed by EDGE id (not directed edge).")
    A("EDGE_LEN = [")
    A(_floats(list(mat.EDGE_LEN)))
    A("]")
    A("")

    A("# DE_LEN[de] -- same lengths keyed by directed edge, so no shifting at runtime.")
    A("DE_LEN = [")
    A(_floats([mat.de_length(de) for de in range(mat.N_DIRECTED)]))
    A("]")
    A("")

    A("# TRANSITION_FLAT[de * 4 + turn] -> resulting directed edge, or -1 if no road.")
    A("TRANSITION_FLAT = [")
    flat = []
    for de in range(mat.N_DIRECTED):
        for t in range(mat.N_TURNS):
            flat.append(mat.TRANSITION[de][t])
    A(_ints(flat, per_line=8))
    A("]")
    A("")

    A("# DE_TAIL[de] / DE_HEAD[de] -- the node you leave and the node you arrive at.")
    A("DE_TAIL = [")
    A(_ints([mat.de_tail(de) for de in range(mat.N_DIRECTED)]))
    A("]")
    A("DE_HEAD = [")
    A(_ints([mat.de_head(de) for de in range(mat.N_DIRECTED)]))
    A("]")
    A("")

    A("# DE_DIR[de] -- 0 if this directed edge runs u->v, 1 if v->u. Needed to compare")
    A("# two positions on the SAME physical road in one common frame.")
    A("DE_DIR = [")
    A(_ints([mat.de_dir(de) for de in range(mat.N_DIRECTED)]))
    A("]")
    A("DE_EDGE = [")
    A(_ints([mat.de_edge(de) for de in range(mat.N_DIRECTED)]))
    A("]")
    A("DE_REVERSE = [")
    A(_ints([de ^ 1 for de in range(mat.N_DIRECTED)]))
    A("]")
    A("")

    A("# NODE_DIST_FLAT[a * N_NODES + b] -- all-pairs shortest node-to-node distance,")
    A("# inches, from Floyd-Warshall over the 5 nodes. This is what makes a geodesic")
    A("# distance computable on a micro:bit with no graph search at runtime.")
    A("NODE_DIST_FLAT = [")
    A(_floats(mat.shortest_path_flat()))
    A("]")
    A("")

    A("# NODE_HUB -- the centre junction, where the four-way stop is. Looked up by name")
    A("# rather than written as a literal, so it survives a re-lettered mat.")
    A("NODE_HUB = %d" % mat.NODE_NAMES.index("C"))
    A("")

    A("# PATROL_NEXT[de] -- the turn that keeps you on the outer loop, going the way you")
    A("# already are. Derived from the topology rather than written out as a letter")
    A("# sequence, so it stays correct if the mat is ever re-measured.")
    patrol = []
    for de in range(mat.N_DIRECTED):
        if mat.de_edge(de) in mat.ARC_EDGES:
            # Stay on the loop: pick the turn whose target edge is also an arc running
            # in the same rotational direction.
            want = None
            for t in range(mat.N_TURNS):
                out = mat.TRANSITION[de][t]
                if out == -1 or t == mat.UTURN:
                    continue
                if mat.de_edge(out) in mat.ARC_EDGES and mat.de_dir(out) == mat.de_dir(de):
                    want = t
                    break
            patrol.append(want if want is not None else mat.first_legal_turn(de))
        else:
            # On a spoke: rejoin the loop at the first opportunity, CLOCKWISE
            # (direction 0) for preference so a rejoining cop matches the flow --
            # any arc only as a fallback. Two cops circulating opposite ways
            # meet head-on mid-arc, which patrol should never manufacture.
            want = None
            for t in range(mat.N_TURNS):
                out = mat.TRANSITION[de][t]
                if out == -1 or t == mat.UTURN:
                    continue
                if mat.de_edge(out) in mat.ARC_EDGES and mat.de_dir(out) == 0:
                    want = t
                    break
            if want is None:
                for t in range(mat.N_TURNS):
                    out = mat.TRANSITION[de][t]
                    if out == -1 or t == mat.UTURN:
                        continue
                    if mat.de_edge(out) in mat.ARC_EDGES:
                        want = t
                        break
            patrol.append(want if want is not None else mat.first_legal_turn(de))
    A("PATROL_TURN = [")
    A(_ints(patrol))
    A("]")
    A("")

    A("# ---- tuning, all mirrored from config/mat_config.json ----")
    A("")
    A("# Commandable speeds in inches/second, indexed by SPD_*.")
    A("SPEEDS = [")
    A(_floats(list(config.SPEEDS)))
    A("]")
    A("# Motor percentages that produce those speeds. UNCALIBRATED -- measure and set.")
    A("SPEED_PCT = [" + ", ".join("%d" % p for p in config.SPEED_PCT) + "]")
    A("")
    A("CAPTURE_RADIUS_IN = %.4f" % config.CAPTURE_RADIUS_IN)
    A("# A captured robber CLOSES its road. This is the berth given to the wreck.")
    A("CORPSE_CLEAR_IN = %.4f" % config.CORPSE_CLEAR_IN)
    A("# Body clearance, mirrored here so corpse_bars can ask whether a wreck is")
    A("# actually IN a junction rather than merely somewhere down one of its roads.")
    A("COLLISION_DIST_IN = %.4f" % config.COLLISION_DIST)
    A("CAPTURE_HOLD_MS = %d" % int(config.CAPTURE_HOLD_S * 1000))
    A("COPS_REQUIRED_FOR_CAPTURE = %d" % config.COPS_REQUIRED_FOR_CAPTURE)
    A("")
    A("# Patrol route metadata retained for config/report compatibility.")
    A("PATROL_LAP_JUNCTIONS = %d" % len(mat.ARC_EDGES))
    A("PATROL_OFFSET_JUNCTIONS = %d" % config.PATROL_OFFSET_JUNCTIONS)
    A("COP_PURSUIT_PAUSE_MS = %d" % int(config.COP_PURSUIT_PAUSE_S * 1000))
    A("")
    A("# Stop signs are directional approaches. SIGN_ON_DE[de] = 1 only when the")
    A("# robot is travelling toward a sign that faces it. SIGN_AT_NODE is derived")
    A("# for junction occupancy/queue handling; it does NOT make every approach stop.")
    sign_de_flags = [0] * mat.N_DIRECTED
    sign_flags = [0] * mat.N_NODES
    for approach in config.SIGN_APPROACHES:
        parts = approach.split(">")
        if len(parts) != 2 or parts[0] not in mat.NODE_NAMES or parts[1] not in mat.NODE_NAMES:
            raise SystemExit("SIGN_APPROACHES entry %r must be A>B using junction names (%s)"
                             % (approach, ", ".join(mat.NODE_NAMES)))
        tail = mat.NODE_NAMES.index(parts[0])
        head = mat.NODE_NAMES.index(parts[1])
        found = -1
        for de in range(mat.N_DIRECTED):
            if mat.de_tail(de) == tail and mat.de_head(de) == head:
                found = de
                break
        if found < 0:
            raise SystemExit("SIGN_APPROACHES entry %r is not a road on this mat" % approach)
        sign_de_flags[found] = 1
        sign_flags[head] = 1
    A("SIGN_ON_DE = [" + ", ".join("%d" % f for f in sign_de_flags) + "]")
    A("SIGN_AT_NODE = [" + ", ".join("%d" % f for f in sign_flags) + "]")
    A("STOP_LINE_IN = %.4f" % config.STOP_LINE_IN)
    A("STOP_SLOW_IN = %.4f" % config.STOP_SLOW_IN)
    A("SIGN_VIS_IN = %.4f" % config.SIGN_VIS_IN)
    A("STOP_HOLD_MS = %d" % int(config.STOP_HOLD_S * 1000))
    A("STOP_CLEAR_IN = %.4f" % config.STOP_CLEAR_IN)
    A("# Right-of-way: first to stop goes first, compared as wait tokens in the")
    A("# position broadcasts. Relative durations, so no shared clock is needed.")
    A("WAIT_TOK_MS = %d" % config.WAIT_TOK_MS)
    A("ARRIVAL_TOKEN_MS = %d" % config.ARRIVAL_TOKEN_MS)
    A("ARRIVAL_TIE_TOKENS = %d" % config.ARRIVAL_TIE_TOKENS)
    A("")
    A("# Patrol gap keeping, radio positions only. Follower stops, head-on slows.")
    A("GAP_SLOW_IN = %.4f" % config.GAP_SLOW_IN)
    A("GAP_HOLD_IN = %.4f" % config.GAP_HOLD_IN)
    A("")
    A("# The robbers' breakout gate: armed by the pursuit broadcast, they leave when")
    A("# the bank exit has been clear this long, or when patience runs out. The gate")
    A("# is usable road -- do not re-tune it below the high teens; see the config.")
    A("BREAKOUT_CLEAR_IN = %.4f" % config.BREAKOUT_CLEAR_IN)
    A("BREAKOUT_STREAK = %d" % config.BREAKOUT_STREAK)
    A("BREAKOUT_PATIENCE_MS = %d" % int(config.BREAKOUT_PATIENCE_S * 1000))
    A("")
    A("BANK_DE = %d" % config.BANK_DE)
    A("BANK_FRAC = %.4f" % config.BANK_FRAC)
    A("COP_1_START_DE = %d" % config.COP_1_START_DE)
    A("COP_2_START_DE = %d" % config.COP_2_START_DE)
    A("")
    A("# ROB_1 works the middle, ROB_2 works the rim. A tie-break, not a route.")
    A("ROBBER_ROUTE_BIAS_IN = %.4f" % config.ROBBER_ROUTE_BIAS_IN)
    A("# A robber refuses a turn that puts a cop within this many inches down the road.")
    A("ROBBER_AVOID_IN = %.4f" % config.ROBBER_AVOID_IN)
    A("# Inches taken off a U-turn's escape score, so a robber does not flip every junction.")
    A("ROBBER_UTURN_PENALTY_IN = %.4f" % config.ROBBER_UTURN_PENALTY_IN)
    A("# 1 = close-together robbers refuse each other's road.")
    A("ROBBER_SCATTER_ENABLE = %d" % (1 if config.ROBBER_SCATTER_ENABLE else 0))
    A("ROBBER_SCATTER_IN = %.4f" % config.ROBBER_SCATTER_IN)
    A("")
    A("# Below this separation a cop eases off so it does not shunt the robber along.")
    A("COP_EASE_IN = %.4f" % config.COP_EASE_IN)
    A("# Beyond this, cop 2 takes an approach road that cop 1 is not using.")
    A("PINCER_MIN_IN = %.4f" % config.PINCER_MIN_IN)
    A("# Cop separation below which cop 2 refuses cop 1's road. The symmetry breaker.")
    A("COP_BUNCH_IN = %.4f" % config.COP_BUNCH_IN)
    A("# Inches up the road ahead of the robber each cop aims. Cop 1 tails, cop 2 cuts off.")
    A("COP_1_LEAD_IN = %.4f" % config.COP_1_LEAD_IN)
    A("COP_2_LEAD_IN = %.4f" % config.COP_2_LEAD_IN)
    A("")
    A("# How long it takes to CHANGE DIRECTION. A differential-drive car on a single")
    A("# line cannot round a corner: at a crossing it halts, settles, pivots in place")
    A("# until the sensor bar finds the road it wants, and only then drives on. drive.py")
    A("# executes exactly these pauses and the simulator charges exactly this much time,")
    A("# so a turn costs the same in the rehearsal as it does on the mat.")
    A("#")
    A("# The two pivot figures are DERIVED from one yaw rate, because 90 degrees and 180")
    A("# degrees are the same car swinging for different lengths of time.")
    A("PIVOT_RATE_DPS = %.4f" % config.PIVOT_RATE_DPS)
    A("TURN_90_MS = %d" % config.TURN_90_MS)
    A("UTURN_PIVOT_MS = %d" % config.UTURN_PIVOT_MS)
    A("JUNCTION_BRAKE_MS = %d" % config.JUNCTION_BRAKE_MS)
    A("BANK_EXIT_MS = %d" % config.BANK_EXIT_MS)
    A("# A pivot turns the car without moving it OFF the crossing it just took, so")
    A("# junction detection stays deaf this long afterwards. Robot-only: the")
    A("# simulator has no sensor to re-trigger.")
    A("JUNCTION_CLEAR_MS = %d" % config.JUNCTION_CLEAR_MS)
    A("BANK_EXIT_TURN_SIGN = %d" % config.BANK_EXIT_TURN_SIGN)
    A("")
    A("# How long a blocked lane is tolerated before giving up and rerouting.")
    A("BLOCKED_UTURN_MS = %d" % int(config.BLOCKED_UTURN_S * 1000))
    A("STALE_MS = %d" % int(config.STALE_S * 1000))
    A("BROADCAST_MS = %d" % int(1000.0 / config.BROADCAST_HZ))
    A("RADIO_GROUP = %d" % config.RADIO_GROUP)
    A("")
    A("# ---- micro:bit only. The simulator never reads anything below this line. ----")
    A("MOTOR_PWM_MAX = %d" % config.MOTOR_PWM_MAX)
    A("MOTOR_PWM_MIN = %d" % config.MOTOR_PWM_MIN)
    A("NUM_LINE_SENSORS = %d" % config.NUM_LINE_SENSORS)
    A("# What the thresholded sensor reads when it is OVER THE TAPE. hal_read_line()")
    A("# normalises to 1-means-on-the-road, so nothing above this line ever has to")
    A("# know whether the mat is white roads on navy or a black line on white.")
    A("LINE_TAPE_VALUE = %d" % config.LINE_TAPE_VALUE)
    A("POS_MAX_STEP_MS = %d" % config.POS_MAX_STEP_MS)
    A("KP = %.4f" % config.KP)
    A("ANALOG_KP = %.4f" % config.ANALOG_KP)
    A("ANALOG_KD = %.4f" % config.ANALOG_KD)
    A("ANALOG_MIN_CONTRAST = %d" % config.ANALOG_MIN_CONTRAST)
    A("WHITE_MIN = %d" % config.WHITE_MIN)
    A("LINE_FILTER_NEW = %.4f" % config.LINE_FILTER_NEW)
    A("LINE_MIN_SIGNAL = %d" % config.LINE_MIN_SIGNAL)
    A("BLUE_CROSS_MS = %d" % config.BLUE_CROSS_MS)
    A("JUNCTION_CONFIRM_FRAMES = %d" % config.JUNCTION_CONFIRM_FRAMES)
    A("JUNCTION_ENTRY_PCT = %d" % config.JUNCTION_ENTRY_PCT)
    A("JUNCTION_CENTER_MS = %d" % config.JUNCTION_CENTER_MS)
    A("SENSOR_TURN_PCT = %d" % config.SENSOR_TURN_PCT)
    A("SENSOR_TURN_MIN_MS = %d" % config.SENSOR_TURN_MIN_MS)
    A("SENSOR_TURN_MAX_MS = %d" % config.SENSOR_TURN_MAX_MS)
    A("SENSOR_TURN_CONFIRM = %d" % config.SENSOR_TURN_CONFIRM)
    A("BANK_SEARCH_MAX_MS = %d" % config.BANK_SEARCH_MAX_MS)
    A("BANK_LINE_CONFIRM_FRAMES = %d" % config.BANK_LINE_CONFIRM_FRAMES)
    A("ODOM_POLL_MS = %d" % config.ODOM_POLL_MS)
    A("SPEED_KP_PCT = %.4f" % config.SPEED_KP_PCT)
    A("SPEED_PCT_MIN = %d" % config.SPEED_PCT_MIN)
    A("SPEED_PCT_MAX = %d" % config.SPEED_PCT_MAX)
    A("ESTOP_DIST_CM = %.2f" % config.ESTOP_DIST_CM)
    A("COLLISION_AVOID_CM = %.2f" % config.COLLISION_AVOID_CM)
    A("LOST_LINE_MS = %d" % config.LOST_LINE_MS)
    A("PIVOT_RECOVERY_PCT = %d" % config.PIVOT_RECOVERY_PCT)
    A("LOST_EDGE_FACTOR = %.2f" % config.LOST_EDGE_FACTOR)
    A("# Sensor side of the stop sign. The geometry is up with STOP_LINE_IN.")
    A("STOP_SIGN_HOLD_MS = %d" % config.STOP_SIGN_HOLD_MS)
    A("STOP_SIGN_LOCKOUT_MS = %d" % config.STOP_SIGN_LOCKOUT_MS)
    A("# Camera ranging: distance in inches = SIGN_CAL_K / red block width in px.")
    A("# UNCALIBRATED until measured on the real sign; unused until the block-width")
    A("# API spelling is captured from the real editor.")
    A("SIGN_CAL_K = %.4f" % config.SIGN_CAL_K)
    A("SIGN_MIN_WIDTH_PX = %d" % config.SIGN_MIN_WIDTH_PX)
    A("HUSKY_POLL_MS = %d" % config.HUSKY_POLL_MS)
    A("RED_LEARNED_ID = %d" % config.RED_LEARNED_ID)
    A("HUSKYLENS_MAX_ID = %d" % config.HUSKYLENS_MAX_ID)
    A("REROUTE_HOLD_MS = %d" % int(config.REROUTE_HOLD_S * 1000))
    A("BLOCKED_SPEED_IN_S = %.2f" % config.BLOCKED_SPEED_IN_S)
    A(END)
    return "\n".join(L)


def main():
    check_only = "--check" in sys.argv
    block = build_block()

    with open(RULES_PATH) as fh:
        text = fh.read()

    i = text.find(BEGIN)
    j = text.find(END)
    if i == -1 or j == -1:
        print("FAIL: markers not found in %s" % RULES_PATH)
        return 1
    new = text[:i] + block + text[j + len(END):]

    if new == text:
        print("robot/rules.py tables are up to date")
        return 0
    if check_only:
        print("FAIL: robot/rules.py tables are STALE -- run python3 -m sim.gen_rules")
        return 1
    with open(RULES_PATH, "w") as fh:
        fh.write(new)
    print("rewrote table block in robot/rules.py")
    return 0


if __name__ == "__main__":
    sys.exit(main())
