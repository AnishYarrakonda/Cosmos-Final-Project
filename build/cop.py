# ============================================================================
# cop.py -- MAKECODE-READY FULL COP PROGRAM.
#
# Paste this entire file into the MakeCode Python view. Add both extensions BY
# URL first (searching for "Maqueen Plus V3" finds nothing -- DFRobot folded V3
# support into the library still called V2):
#     https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#     https://github.com/DFRobot/pxt-DFRobot_HuskyLens
# ============================================================================



# --------------------------------------------------------------------------
# ---- rules.py
# --------------------------------------------------------------------------

# ============================================================================
# robot/rules.py -- THE decision logic for Pursuit City. There is no other.
#
# This file is written in the restricted MakeCode Python dialect so it can be
# pasted onto a micro:bit, and that dialect is also valid CPython, so the
# simulator imports this exact file and measures it. There is no translation
# step between "what we tested" and "what we flashed", which means the sim
# cannot be right about a policy the robot does not actually run.
#
# Dialect rules obeyed throughout, no exceptions:
#   no import        no class          no dict         no tuple
#   no f-string      no comprehension  no generator    no default arguments
#   no *args         no try/except     no enumerate    no zip
#   no float("inf")  -- BIG below is the sentinel
#
# WORLD MODEL CONVENTION
# ----------------------
# Every decision function takes the same three parallel lists, indexed by robot
# id (0=cop1, 1=cop2, 2=robber1, 3=robber2):
#
#   w_de[i]    directed edge that robot i is on          0..15
#   w_frac[i]  how far along that edge, 0.0 at the tail  0.0..1.0
#   w_ok[i]    1 if robot i is BOTH still in play AND heard from recently
#   w_dead[i]  1 if robot i is a CAPTURED robber lying in the road
#
# w_ok is the only thing standing between a chase and a ghost hunt: a unit that
# browns out or drives out of radio range stops being a valid target within
# STALE_MS rather than leaving a phantom at its last known position forever.
#
# w_dead exists because w_ok cannot answer "is there a wreck in that road". It
# folds together "in play" and "heard from recently", so a captured robber reads
# as 0 -- indistinguishable from a robot that has browned out -- and every
# decision function was blind to it. The cops did not route around corpses
# because they could not see them. A corpse never moves, so its position stays
# good forever and no staleness applies to it.
# ============================================================================

# === BEGIN GENERATED TABLES -- do not edit, run sim/gen_rules.py ===
#
# Generated from mat_config.json
# Topology: 5 nodes, 8 edges, 16 directed edges.

N_NODES = 5
N_EDGES = 8
N_DIRECTED = 16

# Turn codes. A turn is what you do AT THE FAR END of the edge you are on.
TURN_LEFT = 0
TURN_STRAIGHT = 1
TURN_RIGHT = 2
TURN_UTURN = 3
N_TURNS = 4

# Speed indices into SPEEDS / SPEED_PCT below.
SPD_STOP = 0
SPD_SLOW = 1
SPD_CRUISE = 2
SPD_FAST = 3

# Phase codes, broadcast by the base station. Robots never decide these.
# MONOTONE ON PURPOSE: the radio is unacknowledged and unordered, so a robot
# rejects any phase lower than the one it already holds. Without that, one
# late-delivered PATROL packet drops a cop out of the chase.
# PATROL ends only when a person presses the button on the base; PURSUIT arms
# the robbers, who pick their own moment (robber_breakout). HALT is not a
# phase -- a monotone phase could never resume -- it travels as its own
# message type and sets a flag beside the phase.
PHASE_SETUP = 0
PHASE_PATROL = 1
PHASE_PURSUIT = 2
PHASE_DONE = 3

# Role ids. Cops are 0 and 1, robbers 2 and 3, base 4.
ID_COP_1 = 0
ID_COP_2 = 1
ID_ROB_1 = 2
ID_ROB_2 = 3
ID_BASE = 4
N_ROBOTS = 4

# Edge lengths in inches, indexed by EDGE id (not directed edge).
EDGE_LEN = [
    30.8724, 30.8724, 30.8724, 30.8724, 13.7795, 13.7795, 12.0079, 12.0079,
]

# DE_LEN[de] -- same lengths keyed by directed edge, so no shifting at runtime.
DE_LEN = [
    30.8724, 30.8724, 30.8724, 30.8724, 30.8724, 30.8724, 30.8724, 30.8724,
    13.7795, 13.7795, 13.7795, 13.7795, 12.0079, 12.0079, 12.0079, 12.0079,
]

# TRANSITION_FLAT[de * 4 + turn] -> resulting directed edge, or -1 if no road.
TRANSITION_FLAT = [
    -1, 2, 12, 1, 8, 7, -1, 0,
    -1, 4, 11, 3, 12, 1, -1, 2,
    -1, 6, 15, 5, 11, 3, -1, 4,
    -1, 0, 8, 7, 15, 5, -1, 6,
    13, 10, 14, 9, 7, -1, 0, 8,
    3, -1, 4, 11, 14, 9, 13, 10,
    10, 14, 9, 13, 1, -1, 2, 12,
    5, -1, 6, 15, 9, 13, 10, 14,
]

# DE_TAIL[de] / DE_HEAD[de] -- the node you leave and the node you arrive at.
DE_TAIL = [
    0, 1, 1, 2, 2, 3, 3, 0, 0, 4, 4, 2, 1, 4, 4, 3,
]
DE_HEAD = [
    1, 0, 2, 1, 3, 2, 0, 3, 4, 0, 2, 4, 4, 1, 3, 4,
]

# DE_DIR[de] -- 0 if this directed edge runs u->v, 1 if v->u. Needed to compare
# two positions on the SAME physical road in one common frame.
DE_DIR = [
    0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1,
]
DE_EDGE = [
    0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7,
]
DE_REVERSE = [
    1, 0, 3, 2, 5, 4, 7, 6, 9, 8, 11, 10, 13, 12, 15, 14,
]

# NODE_DIST_FLAT[a * N_NODES + b] -- all-pairs shortest node-to-node distance,
# inches, from Floyd-Warshall over the 5 nodes. This is what makes a geodesic
# distance computable on a micro:bit with no graph search at runtime.
NODE_DIST_FLAT = [
    0.0000, 25.7874, 27.5591, 25.7874, 13.7795, 25.7874, 0.0000, 25.7874,
    24.0157, 12.0079, 27.5591, 25.7874, 0.0000, 25.7874, 13.7795, 25.7874,
    24.0157, 25.7874, 0.0000, 12.0079, 13.7795, 12.0079, 13.7795, 12.0079,
    0.0000,
]

# NODE_HUB -- the centre junction, where the four-way stop is. Looked up by name
# rather than written as a literal, so it survives a re-lettered mat.
NODE_HUB = 4

# PATROL_NEXT[de] -- the turn that keeps you on the outer loop, going the way you
# already are. Derived from the topology rather than written out as a letter
# sequence, so it stays correct if the mat is ever re-measured.
PATROL_TURN = [
    1, 1, 1, 1, 1, 1, 1, 1, 0, 2, 2, 0, 0, 2, 2, 0,
]

# ---- frozen MakeCode tuning values ----------------------------------------

# Commandable speeds in inches/second, indexed by SPD_*.
SPEEDS = [
    0.0000, 3.7495, 7.9697, 12.7000,
]
# Measured over 100 cm: 30%=10.5 s, 55%=4.94 s, 90%=3.10 s.
SPEED_PCT = [0, 30, 55, 90]

CAPTURE_RADIUS_IN = 12.0000
# A captured robber CLOSES its road. This is the berth given to the wreck.
CORPSE_CLEAR_IN = 6.5000
# Body clearance, mirrored here so corpse_bars can ask whether a wreck is
# actually IN a junction rather than merely somewhere down one of its roads.
COLLISION_DIST_IN = 6.8898
CAPTURE_HOLD_MS = 500
COPS_REQUIRED_FOR_CAPTURE = 2

# Patrol route metadata retained for config/report compatibility.
PATROL_LAP_JUNCTIONS = 4
PATROL_OFFSET_JUNCTIONS = 4
COP_PURSUIT_PAUSE_MS = 5000

# Stop signs are directional approaches. SIGN_ON_DE[de] = 1 only when the
# robot is travelling toward a sign that faces it. SIGN_AT_NODE is derived
# for junction occupancy/queue handling; it does NOT make every approach stop.
SIGN_ON_DE = [0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0]
SIGN_AT_NODE = [0, 0, 0, 0, 1]
STOP_LINE_IN = 8.0000
STOP_SLOW_IN = 9.8400
SIGN_VIS_IN = 14.0000
STOP_HOLD_MS = 2000
STOP_CLEAR_IN = 8.0000
# Right-of-way: first to stop goes first, compared as wait tokens in the
# position broadcasts. Relative durations, so no shared clock is needed.
WAIT_TOK_MS = 250
ARRIVAL_TOKEN_MS = 100
ARRIVAL_TIE_TOKENS = 3

# Patrol gap keeping, radio positions only. Follower stops, head-on slows.
GAP_SLOW_IN = 15.7500
GAP_HOLD_IN = 11.8100

# The robbers' breakout gate: armed by the pursuit broadcast, they leave when
# the bank exit has been clear this long, or when patience runs out. The gate
# is usable road -- do not re-tune it below the high teens; see the config.
BREAKOUT_CLEAR_IN = 30.0000
BREAKOUT_STREAK = 3
BREAKOUT_PATIENCE_MS = 20000

BANK_DE = 2
BANK_FRAC = 0.7238
COP_1_START_DE = 0
COP_2_START_DE = 4

# ROB_1 works the middle, ROB_2 works the rim. A tie-break, not a route.
ROBBER_ROUTE_BIAS_IN = 40.0000
# A robber refuses a turn that puts a cop within this many inches down the road.
ROBBER_AVOID_IN = 22.0000
# Inches taken off a U-turn's escape score, so a robber does not flip every junction.
ROBBER_UTURN_PENALTY_IN = 6.0000
# 1 = close-together robbers refuse each other's road.
ROBBER_SCATTER_ENABLE = 1
ROBBER_SCATTER_IN = 30.0000

# Below this separation a cop eases off so it does not shunt the robber along.
COP_EASE_IN = 9.0000
# Beyond this, cop 2 takes an approach road that cop 1 is not using.
PINCER_MIN_IN = 36.0000
# Cop separation below which cop 2 refuses cop 1's road. The symmetry breaker.
COP_BUNCH_IN = 24.0000
# Inches up the road ahead of the robber each cop aims. Cop 1 tails, cop 2 cuts off.
COP_1_LEAD_IN = 0.0000
COP_2_LEAD_IN = 14.0000

# How long it takes to CHANGE DIRECTION. A differential-drive car on a single
# line cannot round a corner: at a crossing it halts, settles, pivots in place
# until the sensor bar finds the road it wants, and only then drives on. drive.py
# executes exactly these pauses and the simulator charges exactly this much time,
# so a turn costs the same in the rehearsal as it does on the mat.
#
# The two pivot figures are DERIVED from one yaw rate, because 90 degrees and 180
# degrees are the same car swinging for different lengths of time.
PIVOT_RATE_DPS = 100.0000
TURN_90_MS = 900
UTURN_PIVOT_MS = 1800
JUNCTION_BRAKE_MS = 120
BANK_EXIT_MS = 1200
# A pivot turns the car without moving it OFF the crossing it just took, so
# junction detection stays deaf this long afterwards. Robot-only: the
# simulator has no sensor to re-trigger.
JUNCTION_CLEAR_MS = 400
BANK_EXIT_TURN_SIGN = 1

# How long a blocked lane is tolerated before giving up and rerouting.
BLOCKED_UTURN_MS = 2000
STALE_MS = 2000
BROADCAST_MS = 200
RADIO_GROUP = 7

# ---- micro:bit only. The simulator never reads anything below this line. ----
MOTOR_PWM_MAX = 255
MOTOR_PWM_MIN = 30
NUM_LINE_SENSORS = 5
# What the thresholded sensor reads when it is OVER THE TAPE. hal_read_line()
# normalises to 1-means-on-the-road, so nothing above this line ever has to
# know whether the mat is white roads on navy or a black line on white.
LINE_TAPE_VALUE = 0
POS_MAX_STEP_MS = 400
KP = 18.0000
ANALOG_KP = 12.0000
ANALOG_KD = 8.0000
ANALOG_MIN_CONTRAST = 150
WHITE_MIN = 3333
LINE_FILTER_NEW = 0.3500
LINE_MIN_SIGNAL = 120
BLUE_CROSS_MS = 260
JUNCTION_CONFIRM_FRAMES = 3
JUNCTION_ENTRY_PCT = 25
WHEEL_DIAMETER_CM = 4.35
WHEEL_TRACK_CM = 9.0
WHEEL_OUTSIDE_WIDTH_CM = 10.0
ROBOT_WIDTH_CM = 10.0
ROBOT_CHASSIS_LENGTH_CM = 11.0
HUSKYLENS_OVERHANG_CM = 0.5
ROBOT_LENGTH_CM = 11.5
LINE_SENSOR_TO_AXLE_CM = 5.5
JUNCTION_CENTER_MAX_MS = 2200
SENSOR_TURN_PCT = 17
SENSOR_TURN_MIN_MS = 180
SENSOR_TURN_MAX_MS = 3000
SENSOR_TURN_CONFIRM = 3
BANK_SEARCH_MAX_MS = 5000
BANK_LINE_CONFIRM_FRAMES = 3
ODOM_POLL_MS = 250
ODOM_MAX_SPEED_CM_S = 60
SPEED_KP_PCT = 1.0000
SPEED_PCT_MIN = 15
SPEED_PCT_MAX = 90
ESTOP_DIST_CM = 4.00
COLLISION_AVOID_CM = 6.00
LOST_LINE_MS = 700
PIVOT_RECOVERY_PCT = 35
LOST_EDGE_FACTOR = 2.50
# Sensor side of the stop sign. The geometry is up with STOP_LINE_IN.
STOP_SIGN_HOLD_MS = 2000
STOP_SIGN_LOCKOUT_MS = 2500
# Camera ranging: distance in inches = SIGN_CAL_K / red block width in px.
# UNCALIBRATED until measured on the real sign; unused until the block-width
# API spelling is captured from the real editor.
SIGN_CAL_K = 320.0000
SIGN_MIN_WIDTH_PX = 5
HUSKY_POLL_MS = 300
RED_LEARNED_ID = 1
HUSKYLENS_MAX_ID = 8
REROUTE_HOLD_MS = 6000
BLOCKED_SPEED_IN_S = 1.00
# === END GENERATED TABLES ===


# Sentinel for "no distance yet" / "unreachable". MakeCode has no float("inf")
# and comparisons against a plain large number behave identically here because
# every real distance on this mat is under 120 inches.
BIG = 1000000.0

# Distance epsilon for argmin/argmax ties. Ties resolve to the LOWER index,
# which is what makes cop 1 and cop 2 agree about cop 1's intent without
# exchanging a single extra radio packet.
EPS = 0.0001


# ----------------------------------------------------------------------------
# GEOMETRY
# ----------------------------------------------------------------------------

#: Junction-to-junction distances with the CLOSED roads taken out. Refreshed once
#: per decision by set_open_roads; identical to NODE_DIST_FLAT while nothing is
#: shut, which is every run until the first capture.
#:
#: Built with a loop, not `[0.0] * 25`: list repetition is one more thing the
#: MakeCode dialect does not have -- the editor turned it into a TODO node and
#: every index into the table became a type error. And SEEDED with one element,
#: not grown from `[]`: a module-level empty list types as `any[]` in the
#: editor and every read of it errors too. Both found by pasting the build into
#: the real editor, which is what the build is for.
OPEN_DIST_FLAT = [0.0]
_odf_i = 1
while _odf_i < N_NODES * N_NODES:
    OPEN_DIST_FLAT.append(0.0)
    _odf_i = _odf_i + 1


def set_open_roads(bars: List[number]):
    """Re-solve junction-to-junction distances with the closed roads removed.

    Five nodes. Floyd-Warshall over five nodes is 125 comparisons and it runs on
    a micro:bit without noticing, which is the only reason this is affordable --
    and it has to happen, because otherwise every distance in the project quietly
    routes through roads that have a wrecked robot lying in them.

    That was not a small effect. The cops kept steering toward a target by the
    shortest path on paper, arriving at a junction, finding the road they wanted
    was shut, and taking whatever was left -- which was often backwards. After
    the first capture the second robber escaped roughly one run in six. With the
    closures in the table the cops route around a shut road from several
    junctions away instead of discovering it at the last moment.

    geodesic() deliberately does NOT use this. That one is a physical distance
    between two bodies and it answers the capture rule; how far apart two robots
    are does not change because a road shut.
    """
    a = 0
    while a < N_NODES:
        b = 0
        while b < N_NODES:
            if a == b:
                OPEN_DIST_FLAT[a * N_NODES + b] = 0.0
            else:
                OPEN_DIST_FLAT[a * N_NODES + b] = BIG
            b = b + 1
        a = a + 1
    de = 0
    while de < N_DIRECTED:
        if bars[DE_EDGE[de]] == 0:
            u = DE_TAIL[de]
            v = DE_HEAD[de]
            if DE_LEN[de] < OPEN_DIST_FLAT[u * N_NODES + v]:
                OPEN_DIST_FLAT[u * N_NODES + v] = DE_LEN[de]
        de = de + 1
    k = 0
    while k < N_NODES:
        i = 0
        while i < N_NODES:
            j = 0
            while j < N_NODES:
                through = OPEN_DIST_FLAT[i * N_NODES + k] + OPEN_DIST_FLAT[k * N_NODES + j]
                if through < OPEN_DIST_FLAT[i * N_NODES + j]:
                    OPEN_DIST_FLAT[i * N_NODES + j] = through
                j = j + 1
            i = i + 1
        k = k + 1


def node_dist(a: number, b: number):
    """Shortest distance between two junctions, inches, ALONG OPEN ROADS.
    Table lookup only -- set_open_roads did the solve once for this decision."""
    return OPEN_DIST_FLAT[a * N_NODES + b]


def node_dist_physical(a: number, b: number):
    """Shortest distance ignoring closures. Used by geodesic(), which measures
    how far apart two bodies are and must not change because a road shut."""
    return NODE_DIST_FLAT[a * N_NODES + b]


def edge_coord(de: number, frac: number):
    """Position along the PHYSICAL road, measured in that road's own canonical
    direction. Two robots on the same road may hold opposite directed edges, so
    their fracs are not comparable until both are expressed this way."""
    L = DE_LEN[de]
    along = frac * L
    if DE_DIR[de] == 1:
        return L - along
    return along


def geodesic(de_a: number, frac_a: number, de_b: number, frac_b: number):
    """Shortest distance along the roads between two positions, inches.

    Both robots sit part-way along a road, so any route has to leave via one
    end and arrive via one end: four endpoint pairings. The fifth candidate is
    the direct along-road distance, which only exists when both are on the same
    physical road and is often far shorter than any route through a junction.
    """
    La = DE_LEN[de_a]
    Lb = DE_LEN[de_b]
    back_a = frac_a * La
    fwd_a = La - back_a
    back_b = frac_b * Lb
    fwd_b = Lb - back_b

    best = fwd_a + node_dist_physical(DE_HEAD[de_a], DE_TAIL[de_b]) + back_b
    d = fwd_a + node_dist_physical(DE_HEAD[de_a], DE_HEAD[de_b]) + fwd_b
    if d < best:
        best = d
    d = back_a + node_dist_physical(DE_TAIL[de_a], DE_TAIL[de_b]) + back_b
    if d < best:
        best = d
    d = back_a + node_dist_physical(DE_TAIL[de_a], DE_HEAD[de_b]) + fwd_b
    if d < best:
        best = d

    if DE_EDGE[de_a] == DE_EDGE[de_b]:
        direct = edge_coord(de_a, frac_a) - edge_coord(de_b, frac_b)
        if direct < 0.0:
            direct = -direct
        if direct < best:
            best = direct
    return best


def dist_node_to_pos(node: number, t_de: number, t_frac: number):
    """Distance from a junction to a position part-way along some road."""
    L = DE_LEN[t_de]
    back = t_frac * L
    d1 = node_dist(node, DE_TAIL[t_de]) + back
    d2 = node_dist(node, DE_HEAD[t_de]) + (L - back)
    if d2 < d1:
        return d2
    return d1


def dist_after_turn(out_de: number, t_de: number, t_frac: number):
    """Distance to a target GIVEN that you commit to driving down out_de.

    Scored from the FAR end of out_de, not from the junction you are standing
    on. This is the whole reason turn selection works: the distance from a
    junction to a target does not depend on which road you pick, so scoring
    from the junction returns the same number for all four turns and the
    argmin is meaningless. Committing to the road is the actual decision.
    """
    if DE_EDGE[out_de] == DE_EDGE[t_de]:
        # Target is on the road we are about to enter. How far down it we have
        # to drive is its coordinate in OUR direction of travel.
        c = edge_coord(t_de, t_frac)
        if DE_DIR[out_de] == 1:
            return DE_LEN[out_de] - c
        return c
    return DE_LEN[out_de] + dist_node_to_pos(DE_HEAD[out_de], t_de, t_frac)


def dist_ahead(de: number, frac: number, t_de: number, t_frac: number):
    """Distance to a target given that I commit to driving FORWARD from where I
    am now -- part-way along a road, not standing on a junction.

    dist_after_turn answers the same question for a robot sitting AT a junction,
    where "the tail of the road" and "where I am" are the same point. Part-way
    along a road they are not, and using it there measures from a node the robot
    has already passed.

    That was not academic. A robber leaving the bank is 8 in from one junction
    and 20 in from the other; scored from the nodes, both directions looked
    equally safe with a patrol car 29 in beyond the near one. It drove straight
    into it and was arrested 2.4 s after its wheels touched the line, every run.
    """
    L = DE_LEN[de]
    if DE_EDGE[t_de] == DE_EDGE[de]:
        # Same physical road. Is the target in front of me, in MY direction?
        gap = edge_coord(t_de, t_frac) - edge_coord(de, frac)
        if DE_DIR[de] == 1:
            gap = -gap
        if gap >= 0.0:
            return gap
        # BEHIND ME, and therefore not ahead of me at any distance. Falling
        # through to the general formula below gets this catastrophically wrong:
        # dist_node_to_pos takes the SHORTEST route from my head node, and the
        # shortest route to something on my own road is straight back down my own
        # road. A cop at a junction with a wreck five inches behind it was told
        # the wreck was five inches AHEAD, so it stopped, turned round, was told
        # the same thing about the other direction, and turned round again --
        # measured, once every two seconds for 140 s without ever leaving the
        # junction.
        #
        # To actually reach it going forward I would have to leave this road and
        # come back onto it, which is a different question from the one being
        # asked. BIG is the honest answer to "what is in front of me": nothing.
        return BIG
    return (1.0 - frac) * L + dist_node_to_pos(DE_HEAD[de], t_de, t_frac)


def usable_road(de: number, frac: number, t_de: number, t_frac: number):
    """How much road I ACTUALLY get in this direction before I meet that robot.

    Not the same as the distance to it, and the difference is the whole point.
    Both teams move at the same speed, so:

      * a car coming the other way down this road closes the gap from both ends.
        We meet in the MIDDLE. Half the distance is all I ever get.
      * a car ahead of me going the same way is not a barrier at all -- it stays
        exactly where it is relative to me -- so the raw distance stands, and
        that is already conservative.

    Which of the two it is comes from the car's own direction of travel: measure
    the road from IT to ME, its way round. If that is no longer than the road
    from me to it, it is pointed at me.

    Scored on distance alone, a patrol car 25 in up the road read as comfortably
    clear against a 24 in threshold -- and was 1.3 s away at a 19.6 in/s closing
    speed. The robber drove into it. Halving turns "25 inches" into "12 inches of
    road and then a police car", which is what it actually is.
    """
    mine = dist_ahead(de, frac, t_de, t_frac)
    if mine >= BIG:
        return BIG
    if DE_EDGE[t_de] != DE_EDGE[de]:
        # Not on my road. It is converging on a junction I am also heading for,
        # and whoever reaches that junction first owns it -- which is a race, not
        # a head-on, and I get another decision when I arrive. Halving here as
        # well was too pessimistic to be useful: it declared the whole hub-ward
        # half of the mat closed whenever a cop was anywhere on the far side of
        # the junction, and the robbers never once used the spokes.
        return mine
    if dist_ahead(t_de, t_frac, de, frac) <= mine + EPS:
        return 0.5 * mine
    return mine


def nearest_cop_ahead(de: number, frac: number, w_de: List[number], w_frac: List[number], w_ok: List[number]):
    """Usable road in this direction before the closest cop stops it being road.
    BIG when no cop is audible, which reads as 'that way is completely clear'."""
    best = BIG
    c = ID_COP_1
    while c <= ID_COP_2:
        if w_ok[c] == 1:
            d = usable_road(de, frac, w_de[c], w_frac[c])
            if d < best:
                best = d
        c = c + 1
    return best


def turn_is_legal(de: number, turn: number):
    """1 or 0, never a bare comparison: MakeCode types `x != -1` as boolean,
    and the caller comparing that against 1 is a type error in the editor.
    Everything in this dialect speaks integer flags."""
    if TRANSITION_FLAT[de * N_TURNS + turn] != -1:
        return 1
    return 0


def turn_result(de: number, turn: number):
    """Directed edge entered by taking `turn` at the far end of `de`, or -1."""
    return TRANSITION_FLAT[de * N_TURNS + turn]


def first_legal_turn(de: number):
    """Last-resort fallback. Every junction on this mat has at least one exit,
    so this only ever returns -1 if the topology tables are corrupt."""
    t = 0
    while t < N_TURNS:
        if TRANSITION_FLAT[de * N_TURNS + t] != -1:
            return t
        t = t + 1
    return -1


# ----------------------------------------------------------------------------
# INTERCEPTION
# ----------------------------------------------------------------------------
#
# Both teams move at the same speed. That single fact means a cop that always
# drives at where the robber IS can never catch one running laps: the gap simply
# freezes. Measured, before this existed -- a failing run settled at cop 1 26.0
# inches behind and cop 2 8.4 inches behind and stayed there, unchanged, for two
# solid minutes until the clock ran out.
#
# The escape is to drive at where the robber WILL BE. Aiming far enough ahead
# flips the shortest route onto the other side of the loop, so the cop meets the
# robber head-on instead of tailing it forever. That is the "cut it off" half of
# the pincer, and it is not a stylistic choice -- it is the only thing that
# closes an equal-speed chase on a cyclic map.

#: project_ahead writes its answer here. MakeCode has no tuple unpacking, so a
#: pair of module globals is the dialect-safe way to return two values.
PROJ_DE = 0
PROJ_FRAC = 0.0


def project_ahead(de: number, frac: number, ahead_in: number):
    """Where a robot ends up if it drives `ahead_in` inches without leaving the
    road it is on, taking the loop continuation at each junction.

    An assumption, and a deliberately simple one: the robber is presumed to keep
    going rather than to double back. It is right most of the time while a
    robber is running the loop, and being wrong only costs the interceptor a
    junction -- it re-plans at the next one anyway.
    """
    global PROJ_DE, PROJ_FRAC
    cur = de
    along = frac * DE_LEN[cur]
    left = ahead_in
    guard = 0
    while guard < 8:
        remain = DE_LEN[cur] - along
        if left <= remain:
            along = along + left
            left = 0.0
            guard = 8
        else:
            left = left - remain
            nxt = turn_result(cur, PATROL_TURN[cur])
            if nxt == -1:
                nxt = turn_result(cur, first_legal_turn(cur))
            if nxt == -1:
                guard = 8
            else:
                cur = nxt
                along = 0.0
                guard = guard + 1
    L = DE_LEN[cur]
    f = 0.0
    if L > 0.0:
        f = along / L
    if f > 1.0:
        f = 1.0
    if f < 0.0:
        f = 0.0
    PROJ_DE = cur
    PROJ_FRAC = f



#: Nothing is shut at boot. Filled properly by set_open_roads once a decision.
#: The literal rather than new_bars(), which is defined further down the file.
set_open_roads([0, 0, 0, 0, 0, 0, 0, 0])

# ----------------------------------------------------------------------------
# TARGET SELECTION
# ----------------------------------------------------------------------------

def choose_target(w_de: List[number], w_frac: List[number], w_ok: List[number]):
    """Which robber BOTH cops go after. Returns a robot id, or -1 if none left.

    Scored by the sum of both cops' distances, so the answer is the robber the
    pair can converge on soonest rather than whichever one happens to be
    nearest to each cop individually. That distinction matters: if each cop
    picked its own nearest robber they would split up, and a capture needs two
    cops on ONE robber, so the demo would never end.

    Both cops run this identically over the same broadcast world model and get
    the same answer, so no negotiation protocol is required.
    """
    best = -1
    best_score = BIG
    r = ID_ROB_1
    while r <= ID_ROB_2:
        if w_ok[r] == 1:
            score = 0.0
            c = ID_COP_1
            while c <= ID_COP_2:
                if w_ok[c] == 1:
                    score = score + geodesic(w_de[c], w_frac[c], w_de[r], w_frac[r])
                c = c + 1
            if score < best_score - EPS:
                best_score = score
                best = r
        r = r + 1
    return best


# ----------------------------------------------------------------------------
# COP
# ----------------------------------------------------------------------------

def new_bars():
    """A fresh "which roads are shut" list, one flag per physical edge.

    A LIST and not a bitmask, deliberately. The bitmask version tested membership
    with (mask / bit) % 2 == 1, which is correct only under INTEGER division --
    and the dialect this file is written in has to be valid CPython too, where /
    is float division. 38 / 4 is 9.5, 9.5 % 2 is 1.5, and the test says road 2 is
    open when it is shut. It failed silently and only for masks with a lower bit
    already set, so a single closed road worked and two did not.

    Eight roads. A list of eight flags has no arithmetic in it at all and means
    the same thing in both dialects, which is worth more here than compactness.
    """
    return [0, 0, 0, 0, 0, 0, 0, 0]


def bars_copy(bars: List[number]):
    out = new_bars()
    e = 0
    while e < N_EDGES:
        out[e] = bars[e]
        e = e + 1
    return out


def bars_add(bars: List[number], edge: number):
    """A COPY with `edge` shut. Copied rather than mutated: callers hold on to
    the hard closures and add their own temporary bars to them, and a shared list
    quietly mutated in place would make one robot's reroute bar everybody's."""
    if edge == -1:
        return bars
    out = bars_copy(bars)
    out[edge] = 1
    return out


def bars_or(a: List[number], b: List[number]):
    out = bars_copy(a)
    e = 0
    while e < N_EDGES:
        if b[e] == 1:
            out[e] = 1
        e = e + 1
    return out


def turn_is_barred(out_de: number, bars: List[number]):
    """1 if entering out_de is off limits. Physical, not directed: a road you
    cannot get down is equally impassable in either direction."""
    return bars[DE_EDGE[out_de]]


def node_bars(node: number):
    """Every physical road that meets this junction, shut."""
    bars = new_bars()
    de = 0
    while de < N_DIRECTED:
        if DE_TAIL[de] == node:
            bars[DE_EDGE[de]] = 1
        de = de + 1
    return bars


def corpse_bars(w_de: List[number], w_frac: List[number], w_dead: List[number]):
    """The roads a captured robber has CLOSED. For everybody, permanently.

    A caught robber stops where it is and stays there. It is not an obstacle to
    be squeezed past -- a line-follow course is one lane wide, there is no past
    -- it is a road closure, and it closes the road for the cops and for the
    surviving robber alike.

    AND IF IT IS LYING NEAR A JUNCTION IT CLOSES THE JUNCTION, every road that
    meets there. That is the geometry, not a flourish: a wreck 5 in from a
    junction is inside the clearance of every road that meets it, so a car coming
    down any of them has to stop short whatever it intended to do next. Closing
    only the road the body is technically on left cars driving hopefully up to
    the crossing and halting there for the rest of the demo, because their route
    was legal and the last few inches of it were not.

    A blocked junction is a legitimate thing for the demo to have to cope with
    rather than something to design away. Losing one junction never disconnects
    this mat -- the rim is a cycle and the hub is a second route -- and a robot
    caught inside a closed zone is not trapped either: see escape_turn.
    """
    bars = new_bars()
    i = ID_ROB_1
    while i <= ID_ROB_2:
        if w_dead[i] == 1:
            de = w_de[i]
            bars[DE_EDGE[de]] = 1
            # A junction with the wreck inside CORPSE_CLEAR_IN of it is closed
            # outright. The SAME radius the stopping rule uses, on purpose: a
            # robot on this road halts CORPSE_CLEAR_IN short of the body, and a
            # robot on any other road never enters the crossing at all, so
            # between them nothing ever gets nearer than that to it -- one number,
            # two mechanisms, no gap between them for something to squeeze
            # through. At 9 in this was too much: a spoke is only 12 in long, so
            # a robber caught anywhere on one shut both of its junctions and
            # every road that met them, and both-caught fell from 96% to 74%. A
            # wreck is a road closure, not a quarantine of the neighbourhood.
            L = DE_LEN[de]
            if w_frac[i] * L <= CORPSE_CLEAR_IN:
                bars = bars_or(bars, node_bars(DE_TAIL[de]))
            if (1.0 - w_frac[i]) * L <= CORPSE_CLEAR_IN:
                bars = bars_or(bars, node_bars(DE_HEAD[de]))
        i = i + 1
    return bars


def block_bars(w_de: List[number], w_frac: List[number], w_dead: List[number], avoid_edge: number):
    """Every road this robot may not enter: the ones a corpse has closed, plus
    the one it recently gave up trying to get down.

    Built once per decision by the caller and handed to every routing function,
    so a road closure cannot be honoured in one place and forgotten in another.
    The corpse half is HARD and is re-derived rather than dropped in the fallback
    paths; the reroute bar is only a preference and may be given up when there is
    no other way through.
    """
    return bars_add(corpse_bars(w_de, w_frac, w_dead), avoid_edge)


def corpse_gap_ahead(de: number, frac: number, w_de: List[number], w_frac: List[number], w_dead: List[number]):
    """Inches of road between me and the nearest corpse in FRONT of me on this
    road, or BIG if there is none.

    For stopping short, not for routing -- routing is corpse_bars's job, and no
    robot ever chooses to enter a closed road. This is for the one that was
    already on the road when the capture happened, and it is the difference
    between halting a clear body-length short of the wreck and parking against
    it.
    """
    best = BIG
    i = ID_ROB_1
    while i <= ID_ROB_2:
        if w_dead[i] == 1:
            # THIS ROAD ONLY. A wreck on a road I am not on is not something I
            # have to stop for -- I am never going to enter that road, because
            # corpse_bars has closed it, and if the wreck is actually in the
            # crossing then corpse_bars has closed the crossing too. Between them
            # those two cover it, and they cover it by ROUTING rather than by
            # stopping cars in the middle of junctions they were entitled to
            # cross.
            if DE_EDGE[w_de[i]] == DE_EDGE[de]:
                d = dist_ahead(de, frac, w_de[i], w_frac[i])
                if d < best:
                    best = d
        i = i + 1
    return best


def best_turn_toward(my_de: number, t_de: number, t_frac: number, bars: List[number]):
    """Legal turn that most reduces distance to the target, skipping any turn
    onto a barred road.

    Two independent bars, because two different things want to close a road:
    the pincer (stay off the partner's approach) and the reroute (that lane is
    physically blocked). Collapsing them into one argument meant whichever was
    set last silently cancelled the other.
    """
    best_t = -1
    best_d = BIG
    t = 0
    while t < N_TURNS:
        out = TRANSITION_FLAT[my_de * N_TURNS + t]
        if out != -1:
            if turn_is_barred(out, bars) == 0:
                d = dist_after_turn(out, t_de, t_frac)
                if d < best_d - EPS:
                    best_d = d
                    best_t = t
        t = t + 1
    return best_t


def patrol_turn_avoiding(my_de: number, bars: List[number]):
    """Outer-loop continuation, unless that road is blocked -- then any other
    legal road. A patrolling cop that keeps turning back into a stalled robot
    never completes its lap."""
    t = PATROL_TURN[my_de]
    out = turn_result(my_de, t)
    if out != -1:
        if turn_is_barred(out, bars) == 0:
            return t
    alt = 0
    while alt < N_TURNS:
        out = TRANSITION_FLAT[my_de * N_TURNS + alt]
        if out != -1:
            if alt != TURN_UTURN:
                if turn_is_barred(out, bars) == 0:
                    return alt
        alt = alt + 1
    return first_legal_turn(my_de)


def inbound_turn(my_de: number, bars: List[number]):
    """The turn at this junction that puts the cop on a spoke into the hub.

    Found by asking which turn lands on a road whose HEAD is the hub, rather
    than being written down as "turn right". Written down it would be wrong the
    moment a cop is going round the loop the other way, or the mat is
    re-measured with the hub off centre -- and the config file explicitly allows
    an off-centre hub.

    Falls back to carrying on round the loop when this junction has no spoke, or
    the spoke is barred. The cop gets another chance at the next junction, which
    is a better failure than stopping.
    """
    t = 0
    while t < N_TURNS:
        if t != TURN_UTURN:
            out = TRANSITION_FLAT[my_de * N_TURNS + t]
            if out != -1:
                if DE_HEAD[out] == NODE_HUB:
                    if turn_is_barred(out, bars) == 0:
                        return t
        t = t + 1
    return patrol_turn_avoiding(my_de, bars)


def edge_is_occupied(edge: number, me: number, w_de: List[number], w_ok: List[number]):
    """1 if any robot other than `me` that we can currently hear is on this road."""
    i = 0
    while i < N_ROBOTS:
        if i != me:
            if w_ok[i] == 1:
                if DE_EDGE[w_de[i]] == edge:
                    return 1
        i = i + 1
    return 0


def hub_exit_turn(me: number, my_de: number, w_de: List[number], w_frac: List[number], w_ok: List[number], bars: List[number]):
    """Which way to leave the four-way stop at the hub: the clear exit whose far
    junction is FURTHEST from where the other cop actually is.

    Two separate things make this not "carry straight on".

    The cheap one: the cops arrive down opposite spokes, so the road cop 1 would
    leave by is the very road cop 2 is sitting on waiting its turn. Driving
    straight through put them nose to nose on it every single time and the demo
    stalled in the junction with neither able to move.

    The expensive one: where the pair END UP decides whether a capture is
    possible at all. Both cops leaving on the same side of the loop is the
    equal-speed stern chase -- both behind the robber, neither able to close,
    every distance frozen to the tenth of an inch for the rest of the episode.
    Measured at 83% both-caught with 7.5% of runs taking nobody at all. Sending
    them out opposite each other restores the half-lap separation the pincer
    needs, and it is also what "cross the intersection and split up" looks like.

    Scored against the partner's real POSITION, not against the junction it is
    heading for. The two cops cross seconds apart, so by the time the second one
    goes the first is somewhere along a road rather than at a node -- and
    steering away from its destination sent cop 2 out on the very road cop 1 had
    just taken, both exits scoring equal.
    """
    other = ID_COP_1
    if me == ID_COP_1:
        other = ID_COP_2
    know_other = w_ok[other]

    best_t = -1
    best_score = -1.0
    t = 0
    while t < N_TURNS:
        if t != TURN_UTURN:
            out = TRANSITION_FLAT[my_de * N_TURNS + t]
            if out != -1:
                if turn_is_barred(out, bars) == 0:
                    if edge_is_occupied(DE_EDGE[out], me, w_de, w_ok) == 0:
                        score = 0.0
                        if know_other == 1:
                            score = dist_node_to_pos(DE_HEAD[out], w_de[other],
                                                     w_frac[other])
                        if score > best_score + EPS:
                            best_score = score
                            best_t = t
        t = t + 1
    if best_t != -1:
        return best_t

    # Every way out is occupied. Straight beats stopping in the junction; the
    # collision layer will hold us off whatever is actually in the way.
    if turn_is_legal(my_de, TURN_STRAIGHT) == 1:
        return TURN_STRAIGHT
    return first_legal_turn(my_de)


# ----------------------------------------------------------------------------
# PATROL PLAN
# ----------------------------------------------------------------------------
#
# Both cops must complete the entire outer loop before an inner road is legal.
# State is indexed by cop id so this same implementation runs in the simulator
# (both agents in one process) and in each independently flashed micro:bit.
patrol_outer_count = [0, 0]
patrol_last_de = [-1, -1]
patrol_rejoining = [0, 0]


def patrol_plan_reset():
    patrol_outer_count[0] = 0
    patrol_outer_count[1] = 0
    patrol_last_de[0] = -1
    patrol_last_de[1] = -1
    patrol_rejoining[0] = 0
    patrol_rejoining[1] = 0


def patrol_plan_turn(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number], bars: List[number]):
    """Full outer lap, one safe centre transaction, then repeat."""
    my_de = w_de[me]
    if patrol_last_de[me] == -1:
        patrol_last_de[me] = my_de
        if my_de < 8:
            patrol_outer_count[me] = 1
    elif patrol_last_de[me] != my_de:
        patrol_last_de[me] = my_de
        if my_de < 8:
            if patrol_rejoining[me] == 1:
                patrol_outer_count[me] = 1
                patrol_rejoining[me] = 0
            else:
                patrol_outer_count[me] = patrol_outer_count[me] + 1

    if DE_HEAD[my_de] == NODE_HUB:
        patrol_rejoining[me] = 1
        return hub_exit_turn(me, my_de, w_de, w_frac, w_ok, bars)

    if my_de < 8:
        if patrol_outer_count[me] >= PATROL_LAP_JUNCTIONS:
            return inbound_turn(my_de, bars)
        return patrol_turn_avoiding(my_de, bars)

    # Outbound centre spoke: rejoin clockwise at the rim.
    return patrol_turn_avoiding(my_de, bars)


def dist_to_next_node(de: number, frac: number):
    """Inches of road left before the junction this road is heading into."""
    return (1.0 - frac) * DE_LEN[de]


def at_sign_line(de: number, frac: number):
    """1 when this robot has reached the stop line at a SIGNED junction.

    Signs face particular incoming roads. A robot on any other approach passes
    the same junction freely.
    """
    if SIGN_ON_DE[de] == 0:
        return 0
    if dist_to_next_node(de, frac) > STOP_LINE_IN:
        return 0
    return 1


def in_node_box(node: number, de: number, frac: number):
    """1 while a robot is within STOP_CLEAR_IN of that junction, either side.

    Both approaching and leaving count. A junction is one crossing point, and a
    robot that has entered but not yet left is exactly as much in the way as
    one that is about to enter.
    """
    L = DE_LEN[de]
    if DE_HEAD[de] == node:
        if (1.0 - frac) * L <= STOP_CLEAR_IN:
            return 1
        return 0
    if DE_TAIL[de] == node:
        if frac * L <= STOP_CLEAR_IN:
            return 1
    return 0


def in_sign_zone(de: number, frac: number):
    """1 while this robot is within STOP_CLEAR_IN of a SIGNED junction, either
    side of it. This is the region where a stationary robot ahead is somebody
    doing the four-way stop, not a blocked lane -- the blocked-lane U-turn is
    suppressed here, because turning round out of a queue at a stop sign was
    exactly the wrong reading of the situation."""
    if SIGN_AT_NODE[DE_HEAD[de]] == 1:
        if in_node_box(DE_HEAD[de], de, frac) == 1:
            return 1
    if SIGN_AT_NODE[DE_TAIL[de]] == 1:
        if in_node_box(DE_TAIL[de], de, frac) == 1:
            return 1
    return 0


def sign_speed_cap(phase: number, dist_in: number):
    """Speed cap on the approach to a stop sign, or -1 for "no cap".

    dist_in is inches of road left before the signed junction (BIG when the
    road ahead has no sign). The band is the same shape as the corpse rule:
    ease off while the sign is still a road away, arrive at the line slowly,
    stop AT it -- not far before, not skidding past.

    Outside PATROL there is no cap at all. During PURSUIT both teams ignore
    the signs: the cops have their sirens on and the robbers are robbers.
    The caller decides when the STOP is over (right_of_way_hold) and applies
    its lockout so a sign just crossed does not re-arm while pulling away.
    """
    if phase != PHASE_PATROL:
        return -1
    if dist_in > SIGN_VIS_IN:
        return -1
    if dist_in > STOP_SLOW_IN:
        return SPD_CRUISE
    if dist_in > STOP_LINE_IN:
        return SPD_SLOW
    return SPD_STOP


def wait_token(held_ms: number):
    """How long I have been stopped at a sign line, in WAIT_TOK_MS units,
    capped at the single decimal digit the radio packet has room for. Rounded
    DOWN, so nobody over-claims their place in the queue."""
    t = int(held_ms / WAIT_TOK_MS)
    if t > 9:
        t = 9
    return t


def right_of_way_hold(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number], w_wait: List[number], held_ms: number):
    """1 = sit still at the sign line, 0 = cross. First to stop goes first.

    Rules, in order:

      * everybody waits STOP_HOLD_MS at the line. That is the stop itself, and
        it is the whole reason the sign is red and the camera is fitted.
      * a junction with somebody physically inside it is occupied. Wait for it
        to clear -- it is one crossing point.
      * among robots waiting at lines into the SAME junction, the one that has
        waited longest goes first, read off the wait token in their position
        broadcasts. Ties break to the lower robot id.

    Why this cannot deadlock: the occupied-box rule clears when the winner
    drives through (the box is STOP_CLEAR_IN deep, not the whole road); the
    token comparison is a strict total order once ids break ties; and a robot
    that cannot hear its rival does not wait on it -- a silent radio must not
    be able to park a robot at a stop sign for the rest of the demo.

    Known race, accepted: tokens quantise waiting time into WAIT_TOK_MS steps
    and travel one broadcast behind, so two robots that stopped within a step
    of each other can briefly both believe they win. The window is one token
    wide; the occupied-box rule catches whoever is second across it, and the
    contact layer is the backstop under that. An acknowledged claim protocol
    would close the window, on a radio with no acknowledgements.

    Why not the right-hand rule (which a deleted sim prototype implemented):
    it needs arrival bearings, it has no answer for two cars dead opposite
    each other -- neither is on the other's right -- and it can starve one
    approach behind a busy one. Waited-longest with an id tie-break is a
    strict total order: somebody always goes, and it is the robot that has
    genuinely been there longest, which is also what the graded traffic law
    actually says.
    """
    if at_sign_line(w_de[me], w_frac[me]) == 0:
        return 0
    if held_ms < STOP_HOLD_MS:
        return 1
    node = DE_HEAD[w_de[me]]
    my_tok = wait_token(held_ms)
    i = 0
    while i < N_ROBOTS:
        if i != me:
            if w_ok[i] == 1:
                # Occupied junction: a rival inside the box that is NOT itself
                # queued at a line (its wait token is zero -- it is crossing,
                # or pulling away). A rival that IS queued also sits inside the
                # box, because the stop line is exactly the box edge; counting
                # it as an occupant deadlocked every four-way meet on the spot,
                # both cops each holding for the other, forever. Queued rivals
                # are settled by the token comparison below instead.
                if w_wait[i] == 0:
                    if in_node_box(node, w_de[i], w_frac[i]) == 1:
                        return 1
                if w_wait[i] > 0:
                    if DE_HEAD[w_de[i]] == node:
                        if at_sign_line(w_de[i], w_frac[i]) == 1:
                            if w_wait[i] > my_tok:
                                return 1
                            if w_wait[i] == my_tok:
                                if i < me:
                                    return 1
        i = i + 1
    return 0


def right_of_way_hold_fixed(me: number, w_de: List[number],
                            w_frac: List[number], w_ok: List[number],
                            w_wait: List[number],
                            w_arrival: List[number], held_ms: number,
                            my_arrival: number):
    """Race-free hardware arbitration using one fixed arrival timestamp."""
    if held_ms < STOP_HOLD_MS:
        return 1
    node = DE_HEAD[w_de[me]]
    i = 0
    while i < N_ROBOTS:
        if i != me and w_ok[i] == 1:
            if w_wait[i] == 0:
                if in_node_box(node, w_de[i], w_frac[i]) == 1:
                    return 1
            elif DE_HEAD[w_de[i]] == node:
                difference = w_arrival[i] - my_arrival
                if difference < 0:
                    if 0 - difference > ARRIVAL_TIE_TOKENS:
                        return 1
                absolute = difference
                if absolute < 0:
                    absolute = 0 - absolute
                if absolute <= ARRIVAL_TIE_TOKENS and i < me:
                    return 1
        i = i + 1
    return 0


def escape_turn(my_de: number, w_de: List[number], w_frac: List[number], w_dead: List[number]):
    """Every road out is shut. Take the one that puts the most road between me
    and the nearest wreck.

    A closed junction must not be a trap. A robot that was standing at a crossing
    when a robber was caught beside it has every exit barred, including the one
    it came in on -- and "refuse all of them" means it stands there for the rest
    of the demo, which is what it did: 136 seconds, measured.

    So the closure is a rule about not driving INTO a wreck, not a rule about
    being sealed in. Ranking the exits by how much clear road each one gives
    means the robot leaves the area by the longest way away from the body, which
    is exactly what a driver would do, and it needs no special case for "am I
    inside a closed zone" because when nothing is closed every exit scores BIG
    and the first legal one wins.
    """
    best_t = -1
    best = 0.0 - BIG
    t = 0
    while t < N_TURNS:
        out = TRANSITION_FLAT[my_de * N_TURNS + t]
        if out != -1:
            g = corpse_gap_ahead(out, 0.0, w_de, w_frac, w_dead)
            if t == TURN_UTURN:
                g = g - ROBBER_UTURN_PENALTY_IN
            if g > best + EPS:
                best = g
                best_t = t
        t = t + 1
    if best_t == -1:
        return first_legal_turn(my_de)
    return best_t


def cop_turn(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number], w_dead: List[number], target: number, phase: number, bars: List[number]):
    """Which way this cop turns at the junction it is arriving at.

    PATROL  -- follow this cop's fixed five-road circuit through the hub.
    PURSUIT -- cop 1 takes the shortest road to the target. Cop 2 takes the
               shortest road that is NOT cop 1's, so the two of them arrive
               from different directions instead of nose to tail.

    blocked_edge is a road this cop recently failed to get down (a captured
    robber parked across it, most likely). It stays barred for a few seconds so
    the cop actually routes around rather than U-turning, driving back, and
    hitting the same obstacle forever.

    The pincer switches itself off inside PINCER_MIN_IN. Past that point the
    capture test wants both cops close, and deliberately holding one on a
    longer road would keep it out of range exactly when it is needed.
    """
    my_de = w_de[me]
    if phase != PHASE_PURSUIT:
        return patrol_plan_turn(me, w_de, w_frac, w_ok, bars)
    if target == -1:
        return patrol_plan_turn(me, w_de, w_frac, w_ok, bars)

    t_de = w_de[target]
    t_frac = w_frac[target]

    # Cop 1 tails, cop 2 cuts off. The lead distance is what turns cop 2 from a
    # second tail into an interceptor: aim far enough up the robber's road and
    # the shortest way there is round the other side of the loop.
    #
    # Dropped inside the capture radius. At that range the aim point has to be
    # the robber itself or the pair never both satisfy the radius test at the
    # same instant, which is the whole capture condition.
    raw_d = geodesic(my_de, w_frac[me], t_de, t_frac)
    lead = COP_1_LEAD_IN
    if me == ID_COP_2:
        lead = COP_2_LEAD_IN
    if raw_d <= CAPTURE_RADIUS_IN:
        lead = 0.0
    if lead > 0.0:
        project_ahead(t_de, t_frac, lead)
        t_de = PROJ_DE
        t_frac = PROJ_FRAC

    pincer_edge = -1
    if me == ID_COP_2:
        if w_ok[ID_COP_1] == 1:
            my_d = geodesic(my_de, w_frac[me], t_de, t_frac)
            sep = geodesic(my_de, w_frac[me], w_de[ID_COP_1], w_frac[ID_COP_1])
            # Split off cop 1's road either because there is plenty of road left
            # to make the detour back up, or -- more importantly -- because we
            # are right on top of each other. Two cops running identical logic
            # from a symmetric start converge onto the same point and then jam,
            # and separation is the only thing that breaks the symmetry.
            #
            # Never inside the capture radius, though: the last few inches are
            # exactly when the rule needs both of us close, and holding one cop
            # out on a longer road there is how you lose a capture you had.
            split = 0
            if my_d > CAPTURE_RADIUS_IN:
                if my_d > PINCER_MIN_IN:
                    split = 1
                if sep < COP_BUNCH_IN:
                    split = 1
            if split == 1:
                # Re-run cop 1's own decision from its broadcast position. It is
                # deterministic and we hold the same inputs it does, so this
                # reproduces its answer without asking it for anything.
                pt = best_turn_toward(w_de[ID_COP_1], t_de, t_frac, bars)
                if pt != -1:
                    pincer_edge = DE_EDGE[turn_result(w_de[ID_COP_1], pt)]

    t = best_turn_toward(my_de, t_de, t_frac, bars_add(bars, pincer_edge))
    if t == -1:
        # Nothing left once the partner's road is excluded. Converging beats
        # standing still, so drop the pincer but keep the physical block.
        t = best_turn_toward(my_de, t_de, t_frac, bars)
    if t == -1:
        # The reroute bar is the only thing left in the way. Drop it -- it is a
        # preference, and the timer will have expired by the time we get back
        # there. The CORPSE bars stay: there is a wreck in those roads.
        t = best_turn_toward(my_de, t_de, t_frac,
                             corpse_bars(w_de, w_frac, w_dead))
    if t == -1:
        t = escape_turn(my_de, w_de, w_frac, w_dead)
    return t


def corpse_speed(de: number, frac: number, w_de: List[number], w_frac: List[number], w_dead: List[number]):
    """Speed forced by a corpse ahead on this road, or -1 for "nothing to say".

    Two bands, and they are the same shape as the stop sign: ease off while it
    is still a road away, come to rest a clear CORPSE_CLEAR_IN short of it. Then
    stay there -- the road is closed, and the blocked-lane timer will turn the
    robot round and route it somewhere else within BLOCKED_UTURN_MS.

    Nobody is expected to reach this often. corpse_bars stops anyone CHOOSING a
    closed road, so the only way onto one is to have been on it already when the
    capture happened. This is the rule for that robot.
    """
    gap = corpse_gap_ahead(de, frac, w_de, w_frac, w_dead)
    if gap >= BIG:
        return -1
    if gap <= CORPSE_CLEAR_IN:
        return SPD_STOP
    if gap <= CORPSE_CLEAR_IN + STOP_SLOW_IN:
        return SPD_SLOW
    return -1


def cop_gap_speed_cap(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number]):
    """Patrol spacing behind the partner, from radio positions alone: the cap
    this cop's speed must not exceed, or -1 for "no cap".

    Measured with usable_road, not raw distance, so a partner coming the OTHER
    way reads as half the gap it looks like -- the same arithmetic the robbers
    trust their lives to. Two bands, corpse-shaped: ease off inside
    GAP_SLOW_IN, hold inside GAP_HOLD_IN.

    Only the FOLLOWER stops: if the partner is pointed at me, we are not in a
    tail, and two cops both applying a STOP would park nose to nose in the
    middle of a road with nothing to un-park them. The follower test is which
    of us has the other AHEAD by the shorter road; the head-on case degrades
    to SLOW and resolves at the next junction.

    A partner we cannot hear casts no cap at all. A silent radio must not be
    able to park a cop, which is the same doctrine as the stop-sign hold.
    """
    other = ID_COP_1
    if me == ID_COP_1:
        other = ID_COP_2
    if w_ok[other] == 0:
        return -1
    gap = usable_road(w_de[me], w_frac[me], w_de[other], w_frac[other])
    if gap >= BIG:
        return -1
    if gap > GAP_SLOW_IN:
        return -1
    if gap > GAP_HOLD_IN:
        return SPD_SLOW
    theirs = dist_ahead(w_de[other], w_frac[other], w_de[me], w_frac[me])
    mine = dist_ahead(w_de[me], w_frac[me], w_de[other], w_frac[other])
    if theirs <= mine + EPS:
        return SPD_SLOW
    return SPD_STOP


def cop_speed(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number], w_dead: List[number], target: number, phase: number):
    """Speed index for a cop.

    In PURSUIT a cop never STOPs: with equal speeds on both teams, a stationary
    cop is a cop that has left the chase. The two places a cop does stop are
    the stop sign (right_of_way_hold's decision, made by the caller) and the
    patrol gap hold behind its partner -- all this does otherwise is pick the
    cruising band.
    """
    # A closed road outranks everything else here, including the rule that a cop
    # in pursuit never stops. It is not a tactical choice: there is a wrecked
    # robot across the lane and the course is one lane wide.
    hazard = corpse_speed(w_de[me], w_frac[me], w_de, w_frac, w_dead)
    if hazard != -1:
        return hazard

    if phase != PHASE_PURSUIT:
        cap = cop_gap_speed_cap(me, w_de, w_frac, w_ok)
        if cap != -1:
            return cap
        if w_de[me] >= 8:
            return SPD_SLOW
        return SPD_CRUISE
    if target == -1:
        return SPD_CRUISE
    d = geodesic(w_de[me], w_frac[me], w_de[target], w_frac[target])
    if d < COP_EASE_IN:
        # Close enough that flat-out would shunt the robber down the road
        # instead of holding station beside it while the partner arrives.
        return SPD_CRUISE
    return SPD_FAST


# ----------------------------------------------------------------------------
# ROBBER
# ----------------------------------------------------------------------------

def nearest_cop_after_turn(out_de: number, w_de: List[number], w_frac: List[number], w_ok: List[number]):
    """Usable road down out_de before the closest cop stops it being road.

    A robber choosing a turn is standing ON the junction, which is the tail of
    out_de -- so this is nearest_cop_ahead from frac 0, and deliberately the
    same function the bank exit uses. The first decision of the escape and every
    one after it are then made by identical arithmetic.
    """
    return nearest_cop_ahead(out_de, 0.0, w_de, w_frac, w_ok)


def robber_partner(me: number):
    if me == ID_ROB_1:
        return ID_ROB_2
    return ID_ROB_1


def road_touches_hub(de: number):
    """1 if this road is one of the spokes -- either end of it is the hub."""
    if DE_HEAD[de] == NODE_HUB:
        return 1
    if DE_TAIL[de] == NODE_HUB:
        return 1
    return 0


def route_bonus(me: number, my_de: number, out_de: number):
    """Inches of equivalent safety for a road matching this robber's half of the
    city, at the FIRST junction out of the bank only. ROB_1 goes through the
    middle, ROB_2 stays on the rim.

    THE SPLIT IS ONE DECISION, NOT A ROUTING POLICY. Two robbers who bolt from
    the same building in the same direction are one problem for the cops to
    solve; sending them through different junctions makes it two, and the pincer
    that beats a single evader has to be taken apart and used twice. That is
    worth a lot, and it is worth it once.

    Which is why it switches off as soon as they are off the bank's own road.
    Applied for the whole chase it is not a split, it is a standing order to
    prefer the middle of the city -- and the middle is the most dangerous ground
    on this mat. Everything is within about 30 in of the hub and the capture
    radius is 18, so a robber that keeps choosing spokes keeps walking back into
    range: measured at 44% of its time on the spokes, and the first capture came
    twice as fast. A robber goes THROUGH the intersection. It does not live in
    it.

    "Still on the bank's road" comes from the world model and needs no memory, so
    the robot and the simulator cannot disagree about when it has expired.

    It is LARGER than ROBBER_AVOID_IN and that is safe, because it is applied
    strictly inside the gate: robber_turn ranks only roads that already have
    enough usable road down them, and this reorders those. A preference may
    choose between survivable roads. It may never choose which way to die.

    Measured: the two robbers leave through different junctions in about 55% of
    runs. The rest of the time the spoke genuinely is not safe at that moment and
    both stay on the rim, which is the right answer and not something to tune
    away.
    """
    if ROBBER_SCATTER_ENABLE == 0:
        return 0.0
    if DE_EDGE[my_de] != DE_EDGE[BANK_DE]:
        return 0.0
    spoke = road_touches_hub(out_de)
    if me == ID_ROB_1:
        if spoke == 1:
            return ROBBER_ROUTE_BIAS_IN
        return 0.0
    if spoke == 1:
        return 0.0 - ROBBER_ROUTE_BIAS_IN
    return 0.0


def robber_turn(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number], w_dead: List[number], phase: number, bars: List[number]):
    """Which way this robber turns. Maximise distance from the nearest cop,
    with three corrections that matter more than the raw score:

      1. A road with a cop already close down it is refused outright, however
         well it scores on paper -- that is driving into the closing jaw.
      2. U-turns are penalised. Flipping direction is often optimal against a
         single pursuer, and a robber that does it at every junction looks
         broken rather than clever.
      3. When the two robbers are close together they refuse each other's road,
         so one capture does not hand the cops the second robber standing next
         to the first.
    """
    my_de = w_de[me]
    if phase != PHASE_PURSUIT:
        return TURN_STRAIGHT

    partner = robber_partner(me)

    scatter = 0
    if ROBBER_SCATTER_ENABLE == 1:
        if w_ok[partner] == 1:
            if geodesic(my_de, w_frac[me], w_de[partner], w_frac[partner]) < ROBBER_SCATTER_IN:
                scatter = 1

    # PASS 1 -- only roads with real room down them, ranked with the preferences.
    #
    # ROBBER_AVOID_IN is a GATE here, not a term in the score, and that
    # distinction is the whole function. It used to be a large subtraction, which
    # works right up until every road is bad -- and then every candidate carries
    # the same huge negative, the ranking between them collapses, and whatever
    # small preferences are left decide. Measured: cornered at the east junction
    # with 11, 23 and 18 inches of road available, the robber took the ELEVEN,
    # because that was the one its route preference liked. It drove down a spoke
    # into the hub with both cops converging on it and was arrested 1.6 s later.
    #
    # Preferences may choose between roads that are all survivable. They may
    # never choose which way to die.
    best_t = -1
    best_s = -BIG
    t = 0
    while t < N_TURNS:
        out = TRANSITION_FLAT[my_de * N_TURNS + t]
        if out != -1:
            if turn_is_barred(out, bars) == 0:
                s = nearest_cop_after_turn(out, w_de, w_frac, w_ok)
                if s >= ROBBER_AVOID_IN:
                    if t == TURN_UTURN:
                        s = s - ROBBER_UTURN_PENALTY_IN
                    if scatter == 1:
                        if DE_EDGE[out] == DE_EDGE[w_de[partner]]:
                            s = s - ROBBER_SCATTER_IN
                    s = s + route_bonus(me, my_de, out)
                    if s > best_s + EPS:
                        best_s = s
                        best_t = t
        t = t + 1
    if best_t != -1:
        return best_t

    # PASS 2 -- boxed in. Take the most road there is, and drop every preference:
    # not the partner's road, not this robber's half of the city. Both exist to
    # make two robbers harder to catch than one, and neither is worth anything to
    # a robber that is about to be caught right now.
    #
    # The U-turn penalty stays, small, because turning round is often genuinely
    # the best escape here and the penalty is only there to stop a robber
    # flip-flopping at every junction when nothing is chasing it closely.
    t = 0
    while t < N_TURNS:
        out = TRANSITION_FLAT[my_de * N_TURNS + t]
        if out != -1:
            # A CLOSED road is not a worse option, it is not an option. Skipped
            # outright here rather than penalised, which is what the reroute bar
            # gets, because that one is only a preference.
            if turn_is_barred(out, corpse_bars(w_de, w_frac, w_dead)) == 0:
                s = nearest_cop_after_turn(out, w_de, w_frac, w_ok)
                if t == TURN_UTURN:
                    s = s - ROBBER_UTURN_PENALTY_IN
                if turn_is_barred(out, bars) == 1:
                    s = s - ROBBER_AVOID_IN
                if s > best_s + EPS:
                    best_s = s
                    best_t = t
        t = t + 1
    if best_t == -1:
        best_t = escape_turn(my_de, w_de, w_frac, w_dead)
    return best_t


def robber_speed(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number], w_dead: List[number], phase: number):
    """Robbers run flat out whenever they are loose. There is no situation
    where a slower robber survives longer -- the cops move at the same speed."""
    if phase != PHASE_PURSUIT:
        return SPD_STOP
    hazard = corpse_speed(w_de[me], w_frac[me], w_de, w_frac, w_dead)
    if hazard != -1:
        return hazard
    return SPD_FAST


def robber_exit_de(me: number, w_de: List[number], w_frac: List[number], w_ok: List[number]):
    """Which way round to join the line when coming off the bank.

    SAFETY, AND NOTHING ELSE. Both robbers ask the same question about the same
    building and get the same answer, so they leave together and in the same
    direction. Whichever way has more usable road wins.

    Measured with dist_ahead from the parking spot, NOT from the ends of the
    arc: the bank is 8 in from one junction and 20 in from the other, and
    measuring from the nodes made a patrol car bearing down on the near one look
    like a car 29 in away. The robber drove into it and was arrested 2.4 s after
    reaching the line, every run.

    THE TWO ROBBERS ARE NOT SPLIT HERE, and that was tried first. Sending ROB_1
    out of the hub-ward end and ROB_2 the other way splits them immediately and
    looks exactly right -- but on this mat the hub-ward end of the bank arc is
    also where the cops come back out of the hub, about 9 in away, so the split
    was really a rule for deciding which robber to sacrifice. It cost 20 points
    of both-caught and killed ROB_1 within 4 s.

    They split at the FIRST JUNCTION instead, by route_bonus, where there is a
    real choice between the spoke into the middle and the arc round the rim and
    both of them have been scored for safety first. That is also the more
    faithful reading of "one goes through the intersection": through it, on the
    far side of a junction, rather than out of a building.
    """
    a = BANK_DE
    b = DE_REVERSE[BANK_DE]
    if nearest_cop_ahead(b, 1.0 - BANK_FRAC, w_de, w_frac, w_ok) > \
            nearest_cop_ahead(a, BANK_FRAC, w_de, w_frac, w_ok) + EPS:
        return b
    return a


def bank_exit_clear_in(w_de: List[number], w_frac: List[number], w_ok: List[number]):
    """Usable road out of the bank, the BETTER of the two directions along its
    road, measured from the join point with the same arithmetic robber_exit_de
    uses to choose between them. Asks about the BANK, not about any robber, so
    both robbers get the same answer on the same decision."""
    a = nearest_cop_ahead(BANK_DE, BANK_FRAC, w_de, w_frac, w_ok)
    b = nearest_cop_ahead(DE_REVERSE[BANK_DE], 1.0 - BANK_FRAC, w_de, w_frac, w_ok)
    if b > a:
        return b
    return a


def robber_breakout_clear(w_de: List[number], w_frac: List[number], w_ok: List[number]):
    """1 when this decision's radio picture says leaving the bank is
    survivable: at least one way out has BREAKOUT_CLEAR_IN of USABLE road.

    Usable road, not distance -- that is the whole fix. The release this
    replaces (an operator button the robbers obeyed instantly, and before
    that a timer) kept firing with a patrol car about 9 inches from the bank:
    at equal speeds, "9 inches away and closing" is 4.5 inches of road and
    then a police car, and the first robber out was arrested within seconds,
    every single run. usable_road already halves the gap to an oncoming car,
    so that moment scores 4.5 against a 30-inch bar and is refused. Do not
    re-tune BREAKOUT_CLEAR_IN below the teens or that failure comes back.

    Stale radio reads as clear (nearest_cop_ahead returns BIG with nobody
    audible) -- the patience timer in robber_breakout bounds how wrong that
    can go, and a robber that cannot hear the world has no better information
    to wait for.
    """
    if bank_exit_clear_in(w_de, w_frac, w_ok) >= BREAKOUT_CLEAR_IN:
        return 1
    return 0


def robber_breakout(clear_streak: number, armed_ms: number):
    """1 = go, now. The robbers are ARMED by the pursuit broadcast but pick
    their own moment: BREAKOUT_STREAK consecutive clear decisions -- one clear
    radio frame is one packet, not a gap in traffic -- or BREAKOUT_PATIENCE_MS
    since arming, so the show never stalls at the bank. Both robbers run this
    on near-identical inputs, so they leave together, and robber_exit_de
    already sends them out the same way."""
    if armed_ms >= BREAKOUT_PATIENCE_MS:
        return 1
    if clear_streak >= BREAKOUT_STREAK:
        return 1
    return 0


# ----------------------------------------------------------------------------
# CAPTURE  (evaluated by the base station; duplicated nowhere else)
# ----------------------------------------------------------------------------

def cops_within_radius(w_de: List[number], w_frac: List[number], w_ok: List[number], r: number):
    """How many cops are currently inside CAPTURE_RADIUS_IN of robber r."""
    n = 0
    c = ID_COP_1
    while c <= ID_COP_2:
        if w_ok[c] == 1:
            if geodesic(w_de[c], w_frac[c], w_de[r], w_frac[r]) <= CAPTURE_RADIUS_IN:
                n = n + 1
        c = c + 1
    return n


def capture_test(w_de: List[number], w_frac: List[number], w_ok: List[number], r: number):
    """1 if robber r satisfies the instantaneous capture condition.

    This is only half the rule. The caller must also require it to hold for
    CAPTURE_HOLD_S continuously -- positions arrive over an unacknowledged
    radio link and one corrupted packet must not be able to end a run.
    """
    if w_ok[r] != 1:
        return 0
    if cops_within_radius(w_de, w_frac, w_ok, r) >= COPS_REQUIRED_FOR_CAPTURE:
        return 1
    return 0


# ----------------------------------------------------------------------------
# LOCALIZATION
# ----------------------------------------------------------------------------

def frac_from_elapsed(de: number, elapsed_ms: number, speed_ips: number):
    """How far along the current road we must be, from time and commanded speed.

    Deliberately NOT from the wheel encoders. The Maqueen extension exposes a
    real-time SPEED, not a cumulative tick count, so anything built on
    differencing it is measuring acceleration and calling it distance. This
    estimate is cruder but its error is bounded and it resets to exactly zero at
    every junction, so it can never accumulate across the mat.
    """
    L = DE_LEN[de]
    if L <= 0.0:
        return 0.0
    f = (elapsed_ms / 1000.0) * speed_ips / L
    if f < 0.0:
        return 0.0
    if f > 1.0:
        return 1.0
    return f


def edge_travel_ms(de: number, speed_ips: number):
    """Nominal time to drive the whole of a road. A junction that has not
    arrived by a comfortable multiple of this means we are lost."""
    if speed_ips <= 0.0:
        return 1000000
    return int(1000.0 * DE_LEN[de] / speed_ips)


# --------------------------------------------------------------------------
# ---- policy_table.py
# --------------------------------------------------------------------------

# ============================================================================
# Replaceable pursuit-policy data.
#
# The hardware/motion/radio code never changes when a new policy is trained.
# The exporter only replaces these mode values and parallel key/action lists.
# An action is TURN * N_SPEEDS + SPEED, so it contains one junction choice and
# one requested road speed. A missing key safely falls back to rules.py.
# ============================================================================

POLICY_STRICT = 0
POLICY_TABLE = 1

# Keep STRICT until a table produced with the exact policy_state_key() encoder
# has been validated in simulation.
COP_PURSUIT_POLICY_MODE = POLICY_STRICT
ROBBER_PURSUIT_POLICY_MODE = POLICY_STRICT

# MakeCode cannot infer a type from a module-level empty list. The -1 key is an
# unreachable sentinel and therefore behaves exactly like an empty table.
COP_POLICY_KEYS = [-1]
COP_POLICY_ACTIONS = [0]
ROBBER_POLICY_KEYS = [-1]
ROBBER_POLICY_ACTIONS = [0]


# --------------------------------------------------------------------------
# ---- policy.py
# --------------------------------------------------------------------------

# ============================================================================
# High-level policy boundary.
#
# Everything below this boundary is a decision: target, junction turn, speed.
# Everything outside it is a skill: radio, odometry, line following, braking,
# collision avoidance, bank launch, and physically executing a turn.
#
# A learned policy may only replace policy_table.py. If a state is absent or a
# learned action names an illegal road, the strict rules remain the fallback.
# ============================================================================

policy_speed_choice = -1


def policy_lookup(keys: List[number], actions: List[number], key: number):
    i = 0
    while i < len(keys):
        if keys[i] == key:
            if i < len(actions):
                return actions[i]
            return -1
        i = i + 1
    return -1


def policy_frac_bucket(frac: number):
    b = int(frac * 4)
    if b < 0:
        b = 0
    if b > 3:
        b = 3
    return b


def policy_nearest_cop(me: number, w_de: List[number],
                       w_frac: List[number], w_ok: List[number]):
    best_id = -1
    best_dist = BIG
    c = ID_COP_1
    while c <= ID_COP_2:
        if w_ok[c] == 1:
            d = geodesic(w_de[me], w_frac[me], w_de[c], w_frac[c])
            if d < best_dist:
                best_dist = d
                best_id = c
        c = c + 1
    return best_id


def policy_state_key(me: number, w_de: List[number],
                     w_frac: List[number], w_ok: List[number],
                     focus: number):
    # Compact, scale-independent graph observation. It contains road IDs and
    # quartiles, never X/Y coordinates or mat dimensions. The simulator and
    # table exporter must call this exact function.
    focus_de = N_DIRECTED
    focus_frac = 0
    if focus >= 0:
        if focus < N_ROBOTS:
            if w_ok[focus] == 1:
                focus_de = w_de[focus]
                focus_frac = policy_frac_bucket(w_frac[focus])
    partner_de = N_DIRECTED
    partner = ID_COP_1
    if me == ID_COP_1:
        partner = ID_COP_2
    elif me == ID_COP_2:
        partner = ID_COP_1
    elif me == ID_ROB_1:
        partner = ID_ROB_2
    else:
        partner = ID_ROB_1
    if w_ok[partner] == 1:
        partner_de = w_de[partner]

    key = me
    key = key * N_DIRECTED + w_de[me]
    key = key * 4 + policy_frac_bucket(w_frac[me])
    key = key * (N_DIRECTED + 1) + focus_de
    key = key * 4 + focus_frac
    key = key * (N_DIRECTED + 1) + partner_de
    return key


def policy_action_turn(action: number):
    return int(action / len(SPEEDS))


def policy_action_speed(action: number):
    return action % len(SPEEDS)


def policy_cop_turn(me: number, w_de: List[number],
                    w_frac: List[number], w_ok: List[number],
                    w_dead: List[number], target: number,
                    phase: number, bars: List[number]):
    global policy_speed_choice
    strict_turn = cop_turn(
        me, w_de, w_frac, w_ok, w_dead, target, phase, bars)
    if phase != PHASE_PURSUIT:
        policy_speed_choice = -1
        return strict_turn
    if COP_PURSUIT_POLICY_MODE != POLICY_TABLE:
        policy_speed_choice = -1
        return strict_turn
    key = policy_state_key(me, w_de, w_frac, w_ok, target)
    action = policy_lookup(COP_POLICY_KEYS, COP_POLICY_ACTIONS, key)
    if action < 0:
        policy_speed_choice = -1
        return strict_turn
    learned_turn = policy_action_turn(action)
    if learned_turn < 0 or learned_turn >= N_TURNS:
        policy_speed_choice = -1
        return strict_turn
    if turn_is_legal(w_de[me], learned_turn) == 0:
        policy_speed_choice = -1
        return strict_turn
    learned_out = turn_result(w_de[me], learned_turn)
    if turn_is_barred(learned_out, bars) == 1:
        policy_speed_choice = -1
        return strict_turn
    policy_speed_choice = policy_action_speed(action)
    return learned_turn


def policy_cop_speed(me: number, w_de: List[number],
                     w_frac: List[number], w_ok: List[number],
                     w_dead: List[number], target: number,
                     phase: number):
    strict_speed = cop_speed(
        me, w_de, w_frac, w_ok, w_dead, target, phase)
    if phase != PHASE_PURSUIT:
        return strict_speed
    if COP_PURSUIT_POLICY_MODE != POLICY_TABLE:
        return strict_speed
    if policy_speed_choice < 0:
        return strict_speed
    hazard = corpse_speed(w_de[me], w_frac[me], w_de, w_frac, w_dead)
    if hazard != -1:
        return hazard
    return policy_speed_choice


def policy_robber_turn(me: number, w_de: List[number],
                       w_frac: List[number], w_ok: List[number],
                       w_dead: List[number], phase: number,
                       bars: List[number]):
    global policy_speed_choice
    strict_turn = robber_turn(
        me, w_de, w_frac, w_ok, w_dead, phase, bars)
    if phase != PHASE_PURSUIT:
        policy_speed_choice = -1
        return strict_turn
    if ROBBER_PURSUIT_POLICY_MODE != POLICY_TABLE:
        policy_speed_choice = -1
        return strict_turn
    focus = policy_nearest_cop(me, w_de, w_frac, w_ok)
    key = policy_state_key(me, w_de, w_frac, w_ok, focus)
    action = policy_lookup(ROBBER_POLICY_KEYS, ROBBER_POLICY_ACTIONS, key)
    if action < 0:
        policy_speed_choice = -1
        return strict_turn
    learned_turn = policy_action_turn(action)
    if learned_turn < 0 or learned_turn >= N_TURNS:
        policy_speed_choice = -1
        return strict_turn
    if turn_is_legal(w_de[me], learned_turn) == 0:
        policy_speed_choice = -1
        return strict_turn
    learned_out = turn_result(w_de[me], learned_turn)
    if turn_is_barred(learned_out, bars) == 1:
        policy_speed_choice = -1
        return strict_turn
    policy_speed_choice = policy_action_speed(action)
    return learned_turn


def policy_robber_speed(me: number, w_de: List[number],
                        w_frac: List[number], w_ok: List[number],
                        w_dead: List[number], phase: number):
    strict_speed = robber_speed(me, w_de, w_frac, w_ok, w_dead, phase)
    if phase != PHASE_PURSUIT:
        return strict_speed
    if ROBBER_PURSUIT_POLICY_MODE != POLICY_TABLE:
        return strict_speed
    if policy_speed_choice < 0:
        return strict_speed
    hazard = corpse_speed(w_de[me], w_frac[me], w_de, w_frac, w_dead)
    if hazard != -1:
        return hazard
    return policy_speed_choice


# --------------------------------------------------------------------------
# ---- proto.py
# --------------------------------------------------------------------------

# ============================================================================
# robot/proto.py -- the radio protocol, packed into a single micro:bit number.
#
# MakeCode's radio can send one number, so everything is packed into decimal
# digit fields. Decimal rather than bit shifts purely so a packet is readable
# on the serial monitor when something goes wrong at 9pm the night before.
#
#     T IIIIII                     -- conceptually  T | ID | A | B | C
#     msg = TYPE*10_000_000 + ID*1_000_000 + A*10_000 + B*100 + C
#
#     TYPE  1..9    message type below
#     ID    0..4    who is speaking (robots 0-3, base 4)
#     A     0..99   directed edge, phase, or captured-robot id
#     B     0..99   fraction along that edge, in percent
#     C     0..99   flags; for TYPE_STATE this is wait*10 + active, where
#                   wait is how long I have been stopped at a sign line in
#                   units of WAIT_TOK_MS, capped at 9. Relative durations,
#                   not timestamps -- five micro:bits have five clocks, but
#                   "who has waited longer" needs no shared clock at all.
#
# Widest possible value is 9*10^7 + 4*10^6 + ... < 1.0e8, which fits a 32-bit
# signed int with three orders of magnitude to spare.
#
# Unpacking uses int(m / k), never bare /. In CPython / is float division and
# 1.0 == TYPE_STATE is True but (m / 10000000) % 10 is a float remainder that
# almost never lands exactly on an integer -- the whole radio layer dies
# silently. rules.py carries the same warning for the same reason, and
# test_robot.py round-trips every packer through every unpacker in CPython so
# this cannot quietly regress.
#
# NOTHING IS ACKNOWLEDGED. Every consumer must tolerate loss, which is what the
# staleness timer in each program is for: a robot that stops being heard is
# dropped from the world model rather than left as a ghost at its last position.
# The base re-broadcasts PHASE every second and HALT every second while halted,
# so a lost one-shot costs at most a second, not the show.
# ============================================================================

TYPE_STATE = 1        # robot -> everyone: this is where I am
TYPE_PHASE = 2        # base  -> everyone: the show has moved on
TYPE_CAPTURED = 3     # base  -> everyone: robber A is out of play
TYPE_ALLSTOP = 4      # base  -> everyone: stop, now, forever (the kill switch)
TYPE_HELLO = 5        # robot -> base: I am placed and ready
TYPE_HALT = 6         # base  -> everyone: freeze where you are (resumable)
TYPE_RESUME = 7       # base  -> everyone: carry on from where you froze
TYPE_WAIT = 8         # cop -> everyone: fixed mission-relative stop arrival


def pack(mtype: number, rid: number, a: number, b: number, c: number):
    return mtype * 10000000 + rid * 1000000 + a * 10000 + b * 100 + c


def msg_type(m: number):
    return int(m / 10000000) % 10


def msg_id(m: number):
    return int(m / 1000000) % 10


def msg_a(m: number):
    return int(m / 10000) % 100


def msg_b(m: number):
    return int(m / 100) % 100


def msg_c(m: number):
    return m % 100


def msg_active(m: number):
    """TYPE_STATE only: 1 while the sender is in play and on the road."""
    return msg_c(m) % 10


def msg_wait(m: number):
    """TYPE_STATE only: how long the sender has been stopped at a sign line,
    in WAIT_TOK_MS units, capped at 9. Zero means not waiting at a line."""
    return int(msg_c(m) / 10) % 10


def pack_state(rid: number, de: number, frac: number, active: number, wait_tok: number):
    """A robot's own position. frac is 0.0..1.0 and travels as a percent, so
    the wire resolution is one hundredth of a road -- about 0.29 in on an arc,
    far finer than the position estimate itself is accurate.

    wait_tok is min(9, ms stopped at a sign line // WAIT_TOK_MS), computed by
    the sender rounding DOWN so nobody over-claims their place in the queue."""
    pct = int(frac * 99.0)
    if pct < 0:
        pct = 0
    if pct > 99:
        pct = 99
    flag = 0
    if active:
        flag = 1
    tok = wait_tok
    if tok < 0:
        tok = 0
    if tok > 9:
        tok = 9
    return pack(TYPE_STATE, rid, de, pct, tok * 10 + flag)


# TYPE_PHASE used to carry an audience selector in field B, because the old
# scripted timeline legitimately had the cops and robbers in different phases
# (cops INBOUND while robbers still held). The two-mode demo has one shared
# timeline -- robber independence is expressed by the breakout DECISION, not by
# a phase difference -- so the selector was dead logic in an untested dialect
# and it was removed. Field B is reserved (always 0). All five units are
# reflashed together, so there is no wire-compatibility concern.


def pack_phase(phase: number):
    return pack(TYPE_PHASE, ID_BASE, phase, 0, 0)


def pack_captured(robber_id: number):
    return pack(TYPE_CAPTURED, ID_BASE, robber_id, 0, 0)


def pack_allstop():
    return pack(TYPE_ALLSTOP, ID_BASE, 0, 0, 0)


def pack_halt():
    return pack(TYPE_HALT, ID_BASE, 0, 0, 0)


def pack_resume():
    return pack(TYPE_RESUME, ID_BASE, 0, 0, 0)


def pack_hello(rid: number, de: number):
    return pack(TYPE_HELLO, rid, de, 0, 0)


def pack_wait_arrival(rid: number, token: number):
    """Fixed 100 ms arrival tick, up to 27.7 hours after patrol starts."""
    t = token
    if t < 0:
        t = 0
    if t > 999999:
        t = 999999
    a = int(t / 10000) % 100
    b = int(t / 100) % 100
    c = t % 100
    return pack(TYPE_WAIT, rid, a, b, c)


def msg_wait_arrival(m: number):
    return msg_a(m) * 10000 + msg_b(m) * 100 + msg_c(m)


# --------------------------------------------------------------------------
# ---- hal.py
# --------------------------------------------------------------------------

# ============================================================================
# robot/hal.py -- every hardware call in the project, and nothing else.
#
# This is the ONLY file that names a vendor function. cop_main / robber_main /
# base_main talk to the robot exclusively through hal_* below, so porting to
# different hardware, or stubbing it out on a desk, means editing one file.
#
# PROVENANCE. The TypeScript function names, parameters and ranges below were
# read off the extensions' own source -- see robot/makecode_api_reference.py for
# URLs. The snake_case PYTHON spelling is MakeCode's mechanical conversion of
# those names and has NOT been observed in the editor. If flashing fails with
# "name is not defined", that is the first place to look: open MakeCode, drag
# the one block that failed, flip to the Python view, and correct the spelling
# here. Nothing outside this file needs to change.
#
# EXTENSION NAME TRAP: the V3 robot uses the extension called "V2". DFRobot
# merged V3 support into the V2 library and kept the old name, so searching the
# editor for "Maqueen Plus V3" finds nothing. Add both by URL:
#     https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#     https://github.com/DFRobot/pxt-DFRobot_HuskyLens
#
# Constants (MOTOR_PWM_MAX, RADIO_GROUP, RED_LEARNED_ID, ...) come from the
# generated table block in rules.py, which build.py concatenates ABOVE this file.
# ============================================================================

# Radio inbox. MakeCode's radio API is event-driven and this dialect has no
# queue type, so it is a fixed array plus a count, drained by polling. Nothing
# in the main loop is ever allowed to block waiting for a packet.
RADIO_INBOX_MAX = 16
radio_inbox = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
radio_inbox_n = 0
hal_last_left_pct = 0
hal_last_right_pct = 0

def hal_init_common():
    maqueenPlusV2.i2c_init()
    radio.set_group(RADIO_GROUP)


def hal_init_base():
    # The base station is a BARE micro:bit -- no Maqueen underneath it. The
    # vendor's i2c_init() loops forever polling the robot board's version
    # register (flashing an X on the display) until it answers, so calling it
    # with no robot attached hangs the base at boot. The radio is the only
    # hardware the base owns.
    radio.set_group(RADIO_GROUP)


def hal_init_camera():
    # COLOR_RECOGNITION, not tag recognition. The HuskyLens runs ONE algorithm
    # at a time and the only thing this project asks of it is "is there a red
    # stop sign in front of me". Red itself is taught on the device: point the
    # camera at the sign, press the learn button, and it becomes id 1. There is
    # no way to do that from code, so it is a setup step, not a line here.
    huskylens.init_i2c()
    huskylens.init_mode(protocolAlgorithm.ALGORITHM_COLOR_RECOGNITION)


def hal_motors(left_pct: number, right_pct: number):
    global hal_last_left_pct, hal_last_right_pct
    hal_last_left_pct = left_pct
    hal_last_right_pct = right_pct
    # The extension takes an UNSIGNED 0..255 speed plus a separate direction
    # enum -- there is no signed form -- so sign and magnitude are split here.
    # Percent stays the interface to the rest of the program; this is the only
    # place that knows about 0..255.
    lmag = left_pct
    ldir = maqueenPlusV2.MyEnumDir.FORWARD
    if lmag < 0:
        lmag = -lmag
        ldir = maqueenPlusV2.MyEnumDir.BACKWARD
    rmag = right_pct
    rdir = maqueenPlusV2.MyEnumDir.FORWARD
    if rmag < 0:
        rmag = -rmag
        rdir = maqueenPlusV2.MyEnumDir.BACKWARD

    lpwm = (lmag * MOTOR_PWM_MAX) / 100
    rpwm = (rmag * MOTOR_PWM_MAX) / 100

    # Below roughly 30 PWM the motors do not have the torque to move the car at
    # all (DFRobot's own warning). Snap anything in the dead band up to the
    # floor, and a true zero all the way down, so "slow" never quietly becomes
    # "stalled" -- a stalled robot still believes it is driving, and the
    # time-based position estimate would run away from reality.
    if lpwm > 0 and lpwm < MOTOR_PWM_MIN:
        lpwm = MOTOR_PWM_MIN
    if rpwm > 0 and rpwm < MOTOR_PWM_MIN:
        rpwm = MOTOR_PWM_MIN

    if lpwm <= 0 and rpwm <= 0:
        maqueenPlusV2.control_motor_stop(maqueenPlusV2.MyEnumMotor.ALL_MOTOR)
        return
    maqueenPlusV2.control_motor(maqueenPlusV2.MyEnumMotor.LEFT_MOTOR, ldir, lpwm)
    maqueenPlusV2.control_motor(maqueenPlusV2.MyEnumMotor.RIGHT_MOTOR, rdir, rpwm)


def hal_stop():
    global hal_last_left_pct, hal_last_right_pct
    hal_last_left_pct = 0
    hal_last_right_pct = 0
    maqueenPlusV2.control_motor_stop(maqueenPlusV2.MyEnumMotor.ALL_MOTOR)


def hal_read_line_analog():
    """Five raw reflectance values, leftmost first.

    On V3, white is high reflectance (about 3800 in DFRobot's example) and a
    dark line is lower (about 2700). Unlike the digital patrol firmware, these
    values let drive.py deliberately follow a WHITE road on a dark mat.
    """
    vals = []
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_L2))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_L1))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_M))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_R1))
    vals.append(maqueenPlusV2.read_line_sensor_data(maqueenPlusV2.MyEnumLineSensor.SENSOR_R2))
    return vals


def hal_read_line():
    # Use the same measured analog split as the standalone patrol. The built-in
    # digital patrol polarity is for black tape and was the source of the old
    # white-road failure.
    raw = hal_read_line_analog()
    out = []
    i = 0
    while i < NUM_LINE_SENSORS:
        if raw[i] > WHITE_MIN:
            out.append(1)
        else:
            out.append(0)
        i = i + 1
    return out


def hal_line_self_test():
    """Hold B at power-on to run this. Shows the five sensors live on the LED
    matrix until A is pressed: a lit column means that sensor is reading
    ON THE ROAD, after normalisation.

    This is how LINE_TAPE_VALUE gets measured, and it is the first thing to do
    on a mat nobody has driven on before. Sit the robot squarely on a road: the
    middle column should be lit and the outer ones dark. If it is exactly
    inverted, flip LINE_TAPE_VALUE in the config and rebuild. If every column is
    lit or every one is dark whatever you do, the threshold is wrong on the
    board itself and no software change will fix it.

    Then push the robot slowly over a junction. Every column should light at
    once. If they do not, that junction has no full-width bar of tape across it
    and the robot will drive past it without ever knowing -- see the mat prep
    note about stubbing the four T-junctions.
    """
    while True:
        if hal_button_a():
            while hal_button_a():
                hal_pause(10)
            hal_clear_display()
            return
        vals = hal_read_line()
        basic.clear_screen()
        i = 0
        while i < NUM_LINE_SENSORS:
            if vals[i] == 1:
                led.plot(i, 2)
                led.plot(i, 1)
                led.plot(i, 3)
            i = i + 1
        hal_pause(60)


def hal_read_distance_cm():
    return maqueenPlusV2.read_ultrasonic(DigitalPin.P13, DigitalPin.P14)


def hal_read_wheel_speeds():
    vals = []
    vals.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.LEFT))
    vals.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.RIGHT))
    return vals


def hal_red_in_view():
    # request() latches a frame; is_appear() reports on THAT frame, so the two
    # always go together. Returns True when the learned red colour is somewhere
    # in the picture -- there is no distance in this answer, which is why every
    # caller also checks the ultrasonic before deciding a sign is close enough
    # to stop for.
    huskylens.request()
    return huskylens.is_appear(RED_LEARNED_ID, HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK)


def hal_red_width():
    return huskylens.reade_box(RED_LEARNED_ID, Content1.WIDTH)


def hal_poll_red_width():
    huskylens.request()
    if huskylens.is_appear(
            RED_LEARNED_ID,
            HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        return huskylens.reade_box(RED_LEARNED_ID, Content1.WIDTH)
    return 0


def hal_set_rgb(r: number, g: number, b: number):
    # The board exposes a fixed palette on this path rather than free 24-bit
    # colour, so the (r, g, b) contract is honoured by snapping to the nearest
    # palette entry. Only primaries are ever requested by this project.
    c = maqueenPlusV2.CarLightColors.BLACK
    if r > 0 and g > 0 and b > 0:
        c = maqueenPlusV2.CarLightColors.WHITE
    elif r > 0 and g > 0:
        c = maqueenPlusV2.CarLightColors.YELLOW
    elif r > 0 and b > 0:
        c = maqueenPlusV2.CarLightColors.PURPLE
    elif g > 0 and b > 0:
        c = maqueenPlusV2.CarLightColors.CYAN
    elif r > 0:
        c = maqueenPlusV2.CarLightColors.RED
    elif g > 0:
        c = maqueenPlusV2.CarLightColors.GREEN
    elif b > 0:
        c = maqueenPlusV2.CarLightColors.BLUE
    maqueenPlusV2.set_rgbl_led(maqueenPlusV2.DirectionType.ALL, c)


def hal_show_string(text: str):
    basic.show_string(text)


def hal_show_number(n: number):
    basic.show_number(n)


def hal_show_ok():
    basic.show_icon(IconNames.YES)


def hal_show_fail():
    basic.show_icon(IconNames.NO)


def hal_clear_display():
    basic.clear_screen()


def hal_radio_send(n: number):
    radio.send_number(n)


def hal_log(text: str):
    # Serial, not print() -- print() does not exist in this dialect. Only
    # visible with the micro:bit connected over USB and the editor's console
    # panel open; costs nothing when nobody is watching, so it is left in
    # rather than stripped after bring-up.
    serial.write_line(text)


def hal_radio_recv():
    # Non-blocking poll. Returns -1 when nothing is pending. The handler at the
    # bottom of each built program pushes into the inbox this drains.
    global radio_inbox_n
    if radio_inbox_n <= 0:
        return -1
    v = radio_inbox[0]
    i = 0
    while i < radio_inbox_n - 1:
        radio_inbox[i] = radio_inbox[i + 1]
        i = i + 1
    radio_inbox_n = radio_inbox_n - 1
    return v


def hal_button_a():
    return input.button_is_pressed(Button.A)


def hal_button_b():
    return input.button_is_pressed(Button.B)


def hal_millis():
    return input.running_time()


def hal_pause(ms: number):
    basic.pause(ms)



# ----------------------------------------------------------------------------
# Radio receive handler. Inserted immediately after hal.py: the inbox already
# exists there, and registration must happen before role_main's permanent loop.
# ----------------------------------------------------------------------------

def on_received_number(receivedNumber: number):
    global radio_inbox_n
    if radio_inbox_n < RADIO_INBOX_MAX:
        radio_inbox[radio_inbox_n] = receivedNumber
        radio_inbox_n = radio_inbox_n + 1

radio.on_received_number(on_received_number)


# --------------------------------------------------------------------------
# ---- drive.py
# --------------------------------------------------------------------------

# ============================================================================
# robot/drive.py -- line following, junction detection, and position.
#
# Shared by cop_main and robber_main; the base station does not include it
# because it never moves.
#
# HOW A ROBOT KNOWS WHERE IT IS
# -----------------------------
# Position is (my_de, my_frac): which road, and how far along it.
#
#   at boot     the operator declares the starting road on the buttons
#   at junction my_de = TRANSITION[my_de][turn], my_frac = 0   <-- HARD RESET
#   in between  wheel-speed feedback is integrated into distance / road length
#
# Junctions are absolute landmarks. Position snaps back to an exactly known
# value every 2-6 seconds, so error cannot accumulate across the mat -- the
# worst it can ever be is one road's worth, and then it is gone.
#
# Maqueen exposes wheel speed rather than cumulative ticks. Integrating that
# measured rate is valid odometry; junction detection then snaps accumulated
# drift back to zero every road. If speed feedback is temporarily unavailable,
# the commanded nominal speed is the bounded fallback for that sample.
# ============================================================================

my_de = 0
my_frac = 0.0
edge_start_ms = 0
last_error_sign = 1
last_line_error = 0.0
filtered_line_error = 0.0
lost_line_start = -1
both_blue_since = -1
is_lost = 0
pending_turn = 1          # TURN_STRAIGHT
cmd_speed_idx = 2         # SPD_CRUISE

#: Inches driven along the CURRENT road, integrated. See update_position.
edge_in = 0.0
#: When the integrator was last paid out. Distinct from edge_start_ms, which is
#: when the road was entered and never moves.
pos_last_ms = 0

#: Junction detection is deaf until BOTH of these say it may listen again: the
#: bar has read "no junction" at least once since the last one, and enough time
#: has passed to have driven clear of it.
junction_seen_clear = 1
junction_deaf_until_ms = 0
junction_streak = 0

# Encoder sample shared by odometry and closed-loop speed control.
next_odom_read_ms = 0
last_measured_speed_in_s = 0.0
new_speed_sample = 0
speed_control_pct = 30.0


def declare_start(default_de: number):
    """Boot-time placement. Button A cycles the candidate starting road and
    shows its number; button B locks it in. This is the one absolute position
    fix the robot ever gets, so it is worth the two seconds it costs.

    The mat should be marked with tape at each start road so 'de 0' means the
    same thing every run.
    """
    cand = default_de
    hal_show_number(cand)
    locked = 0
    while locked == 0:
        if hal_button_a():
            cand = (cand + 1) % N_DIRECTED
            hal_show_number(cand)
            while hal_button_a():
                hal_pause(10)
        if hal_button_b():
            locked = 1
            while hal_button_b():
                hal_pause(10)
        hal_pause(20)
    anchor_at(cand, 0.0)
    hal_show_ok()


def set_cmd_speed(idx: number):
    """Record what the wheels were just told to do.

    Every stop in the program goes through here, because the position estimate
    is paid out at the CURRENTLY COMMANDED speed and a stop that does not say so
    is credited as driving. A cop held at a four-way stop for a second was
    getting seven inches up the road for it.
    """
    global cmd_speed_idx
    cmd_speed_idx = idx


def update_position():
    """Integrate the V3 wheel-speed encoders and snap back at every junction.

    Exact road dimensions are not required to drive: the line and junction
    sensors own physical motion. Lengths only convert measured distance to the
    radio fraction used for planning between landmarks.
    """
    global my_frac, is_lost, edge_in, pos_last_ms
    global next_odom_read_ms, last_measured_speed_in_s, new_speed_sample
    now = hal_millis()
    dt = now - pos_last_ms
    pos_last_ms = now
    if dt < 0:
        dt = 0
    if dt > POS_MAX_STEP_MS:
        dt = POS_MAX_STEP_MS
    if now >= next_odom_read_ms:
        next_odom_read_ms = now + ODOM_POLL_MS
        speeds = hal_read_wheel_speeds()
        average_cm_s = (abs(speeds[0]) + abs(speeds[1])) / 2.0
        magnitude = abs(hal_last_left_pct) + abs(hal_last_right_pct)
        forward = hal_last_left_pct + hal_last_right_pct
        ratio = 0.0
        if magnitude > 0 and forward > 0:
            ratio = forward / magnitude
        last_measured_speed_in_s = average_cm_s * ratio / 2.54
        new_speed_sample = 1
    distance_speed = last_measured_speed_in_s
    if (abs(hal_last_left_pct) + abs(hal_last_right_pct) <= 0
            or hal_last_left_pct + hal_last_right_pct <= 0):
        distance_speed = 0.0
    edge_in = edge_in + (dt / 1000.0) * distance_speed

    L = DE_LEN[my_de]
    if L <= 0.0:
        my_frac = 0.0
    else:
        f = edge_in / L
        if f < 0.0:
            f = 0.0
        if f > 1.0:
            f = 1.0
        my_frac = f
    if edge_in > L * LOST_EDGE_FACTOR:
        is_lost = 1
    else:
        is_lost = 0


def drive_axle_forward_cm(
        target_cm: number, speed_pct: number, max_time_ms: number):
    """Move the drive axle a measured distance using encoder speed feedback."""
    travelled_cm = 0.0
    started = hal_millis()
    last_ms = started
    hal_motors(speed_pct, speed_pct)
    while (travelled_cm < target_cm
            and hal_millis() - started < max_time_ms):
        now = hal_millis()
        elapsed_ms = now - last_ms
        if elapsed_ms >= 50:
            if elapsed_ms > POS_MAX_STEP_MS:
                elapsed_ms = POS_MAX_STEP_MS
            speeds = hal_read_wheel_speeds()
            average_cm_s = (abs(speeds[0]) + abs(speeds[1])) / 2.0
            if average_cm_s <= ODOM_MAX_SPEED_CM_S:
                travelled_cm = (
                    travelled_cm + average_cm_s * elapsed_ms / 1000.0)
            last_ms = now
        hal_pause(10)
    hal_stop()
    return travelled_cm


def speed_pct_for_command():
    """Encoder feedback that turns a policy speed index into motor percent."""
    global speed_control_pct, new_speed_sample
    if cmd_speed_idx == SPD_STOP:
        speed_control_pct = 0
        new_speed_sample = 0
        return 0
    if speed_control_pct < SPEED_PCT_MIN:
        speed_control_pct = SPEED_PCT[cmd_speed_idx]
    if new_speed_sample == 1:
        error_cm_s = (
            SPEEDS[cmd_speed_idx] - last_measured_speed_in_s) * 2.54
        speed_control_pct = speed_control_pct + SPEED_KP_PCT * error_cm_s
        new_speed_sample = 0
    if speed_control_pct < SPEED_PCT_MIN:
        speed_control_pct = SPEED_PCT_MIN
    if speed_control_pct > SPEED_PCT_MAX:
        speed_control_pct = SPEED_PCT_MAX
    return speed_control_pct


def anchor_at(de: number, frac: number):
    """Hard-reset the estimate: this road, this far along, as of now.

    Called at every junction and after every re-entry onto the line. The whole
    localization scheme rests on this happening every few seconds -- error
    cannot accumulate across the mat because it is thrown away this often.
    """
    global my_de, my_frac, edge_in, edge_start_ms, pos_last_ms
    my_de = de
    my_frac = frac
    edge_in = frac * DE_LEN[de]
    edge_start_ms = hal_millis()
    pos_last_ms = edge_start_ms


def bar_on_junction(line_vals: List[number]):
    """Broad printed junction: at least four of the five sensors see white."""
    i = 0
    count = 0
    while i < NUM_LINE_SENSORS:
        if line_vals[i] == 1:
            count = count + 1
        i = i + 1
    if count >= 4:
        return 1
    return 0


def at_junction(line_vals: List[number]):
    """Is this a NEW junction?

    A pivot swings the car without moving it off the crossing, so a robot that
    has just turned is still standing on the tape that told it to turn. Read
    naively, one junction is detected on every pass of the main loop: it turns,
    reads the same all-five, turns again, and stays there pivoting on one square
    of tape until somebody picks it up.

    Two conditions to re-arm, because either alone breaks. Time alone is wrong
    when the car is crawling and takes longer than the timeout to clear a wide
    crossing. Clearance alone is wrong when a pivot leaves the bar half on the
    band, flickering, and re-arms on a single dropout.
    """
    global junction_seen_clear, junction_streak
    raw = bar_on_junction(line_vals)
    if raw == 0:
        junction_streak = 0
        junction_seen_clear = 1
        return 0
    if junction_seen_clear == 0:
        return 0
    if hal_millis() < junction_deaf_until_ms:
        return 0
    junction_streak = junction_streak + 1
    if junction_streak >= JUNCTION_CONFIRM_FRAMES:
        junction_streak = 0
        return 1
    return 0


def line_is_lost(line_vals: List[number]):
    i = 0
    while i < NUM_LINE_SENSORS:
        if line_vals[i] == 1:
            return 0
        i = i + 1
    return 1


def line_error(line_vals: List[number]):
    """Weighted centroid of the lit sensors. Positive means the line is to the
    right, so the robot should steer right."""
    total = 0.0
    count = 0
    i = 0
    while i < NUM_LINE_SENSORS:
        if line_vals[i] == 1:
            total = total + (i - 2)
            count = count + 1
        i = i + 1
    if count == 0:
        return 0.0
    return total / count


def pivot_in_place(sign: number, ms: number):
    """Swing the nose without going anywhere. sign +1 turns right, -1 turns left.

    Settle first. The car arrives at a crossing still rolling, and starting a
    pivot against that momentum puts the sensor bar somewhere other than over
    the junction when the wheels start to counter-rotate.
    """
    hal_stop()
    hal_pause(JUNCTION_BRAKE_MS)
    if sign >= 0:
        hal_motors(PIVOT_RECOVERY_PCT, -PIVOT_RECOVERY_PCT)
    else:
        hal_motors(-PIVOT_RECOVERY_PCT, PIVOT_RECOVERY_PCT)
    hal_pause(ms)
    hal_stop()


def physical_turn_for(de: number, logical_turn: number):
    # The Four-Loop print pinches at TOP and BOTTOM. Continuing around the rim
    # is logically straight in the graph but physically a cusp pivot.
    if logical_turn == TURN_STRAIGHT:
        if de == 2 or de == 6:
            return TURN_LEFT
        if de == 1 or de == 5:
            return TURN_RIGHT
    return logical_turn


def sensor_pivot(turn: number):
    """Pivot until the middle sensor leaves the old road and finds the exit."""
    direction = -1
    if turn == TURN_RIGHT:
        direction = 1
    started = hal_millis()
    saw_blue = 0
    centred = 0
    while hal_millis() - started < SENSOR_TURN_MAX_MS:
        if direction < 0:
            hal_motors(0 - SENSOR_TURN_PCT, SENSOR_TURN_PCT)
        else:
            hal_motors(SENSOR_TURN_PCT, 0 - SENSOR_TURN_PCT)
        elapsed = hal_millis() - started
        vals = hal_read_line()
        if elapsed >= SENSOR_TURN_MIN_MS:
            if vals[2] == 0:
                saw_blue = 1
                centred = 0
            elif saw_blue == 1:
                centred = centred + 1
                if centred >= SENSOR_TURN_CONFIRM:
                    break
        hal_pause(10)
    hal_stop()


def take_junction(turn: number):
    """EXECUTE a turn, then re-anchor the position estimate. This is the moment
    all accumulated timing error is discarded.

    The execution half of this used to be missing. take_junction updated my_de
    and returned, and the line follower carried straight on -- so a cop that had
    decided to turn right drove through the junction believing it had turned,
    and every position it broadcast from then on was wrong. It cannot round a
    corner by following the line either: there is no curve to follow, the two
    roads cross at ninety degrees. A pivot is the only way through, and it costs
    TURN_90_MS of standing still. The simulator charges exactly this.
    """
    global junction_seen_clear, junction_deaf_until_ms
    out = turn_result(my_de, turn)
    if out == -1:
        turn = first_legal_turn(my_de)
        out = turn_result(my_de, turn)
    if out == -1:
        return
    physical_turn = physical_turn_for(my_de, turn)

    # Move the axle, rather than only the forward sensor bar, into the crossing.
    hal_stop()
    hal_pause(JUNCTION_BRAKE_MS)
    drive_axle_forward_cm(
        LINE_SENSOR_TO_AXLE_CM,
        JUNCTION_ENTRY_PCT,
        JUNCTION_CENTER_MAX_MS)

    if physical_turn == TURN_RIGHT or physical_turn == TURN_LEFT:
        sensor_pivot(physical_turn)
    elif physical_turn == TURN_UTURN:
        pivot_in_place(1, UTURN_PIVOT_MS)
    anchor_at(out, 0.0)
    # Standing on the crossing we just took. Deaf until we have driven off it.
    junction_seen_clear = 0
    junction_deaf_until_ms = hal_millis() + JUNCTION_CLEAR_MS


def do_uturn():
    """Pivot in place, then treat the reversed road as freshly entered from the
    far end -- which is exactly where we now are.

    The same physical spot, walked the other way, so the fraction mirrors: 0.3
    of the way along becomes 0.7 of the way along the reverse. The old version
    backdated a timestamp to fake this, which only worked while the estimate was
    a straight-line extrapolation from one; the integrator can just be told.
    """
    rev = DE_REVERSE[my_de]
    back = 1.0 - my_frac
    pivot_in_place(1, UTURN_PIVOT_MS)
    if back < 0.0:
        back = 0.0
    if back > 1.0:
        back = 1.0
    anchor_at(rev, back)


def join_from_bank(exit_de: number):
    """Drive forward until the real white road is found, then turn onto it."""
    global junction_seen_clear, junction_deaf_until_ms
    sign = BANK_EXIT_TURN_SIGN
    if exit_de != BANK_DE:
        sign = -sign

    started = hal_millis()
    confirmed = 0
    while hal_millis() - started < BANK_SEARCH_MAX_MS:
        hal_motors(JUNCTION_ENTRY_PCT, JUNCTION_ENTRY_PCT)
        vals = hal_read_line()
        white_count = 0
        i = 0
        while i < NUM_LINE_SENSORS:
            if vals[i] == 1:
                white_count = white_count + 1
            i = i + 1
        if white_count >= 2:
            confirmed = confirmed + 1
            if confirmed >= BANK_LINE_CONFIRM_FRAMES:
                break
        else:
            confirmed = 0
        hal_pause(10)
    if confirmed < BANK_LINE_CONFIRM_FRAMES:
        hal_stop()
        return 0

    # The sensor bar reaches the road before the axle.
    drive_axle_forward_cm(
        LINE_SENSOR_TO_AXLE_CM,
        JUNCTION_ENTRY_PCT,
        JUNCTION_CENTER_MAX_MS)
    if sign >= 0:
        sensor_pivot(TURN_RIGHT)
    else:
        sensor_pivot(TURN_LEFT)

    frac = BANK_FRAC
    if exit_de != BANK_DE:
        # Same physical spot walked the other way, so the fraction mirrors.
        frac = 1.0 - BANK_FRAC
    anchor_at(exit_de, frac)
    # Sitting across the road with the whole bar on tape. Same deafness a
    # junction gets, for the same reason.
    junction_seen_clear = 0
    junction_deaf_until_ms = hal_millis() + JUNCTION_CLEAR_MS
    return 1


def follow_line(line_vals: List[number], speed_pct: number):
    """Smoothed five-sensor centroid for the white road on navy."""
    global last_error_sign, last_line_error, filtered_line_error
    global lost_line_start, both_blue_since
    now = hal_millis()
    vals = hal_read_line_analog()
    weighted = 0.0
    total = 0.0
    i = 0
    while i < NUM_LINE_SENSORS:
        w = vals[i] - WHITE_MIN
        if w < 0:
            w = 0
        weighted = weighted + (i - 2) * w
        total = total + w
        i = i + 1

    if total >= LINE_MIN_SIGNAL:
        lost_line_start = -1
        both_blue_since = -1
        measured = weighted / total
        filtered_line_error = (
            filtered_line_error * (1.0 - LINE_FILTER_NEW)
            + measured * LINE_FILTER_NEW)
        last_line_error = filtered_line_error
        if filtered_line_error > 0.05:
            last_error_sign = 1
        elif filtered_line_error < -0.05:
            last_error_sign = -1
        correction = ANALOG_KP * filtered_line_error
        left = speed_pct + correction
        right = speed_pct - correction
        maximum = speed_pct + 8
        if maximum > SPEED_PCT_MAX:
            maximum = SPEED_PCT_MAX
        if left < SPEED_PCT_MIN:
            left = SPEED_PCT_MIN
        if right < SPEED_PCT_MIN:
            right = SPEED_PCT_MIN
        if left > maximum:
            left = maximum
        if right > maximum:
            right = maximum
        hal_motors(left, right)
        return

    # Thin blue grid stripe: keep the previous heading long enough to cross it.
    if both_blue_since < 0:
        both_blue_since = now
    if now - both_blue_since <= BLUE_CROSS_MS:
        hal_motors(speed_pct, speed_pct)
        return

    # True loss: slow pivot toward the most recent side of the road.
    if lost_line_start < 0:
        lost_line_start = now
    if last_error_sign >= 0:
        hal_motors(SENSOR_TURN_PCT, 0 - SENSOR_TURN_PCT)
    else:
        hal_motors(0 - SENSOR_TURN_PCT, SENSOR_TURN_PCT)


# --------------------------------------------------------------------------
# ---- cop_main.py
# --------------------------------------------------------------------------

# ============================================================================
# robot/cop_main.py -- the cop program. Flash to BOTH cop micro:bits.
#
# At boot, button A picks which cop this is (0 or 1) and then which road it is
# standing on; button B locks each choice in. Two units, one program.
#
# WHAT THIS FILE DOES AND DOES NOT DECIDE
# ---------------------------------------
# It does not decide where to go. Every turn and every speed comes out of
# rules.py, which is the same file the simulator measured. This file's job is
# to keep an accurate picture of the world, hand it to rules.py, and carry out
# the answer without driving into anything.
#
# THE SHOW HAS TWO MODES AND A BUTTON
# -----------------------------------
# SETUP until the base speaks, then PATROL -- two fixed circuits through the
# hub, stopping at the two directional red signs -- for as long as the operator
# lets it run. The pursuit button on the base flips everyone to PURSUIT at
# once: sirens on, signs ignored, robbers armed. The base can also HALT and
# RESUME the whole show (freeze in place, radio stays alive) without ending it;
# ALLSTOP still ends it for good.
#
# THE CAMERA IS FOR THE STOP SIGN AND NOTHING ELSE
# ------------------------------------------------
# The HuskyLens runs COLOR_RECOGNITION and answers exactly one question: is
# there red in front of me. It is never used to find, identify or track another
# robot, and it is not consulted at all during PURSUIT.
#
# That is not a limitation being worked around, it is the design. Every robot
# broadcasts its own road and position 5 times a second on the shared radio
# group, so this cop already knows where all three other vehicles are, to better
# accuracy than a camera could tell it and without needing line of sight. A
# camera that can only see forwards, only a few feet, and only what is not
# hidden behind a building has nothing to add to that.
#
# PRIORITY ORDER, highest first. The order is the safety argument:
#   1. all-stop from the base station, or both buttons     -- the kill switch
#   2. HALT from the base                                  -- frozen, resumable
#   3. SETUP: hold still until the base starts the show
#   4. emergency stop on the ultrasonic                    -- about to hit something
#   5. stop sign + right-of-way at any signed junction, PATROL only
#   6. blocked-lane recovery                               -- something is not moving
#   7. line following + junction handling                  -- ordinary driving
# ============================================================================

MY_ID = ID_COP_1
PARTNER_ID = ID_COP_2

phase = PHASE_SETUP
running = 1
halted = 0

# World model, indexed by robot id. w_ok folds "still in play" together with
# "heard from recently"; on the mat those are different failures with the same
# consequence, and planning around a unit you cannot hear is how a chase turns
# into a ghost hunt.
w_de = [0, 0, 0, 0]
w_frac = [0.0, 0.0, 0.0, 0.0]
w_active = [1, 1, 1, 1]
w_last_ms = [-100000, -100000, -100000, -100000]
w_ok = [0, 0, 0, 0]
#: How long each robot says it has been waiting at a stop line, in WAIT_TOK_MS
#: units, straight off its position broadcasts. Right-of-way is decided by
#: comparing these -- relative durations, so no two clocks ever need agreeing.
w_wait = [0, 0, 0, 0]
w_arrival = [0, 0, 0, 0]
#: 1 where a robber is CAPTURED and lying in the road. A corpse never moves, so
#: no staleness applies: once the base says a robber is out, where it is stays true.
w_dead = [0, 0, 0, 0]

last_bcast_ms = 0
last_hello_ms = -10000
blocked_since_ms = -1
avoid_edge = -1
avoid_until_ms = 0
stop_sign_lockout_ms = 0
#: When this cop came to rest at a stop line, or -1 when it is not at one.
#: The hold is timed from the moment it is STOPPED, not from the moment the sign
#: came into view -- otherwise most of the "one second stop" is spent braking.
stopped_at_line_ms = -1
stopped_arrival_token = 0
pursuit_pause_until_ms = -1
mission_start_ms = -1
next_husky_poll_ms = 0
red_distance_in = BIG
red_visible = 0


def pick_identity():
    """Button A cycles COP 1 / COP 2, button B confirms."""
    global MY_ID, PARTNER_ID
    cand = 0
    hal_show_string("C1")
    locked = 0
    while locked == 0:
        if hal_button_a():
            cand = (cand + 1) % 2
            if cand == 0:
                hal_show_string("C1")
            else:
                hal_show_string("C2")
            while hal_button_a():
                hal_pause(10)
        if hal_button_b():
            locked = 1
            while hal_button_b():
                hal_pause(10)
        hal_pause(20)
    MY_ID = cand
    if MY_ID == ID_COP_1:
        PARTNER_ID = ID_COP_2
    else:
        PARTNER_ID = ID_COP_1


def refresh_world():
    """Rebuild w_ok from activity and recency, then drop in our own truth.

    A robot always trusts itself more than the radio, so the self slot is
    overwritten from local state after the incoming packets are folded in.
    """
    now = hal_millis()
    i = 0
    while i < N_ROBOTS:
        fresh = 0
        if now - w_last_ms[i] <= STALE_MS:
            fresh = 1
        if w_active[i] == 1 and fresh == 1:
            w_ok[i] = 1
        else:
            w_ok[i] = 0
        i = i + 1
    w_de[MY_ID] = my_de
    w_frac[MY_ID] = my_frac
    w_ok[MY_ID] = 1
    w_last_ms[MY_ID] = now


def drain_radio():
    global phase, running, halted, pursuit_pause_until_ms, mission_start_ms
    while True:
        m = hal_radio_recv()
        if m == -1:
            return
        t = msg_type(m)
        # DIAGNOSTIC: every packet that lands, of any type.
        hal_log("cop " + str(MY_ID) + " rx type=" + str(t) + " id=" + str(msg_id(m)) + " raw=" + str(m))
        if t == TYPE_STATE:
            rid = msg_id(m)
            if rid != MY_ID and rid < N_ROBOTS:
                w_de[rid] = msg_a(m)
                w_frac[rid] = msg_b(m) / 99.0
                w_active[rid] = msg_active(m)
                w_wait[rid] = msg_wait(m)
                w_last_ms[rid] = hal_millis()
        elif t == TYPE_PHASE:
            # Phase codes only ever go UP. The radio is unacknowledged and
            # unordered, so a PATROL packet that arrives late must not be
            # able to drop this cop back out of the chase.
            if msg_a(m) > phase:
                phase = msg_a(m)
                if phase == PHASE_PATROL and mission_start_ms < 0:
                    mission_start_ms = hal_millis()
                if phase == PHASE_PURSUIT:
                    pursuit_pause_until_ms = (
                        hal_millis() + COP_PURSUIT_PAUSE_MS)
                hal_log("cop " + str(MY_ID) + " phase=" + str(phase))
        elif t == TYPE_WAIT:
            rid = msg_id(m)
            if rid != MY_ID and rid < N_ROBOTS:
                w_arrival[rid] = msg_wait_arrival(m)
        elif t == TYPE_CAPTURED:
            rid = msg_a(m)
            if rid < N_ROBOTS:
                w_active[rid] = 0
                # And it is now a road closure. w_active going to 0 makes it stop
                # being a target; w_dead makes it start being an obstacle, and
                # those are different facts. Without the second one every routing
                # function was blind to the wreck and drove into it.
                if rid >= ID_ROB_1:
                    w_dead[rid] = 1
        elif t == TYPE_ALLSTOP:
            running = 0
        elif t == TYPE_HALT:
            halted = 1
        elif t == TYPE_RESUME:
            halted = 0


def maybe_broadcast():
    global last_bcast_ms
    now = hal_millis()
    if now - last_bcast_ms >= BROADCAST_MS:
        last_bcast_ms = now
        tok = 0
        if stopped_at_line_ms >= 0:
            tok = 1
        hal_radio_send(pack_state(MY_ID, my_de, my_frac, 1, tok))
        if stopped_at_line_ms >= 0:
            hal_radio_send(pack_wait_arrival(MY_ID, stopped_arrival_token))


def show_phase_colour():
    if phase == PHASE_PURSUIT:
        hal_set_rgb(0, 0, 255)      # blue lights: pursuing
    else:
        hal_set_rgb(0, 255, 0)      # green: routine patrol


def poll_stop_camera(now: number):
    global next_husky_poll_ms, red_distance_in, red_visible
    if now < next_husky_poll_ms:
        return
    next_husky_poll_ms = now + HUSKY_POLL_MS
    width = hal_poll_red_width()
    if width >= SIGN_MIN_WIDTH_PX:
        red_visible = 1
        red_distance_in = SIGN_CAL_K / width
    else:
        red_visible = 0
        red_distance_in = BIG


# ---------------------------------------------------------------- boot

hal_init_common()
# Hold B while powering on for the line-sensor self-test. First thing to run on
# a mat nobody has driven on: it is how LINE_TAPE_VALUE gets settled, and how you
# find a junction with no full-width bar of tape across it. Checked BEFORE
# pick_identity, which ends by waiting for B to come up again.
if hal_button_b():
    hal_line_self_test()
hal_init_camera()
pick_identity()
if MY_ID == ID_COP_1:
    declare_start(COP_1_START_DE)
else:
    declare_start(COP_2_START_DE)
hal_radio_send(pack_hello(MY_ID, my_de))
hal_log("cop " + str(MY_ID) + " up, group=" + str(RADIO_GROUP) + ", tx hello de=" + str(my_de))
hal_clear_display()


# ----------------------------------------------------------- main loop

while True:
    drain_radio()

    # POSITION AND VOICE FIRST, BEFORE ANY DECISION TO BAIL OUT.
    #
    # Both of these used to sit below the emergency stop, so a robot held up by
    # anything went silent. Two seconds of that and STALE_MS drops it out of
    # every other unit's world model AND out of the base station's capture test:
    # a robber pinned nose to nose against a cop could not be arrested, because
    # as far as the referee was concerned it was no longer on the mat.
    #
    # update_position has to run every pass for a different reason -- it
    # integrates at the speed last commanded, so a pass that skips it and then
    # stops the wheels credits the stopped time to whatever the wheels were
    # doing before.
    update_position()
    refresh_world()
    maybe_broadcast()
    now = hal_millis()

    # ---- 1. kill switch -----------------------------------------------
    if running == 0 or (hal_button_a() and hal_button_b()):
        set_cmd_speed(SPD_STOP)
        hal_stop()
        # White, not red. Every cop on this mat is carrying a camera that has
        # been taught that red means STOP SIGN, and a stopped robot showing red
        # lights is a stop sign to the one behind it. The sign is the only red
        # object in the city.
        hal_set_rgb(255, 255, 255)
        hal_show_fail()
        hal_pause(50)
        continue

    # ---- 2. HALT from the base: frozen, resumable -----------------------
    # The wheels stop; the position estimate and the broadcasts above carry on,
    # so a resumed show does not restart from a two-second-stale world model
    # and the base never loses sight of a frozen robot. Known blind spot: a
    # HALT arriving mid-pivot lands after the pivot's blocking pause finishes,
    # up to ~900 ms late. White lights, same as the kill switch -- the one red
    # thing in this city is the sign.
    if halted == 1:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 255, 255)
        hal_show_string("H")
        hal_pause(50)
        continue

    # ---- 3. SETUP: the show has not started -----------------------------
    # Hold still and re-offer the HELLO once a second until the base answers
    # with any phase broadcast. A one-shot HELLO at boot meant a base powered
    # on after the robots counted nobody, forever.
    if phase == PHASE_SETUP:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        if now - last_hello_ms >= 1000:
            last_hello_ms = now
            hal_radio_send(pack_hello(MY_ID, my_de))
            hal_log("cop " + str(MY_ID) + " tx hello (retry)")
        hal_pause(50)
        continue

    # Pursuit head start. The cop freezes exactly where the button found it,
    # but position broadcasts above stay live while the robbers leave the bank.
    if (phase == PHASE_PURSUIT
            and now < pursuit_pause_until_ms):
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(0, 0, 255)
        hal_pause(20)
        continue

    dist_cm = hal_read_distance_cm()

    if (phase == PHASE_PATROL and SIGN_ON_DE[my_de] == 1
            and now > stop_sign_lockout_ms):
        poll_stop_camera(now)

    # ---- 4. emergency stop ---------------------------------------------
    if dist_cm > 0 and dist_cm < ESTOP_DIST_CM:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 255, 255)
        if blocked_since_ms < 0:
            blocked_since_ms = now
        continue

    # ---- 5. stop sign + right-of-way, PATROL only -----------------------
    # Signs stand at junctions; the robot's own position estimate says when it
    # has reached a signed line (at_sign_line), and the camera confirms the red
    # on the approach below. If the camera is dead the cop still stops at the
    # line, still yields by the wait-token rule and still crosses -- a dead
    # camera costs the visible sign reaction and nothing else.
    #
    # During PURSUIT this whole rung is skipped: sirens. The lockout stops the
    # sign just crossed re-arming as the robot pulls away from it.
    stop_line_reached = at_sign_line(my_de, my_frac)
    if red_visible == 1 and red_distance_in <= STOP_LINE_IN:
        stop_line_reached = 1
    if (phase == PHASE_PATROL and now > stop_sign_lockout_ms
            and stop_line_reached == 1):
        if stopped_at_line_ms < 0:
            set_cmd_speed(SPD_STOP)
            hal_stop()
            stopped_at_line_ms = now
            stopped_arrival_token = int(
                (now - mission_start_ms) / ARRIVAL_TOKEN_MS)
        held = now - stopped_at_line_ms
        if right_of_way_hold_fixed(
                MY_ID, w_de, w_frac, w_ok, w_wait, w_arrival,
                held, stopped_arrival_token) == 1:
            set_cmd_speed(SPD_STOP)
            hal_stop()
            hal_set_rgb(255, 255, 0)
            continue
        # Cleared to cross: my stop is served and the junction is mine.
        stop_sign_lockout_ms = now + STOP_SIGN_LOCKOUT_MS
        stopped_at_line_ms = -1
    else:
        stopped_at_line_ms = -1

    # THE ONLY PLACE THE CAMERA IS USED: confirm the sign on a signed approach.
    # Amber lights say "sign seen". When the block-width API is captured this is
    # also where width -> distance will refine the braking point (SIGN_CAL_K).
    if phase == PHASE_PATROL and now > stop_sign_lockout_ms:
        if SIGN_ON_DE[my_de] == 1:
            if dist_to_next_node(my_de, my_frac) <= SIGN_VIS_IN:
                if red_visible == 1:
                    hal_set_rgb(255, 255, 0)

    # ---- 6. blocked lane ------------------------------------------------
    # NOT INSIDE A SIGNED JUNCTION'S BOX. The whole point of a four-way stop is
    # that two cars come to a halt facing the same square of tape and one of
    # them waits; treating that as a blocked lane and turning round is exactly
    # the wrong reading of the situation, and it turned the centrepiece of the
    # demo into two cops driving away from each other. Rule 5 owns this region
    # and already has a rule for who goes first.
    if phase == PHASE_PATROL and in_sign_zone(my_de, my_frac) == 1:
        blocked_since_ms = -1
    elif dist_cm > 0 and dist_cm < COLLISION_AVOID_CM:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 100, 0)
        if blocked_since_ms < 0:
            blocked_since_ms = now
        if now - blocked_since_ms >= BLOCKED_UTURN_MS:
            # Give up on this road and remember WHICH one it was. Turning round
            # without remembering just sends the robot back into the same
            # obstacle; in simulation that produced 76 U-turns in a single run
            # and a second chase that never happened.
            avoid_edge = DE_EDGE[my_de]
            avoid_until_ms = now + REROUTE_HOLD_MS
            do_uturn()
            blocked_since_ms = -1
        continue
    else:
        blocked_since_ms = -1

    if now >= avoid_until_ms:
        avoid_edge = -1

    # Roads that are shut. hard_mask is the closures a captured robber has
    # caused and is never dropped; bar_mask adds this robot's own reroute bar,
    # which is only a preference.
    bars = block_bars(w_de, w_frac, w_dead, avoid_edge)
    # Junction distances, re-solved with the closed roads taken out. Five nodes,
    # so this is cheap, and without it every route computed below would happily
    # run through a road with a wrecked robot lying in it.
    set_open_roads(corpse_bars(w_de, w_frac, w_dead))

    # ---- 7. drive --------------------------------------------------------
    target = choose_target(w_de, w_frac, w_ok)
    set_cmd_speed(policy_cop_speed(
        MY_ID, w_de, w_frac, w_ok, w_dead, target, phase))
    if phase == PHASE_PATROL and my_de < 8:
        if dist_cm > 0 and dist_cm <= GAP_HOLD_IN * 2.54:
            set_cmd_speed(SPD_STOP)
        elif dist_cm > 0 and dist_cm < GAP_SLOW_IN * 2.54:
            if cmd_speed_idx > SPD_SLOW:
                set_cmd_speed(SPD_SLOW)
    # Approach shaping for a signed junction: FAST -> CRUISE -> SLOW so the
    # stop at the line is a stop and not a skid. Position-based; the camera
    # ranging refines it once calibrated.
    if phase == PHASE_PATROL and now > stop_sign_lockout_ms:
        sdist = BIG
        if SIGN_ON_DE[my_de] == 1:
            sdist = dist_to_next_node(my_de, my_frac)
            if red_visible == 1 and red_distance_in < sdist:
                sdist = red_distance_in
        cap = sign_speed_cap(phase, sdist)
        if cap != -1 and cap < cmd_speed_idx:
            set_cmd_speed(cap)
    if is_lost == 1:
        # Missed a junction. Crawl and say so, rather than carry on confidently
        # from a position estimate that is already wrong. Set through
        # set_cmd_speed and not just on the motors: the integrator is paid out
        # at the COMMANDED speed, and a crawl the estimate does not know about
        # is a robot that thinks it is a road ahead of where it is.
        set_cmd_speed(SPD_SLOW)
        # Do not scroll "?" here: show_string blocks the control loop while
        # the character animates, exactly when steering needs its fastest
        # updates. The serial position log still exposes the lost estimate.
    if cmd_speed_idx == SPD_STOP:
        hal_stop()
        hal_pause(20)
        continue
    speed_pct = speed_pct_for_command()

    line_vals = hal_read_line()
    if at_junction(line_vals):
        # take_junction does the settle AND the pivot. It used to do neither: the
        # pause was here and the turn itself was never executed, so a cop that
        # decided to turn in at the intersection drove straight past it while
        # broadcasting a position on the spoke.
        pending_turn = policy_cop_turn(
            MY_ID, w_de, w_frac, w_ok, w_dead, target, phase, bars)
        take_junction(pending_turn)
        hal_motors(speed_pct, speed_pct)
        show_phase_colour()
        continue

    follow_line(line_vals, speed_pct)
    show_phase_colour()
