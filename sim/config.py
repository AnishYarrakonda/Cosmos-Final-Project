"""Loads config/mat_config.json and exposes it as validated CAPS constants.

Every physical dimension and tuning constant in this project lives in that JSON file.
No other module in sim/ hardcodes a number you might want to change.

Overrides
---------
Whole file:   PURSUIT_CONFIG=/path/to/other.json
One scalar:   PURSUIT_GEOMETRY__ARC_N_E=29.2      (double underscore = nesting)

Run this file directly for a validation report:  python3 sim/config.py
"""

import json
import math
import os
import sys

# --------------------------------------------------------------------------------------
# LOAD
# --------------------------------------------------------------------------------------

_HERE = os.path.dirname(os.path.abspath(__file__))
_DEFAULT_CONFIG = os.path.join(os.path.dirname(_HERE), "config", "mat_config.json")

CONFIG_PATH = os.environ.get("PURSUIT_CONFIG", _DEFAULT_CONFIG)

with open(CONFIG_PATH) as _f:
    _CFG = json.load(_f)


def _apply_env_overrides(cfg):
    """PURSUIT_SECTION__KEY=value overrides cfg["section"]["key"]. Returns list of notes."""
    notes = []
    for env_key, raw in os.environ.items():
        if not env_key.startswith("PURSUIT_") or env_key == "PURSUIT_CONFIG":
            continue
        path = env_key[len("PURSUIT_"):].split("__")
        node = cfg
        for part in path[:-1]:
            key = part.lower()
            if key not in node:
                node = None
                break
            node = node[key]
        if node is None or not isinstance(node, dict):
            continue
        leaf = path[-1]
        if leaf not in node:
            continue
        old = node[leaf]
        try:
            node[leaf] = type(old)(raw) if not isinstance(old, list) else json.loads(raw)
        except (ValueError, TypeError, json.JSONDecodeError):
            continue
        notes.append("%s: %s -> %s" % (env_key, old, node[leaf]))
    return notes


ENV_OVERRIDES = _apply_env_overrides(_CFG)

_GEO = _CFG["geometry"]
_LAY = _CFG["layout"]
_ROB = _CFG["robot"]
_BANK = _CFG["bank"]
_DYN = _CFG["dynamics"]
_JUN = _CFG["junction"]
_TURN = _CFG["turning"]
_ENV = _CFG["env"]
_DEMO = _CFG["demo"]
_CAP = _CFG["capture"]
_RADIO = _CFG["radio"]
_REN = _CFG["render"]
_MEAS = _CFG["measure"]
_RT = _CFG["robot_tuning"]

# --------------------------------------------------------------------------------------
# GEOMETRY  (inches, along the white line centreline)
# --------------------------------------------------------------------------------------

ARC_N_E = float(_GEO["ARC_N_E"])
ARC_E_S = float(_GEO["ARC_E_S"])
ARC_S_W = float(_GEO["ARC_S_W"])
ARC_W_N = float(_GEO["ARC_W_N"])

SPOKE_N_C = float(_GEO["SPOKE_N_C"])
SPOKE_C_S = float(_GEO["SPOKE_C_S"])
SPOKE_E_C = float(_GEO["SPOKE_E_C"])
SPOKE_C_W = float(_GEO["SPOKE_C_W"])

#: Edge lengths indexed by edge id 0..7 (see mat.EDGES).
EDGE_LENGTHS = (
    ARC_N_E, ARC_E_S, ARC_S_W, ARC_W_N,
    SPOKE_N_C, SPOKE_C_S, SPOKE_E_C, SPOKE_C_W,
)

OUTER_PERIMETER = ARC_N_E + ARC_E_S + ARC_S_W + ARC_W_N

NODE_XY = {k: tuple(v) for k, v in _LAY["NODE_XY"].items()}

# --------------------------------------------------------------------------------------
# ROBOT FOOTPRINT
# --------------------------------------------------------------------------------------

ROBOT_LEN_IN = float(_ROB["ROBOT_LEN_IN"])
ROBOT_WID_IN = float(_ROB["ROBOT_WID_IN"])
#: DERIVED from the ultrasonic threshold the robot actually drives on, read early
#: because the footprint is needed before the tuning section. These were two free
#: numbers describing one physical clearance, and they disagreed by a factor of ten:
#: 0.6 in of bumper here against 15 cm -- 5.9 in -- of held station on the mat. Every
#: measured result was therefore taken on a car with a bumper the real one has not got.
BUMPER_MARGIN_IN = float(_RT["COLLISION_AVOID_CM"]) / 2.54

#: Centre-to-centre distance at which two robots count as touching. DERIVED, not a free
#: parameter: the drawn body and the colliding body must be the same number, otherwise
#: the visualiser shows a gap where the physics sees contact (or the reverse).
#:
#: Nose to tail, which is the worst case and the one the sim's contact layer wants. The
#: crossing at the four-way stop is side-on and clears at less than this -- see the
#: STOP_LINE_IN check in validate(), which uses the perpendicular figure because that is
#: the geometry that actually happens there.
COLLISION_DIST = ROBOT_LEN_IN + BUMPER_MARGIN_IN

#: Nose to flank: my half-length plus its half-width plus the sensor stand-off. What a
#: robot passing ACROSS in front of another one actually needs.
COLLISION_DIST_CROSSING = (ROBOT_LEN_IN + ROBOT_WID_IN) / 2.0 + BUMPER_MARGIN_IN

# --------------------------------------------------------------------------------------
# BANK
# --------------------------------------------------------------------------------------

BANK_EDGE = int(_BANK["BANK_EDGE"])
BANK_DE = int(_BANK["BANK_DE"])
BANK_FRAC = float(_BANK["BANK_FRAC"])
#: Hand-placement spread of the parked robbers, inches along the road.
BANK_PLACE_IN = float(_BANK["BANK_PLACE_IN"])
#: +1 when a RIGHT pivot off the building points the car along BANK_DE. Robot-only:
#: the simulator puts the robber on the road already facing the way it chose, because
#: it has no building to reverse off. This is the number that makes the mat agree.
BANK_EXIT_TURN_SIGN = int(_BANK["BANK_EXIT_TURN_SIGN"])

# --------------------------------------------------------------------------------------
# DYNAMICS
# --------------------------------------------------------------------------------------

DT = float(_DYN["DT"])
DECISION_HZ = float(_DYN["DECISION_HZ"])
A_MAX = float(_DYN["A_MAX"])
V_STOP = float(_DYN["V_STOP"])
V_SLOW = float(_DYN["V_SLOW"])
V_CRUISE = float(_DYN["V_CRUISE"])
V_FAST = float(_DYN["V_FAST"])

#: Policy decision period, seconds. SMDP tau.
TAU = 1.0 / DECISION_HZ
#: Physics substeps per policy decision.
SUBSTEPS = int(round(TAU / DT))

#: Commandable speeds, indexed by rules.SPD_*. STOP must stay at index 0: rules.py reads
#: SPEEDS[SPD_STOP] as "hold position". Only the robbers ever use it, and only while they
#: are still parked at the bank -- a stopped COP has left the chase, because both teams
#: move at the same speed and it can never make the ground back up.
SPEEDS = (V_STOP, V_SLOW, V_CRUISE, V_FAST)

# --------------------------------------------------------------------------------------
# JUNCTIONS
# --------------------------------------------------------------------------------------

JUNCTION_STOP_S = float(_JUN["JUNCTION_STOP_S"])
YIELD_WAIT_S = float(_JUN["YIELD_WAIT_S"])
BAND_LEAD_IN = float(_JUN["BAND_LEAD_IN"])

# --------------------------------------------------------------------------------------
# TURNING  (how long it takes to change direction, not how fast it drives)
# --------------------------------------------------------------------------------------
#
# A differential-drive car on a single line does not round a corner. At a crossing it
# stops, settles, pivots in place until the sensor bar finds the road it wants, and then
# drives on. That is not a decision -- rules.py is never consulted about it -- so it lives
# in the physics layer of the simulator and in drive.py on the robot, driven by the same
# three numbers.
#
# ONE RATE, NOT SEVERAL TIMES. A 90 degree turn and a 180 degree U-turn are the same
# vehicle swinging for different lengths of time, so both are derived from PIVOT_RATE_DPS.
# They used to be independent constants and could disagree about a robot that only has one
# yaw rate.

PIVOT_RATE_DPS = float(_TURN["PIVOT_RATE_DPS"])
JUNCTION_BRAKE_MS = int(_TURN["JUNCTION_BRAKE_MS"])
JUNCTION_CLEAR_MS = int(_TURN["JUNCTION_CLEAR_MS"])
BANK_EXIT_MS = int(_TURN["BANK_EXIT_MS"])

#: Seconds of pivot per degree of yaw. The simulator charges this against the exact turn
#: angle; the robot pauses for the whole-turn figures below.
PIVOT_S_PER_DEG = 1.0 / PIVOT_RATE_DPS if PIVOT_RATE_DPS > 0.0 else 0.0
TURN_90_MS = int(round(90.0 * 1000.0 * PIVOT_S_PER_DEG))
UTURN_PIVOT_MS = int(round(180.0 * 1000.0 * PIVOT_S_PER_DEG))
JUNCTION_BRAKE_S = JUNCTION_BRAKE_MS / 1000.0
BANK_EXIT_S = BANK_EXIT_MS / 1000.0

#: What one crossing costs at a standstill, before the car starts accelerating again.
#: Straight-through pays the settle only; a 90 turn pays settle + pivot.
CROSS_STRAIGHT_S = JUNCTION_BRAKE_S
CROSS_TURN_S = JUNCTION_BRAKE_S + 90.0 * PIVOT_S_PER_DEG
CROSS_UTURN_S = JUNCTION_BRAKE_S + 180.0 * PIVOT_S_PER_DEG

# --------------------------------------------------------------------------------------
# ENVIRONMENT
# --------------------------------------------------------------------------------------

N_COPS = int(_ENV["N_COPS"])
N_ROBBERS = int(_ENV["N_ROBBERS"])
EPISODE_MAX_S = float(_ENV["EPISODE_MAX_S"])
MIN_MIDEDGE_MARGIN = float(_ENV["MIN_MIDEDGE_MARGIN"])

#: Decisions per episode.
MAX_DECISIONS = int(round(EPISODE_MAX_S * DECISION_HZ))

# --------------------------------------------------------------------------------------
# DEMO TIMELINE
# --------------------------------------------------------------------------------------
#
# Two modes and a button. The base station owns the phase; no robot decides a phase for
# itself, so the four units cannot drift out of phase with one another.
#
#   PATROL   the cops work the city on two fixed circuits through the hub, obeying the
#            two directional stop signs -- indefinitely, until a person presses the
#            button on the base. The robbers sit parked in the bank.
#   PURSUIT  the button. Everyone stops caring about signs; the robbers are ARMED and
#            leave the bank at a moment of their own choosing (rules.robber_breakout).
#
# The patrol has no lap quota and no timeout: it ends when the operator says so. The
# simulator stands in for the operator with a plain press time below.

PATROL_OFFSET_JUNCTIONS = int(_DEMO["PATROL_OFFSET_JUNCTIONS"])

#: Seconds one lap of the outer loop takes at cruise, INCLUDING what the four crossings
#: cost. The patrol loop is straight through every junction, so each one is a settle at a
#: standstill plus the time to get back up to cruise afterwards. Nominal, and the honest
#: word for it is "nominal": SPEED_PCT is uncalibrated, so V_CRUISE is an assumption and
#: so is this.
_LAP_ROLL_S = OUTER_PERIMETER / V_CRUISE
#: Time LOST to one stop-and-go, over and above covering the same ground at cruise.
#: Braking costs v/a to travel v^2/2a, which cruising would have done in v/2a; the
#: acceleration out of it costs the same again. So the pair comes to exactly v/a.
_CROSS_RESTART_S = V_CRUISE / A_MAX
NOMINAL_LAP_S = _LAP_ROLL_S + 4.0 * (CROSS_STRAIGHT_S + _CROSS_RESTART_S)

COP_1_START_DE = int(_DEMO["COP_1_START_DE"])
COP_2_START_DE = int(_DEMO["COP_2_START_DE"])

#: The simulated operator: a press time and nothing else. Deliberately no judgement
#: about where the cops are -- the robbers gate their own breakout, and that gate is the
#: thing the measurement exists to validate.
PRESS_AFTER_S = float(_DEMO["PRESS_AFTER_S"])
PRESS_JITTER_S = float(_DEMO["PRESS_JITTER_S"])
COP_PURSUIT_PAUSE_S = float(_DEMO["COP_PURSUIT_PAUSE_S"])

#: The robbers' own breakout gate (mirrored into rules.py; the robots run the same
#: numbers).
BREAKOUT_CLEAR_IN = float(_DEMO["BREAKOUT_CLEAR_IN"])
BREAKOUT_STREAK = int(_DEMO["BREAKOUT_STREAK"])
BREAKOUT_PATIENCE_S = float(_DEMO["BREAKOUT_PATIENCE_S"])

#: Patrol gap keeping, radio positions only.
GAP_SLOW_IN = float(_DEMO["GAP_SLOW_IN"])
GAP_HOLD_IN = float(_DEMO["GAP_HOLD_IN"])
ROBBER_ROUTE_BIAS_IN = float(_DEMO["ROBBER_ROUTE_BIAS_IN"])
ROBBER_AVOID_IN = float(_DEMO["ROBBER_AVOID_IN"])
COP_EASE_IN = float(_DEMO["COP_EASE_IN"])
BLOCKED_UTURN_S = float(_DEMO["BLOCKED_UTURN_S"])
BLOCKED_SPEED_IN_S = float(_DEMO["BLOCKED_SPEED_IN_S"])
BLOCKED_UTURN_DECISIONS = int(round(BLOCKED_UTURN_S * DECISION_HZ))

REROUTE_HOLD_S = float(_DEMO["REROUTE_HOLD_S"])
REROUTE_HOLD_DECISIONS = int(round(REROUTE_HOLD_S * DECISION_HZ))
PINCER_MIN_IN = float(_DEMO["PINCER_MIN_IN"])
COP_BUNCH_IN = float(_DEMO["COP_BUNCH_IN"])
COP_1_LEAD_IN = float(_DEMO["COP_1_LEAD_IN"])
COP_2_LEAD_IN = float(_DEMO["COP_2_LEAD_IN"])
ROBBER_UTURN_PENALTY_IN = float(_DEMO["ROBBER_UTURN_PENALTY_IN"])
ROBBER_SCATTER_ENABLE = bool(_DEMO["ROBBER_SCATTER_ENABLE"])
ROBBER_SCATTER_IN = float(_DEMO["ROBBER_SCATTER_IN"])

# --------------------------------------------------------------------------------------
# STOP SIGNS
# --------------------------------------------------------------------------------------
#
# Stop signs at junctions, and the ONLY use of the HuskyLens anywhere in this project:
# COLOR_RECOGNITION answering "is there red in front of me" -- the one sign that exists
# on this mat. It is never used to see another robot. Positions travel by radio, so
# during the chase the camera has nothing to say that the radio has not already said
# better, and it is not consulted. Cops obey signs throughout PATROL; everyone ignores
# them during PURSUIT.

_STOP = _CFG["stop_sign"]
SIGN_APPROACHES = list(_STOP["SIGN_APPROACHES"])
STOP_LINE_IN = float(_STOP["STOP_LINE_IN"])
STOP_SLOW_IN = float(_STOP["STOP_SLOW_IN"])
SIGN_VIS_IN = float(_STOP["SIGN_VIS_IN"])
STOP_HOLD_S = float(_STOP["STOP_HOLD_S"])
STOP_CLEAR_IN = float(_STOP["STOP_CLEAR_IN"])
WAIT_TOK_MS = int(_STOP["WAIT_TOK_MS"])
ARRIVAL_TOKEN_MS = int(_STOP["ARRIVAL_TOKEN_MS"])
ARRIVAL_TIE_TOKENS = int(_STOP["ARRIVAL_TIE_TOKENS"])
#: Informational: how many decisions that hold spans. rules.right_of_way_hold compares
#: milliseconds directly, on the robot and in the sim alike, so nothing depends on this
#: rounding -- it is here so the config summary can say what the hold costs in decisions.
STOP_HOLD_DECISIONS = int(math.ceil(STOP_HOLD_S * DECISION_HZ - 1e-9))

#: The latest moment the chase can possibly start if nothing goes wrong: the latest
#: simulated button press, plus the robbers' full patience at the bank. Used to check
#: EPISODE_MAX_S leaves an actual chase after it. (Kept under its historical name; the
#: "opening" is no longer scripted, but it still has a worst-case length.)
NOMINAL_OPENING_S = PRESS_AFTER_S + PRESS_JITTER_S + BREAKOUT_PATIENCE_S

# --------------------------------------------------------------------------------------
# CAPTURE
# --------------------------------------------------------------------------------------
#
# A robber is CAUGHT when COPS_REQUIRED_FOR_CAPTURE cops are simultaneously within
# CAPTURE_RADIUS_IN of it (geodesic distance along the roads) and stay there for
# CAPTURE_HOLD_S. The hold is a debounce: on hardware the positions arrive over an
# unacknowledged radio link, and a single corrupted packet must not be able to declare a
# capture that did not happen.
#
# This replaced a geometric cornering rule. Cornering capped at 22% and did not respond
# to tuning; this rule measures ~98%. It is also the only version that survives real
# hardware, because it needs one scalar distance and no pose estimation.

CAPTURE_RADIUS_IN = float(_CAP["CAPTURE_RADIUS_IN"])
#: Everything stops this far short of a captured robber; its road is closed outright.
CORPSE_CLEAR_IN = float(_CAP["CORPSE_CLEAR_IN"])
CAPTURE_HOLD_S = float(_CAP["CAPTURE_HOLD_S"])
# CEILING, not round-to-nearest. The base station holds a millisecond timer against
# CAPTURE_HOLD_MS, so on the mat the wait is the full 0.5 s; at 5 Hz, round() turns
# 2.5 decisions into 2 and the simulator waits 0.4 s instead. That is the wrong
# direction for a rehearsal -- a sim that is MORE permissive than the hardware
# reports captures the robots will not make. Rounding up can only ever make this
# measurement pessimistic.
CAPTURE_HOLD_DECISIONS = int(math.ceil(CAPTURE_HOLD_S * DECISION_HZ - 1e-9))
COPS_REQUIRED_FOR_CAPTURE = int(_CAP["COPS_REQUIRED_FOR_CAPTURE"])

# --------------------------------------------------------------------------------------
# RADIO
# --------------------------------------------------------------------------------------

RADIO_GROUP = int(_RADIO["RADIO_GROUP"])
BROADCAST_HZ = float(_RADIO["BROADCAST_HZ"])
STALE_S = float(_RADIO["STALE_S"])
STALE_DECISIONS = int(round(STALE_S * DECISION_HZ))

# --------------------------------------------------------------------------------------
# MEASUREMENT
# --------------------------------------------------------------------------------------

SEED = int(_MEAS["SEED"])
EPISODES = int(_MEAS["EPISODES"])

#: Longest geodesic on the mat. Half the outer perimeter is the worst case: two agents
#: diametrically opposite on the loop, with the hub route no shorter.
MAX_GEODESIC = 0.5 * OUTER_PERIMETER

# --------------------------------------------------------------------------------------
# RENDER  (presentation only -- never enters physics, reward, or policy)
# --------------------------------------------------------------------------------------

LINE_WIDTH_IN = float(_REN["LINE_WIDTH_IN"])
BAND_WIDTH_IN = float(_REN["BAND_WIDTH_IN"])
BUILDING_INSET_IN = float(_REN["BUILDING_INSET_IN"])
BUILDING_CORNER_IN = float(_REN["BUILDING_CORNER_IN"])
MAT_MARGIN_IN = float(_REN["MAT_MARGIN_IN"])
BORDER_WIDTH_IN = float(_REN["BORDER_WIDTH_IN"])
FIELD_COLOR = str(_REN["FIELD_COLOR"])
LINE_COLOR = str(_REN["LINE_COLOR"])
BAND_COLOR = str(_REN["BAND_COLOR"])
BUILDING_COLOR = str(_REN["BUILDING_COLOR"])
BUILDING_FACE_COLOR = str(_REN["BUILDING_FACE_COLOR"])
BORDER_COLOR = str(_REN["BORDER_COLOR"])
COP_COLOR = str(_REN["COP_COLOR"])
ROBBER_COLOR = str(_REN["ROBBER_COLOR"])
CORPSE_COLOR = str(_REN["CORPSE_COLOR"])
STOP_SIGN_COLOR = str(_REN["STOP_SIGN_COLOR"])
BANK_LABEL = str(_REN["BANK_LABEL"])

# --------------------------------------------------------------------------------------
# ROBOT TUNING  (micro:bit only -- the simulator never reads these)
# --------------------------------------------------------------------------------------

SPEED_PCT = tuple(int(x) for x in _RT["SPEED_PCT"])
MOTOR_PWM_MAX = int(_RT["MOTOR_PWM_MAX"])
MOTOR_PWM_MIN = int(_RT["MOTOR_PWM_MIN"])
NUM_LINE_SENSORS = int(_RT["NUM_LINE_SENSORS"])
#: What the thresholded line sensor returns when it is OVER THE TAPE. hal_read_line()
#: normalises against this so every test in drive.py can read "1 means on the road"
#: whichever way round the mat is printed.
LINE_TAPE_VALUE = int(_RT["LINE_TAPE_VALUE"])
POS_MAX_STEP_MS = int(_RT["POS_MAX_STEP_MS"])
KP = float(_RT["KP"])
ANALOG_KP = float(_RT["ANALOG_KP"])
ANALOG_KD = float(_RT["ANALOG_KD"])
ANALOG_MIN_CONTRAST = int(_RT["ANALOG_MIN_CONTRAST"])
WHITE_MIN = int(_RT["WHITE_MIN"])
LINE_FILTER_NEW = float(_RT["LINE_FILTER_NEW"])
LINE_MIN_SIGNAL = int(_RT["LINE_MIN_SIGNAL"])
BLUE_CROSS_MS = int(_RT["BLUE_CROSS_MS"])
JUNCTION_CONFIRM_FRAMES = int(_RT["JUNCTION_CONFIRM_FRAMES"])
JUNCTION_ENTRY_PCT = int(_RT["JUNCTION_ENTRY_PCT"])
JUNCTION_CENTER_MS = int(_RT["JUNCTION_CENTER_MS"])
SENSOR_TURN_PCT = int(_RT["SENSOR_TURN_PCT"])
SENSOR_TURN_MIN_MS = int(_RT["SENSOR_TURN_MIN_MS"])
SENSOR_TURN_MAX_MS = int(_RT["SENSOR_TURN_MAX_MS"])
SENSOR_TURN_CONFIRM = int(_RT["SENSOR_TURN_CONFIRM"])
BANK_SEARCH_MAX_MS = int(_RT["BANK_SEARCH_MAX_MS"])
BANK_LINE_CONFIRM_FRAMES = int(_RT["BANK_LINE_CONFIRM_FRAMES"])
ODOM_POLL_MS = int(_RT["ODOM_POLL_MS"])
SPEED_KP_PCT = float(_RT["SPEED_KP_PCT"])
SPEED_PCT_MIN = int(_RT["SPEED_PCT_MIN"])
SPEED_PCT_MAX = int(_RT["SPEED_PCT_MAX"])
ESTOP_DIST_CM = float(_RT["ESTOP_DIST_CM"])
COLLISION_AVOID_CM = float(_RT["COLLISION_AVOID_CM"])
LOST_LINE_MS = int(_RT["LOST_LINE_MS"])
PIVOT_RECOVERY_PCT = int(_RT["PIVOT_RECOVERY_PCT"])
LOST_EDGE_FACTOR = float(_RT["LOST_EDGE_FACTOR"])
STOP_SIGN_HOLD_MS = int(_RT["STOP_SIGN_HOLD_MS"])
STOP_SIGN_LOCKOUT_MS = int(_RT["STOP_SIGN_LOCKOUT_MS"])
SIGN_CAL_K = float(_RT["SIGN_CAL_K"])
SIGN_MIN_WIDTH_PX = int(_RT["SIGN_MIN_WIDTH_PX"])
HUSKY_POLL_MS = int(_RT["HUSKY_POLL_MS"])
RED_LEARNED_ID = int(_RT["RED_LEARNED_ID"])
HUSKYLENS_MAX_ID = int(_RT["HUSKYLENS_MAX_ID"])

# --------------------------------------------------------------------------------------
# VALIDATION
# --------------------------------------------------------------------------------------

def validate():
    """Return (errors, warnings). Errors mean the config cannot produce a valid model."""
    errors = []
    warnings = []

    if any(L <= 0 for L in EDGE_LENGTHS):
        errors.append("All edge lengths must be positive: %r" % (EDGE_LENGTHS,))

    if abs(SUBSTEPS * DT - TAU) > 1e-9:
        errors.append(
            "DT (%g) does not divide the decision period (%g) evenly." % (DT, TAU)
        )

    if PIVOT_RATE_DPS <= 0.0:
        errors.append(
            "PIVOT_RATE_DPS must be positive, got %g. A car that cannot yaw cannot take "
            "the turns rules.py chooses for it." % PIVOT_RATE_DPS
        )
    elif 90.0 * PIVOT_S_PER_DEG < DT:
        warnings.append(
            "A 90 degree pivot takes %.3f s, less than one physics substep (%.3f s). The "
            "turn is effectively instantaneous again and the simulator is back to "
            "teleporting robots round corners."
            % (90.0 * PIVOT_S_PER_DEG, DT)
        )
    if CROSS_UTURN_S >= BLOCKED_UTURN_S:
        warnings.append(
            "A U-turn takes %.2f s to execute but a robot only waits %.2f s before "
            "ordering one. It will spend more of the episode turning round than deciding "
            "to." % (CROSS_UTURN_S, BLOCKED_UTURN_S)
        )

    if not (0.0 <= BANK_FRAC <= 1.0):
        errors.append("BANK_FRAC must be in [0, 1], got %g." % BANK_FRAC)
    if not (0 <= BANK_EDGE < len(EDGE_LENGTHS)):
        errors.append("BANK_EDGE must be a valid edge id 0..7, got %d." % BANK_EDGE)

    if PATROL_OFFSET_JUNCTIONS < 1:
        errors.append("PATROL_OFFSET_JUNCTIONS must be at least 1, got %d."
                      % PATROL_OFFSET_JUNCTIONS)
    nominal_opening = NOMINAL_OPENING_S
    if nominal_opening >= EPISODE_MAX_S:
        errors.append(
            "The latest possible chase start (%g s: press + jitter + breakout patience) "
            "is past EPISODE_MAX_S (%g): there would be no chase at all."
            % (nominal_opening, EPISODE_MAX_S)
        )
    elif EPISODE_MAX_S - nominal_opening < 60.0:
        warnings.append(
            "Only %g s of pursuit after the latest possible chase start (%g s). Two "
            "captures typically need 60 s or more."
            % (EPISODE_MAX_S - nominal_opening, nominal_opening)
        )
    if PRESS_AFTER_S - PRESS_JITTER_S < NOMINAL_LAP_S:
        warnings.append(
            "The earliest simulated press (%g s) lands inside the first nominal lap "
            "(%g s): most runs would show almost no patrol before the chase."
            % (PRESS_AFTER_S - PRESS_JITTER_S, NOMINAL_LAP_S)
        )
    if GAP_HOLD_IN <= COLLISION_DIST:
        errors.append(
            "GAP_HOLD_IN (%g) is inside COLLISION_DIST (%g): the gap hold would only "
            "fire once the contact layer was already holding the cops apart."
            % (GAP_HOLD_IN, COLLISION_DIST)
        )
    if GAP_SLOW_IN <= GAP_HOLD_IN:
        errors.append(
            "GAP_SLOW_IN (%g) must exceed GAP_HOLD_IN (%g): the slow band is the "
            "warning that makes the hold a stop instead of a lurch."
            % (GAP_SLOW_IN, GAP_HOLD_IN)
        )
    if BREAKOUT_CLEAR_IN < 18.0:
        warnings.append(
            "BREAKOUT_CLEAR_IN (%g) is under 18 in. The failure this gate exists for "
            "was a patrol car ~9 in from the bank -- 4.5 in of usable road -- releasing "
            "the robbers into an arrest. Twice that distance is the floor worth having."
            % BREAKOUT_CLEAR_IN
        )
    if BREAKOUT_STREAK < 1:
        errors.append("BREAKOUT_STREAK must be at least 1, got %d." % BREAKOUT_STREAK)
    if WAIT_TOK_MS * 9 < int(STOP_HOLD_S * 1000):
        errors.append(
            "The wait token saturates at 9 x WAIT_TOK_MS = %d ms, below the mandatory "
            "hold of %d ms: every rival would tie at 9 before anyone was free to go, and "
            "first-to-stop would collapse into lowest-id-first."
            % (WAIT_TOK_MS * 9, int(STOP_HOLD_S * 1000))
        )
    if STOP_LINE_IN >= min(SPOKE_N_C, SPOKE_C_S, SPOKE_E_C, SPOKE_C_W):
        errors.append(
            "STOP_LINE_IN (%g) is not shorter than the shortest spoke (%g): a cop would "
            "be past its stop line before it had turned onto the road."
            % (STOP_LINE_IN, min(SPOKE_N_C, SPOKE_C_S, SPOKE_E_C, SPOKE_C_W))
        )
    # The two cops arrive down OPPOSITE spokes and stop facing each other across the
    # hub. STOP_LINE_IN is measured to the robot centre, so the gap between their noses
    # is 2 * STOP_LINE_IN - ROBOT_LEN_IN. If that falls inside the sensor thresholds the
    # four-way stop becomes a stand-off: at 3 in the noses were 1.3 in apart, well inside
    # the 8 cm e-stop, and on the mat neither robot would ever have pulled away.
    _nose_gap = 2.0 * STOP_LINE_IN - ROBOT_LEN_IN
    _avoid_in = COLLISION_AVOID_CM / 2.54
    if _nose_gap <= ESTOP_DIST_CM / 2.54:
        errors.append(
            "STOP_LINE_IN (%g) leaves only %.2f in between two cops stopped on opposite "
            "spokes, inside the %.2f in ultrasonic e-stop. Neither would move again."
            % (STOP_LINE_IN, _nose_gap, ESTOP_DIST_CM / 2.54)
        )
    elif _nose_gap <= _avoid_in:
        warnings.append(
            "STOP_LINE_IN (%g) leaves %.2f in between two cops stopped on opposite "
            "spokes, inside the %.2f in collision-avoid threshold. They will hold each "
            "other off rather than obey the stop-sign ordering."
            % (STOP_LINE_IN, _nose_gap, _avoid_in)
        )
    # The cop crossing the hub passes STOP_LINE_IN from the cop still waiting at its
    # own line, so that distance has to clear the body radius on its own -- otherwise
    # the pair register as touching, both arm the blocked-lane timer, and the four-way
    # stop turns into two U-turns.
    # Side-on, not nose to tail: the cop crossing the hub goes ACROSS the waiting cop's
    # line of sight, so what has to clear is my half-length plus its half-width plus the
    # ultrasonic stand-off. Comparing against the nose-to-tail figure asked for a whole
    # extra body length of spoke that this geometry never needed.
    if STOP_LINE_IN <= COLLISION_DIST_CROSSING:
        errors.append(
            "STOP_LINE_IN (%g) leaves only %.2f in between a cop crossing the hub and one "
            "waiting at its line, against a side-on clearance of %.2f. They will read as "
            "touching and U-turn out of the four-way stop."
            % (STOP_LINE_IN, STOP_LINE_IN, COLLISION_DIST_CROSSING))

    if STOP_CLEAR_IN <= COLLISION_DIST:
        warnings.append(
            "STOP_CLEAR_IN (%g) is inside COLLISION_DIST (%g): cop 2 would only be "
            "released once it was already nose to nose with cop 1 in the junction."
            % (STOP_CLEAR_IN, COLLISION_DIST)
        )

    # The capture radius has to sit in the window between "the collision layer would have
    # stopped the cop first" and "that is not visibly a capture".
    if CAPTURE_RADIUS_IN <= COLLISION_DIST:
        errors.append(
            "CAPTURE_RADIUS_IN (%g) must exceed COLLISION_DIST (%g), or the collision-avoid "
            "layer halts a cop before it can ever satisfy the capture test."
            % (CAPTURE_RADIUS_IN, COLLISION_DIST)
        )
    if COP_EASE_IN >= CAPTURE_RADIUS_IN:
        errors.append(
            "COP_EASE_IN (%g) must stay below CAPTURE_RADIUS_IN (%g), or cops slow down "
            "before the capture test can fire." % (COP_EASE_IN, CAPTURE_RADIUS_IN)
        )
    if not (1 <= COPS_REQUIRED_FOR_CAPTURE <= N_COPS):
        errors.append(
            "COPS_REQUIRED_FOR_CAPTURE (%d) must be between 1 and N_COPS (%d)."
            % (COPS_REQUIRED_FOR_CAPTURE, N_COPS)
        )
    if CAPTURE_HOLD_DECISIONS < 1:
        errors.append(
            "CAPTURE_HOLD_S (%g) rounds to zero decisions at %g Hz, so the debounce is "
            "inactive and one bad packet can declare a capture."
            % (CAPTURE_HOLD_S, DECISION_HZ))

    if STALE_S <= 1.0 / BROADCAST_HZ:
        errors.append(
            "STALE_S (%g) must exceed the broadcast period (%g s) or every robot is "
            "considered dead the instant it is heard from."
            % (STALE_S, 1.0 / BROADCAST_HZ))

    if COP_1_START_DE == COP_2_START_DE:
        warnings.append(
            "Both cops start on directed edge %d. The pincer wants them apart at the moment "
            "pursuit begins." % COP_1_START_DE)

    # The property that keeps the game non-degenerate: for ADJACENT rim nodes the arc must
    # beat the two-spoke route through the hub. If it doesn't, every path collapses onto the
    # hub and the mat stops being interesting.
    for name, arc, via_hub in (
        ("N-E", ARC_N_E, SPOKE_N_C + SPOKE_E_C),
        ("E-S", ARC_E_S, SPOKE_E_C + SPOKE_C_S),
        ("S-W", ARC_S_W, SPOKE_C_S + SPOKE_C_W),
        ("W-N", ARC_W_N, SPOKE_C_W + SPOKE_N_C),
    ):
        if arc >= via_hub:
            warnings.append(
                "%s arc (%.2f) is NOT shorter than the hub route (%.2f). Adjacent rim nodes "
                "will route through the hub and the game becomes degenerate." % (name, arc, via_hub)
            )

    # Opposite rim nodes should go THROUGH the hub, otherwise the spokes are dead weight.
    for name, via_hub, around in (
        ("N-S", SPOKE_N_C + SPOKE_C_S, min(ARC_N_E + ARC_E_S, ARC_W_N + ARC_S_W)),
        ("E-W", SPOKE_E_C + SPOKE_C_W, min(ARC_N_E + ARC_W_N, ARC_E_S + ARC_S_W)),
    ):
        if via_hub >= around:
            warnings.append(
                "%s route through the hub (%.2f) is not shorter than going around (%.2f). "
                "The spokes are never used." % (name, via_hub, around)
            )

    hub_off_v = abs(SPOKE_N_C - SPOKE_C_S)
    hub_off_h = abs(SPOKE_E_C - SPOKE_C_W)
    if hub_off_v > 0.05 or hub_off_h > 0.05:
        warnings.append(
            "Hub is off-centre by %.2f\" vertically / %.2f\" horizontally. That is fine and "
            "fully supported - just noting it, since it makes the shortest-path matrix "
            "asymmetric." % (hub_off_v, hub_off_h)
        )

    stop_dist = 0.5 * V_CRUISE * V_CRUISE / A_MAX
    if BAND_LEAD_IN < stop_dist:
        warnings.append(
            "BAND_LEAD_IN (%.2f\") is shorter than the cruise stopping distance (%.2f\"). "
            "A robot detecting a band at cruise cannot stop before the junction."
            % (BAND_LEAD_IN, stop_dist)
        )

    half_mat = 0.5 * max(SPOKE_E_C + SPOKE_C_W, SPOKE_N_C + SPOKE_C_S)
    if CAPTURE_RADIUS_IN > half_mat:
        warnings.append(
            "Capture radius (%.1f\") exceeds half the mat (%.1f\"). Cops would catch a "
            "robber from most of the board and the chase would not read as a chase."
            % (CAPTURE_RADIUS_IN, half_mat)
        )

    if len(SPEED_PCT) != len(SPEEDS):
        errors.append(
            "SPEED_PCT has %d entries but SPEEDS has %d. Every commandable speed needs a "
            "motor percentage." % (len(SPEED_PCT), len(SPEEDS)))
    if SIGN_VIS_IN <= STOP_SLOW_IN:
        warnings.append(
            "SIGN_VIS_IN (%g) is not beyond STOP_SLOW_IN (%g): the approach would go "
            "straight from FAST to SLOW with no cruise band, which reads as a lurch."
            % (SIGN_VIS_IN, STOP_SLOW_IN))
    if SIGN_MIN_WIDTH_PX < 1:
        errors.append("SIGN_MIN_WIDTH_PX must be at least 1, got %d." % SIGN_MIN_WIDTH_PX)
    valid_nodes = set(NODE_XY)
    valid_roads = {
        "N>E", "E>N", "E>S", "S>E", "S>W", "W>S", "W>N", "N>W",
        "N>C", "C>N", "C>S", "S>C", "E>C", "C>E", "C>W", "W>C",
    }
    if len(SIGN_APPROACHES) != 2:
        errors.append(
            "This photographed mat has exactly two stop signs; SIGN_APPROACHES has %d."
            % len(SIGN_APPROACHES))
    for approach in SIGN_APPROACHES:
        parts = approach.split(">")
        if (len(parts) != 2 or parts[0] not in valid_nodes
                or parts[1] not in valid_nodes or approach not in valid_roads):
            errors.append(
                "Invalid SIGN_APPROACHES entry %r; use a directed road such as N>C."
                % approach)

    if SPEEDS[0] != 0.0:
        errors.append(
            "SPEEDS[0] must be the STOP speed (0.0), got %g. rules.py indexes speed 0 as "
            "'hold position'." % SPEEDS[0]
        )

    return errors, warnings


def report():
    """Human-readable config summary + validation. Returns process exit code."""
    errors, warnings = validate()

    print("Pursuit City config")
    print("  source: %s" % CONFIG_PATH)
    if ENV_OVERRIDES:
        print("  env overrides:")
        for note in ENV_OVERRIDES:
            print("    %s" % note)
    print()
    print("  GEOMETRY (inches)")
    print("    arcs         N-E %7.3f   E-S %7.3f   S-W %7.3f   W-N %7.3f"
          % (ARC_N_E, ARC_E_S, ARC_S_W, ARC_W_N))
    print("    spokes       N-C %7.3f   C-S %7.3f   E-C %7.3f   C-W %7.3f"
          % (SPOKE_N_C, SPOKE_C_S, SPOKE_E_C, SPOKE_C_W))
    print("    outer perimeter        %7.3f" % OUTER_PERIMETER)
    print("    N-S via hub            %7.3f" % (SPOKE_N_C + SPOKE_C_S))
    print("    E-W via hub            %7.3f" % (SPOKE_E_C + SPOKE_C_W))
    print()
    print("  IMPLIED (rounded-rect model, for cross-checking a tape measure)")
    width = SPOKE_E_C + SPOKE_C_W
    height = SPOKE_N_C + SPOKE_C_S
    slack = 2 * width + 2 * height - OUTER_PERIMETER
    radius = slack / (8.0 - 2.0 * 3.141592653589793)
    print("    mat width x height     %7.3f x %.3f" % (width, height))
    print("    corner radius          %7.3f" % radius)
    if radius < 0:
        print("      ^ NEGATIVE: perimeter is longer than a sharp-cornered rectangle of that")
        print("        size. Re-check the arc measurements against N-S and E-W.")
    elif radius > min(width, height) / 2.0:
        print("      ^ larger than half the short side; geometry is probably inconsistent.")
    print()
    print("  ROBOT  (%s)" % _ROB["_status"].split(" - ")[0])
    print("    footprint              %.2f x %.2f in" % (ROBOT_LEN_IN, ROBOT_WID_IN))
    print("    bumper margin          %.2f in" % BUMPER_MARGIN_IN)
    print("    -> COLLISION_DIST      %.2f in   (derived, not a free parameter)"
          % COLLISION_DIST)
    print()
    print("  CAPTURE")
    print("    %d cops within %.1f in (%.0f cm), held %.2f s"
          % (COPS_REQUIRED_FOR_CAPTURE, CAPTURE_RADIUS_IN, CAPTURE_RADIUS_IN * 2.54,
             CAPTURE_HOLD_S))
    print("    debounce = %d consecutive decisions at %.1f Hz"
          % (CAPTURE_HOLD_DECISIONS, DECISION_HZ))
    print()
    print("  DYNAMICS")
    print("    speeds  stop %.2f  slow %.2f  cruise %.2f  fast %.2f in/s   A_MAX %.1f in/s^2"
          % (V_STOP, V_SLOW, V_CRUISE, V_FAST, A_MAX))
    print("    dt %.3f s   decision %.1f Hz   tau %.2f s   substeps %d"
          % (DT, DECISION_HZ, TAU, SUBSTEPS))
    print("    free-running outer lap at cruise   %6.2f s" % _LAP_ROLL_S)
    print("    cruise stopping distance           %6.2f in" % (0.5 * V_CRUISE ** 2 / A_MAX))
    print()
    print("  TURNING  (charged by the simulator, executed by drive.py)")
    print("    pivot rate             %6.1f deg/s   -> 90 in %d ms, 180 in %d ms"
          % (PIVOT_RATE_DPS, TURN_90_MS, UTURN_PIVOT_MS))
    print("    settle at a crossing   %6d ms      lost to one stop-and-go %.2f s"
          % (JUNCTION_BRAKE_MS, _CROSS_RESTART_S))
    print("    a crossing costs       straight %.2f s   turn %.2f s   U-turn %.2f s"
          % (CROSS_STRAIGHT_S, CROSS_TURN_S, CROSS_UTURN_S))
    print("    bank exit              %6d ms      (off the track until it finishes)"
          % BANK_EXIT_MS)
    print("    -> patrol lap with its 4 crossings %6.2f s  (%.2f s of it standing still)"
          % (NOMINAL_LAP_S, NOMINAL_LAP_S - _LAP_ROLL_S))
    print()
    print("  DEMO TIMELINE  (two modes and a button; real seconds, played back 1:1)")
    _opening = NOMINAL_OPENING_S
    print("    patrol       two fixed five-road circuits through the centre;")
    print("                 nominal outer lap %5.2f s; sim presses the button at %.0f +/- %.0f s"
          % (NOMINAL_LAP_S, PRESS_AFTER_S, PRESS_JITTER_S))
    print("    stop signs   on %s: line %.2f in out, hold %.1f s (%d decisions), "
          "first-to-stop first, clear %.1f in"
          % (",".join(SIGN_APPROACHES), STOP_LINE_IN, STOP_HOLD_S, STOP_HOLD_DECISIONS,
             STOP_CLEAR_IN))
    print("    gap keeping  slow inside %.1f in, hold inside %.1f in (follower only)"
          % (GAP_SLOW_IN, GAP_HOLD_IN))
    print("    breakout     armed by the button; %g in usable road for %d decisions, "
          "or %.0f s patience"
          % (BREAKOUT_CLEAR_IN, BREAKOUT_STREAK, BREAKOUT_PATIENCE_S))
    print("    -> chase starts by %6.2f s worst case, leaving %.2f s of pursuit"
          % (_opening, EPISODE_MAX_S - _opening))
    print("    episode ceiling        %6.2f s" % EPISODE_MAX_S)
    print("    cops start on de %d and de %d" % (COP_1_START_DE, COP_2_START_DE))
    print("    robbers hold at de %d, frac %.2f" % (BANK_DE, BANK_FRAC))
    print()
    print("  RADIO")
    print("    group %d   %.1f Hz per robot   stale after %.1f s"
          % (RADIO_GROUP, BROADCAST_HZ, STALE_S))
    print()

    for w in warnings:
        print("  WARNING: %s" % w)
    for e in errors:
        print("  ERROR:   %s" % e)
    if not errors and not warnings:
        print("  All checks passed.")
    elif not errors:
        print("\n  No errors. Warnings above are advisory.")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(report())
