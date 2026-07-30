"""The hardcoded backup demo, as a table. GENERATED -- DO NOT EDIT.

    python3 -m sim.gen_script

Written by sim/gen_script.py from config/mat_config.json -> scripted_demo.
Edit the config and rerun; an edit here is overwritten and, worse, makes the
simulator and the robot disagree about the same demo.

EVERY NUMBER IN STEP_MS IS scripted_demo.segments[ROLE][i].ms, verbatim. They
are hand-tuned against the mat, one segment at a time, and nothing recomputes
them -- so to make a leg longer, change that one entry and rerun.

This is the whole choreography. Nothing in it asks where the robot is: line
following steers, the ultrasonic stops, and this table decides everything
else off one clock that the base station starts for all four robots at once.

STEP_KIND  0 HOLD (motors off)  1 FOLLOW (line-follow at STEP_ARG percent)
           2 PIVOT (sensor-terminated, STEP_ARG +1 right / -1 left)
           3 CREEP (straight, no steering, STEP_ARG percent)
           4 DONE (captured; hold position)

Roles: 0 COP1, 1 COP2, 2 ROB1, 3 ROB2.
"""

# === CPYTHON ANNOTATION SHIM -- build.py strips this block ===
number = float
List = list
# === END CPYTHON ANNOTATION SHIM ===

# === BEGIN GENERATED TABLES ===

KIND_HOLD = 0
KIND_FOLLOW = 1
KIND_PIVOT = 2
KIND_CREEP = 3
KIND_DONE = 4

ROLE_COP1 = 0
ROLE_COP2 = 1
ROLE_ROB1 = 2
ROLE_ROB2 = 3
N_ROLES = 4

TOTAL_MS = 71000
CIRCUIT_MS = 27500
BREAKOUT_MS = 40000
CAPTURE_RADIUS_CM = 30.0000
PIVOT_PCT = 35
PIVOT_TIMEOUT_MS = 3000
JUNCTION_BRAKE_MS = 120
PIVOT_CONFIRM_FROM_PCT = 55
PIVOT_CONFIRM_SAMPLES = 3
STOP_AFTER_STATE = -1

FOLLOW_MIN_PCT = 14
FOLLOW_MAX_PCT = 60
FOLLOW_SOFT_NUM = 3
FOLLOW_SOFT_DEN = 8
FOLLOW_SEARCH_PCT = 14
BLUE_CROSS_MS = 260
LOOP_MS = 10
ESTOP_CM = 12.00
ESTOP_CLEAR_CM = 16.00
ESTOP_POLL_MS = 60

MOTOR_PWM_MAX = 255
MOTOR_PWM_MIN = 30
NUM_LINE_SENSORS = 5
WHITE_MIN = 3333
RED_LEARNED_ID = 1
RADIO_GROUP = 7

ID_COP_1 = 0
ID_COP_2 = 1
ID_ROB_1 = 2
ID_ROB_2 = 3
ID_BASE = 4

ROLE_FIRST = [
    0, 37, 70, 76
]
ROLE_COUNT = [
    37, 33, 6, 6
]

STEP_KIND = [
    1, 3, 0, 2, 0, 1, 1, 1, 1, 0, 1, 1, 0, 0, 3, 0, 2, 1, 3, 0,
    2, 0, 1, 1, 1, 1, 0, 1, 1, 3, 0, 2, 1, 0, 2, 1, 0, 0, 1, 3,
    0, 2, 1, 1, 1, 1, 0, 1, 1, 0, 0, 3, 0, 2, 1, 3, 0, 2, 0, 1,
    1, 1, 1, 0, 1, 1, 1, 0, 1, 0, 0, 3, 0, 2, 1, 4, 0, 3, 0, 2,
    1, 4
]

STEP_MS = [
    2250, 1088, 120, 900, 2000, 714, 3125, 1122, 721, 2000, 2714, 4375,
    300, 2000, 1088, 120, 900, 3812, 1088, 120, 900, 2401, 714, 3125,
    1122, 721, 2000, 2714, 4375, 675, 120, 900, 1976, 1500, 1800, 7500,
    7900, 2000, 2250, 1088, 120, 900, 714, 3125, 1122, 721, 2000, 2714,
    4375, 300, 4000, 1088, 120, 900, 3812, 1088, 120, 900, 401, 714,
    3125, 1122, 721, 2000, 2714, 4375, 3671, 1500, 9300, 7900, 40000, 2088,
    120, 1000, 9092, 18700, 40000, 2088, 3000, 1000, 17012, 7900
]

STEP_ARG = [
    27, 27, 0, 1, 0, 40, 27, 40, 40, 0, 27, 27, 0, 0, 27, 0, 1, 27, 27, 0,
    1, 0, 40, 27, 40, 40, 0, 27, 27, 55, 0, -1, 55, 0, 1, 55, 0, 0, 27, 27,
    0, 1, 40, 27, 40, 40, 0, 27, 27, 0, 0, 27, 0, 1, 27, 27, 0, 1, 0, 40,
    27, 40, 40, 0, 27, 27, 55, 0, 55, 0, 0, 27, 0, 1, 55, 0, 0, 27, 0, -1,
    55, 0
]

# === END GENERATED TABLES ===


def step_first(role: number):
    """Index of role's first step."""
    return ROLE_FIRST[role]


def step_count(role: number):
    """How many steps role has."""
    return ROLE_COUNT[role]


def step_kind(role: number, i: number):
    return STEP_KIND[ROLE_FIRST[role] + i]


def step_ms(role: number, i: number):
    return STEP_MS[ROLE_FIRST[role] + i]


def step_arg(role: number, i: number):
    return STEP_ARG[ROLE_FIRST[role] + i]


def step_at(role: number, t_ms: number):
    """Which step role is in at t_ms on the shared clock, or -1 past the end.

    Walks from the start every call rather than caching a cursor. The table
    is short and this runs at loop rate, but more importantly a cursor that
    drifts out of step with the clock is a whole class of bug that cannot
    happen if there is no cursor.
    """
    acc = 0
    i = 0
    n = ROLE_COUNT[role]
    while i < n:
        acc = acc + STEP_MS[ROLE_FIRST[role] + i]
        if t_ms < acc:
            return i
        i = i + 1
    return -1


def step_start_ms(role: number, i: number):
    """When step i begins on the shared clock."""
    acc = 0
    j = 0
    while j < i:
        acc = acc + STEP_MS[ROLE_FIRST[role] + j]
        j = j + 1
    return acc


def role_total_ms(role: number):
    """Total scripted time for role. All four must agree."""
    return step_start_ms(role, ROLE_COUNT[role])
