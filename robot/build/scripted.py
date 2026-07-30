# ============================================================================
# scripted.py -- GENERATED. Do not edit; edit the sources and re-run robot/build.py.
#
# Built from: script.py, proto.py, hal.py, script_main.py
#
# Paste this entire file into the MakeCode Python view. Add both extensions BY
# URL first (searching for "Maqueen Plus V3" finds nothing -- DFRobot folded V3
# support into the library still called V2):
#     https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#     https://github.com/DFRobot/pxt-DFRobot_HuskyLens
# ============================================================================



# --------------------------------------------------------------------------
# ---- script.py
# --------------------------------------------------------------------------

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
# ---- script_main.py
# --------------------------------------------------------------------------

# ============================================================================
# robot/script_main.py -- the hardcoded backup demo. ONE program, all four cars.
#
# The adaptive stack (cop_main / robber_main / rules.py) decides what to do from
# where it thinks it is. This one does not decide anything. script.py says what
# to do and for how long, the base station says when the clock starts, and the
# line follower steers. Nothing here asks the robot where it is, so nothing here
# can be wrong about where it is -- which is the entire point, because the
# odometry that answers that question is what stopped being trustworthy.
#
# WHAT IS AND IS NOT HARDCODED
#   hardcoded: every speed, every duration, every turn direction  (script.py)
#   live:      steering (line follower), pivot termination (line sensor),
#              obstacle stop (ultrasonic), start instant (radio)
#
# The live parts are all SAFETY or ACCURACY, never route. A robot that loses the
# road still turns where the script says; it just finds the road again first.
#
# ROLE PICK, at boot, before anything moves:
#   A cycles  COP 1 -> COP 2 -> ROB 1 -> ROB 2 -> COP 1 ...
#   B locks it in and sends HELLO to the base.
# The display shows 1 2 3 4 for the four roles so two people setting up four
# cars can see at a glance that nobody picked the same one twice.
#
# THEN THE BARRIER: the car sits still until the base broadcasts PHASE. Four
# independent stopwatches would make a choreography meaningless -- every car
# zeroes the same clock off the same packet, and every step boundary from then
# on is measured against it.
#
# BASE CONTROLS, unchanged from base_main.py:
#   A       start (PHASE)            B    HALT / RESUME (freeze, resumable)
#   A+B     ALLSTOP (terminal)
#
# HALT freezes the SCRIPT CLOCK, not just the motors. Freezing the wheels while
# the clock ran on would resume the demo several steps further along than the
# car actually is, which is worse than not freezing at all.
# ============================================================================

# ---- role, and the clock ---------------------------------------------------

my_role = 0
role_locked = 0
my_radio_id = 0

# The shared clock. script_t0 is the hal_millis() reading at which the base
# said go; everything downstream is (now - script_t0), never an accumulator.
# A running sum of loop periods drifts, and every timing claim in this program
# rests on this one subtraction being exact.
script_t0 = 0
started = 0
finished = 0

# HALT bookkeeping. The freeze is ONE mechanism: on RESUME the clock's origin is
# slid forward by however long the freeze lasted, so (now - script_t0) picks up
# at exactly the step it was in. There is deliberately no second "frozen script
# time" variable -- the main loop never reads the clock while halted, so a
# stored reading would be write-only state that looked load-bearing and was not.
halted = 0
halt_began = 0

allstopped = 0
cur_step = -1

# ---- follower state --------------------------------------------------------

last_correction = 1
both_blue_since = -1

# ---- pivot state -----------------------------------------------------------
# A pivot is sensor-terminated but TIME-BOXED: it swings until the bar
# reacquires the road, and then holds still for whatever is left of the step.
# Terminating early keeps the heading honest; keeping the step's full duration
# keeps the four clocks together. Doing only the first would desynchronise the
# meet, and doing only the second is the blind timed pivot this replaces.
pivot_step = -1
pivot_done = 0
pivot_saw_dark = 0
pivot_confirm = 0

# ---- e-stop ----------------------------------------------------------------
# Latched with hysteresis. The script clock keeps running through an e-stop:
# the car loses that time and does not get it back. A car that quietly made up
# lost ground afterwards would be somewhere other than where the script says.
estop = 0
next_estop_ms = 0


def clamp_pct(v: number):
    if v > FOLLOW_MAX_PCT:
        return FOLLOW_MAX_PCT
    if v < FOLLOW_MIN_PCT:
        return FOLLOW_MIN_PCT
    return v


def follow_step(vals: List[number], now: number, pct: number):
    """One non-blocking pass of the white-road follower. Writes no position.

    Same five patterns as patrol_main.follow_white_road, in percent instead of
    raw PWM. L1 / M / R1 are sensors 1 / 2 / 3 of five:
        010 straight   110 soft left   100 hard left
                       011 soft right  001 hard right
    """
    global last_correction, both_blue_since

    if pct <= 0:
        hal_stop()
        return

    straight = clamp_pct(pct)
    soft = int(straight * FOLLOW_SOFT_NUM / FOLLOW_SOFT_DEN)

    left = vals[1]
    middle = vals[2]
    right = vals[3]

    if left == 0 and middle == 1 and right == 0:
        both_blue_since = -1
        hal_motors(straight, straight)
        return
    if left == 1 and middle == 1 and right == 0:
        both_blue_since = -1
        last_correction = -1
        hal_motors(soft, straight)
        return
    if left == 1 and middle == 0 and right == 0:
        both_blue_since = -1
        last_correction = -1
        hal_motors(0, straight)
        return
    if left == 0 and middle == 1 and right == 1:
        both_blue_since = -1
        last_correction = 1
        hal_motors(straight, soft)
        return
    if left == 0 and middle == 0 and right == 1:
        both_blue_since = -1
        last_correction = 1
        hal_motors(straight, 0)
        return

    # A wide or well-centred road lights L1/M/R1 together, and so does a
    # junction. Neither is a reason to steer, so drive straight through.
    if middle == 1:
        both_blue_since = -1
        hal_motors(straight, straight)
        return
    if left == 1 and right == 1:
        both_blue_since = -1
        hal_motors(straight, straight)
        return

    # Nothing under the bar. A short gap is a mat grid mark crossing the road --
    # coast, do not react to one missing sample. A long one is a lost line, and
    # the recovery is a slow in-place search in the last direction that worked.
    if both_blue_since < 0:
        both_blue_since = now
    if now - both_blue_since <= BLUE_CROSS_MS:
        hal_motors(straight, straight)
        return
    if last_correction < 0:
        hal_motors(0 - FOLLOW_SEARCH_PCT, FOLLOW_SEARCH_PCT)
    else:
        hal_motors(FOLLOW_SEARCH_PCT, 0 - FOLLOW_SEARCH_PCT)


def pivot_start(idx: number):
    """Arm a pivot. Called once, on the pass that first enters a PIVOT step."""
    global pivot_step, pivot_done, pivot_saw_dark, pivot_confirm
    pivot_step = idx
    pivot_done = 0
    pivot_saw_dark = 0
    pivot_confirm = 0


def pivot_step_run(sign: number, into_ms: number, span_ms: number,
                   vals: List[number]):
    """One pass of a sensor-terminated pivot. Returns 1 while still swinging.

    The sensor is ignored for the first PIVOT_CONFIRM_FROM_PCT of the swing.
    At the start of a turn the bar is still over the road being LEFT, so an
    early confirm would stop the pivot before it had turned anywhere -- the
    car would sit at the junction pointing the way it came, and every step
    after it would be driven in the wrong direction.
    """
    global pivot_done, pivot_saw_dark, pivot_confirm

    if pivot_done == 1:
        hal_stop()
        return 0

    if sign >= 0:
        hal_motors(PIVOT_PCT, 0 - PIVOT_PCT)
    else:
        hal_motors(0 - PIVOT_PCT, PIVOT_PCT)

    if into_ms * 100 < span_ms * PIVOT_CONFIRM_FROM_PCT:
        return 1

    if vals[2] == 0:
        pivot_saw_dark = 1
        pivot_confirm = 0
    elif pivot_saw_dark == 1:
        pivot_confirm = pivot_confirm + 1
        if pivot_confirm >= PIVOT_CONFIRM_SAMPLES:
            pivot_done = 1
            hal_stop()
            return 0
    return 1


def script_now(now: number):
    """Reading on the shared clock.

    A subtraction, never an accumulator. Summing loop periods drifts -- after
    7100 passes at 10 ms the sum is not 71000 -- and every timing claim in this
    program rests on this one line being exact.
    """
    return now - script_t0


def apply_step(idx: number, into_ms: number, now: number, vals: List[number]):
    """Drive whatever step idx says, given how far into it we are."""
    kind = step_kind(my_role, idx)
    arg = step_arg(my_role, idx)

    if kind == KIND_FOLLOW:
        follow_step(vals, now, arg)
        return
    if kind == KIND_CREEP:
        # No steering. A creep exists to put the wheel axis on a junction the
        # bar has already crossed, and the bar is past the line by then, so
        # anything the follower did with it would be a correction toward a road
        # that is no longer under the sensors.
        pct = clamp_pct(arg)
        hal_motors(pct, pct)
        return
    if kind == KIND_PIVOT:
        if pivot_step != idx:
            pivot_start(idx)
        pivot_step_run(arg, into_ms, step_ms(my_role, idx), vals)
        return
    # HOLD and DONE are both "motors off". They are separate kinds because DONE
    # means the run is over for this car and HOLD does not.
    hal_stop()


def lights_for_step(idx: number):
    kind = step_kind(my_role, idx)
    if kind == KIND_DONE:
        hal_set_rgb(255, 0, 0)
        return
    if kind == KIND_HOLD:
        hal_set_rgb(255, 255, 0)
        return
    if my_role == ROLE_COP1 or my_role == ROLE_COP2:
        hal_set_rgb(0, 0, 255)
    else:
        hal_set_rgb(0, 255, 0)


# ---- setup -----------------------------------------------------------------

def show_role():
    hal_show_number(my_role + 1)


def pick_role():
    """A cycles, B locks. Blocks until B -- nothing moves before a role exists."""
    global my_role, role_locked, my_radio_id

    show_role()
    while role_locked == 0:
        if hal_button_a():
            while hal_button_a():
                hal_pause(10)
            my_role = my_role + 1
            if my_role >= N_ROLES:
                my_role = 0
            show_role()
        if hal_button_b():
            while hal_button_b():
                hal_pause(10)
            role_locked = 1
        hal_pause(20)

    my_radio_id = my_role
    hal_show_ok()
    hal_pause(300)
    hal_clear_display()
    hal_radio_send(pack_hello(my_radio_id, 0))


def wait_for_go():
    """Sit still until the base starts the clock. Everything is on this packet."""
    global script_t0, started
    while started == 0:
        m = hal_radio_recv()
        if m != -1:
            if msg_type(m) == TYPE_PHASE:
                # Zero the clock and LEAVE. Falling through to the poll pause
                # below would spend the first 20 ms of the demo standing here,
                # so every car would begin its first leg already 20 ms behind
                # its own clock -- small, constant, and entirely avoidable.
                script_t0 = hal_millis()
                started = 1
                hal_clear_display()
                return
            if msg_type(m) == TYPE_ALLSTOP:
                return
        # A cop that lost its base can still be started by hand.
        if hal_button_a():
            while hal_button_a():
                hal_pause(10)
            script_t0 = hal_millis()
            started = 1
            hal_clear_display()
            return
        hal_pause(20)
    hal_clear_display()


def handle_radio():
    # script_t0 is REBOUND on resume, so it has to be declared here too.
    global halted, halt_began, allstopped, script_t0
    m = hal_radio_recv()
    while m != -1:
        t = msg_type(m)
        if t == TYPE_ALLSTOP:
            allstopped = 1
            return
        if t == TYPE_HALT:
            if halted == 0:
                halted = 1
                halt_began = hal_millis()
        elif t == TYPE_RESUME:
            if halted == 1:
                halted = 0
                # Slide the origin forward by the length of the freeze. The
                # script resumes at the step it was in, not several steps on.
                script_t0 = script_t0 + (hal_millis() - halt_began)
        m = hal_radio_recv()


def check_estop(now: number):
    """Latched obstacle stop, polled at ESTOP_POLL_MS rather than every pass.

    The ultrasonic read blocks for tens of milliseconds. Calling it every
    LOOP_MS would spend the loop inside the sensor and leave the line follower
    correcting a few times a second, which on a mat with 90-degree crossings is
    how a car walks off the road. Between pings the last verdict stands.

    A reading of 0 means "nothing in range" on this sensor, not "touching".
    """
    global estop, next_estop_ms

    if now < next_estop_ms:
        return estop
    next_estop_ms = now + ESTOP_POLL_MS

    gap_cm = hal_read_distance_cm()
    if estop == 0:
        if gap_cm > 0 and gap_cm <= ESTOP_CM:
            estop = 1
    else:
        if gap_cm <= 0 or gap_cm >= ESTOP_CLEAR_CM:
            estop = 0
    return estop


# ---- main ------------------------------------------------------------------

def script_main():
    global cur_step, finished

    hal_init_common()
    pick_role()
    wait_for_go()

    while True:
        now = hal_millis()
        handle_radio()

        if allstopped == 1:
            hal_stop()
            hal_set_rgb(255, 0, 0)
            hal_show_fail()
            return

        if halted == 1:
            hal_stop()
            hal_set_rgb(255, 255, 0)
            hal_pause(LOOP_MS)
            continue

        t = script_now(now)
        idx = step_at(my_role, t)

        if idx == -1:
            if finished == 0:
                finished = 1
                hal_stop()
                hal_set_rgb(0, 0, 0)
                hal_show_ok()
            hal_pause(LOOP_MS)
            continue

        # Bring-up brake. -1 runs the whole timeline; any other value stops the
        # car the moment it would enter the step after that one, which is how a
        # 71 s demo gets built and checked five seconds at a time instead of
        # being debugged all at once on the floor.
        if STOP_AFTER_STATE >= 0 and idx > STOP_AFTER_STATE:
            hal_stop()
            hal_show_number(STOP_AFTER_STATE)
            hal_pause(LOOP_MS)
            continue

        if idx != cur_step:
            cur_step = idx
            lights_for_step(idx)
            hal_log("step " + str(idx) + " t=" + str(t))

        vals = hal_read_line()

        if check_estop(now) == 1:
            # Stopped, but the clock is NOT stopped. See the note at the top.
            hal_stop()
            hal_set_rgb(255, 0, 0)
            hal_pause(LOOP_MS)
            continue

        into = t - step_start_ms(my_role, idx)
        apply_step(idx, into, now, vals)
        hal_pause(LOOP_MS)


script_main()
