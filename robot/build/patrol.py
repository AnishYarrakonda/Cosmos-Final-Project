# ============================================================================
# patrol.py -- GENERATED. Do not edit; edit the sources and re-run robot/build.py.
#
# Built from: patrol_config.py, patrol_main.py
#
# Paste this entire file into the MakeCode Python view. Add both extensions BY
# URL first (searching for "Maqueen Plus V3" finds nothing -- DFRobot folded V3
# support into the library still called V2):
#     https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#     https://github.com/DFRobot/pxt-DFRobot_HuskyLens
# ============================================================================



# --------------------------------------------------------------------------
# ---- patrol_config.py
# --------------------------------------------------------------------------

# ============================================================================
# TUNING FOR THE STANDALONE M1-M5 MILESTONE PATROL.
#
# THIS IS THE ONLY FILE YOU NEED TO EDIT TO RETUNE THE ROBOT.
#
# It is concatenated ahead of patrol_main.py by robot/build.py, so every name
# here is already defined by the time the program runs. patrol_main.py holds
# the logic and the measured mat topology; this file holds the numbers.
#
# After changing anything here:
#
#     python3 robot/build.py
#
# then paste robot/build/patrol.py into MakeCode and reflash both cops.
#
# Values marked UNCALIBRATED are reasoned starting points, not measurements.
# They are expected to need a pass on the real mat.
#
# FOUR SWITCHES TURN OFF ANYTHING THAT HAS NOT BEEN SEEN WORKING. If the car
# misbehaves on the mat, reach for these before reading code:
#
#     ENABLE_TURNS = 0        stop pivoting at junctions; just follow the road
#     ENABLE_ULTRASONIC = 0   ignore the forward distance sensor entirely
#     USE_CAMERA_RANGING = 0  stop bluntly at a red sign instead of braking to it
#     DEBUG_SPEED_SERIAL = 0  silence the serial log
# ============================================================================


# ---- M1: line following ----------------------------------------------------

# THE MEASURED BLUE/WHITE SPLIT. A raw analog line-sensor reading above this is
# the white road; below it is one of the mat's blue grid marks. This is the same
# constant as config/mat_config.json and robot/rules.py, and the pursuit stack's
# hal.py reads the mat in exactly this way.
#
# It is the one number in this file with a claim to having been measured on the
# real mat. If the car cannot hold the line, re-measure THIS before touching
# anything else: park a cop with a sensor over plain road, read the raw value,
# repeat over a blue mark, and put the threshold between them.
WHITE_MIN = 3333

# 60 is the PWM the known-good mat program actually drove at. Anything above it
# is untested; the previous 100 was a guess and is not worth the risk.
BASE_SPEED = 60
LINE_MIN_SPEED = 30
LINE_MAX_SPEED = 60

# A correction reverses the inside wheel at drive_speed * NUM / DEN, and a lost
# line searches in place at drive_speed * SEARCH_NUM / SEARCH_DEN. Both ratios
# are the working mat program's (20/60 and 45/60), expressed so that the M4
# speed controller can still scale the whole follower down.
LINE_CORRECTION_NUMERATOR = 1
LINE_CORRECTION_DENOMINATOR = 3
LINE_SEARCH_NUMERATOR = 3
LINE_SEARCH_DENOMINATOR = 4

# A blue grid mark is narrow. When all sensors briefly see blue, keep going
# straight through it instead of declaring the white road lost.
BLUE_CROSS_MS = 260


# ---- M3: stop sign ---------------------------------------------------------

# Creep speed used to pull into a junction and to leave one.
APPROACH_SPEED = 70

RED_ID = 1
RED_CONFIRM_FRAMES = 2

# One sign arms one stop. It cannot fire again until the camera has reported
# this many consecutive clear frames, which is what stops the car serving the
# same sign twice while it is still in view.
RED_CLEAR_FRAMES = 4

# 1 = use the camera's block width to range the sign and brake on a v^2/2a
# profile. 0 = a confirmed red simply stops the car.
#
# LEAVE THIS AT 0 UNTIL SIGN_K_CM_PX HAS BEEN CALIBRATED. An uncalibrated
# constant fed into a braking profile is noise shaped like control: it will
# brake at the wrong distance and look worse than stopping bluntly. The
# four-point procedure is in docs/patrol_milestones.md.
USE_CAMERA_RANGING = 0

# With ranging OFF, this is what decides where the car stops: the red block's
# width in pixels. The camera sees the sign long before the car reaches it, so
# "any confirmed red" would stop it far too early -- a wide block means a close
# sign.
#
# TUNE THIS BY EYE, no arithmetic needed: put the cop's front bumper on the
# stop line, look at the HuskyLens screen, and read the width of the box it
# draws round the sign. Use that number. Lower it to stop further back.
STOP_WIDTH_PX = 70

# The width at which the car starts SLOWING for that sign, rather than stopping
# at it. The camera picks a sign up from across the mat, so without this the
# car would crawl the whole way in. Roughly half of STOP_WIDTH_PX is a sensible
# start: raise it to approach faster, lower it for a gentler stop.
STOP_SLOW_WIDTH_PX = 40

# Camera ranging: distance_cm = SIGN_K_CM_PX / red block width_px.
# UNCALIBRATED -- mirrors the project's provisional 320 inch-pixel figure.
# Only consulted when USE_CAMERA_RANGING = 1.
SIGN_K_CM_PX = 813
STOP_TARGET_CM = 20
BRAKE_DECEL_CM_S2 = 25

# How long the car sits at the line before right-of-way is even considered.
MIN_STOP_HOLD_MS = 2000


# ---- M4: posted speed limit ------------------------------------------------
#
# The HuskyLens runs ONE algorithm at a time, so the speed-limit sign shares
# COLOR_RECOGNITION with the stop sign and is told apart by learned colour ID:
#
#     colour ID 1 = red STOP sign
#     colour ID 2 = speed-limit sign
#
# ID 2 must not be red (that is ID 1), not white (that is the road), and NOT
# BLUE -- the mat's blue grid marks are in the camera's view and would arm the
# zone by accident. Use a saturated green or orange.
#
# Behaviour: SPEED_SIGN_CONFIRM_FRAMES consecutive sightings arm the zone. For
# the next SPEED_ZONE_MS the posted limit is multiplied by SPEED_ZONE_LAMBDA.
# The timer runs from the FIRST sighting -- seeing the same sign again while
# the zone is live does not extend it. When it expires, the sign cannot re-arm
# for SPEED_ZONE_COOLDOWN_MS, which is what stops the sign still sitting in
# frame from immediately re-triggering.

SPEED_SIGN_ID = 2
SPEED_SIGN_CONFIRM_FRAMES = 2

# One dropped frame -- a glare, a bad angle -- must not reset the run of
# sightings that is about to arm the zone. The streak only resets after this
# many consecutive frames with no sign at all.
SPEED_SIGN_CLEAR_FRAMES = 3

# The coefficient. 0.5 = half speed.
SPEED_ZONE_LAMBDA = 0.5

# T -- how long the zone lasts after the first confirmed sighting.
SPEED_ZONE_MS = 6000

# Re-arm lockout once the zone expires. Long enough that the car has driven
# well clear of the sign that armed it.
SPEED_ZONE_COOLDOWN_MS = 10000

# Floor, in cm/s. SPEED_PWM_MIN is the smallest PWM the motors respond to at
# all, so lambda must not be allowed to command a speed below what the wheels
# can physically deliver -- the car would stall instead of slowing.
SPEED_ZONE_MIN_CM_S = 5

# Posted limits and the closed-loop wheel-speed controller. The controller
# regulates on the encoder reading, which is what M4 asks for.
# UNCALIBRATED.
NORMAL_LIMIT_CM_S = 14
SLOW_LIMIT_CM_S = 8
STOP_APPROACH_CM_S = 6
SPEED_KP_PWM = 2.5

# 38 is the smallest PWM the motors respond to at all. The ceiling matches
# BASE_SPEED: the follower clamps to it anyway, and letting the controller wind
# up above a speed the line follower cannot hold just costs recovery time.
SPEED_PWM_MIN = 38
SPEED_PWM_MAX = 60

# 1 = print "target vs measured" to the serial console once per odometry poll.
# This is the evidence that the encoder speed actually halves inside a zone.
# Set to 0 for the graded run if the serial traffic is a distraction.
DEBUG_SPEED_SERIAL = 1

# How often the camera is asked for a frame. One request serves both sign IDs.
HUSKY_POLL_MS = 300


# ---- M2: gap keeping -------------------------------------------------------
#
# The gap to the car ahead comes from the RADIO first: both cops broadcast
# their graph position, which works around corners and through the cusps where
# the ultrasonic sees nothing. The forward ultrasonic can only ever make the
# gap estimate SMALLER, so a sensor dropout degrades to radio-only rather than
# to a collision.
#
# The controller is proportional and centred on GAP_TARGET_CM: at exactly the
# target gap it commands the same speed as the car ahead, so the spacing holds
# instead of hunting.

GAP_TARGET_CM = 35
GAP_TOLERANCE_CM = 5
GAP_STOP_CM = 30
GAP_SENSOR_MAX_CM = 80

# cm/s of speed change per cm of gap error. Raise it to close a gap faster,
# lower it if the follower surges. UNCALIBRATED.
GAP_KP_CM_S_PER_CM = 0.6

# Once a partner HAS been heard and then goes quiet, this cop is at its
# blindest, so it must not keep running at the full posted limit. Cap it here
# until the radio recovers. A cop that has never heard a partner -- a one-cop
# test -- is unaffected and runs normally.
RADIO_FAILSAFE_CM_S = 8

# Hard ultrasonic stop, on every track including the inner spokes. This is a
# safety net, not gap keeping -- it is below GAP_STOP_CM and should never fire
# during a healthy run.
ESTOP_CM = 8

# 1 = consult the forward ultrasonic at all. Whether the V3 hardware answers
# read_ultrasonic has never been confirmed on this robot, and a sensor that
# returns a small bogus number pins the car at zero speed with clear road
# ahead. IF A COP STALLS FOR NO VISIBLE REASON, SET THIS TO 0 FIRST: gap
# keeping falls back to radio-only, which is already the primary path.
ENABLE_ULTRASONIC = 1

DISTANCE_POLL_MS = 80


# ---- M5: centre intersection transaction -----------------------------------

RADIO_GROUP = 23
BROADCAST_MS = 200
RADIO_STALE_MS = 5000
SOLO_START_TIMEOUT_MS = 2000

# Right-of-way is first-to-stop-goes-first. Each cop stamps one fixed
# mission-relative arrival tick when it reaches the line; the earlier tick has
# priority, and arrivals within ARRIVAL_TIE_TOKENS resolve to the lower cop ID
# so both cars always reach the same answer.
ARRIVAL_TOKEN_MS = 100
ARRIVAL_TIE_TOKENS = 3

# Bounded patience. Every reason to hold at the line expires after this, so a
# partner that dies mid-transaction cannot leave a cop parked in the junction
# for the rest of the run. UNCALIBRATED.
MAX_YIELD_MS = 8000

# How far the body must travel out of the junction before the crossing cop
# stops broadcasting CENTRE OCCUPIED.
CENTRE_CLEAR_CM = 15


# ---- Intersection detection and turning ------------------------------------

# 1 = detect junctions and execute pivots -- the full M1/M5 route. 0 = the car
# never treats a broad white bar as a junction and simply follows the road,
# exactly as the known-good mat program does.
#
# THIS IS THE DEMO-DAY FALLBACK. The turning and right-of-way layer is the
# largest block of code here that has never driven. At 0 the car still does M2
# gap keeping, M3 stop signs and M4 speed zones; only the inner-track route and
# the centre transaction are given up. Flip it rather than debugging on the
# clock.
ENABLE_TURNS = 1

# An intersection is a broad white bar under at least four of the five
# sensors. Multiple frames reject a one-sample reflection.
INTERSECTION_WHITE_COUNT = 4
INTERSECTION_CONFIRM_FRAMES = 3
MIN_JUNCTION_GAP_CM = 15
MIN_JUNCTION_REARM_MS = 1500

# The front sensor bar reaches a crossing before the wheel axle. Move the axle
# into the intersection before pivoting, then rotate through blue and stop only
# after the middle sensor reacquires the selected white branch.
INTERSECTION_ENTRY_SPEED = 65
INTERSECTION_CENTER_MS = 450
TURN_SPEED = 42
MIN_TURN_MS = 180
MAX_TURN_MS = 3000
TURN_ROAD_CONFIRM = 3
TURN_SETTLE_MS = 100
JUNCTION_CLEAR_MS = 180


# ---- Odometry --------------------------------------------------------------

ODOM_POLL_MS = 250


# --------------------------------------------------------------------------
# ---- patrol_main.py
# --------------------------------------------------------------------------

# ============================================================================
# Two-cop milestone patrol for Maqueen Plus V3 + micro:bit + HuskyLens.
#
# There is deliberately NO base station or pursuit code. Both cops run this
# exact file and select C1/C2 at boot. Together they:
#   1. follows the bright WHITE road,
#   2. ignores short blue grid marks that cross the road,
#   3. integrates the wheel encoders for local distance odometry,
#   4. confirms broad white intersections with all five line sensors,
#   5. exchange radio position/intent for gap keeping and right-of-way,
#   6. complete one full outer lap before entering the inner track,
#   7. brake to a measured red sign and obey posted speed-limit markers,
#   8. perform a two-cop stop/yield transaction at the centre intersection.
#
# Line steering reads the RAW analog sensors and compares them against
# WHITE_MIN, the measured blue/white split -- the same way the pursuit stack's
# hal.py reads this mat, and the way the known-good mat program drove. The
# thresholded read_line_sensor_state() cannot tell a blue grid mark from a
# black line, which is the one distinction this mat requires.
#
# Put HuskyLens in I2C mode and teach:
#   colour ID 1 = red STOP sign
#   colour ID 2 = speed-limit sign  (see SPEED_SIGN_ID in patrol_config.py)
#
# EVERY TUNABLE NUMBER LIVES IN robot/patrol_config.py, which build.py
# concatenates ahead of this file. This file holds the logic and the measured
# mat topology; edit the config for speeds, timings and thresholds.
#
# POSITION ORIGINS:
#   C1 starts just after TOP, heading clockwise toward RIGHT.
#   C2 starts just after BOTTOM, heading clockwise toward LEFT.
# Press A to switch C1/C2, then B to confirm. Odometry is relative, so these
# known poses are required.
# ============================================================================

# Radio packet mode field. Protocol, not tuning, so it stays with the logic.
MODE_DRIVE = 1
MODE_WAIT = 2
MODE_CROSS = 3

# Small graph-localization table copied from the measured mat topology.
# Nodes: top=0, right=1, bottom=2, left=3, centre=4.
# A directed edge says which junction is expected next. At that junction,
# TRANSITION_FLAT selects the next directed edge for left/straight/right.
TURN_LEFT = 0
TURN_STRAIGHT = 1
TURN_RIGHT = 2
NODE_TOP = 0
NODE_RIGHT = 1
NODE_BOTTOM = 2
NODE_LEFT = 3
NODE_CENTRE = 4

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
DE_HEAD = [
    1, 0, 2, 1, 3, 2, 0, 3,
    4, 0, 2, 4, 4, 1, 3, 4,
]
DE_TAIL = [
    0, 1, 1, 2, 2, 3, 3, 0,
    0, 4, 4, 2, 1, 4, 4, 3,
]
DE_LEN_CM = [
    73.22, 73.22, 73.22, 73.22, 73.22, 73.22, 73.22, 73.22,
    47.12, 47.12, 47.12, 47.12, 30.48, 30.48, 30.48, 30.48,
]
SIDE_PATROL_TURN = [
    1, 1, 1, 1, 1, 1, 1, 1,
    0, 2, 2, 0, 0, 2, 2, 0,
]

last_correction = 1
both_blue_since = -1
next_husky_poll = 0
red_seen_count = 0
red_clear_count = 0
red_distance_cm = 999
red_width_px = 0
red_visible = 0

# M3. One sign arms one stop, anywhere on the track. sign_armed drops to 0 the
# moment the stop is served and only returns to 1 after RED_CLEAR_FRAMES
# consecutive frames with no red in view -- which is what stops the car serving
# the same sign again while it is still sitting in front of the camera.
sign_armed = 1

# M4 posted-limit zone. speed_zone_until_ms >= 0 means the zone is live; the
# clock runs from the FIRST confirmed sighting and re-detections cannot extend
# it. speed_zone_rearm_ms is the cooldown that stops the same sign, still
# sitting in frame when the zone expires, from immediately re-arming it.
speed_sign_streak = 0
speed_sign_clear_streak = 0
speed_zone_until_ms = -1
speed_zone_rearm_ms = 0
next_speed_log_ms = 0

# Encoder odometry. Maqueen V3 reports each wheel's real-time speed in cm/s;
# integrating their average gives approximate distance travelled along the
# route. It is used to prevent one physical intersection being handled twice.
odometer_cm = 0
last_odom_ms = 0
next_odom_read_ms = 0
last_left_command = 0
last_right_command = 0
last_junction_cm = -100
last_junction_ms = -10000
junction_streak = 0
junction_armed = 1
last_measured_speed_cm_s = 0
new_speed_sample = 0
speed_pwm = 75

# Identity and graph position are assigned during boot.
my_id = 0
partner_id = 1
current_de = 0
edge_start_cm = 0
outer_junction_count = 0
outer_lap_complete = 0
inner_trip_active = 0

# Partner radio state.
partner_de = 4
partner_frac = 0
partner_mode = MODE_DRIVE
partner_wait_token = 0
partner_last_ms = -10000
partner_ever_seen = 0
last_broadcast_ms = -10000

# Stop/intersection state. waiting_at_centre records whether the stop being
# held is one of the two centre approaches: only there does the hold turn into
# a two-cop right-of-way transaction. Everywhere else it is just a stop sign.
waiting_since_ms = -1
waiting_token = 0
waiting_at_centre = 0
waiting_shown = 0
crossing_centre = 0
centre_exit_start_cm = -1
mission_start_ms = 0

# Ultrasonic state.
next_distance_poll_ms = 0
distance_ahead_cm = 999

# Small fixed radio inbox. The MakeCode radio receiver is event-driven.
RADIO_INBOX_MAX = 12
radio_inbox = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
radio_inbox_n = 0


def on_received_number(received_number: number):
    global radio_inbox_n
    if radio_inbox_n < RADIO_INBOX_MAX:
        radio_inbox[radio_inbox_n] = received_number
        radio_inbox_n = radio_inbox_n + 1


radio.on_received_number(on_received_number)


# ---- Hardware calls -------------------------------------------------------

def hal_init():
    maqueenPlusV2.i2c_init()
    radio.set_group(RADIO_GROUP)
    radio.set_transmit_power(7)
    basic.show_string("H")
    huskylens.init_i2c()
    huskylens.init_mode(protocolAlgorithm.ALGORITHM_COLOR_RECOGNITION)


def hal_read_line():
    # RAW ANALOG, not the thresholded state. The mat is a white road on a blue
    # grid, and the thresholded reading cannot tell a blue bar from a black
    # line -- see robot/makecode_api_reference.py. This is the same call, on
    # the same five sensors, that the pursuit stack's hal.py uses.
    values = []
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_L2))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_L1))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_M))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_R1))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_R2))
    return values


def hal_motors(left: number, right: number):
    global last_left_command, last_right_command
    last_left_command = left
    last_right_command = right

    left_dir = maqueenPlusV2.MyEnumDir.FORWARD
    left_speed = left
    if left_speed < 0:
        left_dir = maqueenPlusV2.MyEnumDir.BACKWARD
        left_speed = -left_speed

    right_dir = maqueenPlusV2.MyEnumDir.FORWARD
    right_speed = right
    if right_speed < 0:
        right_dir = maqueenPlusV2.MyEnumDir.BACKWARD
        right_speed = -right_speed

    maqueenPlusV2.control_motor(
        maqueenPlusV2.MyEnumMotor.LEFT_MOTOR, left_dir, left_speed)
    maqueenPlusV2.control_motor(
        maqueenPlusV2.MyEnumMotor.RIGHT_MOTOR, right_dir, right_speed)


def hal_stop():
    global last_left_command, last_right_command
    last_left_command = 0
    last_right_command = 0
    maqueenPlusV2.control_motor_stop(maqueenPlusV2.MyEnumMotor.ALL_MOTOR)


def hal_read_wheel_speeds():
    speeds = []
    speeds.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.LEFT))
    speeds.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.RIGHT))
    return speeds


def hal_read_distance_cm():
    return maqueenPlusV2.read_ultrasonic(DigitalPin.P13, DigitalPin.P14)


def hal_camera_request():
    huskylens.request()


def hal_sign_visible(sign_id: number):
    if huskylens.is_appear(
            sign_id, HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        return 1
    return 0


def hal_sign_width(sign_id: number):
    return huskylens.reade_box(sign_id, Content1.WIDTH)


def hal_show_speed_zone(active: number):
    # Only called on a zone transition, never every pass: the display blocks.
    # "S" for the slow zone -- a single character, like the boot displays.
    if active == 1:
        basic.show_string("S")
    else:
        basic.clear_screen()


def hal_show_waiting(active: number):
    # Edge-triggered only -- the display blocks, and a stop-line hold runs the
    # main loop every 20 ms for seconds at a time.
    if active == 1:
        basic.show_string("W")
    else:
        basic.clear_screen()


def hal_log_speed(target_cm_s: number, measured_cm_s: number,
                  in_zone: number):
    if DEBUG_SPEED_SERIAL == 0:
        return
    serial.write_line("zone=" + str(in_zone)
                      + " target=" + str(target_cm_s)
                      + " measured=" + str(measured_cm_s))


def hal_radio_send(value: number):
    radio.send_number(value)


def hal_radio_recv():
    global radio_inbox_n
    if radio_inbox_n <= 0:
        return -1
    value = radio_inbox[0]
    i = 0
    while i < radio_inbox_n - 1:
        radio_inbox[i] = radio_inbox[i + 1]
        i = i + 1
    radio_inbox_n = radio_inbox_n - 1
    return value


def hal_button_a():
    if input.button_is_pressed(Button.A):
        return 1
    return 0


def hal_button_b():
    if input.button_is_pressed(Button.B):
        return 1
    return 0


# ---- White-road follower --------------------------------------------------

def is_white(value: number):
    # value is a RAW analog reading. WHITE_MIN is the measured split between
    # the white road above it and the mat's blue grid marks below it.
    if value > WHITE_MIN:
        return 1
    return 0


def follow_white_road(line_values: List[number],
                      now: number, requested_pwm: number):
    # This is the ladder from the known-good mat program, with one addition:
    # the caller supplies the drive PWM, so the M4 speed controller can scale
    # the whole follower down inside a posted zone. The original could only
    # ever run at one speed.
    global last_correction, both_blue_since

    if requested_pwm <= 0:
        hal_stop()
        return

    drive_speed = requested_pwm
    if drive_speed > LINE_MAX_SPEED:
        drive_speed = LINE_MAX_SPEED
    if drive_speed < LINE_MIN_SPEED:
        drive_speed = LINE_MIN_SPEED
    correction_speed = int(
        drive_speed * LINE_CORRECTION_NUMERATOR / LINE_CORRECTION_DENOMINATOR)
    search_speed = int(
        drive_speed * LINE_SEARCH_NUMERATOR / LINE_SEARCH_DENOMINATOR)

    left_white = is_white(line_values[1])
    middle_white = is_white(line_values[2])
    right_white = is_white(line_values[3])

    # Normally M sees the white road while L1 and R1 see blue.
    if middle_white == 1:
        both_blue_since = -1
        hal_motors(drive_speed, drive_speed)
        return

    # White moved under L1: correct left by reversing the inside wheel.
    if left_white == 1:
        both_blue_since = -1
        last_correction = -1
        hal_motors(-correction_speed, drive_speed)
        return

    # White moved under R1: correct right.
    if right_white == 1:
        both_blue_since = -1
        last_correction = 1
        hal_motors(drive_speed, -correction_speed)
        return

    # All three see blue. A short event is a blue grid mark crossing the white
    # route, so continue forward through it.
    if both_blue_since < 0:
        both_blue_since = now
    if now - both_blue_since <= BLUE_CROSS_MS:
        hal_motors(drive_speed, drive_speed)
        return

    # Blue lasting longer means the route was lost. Repeat the most recent
    # correction in place until a sensor finds white again. Reversing is
    # reserved for this recovery and for intersection pivots.
    if last_correction < 0:
        hal_motors(-search_speed, search_speed)
    else:
        hal_motors(search_speed, -search_speed)


# ---- Odometry and intersections ------------------------------------------

def update_odometry(now: number):
    global odometer_cm, last_odom_ms, next_odom_read_ms
    global last_measured_speed_cm_s, new_speed_sample

    if last_odom_ms == 0:
        last_odom_ms = now
        next_odom_read_ms = now
        return
    if now < next_odom_read_ms:
        return

    elapsed_ms = now - last_odom_ms
    last_odom_ms = now
    next_odom_read_ms = now + ODOM_POLL_MS

    command_magnitude = abs(last_left_command) + abs(last_right_command)
    command_forward = last_left_command + last_right_command
    if command_magnitude <= 0 or command_forward <= 0:
        return

    wheel_speeds = hal_read_wheel_speeds()
    average_speed = (abs(wheel_speeds[0]) + abs(wheel_speeds[1])) / 2

    # Corrections reverse one wheel, so only the forward part of the measured
    # wheel movement contributes to distance along the road.
    forward_ratio = command_forward / command_magnitude
    last_measured_speed_cm_s = average_speed * forward_ratio
    new_speed_sample = 1
    odometer_cm = odometer_cm + (
        last_measured_speed_cm_s * elapsed_ms / 1000)


def update_speed_controller(target_cm_s: number):
    global speed_pwm, new_speed_sample

    if target_cm_s <= 0:
        speed_pwm = 0
        new_speed_sample = 0
        return
    if speed_pwm < SPEED_PWM_MIN:
        speed_pwm = SPEED_PWM_MIN
    if new_speed_sample == 1:
        error = target_cm_s - last_measured_speed_cm_s
        speed_pwm = speed_pwm + SPEED_KP_PWM * error
        new_speed_sample = 0
    if speed_pwm < SPEED_PWM_MIN:
        speed_pwm = SPEED_PWM_MIN
    if speed_pwm > SPEED_PWM_MAX:
        speed_pwm = SPEED_PWM_MAX


def is_intersection(line_values: List[number]):
    # The single point where the whole turning and right-of-way layer is armed.
    # ENABLE_TURNS = 0 makes every junction invisible, so the car line-follows
    # the road and M2/M3/M4 carry on unaffected.
    if ENABLE_TURNS == 0:
        return 0
    white_count = 0
    i = 0
    while i < 5:
        if is_white(line_values[i]) == 1:
            white_count = white_count + 1
        i = i + 1
    if white_count >= INTERSECTION_WHITE_COUNT:
        return 1
    return 0


def hal_perform_intersection_turn(turn: number):
    hal_stop()
    basic.pause(TURN_SETTLE_MS)

    # The sensor bar is ahead of the wheels. Creep until the axle, rather than
    # just the sensors, reaches the centre of the crossing.
    hal_motors(INTERSECTION_ENTRY_SPEED, INTERSECTION_ENTRY_SPEED)
    basic.pause(INTERSECTION_CENTER_MS)
    hal_stop()
    basic.pause(TURN_SETTLE_MS)

    # Straight is a real random choice at a T-junction and needs no pivot.
    if turn == TURN_STRAIGHT:
        hal_motors(APPROACH_SPEED, APPROACH_SPEED)
        basic.pause(JUNCTION_CLEAR_MS)
        return

    direction = -1
    if turn == TURN_RIGHT:
        direction = 1

    turn_start = input.running_time()
    centered_count = 0
    saw_blue = 0

    while input.running_time() - turn_start < MAX_TURN_MS:
        if direction < 0:
            hal_motors(-TURN_SPEED, TURN_SPEED)
        else:
            hal_motors(TURN_SPEED, -TURN_SPEED)

        elapsed = input.running_time() - turn_start
        turn_values = hal_read_line()
        middle_white = is_white(turn_values[2])
        if elapsed >= MIN_TURN_MS:
            if middle_white == 0:
                # The sensor swept out of the original road and into the blue
                # quadrant between branches.
                saw_blue = 1
                centered_count = 0
            elif saw_blue == 1:
                # White after blue is the selected branch, not the original
                # all-white intersection.
                centered_count = centered_count + 1
                if centered_count >= TURN_ROAD_CONFIRM:
                    break
        else:
            centered_count = 0
        basic.pause(10)

    hal_stop()
    basic.pause(TURN_SETTLE_MS)
    hal_motors(APPROACH_SPEED, APPROACH_SPEED)
    basic.pause(JUNCTION_CLEAR_MS)


def physical_turn_for(de: number, logical_turn: number):
    # The topology calls continuing around the rim "straight". On the actual
    # Four-Loop print, however, the two lobes meet in a cusp at TOP and BOTTOM.
    # A clockwise car must physically pivot left to get from one lobe to the
    # next. The reverse-direction cases pivot right. Side junctions and every
    # spoke use the normal orthogonal logical turn.
    if logical_turn == TURN_STRAIGHT:
        if de == 2 or de == 6:
            return TURN_LEFT
        if de == 1 or de == 5:
            return TURN_RIGHT
    return logical_turn


def road_to_centre_turn(de: number):
    turn = TURN_LEFT
    while turn <= TURN_RIGHT:
        out = TRANSITION_FLAT[de * 4 + turn]
        if out >= 0:
            if DE_HEAD[out] == NODE_CENTRE:
                return turn
        turn = turn + 1
    return -1


def choose_milestone_turn(de: number):
    global outer_junction_count, outer_lap_complete, inner_trip_active
    node = DE_HEAD[de]

    # M1 is non-negotiable: complete all four outer junctions before taking an
    # inner road. C1 returns to TOP; C2 returns to BOTTOM.
    if outer_lap_complete == 0:
        outer_junction_count = outer_junction_count + 1
        if outer_junction_count < 4:
            return SIDE_PATROL_TURN[de]
        outer_lap_complete = 1
        into_centre = road_to_centre_turn(de)
        if into_centre >= 0:
            return into_centre
        return SIDE_PATROL_TURN[de]

    # The first node after leaving the centre rejoins the outer loop.
    if inner_trip_active == 1 and node != NODE_CENTRE:
        inner_trip_active = 0
        outer_junction_count = 0
        return SIDE_PATROL_TURN[de]

    # Count a fresh outer lap, then deliberately send both cars into the centre
    # from their opposite signed approaches for another M5 transaction.
    if node != NODE_CENTRE:
        outer_junction_count = outer_junction_count + 1
        if outer_junction_count >= 4:
            into_centre = road_to_centre_turn(de)
            if into_centre >= 0:
                return into_centre
        return SIDE_PATROL_TURN[de]

    inner_trip_active = 1
    legal_turns = []
    turn = TURN_LEFT
    while turn <= TURN_RIGHT:
        out = TRANSITION_FLAT[de * 4 + turn]
        if out >= 0:
            blocked_by_waiting_partner = 0
            if (partner_mode == MODE_WAIT
                    and DE_HEAD[partner_de] == NODE_CENTRE
                    and out == (partner_de ^ 1)):
                blocked_by_waiting_partner = 1
            if blocked_by_waiting_partner == 0:
                legal_turns.append(turn)
        turn = turn + 1

    # Every top/centre/bottom approach has at least two legal non-U-turn exits.
    # The guard keeps a corrupted position estimate from indexing an empty list.
    if len(legal_turns) == 0:
        return TURN_STRAIGHT
    return legal_turns[randint(0, len(legal_turns) - 1)]


# ---- Camera, radio, traffic, and speed control ---------------------------

def poll_camera(now: number):
    global next_husky_poll, red_seen_count, red_clear_count
    global red_visible, red_distance_cm, red_width_px, sign_armed
    global speed_sign_streak, speed_sign_clear_streak, speed_zone_until_ms

    if now < next_husky_poll:
        return
    next_husky_poll = now + HUSKY_POLL_MS
    hal_camera_request()

    if hal_sign_visible(RED_ID) == 1:
        red_clear_count = 0
        red_seen_count = red_seen_count + 1
        red_width_px = hal_sign_width(RED_ID)
        if red_width_px > 0:
            red_distance_cm = SIGN_K_CM_PX / red_width_px
        if red_seen_count >= RED_CONFIRM_FRAMES:
            red_visible = 1
    else:
        red_seen_count = 0
        red_clear_count = red_clear_count + 1
        if red_clear_count >= RED_CLEAR_FRAMES:
            red_clear_count = 0
            red_visible = 0
            red_distance_cm = 999
            red_width_px = 0
            # The sign is genuinely out of view now, so the next one -- or this
            # one on a later lap -- gets its own stop.
            sign_armed = 1

    # M4. The same latched frame that answered for the red sign answers for the
    # speed-limit colour, so this costs no extra camera traffic. The zone is
    # armed here and expires in update_speed_zone, which runs every pass --
    # this function only runs once per HUSKY_POLL_MS.
    #
    # The streak survives a dropped frame: one glare must not reset a run of
    # sightings that was about to arm the zone.
    if hal_sign_visible(SPEED_SIGN_ID) == 1:
        speed_sign_clear_streak = 0
        speed_sign_streak = speed_sign_streak + 1
        if (speed_sign_streak >= SPEED_SIGN_CONFIRM_FRAMES
                and speed_zone_until_ms < 0
                and now >= speed_zone_rearm_ms):
            speed_zone_until_ms = now + SPEED_ZONE_MS
            hal_show_speed_zone(1)
    else:
        speed_sign_clear_streak = speed_sign_clear_streak + 1
        if speed_sign_clear_streak >= SPEED_SIGN_CLEAR_FRAMES:
            speed_sign_streak = 0


def update_speed_zone(now: number):
    # Expiry has to be checked every pass, not on the camera poll: poll_camera
    # returns early between polls, which would let the zone overrun by up to
    # HUSKY_POLL_MS.
    global speed_zone_until_ms, speed_zone_rearm_ms
    if speed_zone_until_ms >= 0 and now >= speed_zone_until_ms:
        speed_zone_until_ms = -1
        speed_zone_rearm_ms = now + SPEED_ZONE_COOLDOWN_MS
        hal_show_speed_zone(0)


def in_speed_zone():
    if speed_zone_until_ms >= 0:
        return 1
    return 0


def maybe_log_speed(now: number, target_cm_s: number):
    # M4 evidence: commanded target against the speed the encoders actually
    # report, at the odometry rate rather than the loop rate.
    global next_speed_log_ms
    if now < next_speed_log_ms:
        return
    next_speed_log_ms = now + ODOM_POLL_MS
    hal_log_speed(target_cm_s, last_measured_speed_cm_s, in_speed_zone())


def edge_fraction():
    length_cm = DE_LEN_CM[current_de]
    if length_cm <= 0:
        return 0
    value = (odometer_cm - edge_start_cm) / length_cm
    if value < 0:
        value = 0
    if value > 0.99:
        value = 0.99
    return value


def edge_remaining_cm():
    remaining = DE_LEN_CM[current_de] - (odometer_cm - edge_start_cm)
    if remaining < 0:
        remaining = 0
    return remaining


def pack_state(now: number):
    fraction_percent = int(edge_fraction() * 99)
    mode = MODE_DRIVE
    arrival = 0
    if waiting_since_ms >= 0:
        mode = MODE_WAIT
        arrival = waiting_token
    elif crossing_centre == 1:
        mode = MODE_CROSS

    # Decimal fields: ID(1), DE(2), fraction(2), arrival tick(4), mode(1).
    # The maximum is 1,159,899,993, safely inside radio.send_number's signed
    # 32-bit range. The fixed arrival tick never changes while waiting, so
    # both cops always rank the same pair of requests in the same order.
    return (my_id * 1000000000 + current_de * 10000000
            + fraction_percent * 100000 + arrival * 10 + mode)


def packet_sender(message: number):
    return int(message / 1000000000) % 10


def packet_de(message: number):
    return int(message / 10000000) % 100


def packet_fraction(message: number):
    return (int(message / 100000) % 100) / 99


def packet_arrival(message: number):
    return int(message / 10) % 10000


def packet_mode(message: number):
    return message % 10


def broadcast_state(now: number, force: number):
    global last_broadcast_ms
    if force == 0 and now - last_broadcast_ms < BROADCAST_MS:
        return
    last_broadcast_ms = now
    hal_radio_send(pack_state(now))


def drain_radio(now: number):
    global partner_de, partner_frac, partner_mode
    global partner_wait_token, partner_last_ms, partner_ever_seen
    while True:
        message = hal_radio_recv()
        if message < 0:
            return
        sender = packet_sender(message)
        if sender == partner_id:
            # Validate EVERY field before letting it become this cop's picture
            # of the partner. A corrupted packet that survives the radio's own
            # checksum otherwise moves the partner instantly to a position it
            # cannot be at, and the gap controller acts on it.
            received_de = packet_de(message)
            received_mode = packet_mode(message)
            received_frac = packet_fraction(message)
            received_token = packet_arrival(message)
            if (received_de >= 0 and received_de < len(DE_HEAD)
                    and received_mode >= MODE_DRIVE
                    and received_mode <= MODE_CROSS
                    and received_frac >= 0 and received_frac <= 1
                    and received_token >= 0 and received_token <= 9999):
                partner_de = received_de
                partner_frac = received_frac
                partner_wait_token = received_token
                partner_mode = received_mode
                partner_last_ms = now
                partner_ever_seen = 1


def hal_pick_identity():
    global my_id, partner_id, current_de, partner_de
    candidate = 0
    basic.show_string("C1")
    while hal_button_b() == 0:
        if hal_button_a() == 1:
            candidate = (candidate + 1) % 2
            if candidate == 0:
                basic.show_string("C1")
            else:
                basic.show_string("C2")
            while hal_button_a() == 1:
                basic.pause(10)
        basic.pause(20)
    while hal_button_b() == 1:
        basic.pause(10)
    my_id = candidate
    partner_id = 1 - candidate
    if my_id == 0:
        current_de = 0
        partner_de = 4
    else:
        current_de = 4
        partner_de = 0


def signed_centre_approach():
    if current_de == 8 or current_de == 11:
        return 1
    return 0


def at_sign_line():
    # M3, anywhere on the track. Two ways to decide the bumper has reached the
    # line, and which one is live depends on how much calibration has been done:
    #
    #   USE_CAMERA_RANGING = 0 -- the red block is at least STOP_WIDTH_PX wide,
    #       i.e. the sign is close. One number, read straight off the HuskyLens
    #       screen with the car parked on the line.
    #   USE_CAMERA_RANGING = 1 -- the ranged distance has closed to
    #       STOP_TARGET_CM, using the calibrated SIGN_K_CM_PX.
    if sign_armed == 0:
        return 0
    if red_visible == 0:
        return 0
    if USE_CAMERA_RANGING == 1:
        if red_distance_cm <= STOP_TARGET_CM:
            return 1
        return 0
    if red_width_px >= STOP_WIDTH_PX:
        return 1
    return 0


def approaching_sign():
    # True while a stop is still owed and the sign is in view: the car should
    # already be slowing. With ranging on, only once the v^2/2a profile says so.
    if sign_armed == 0:
        return 0
    if red_visible == 0:
        return 0
    if USE_CAMERA_RANGING == 0:
        if red_width_px >= STOP_SLOW_WIDTH_PX:
            return 1
        return 0
    braking_cm = (last_measured_speed_cm_s * last_measured_speed_cm_s
                  / (2 * BRAKE_DECEL_CM_S2))
    if red_distance_cm <= braking_cm + STOP_TARGET_CM:
        return 1
    return 0


def right_of_way_hold(now: number):
    if waiting_since_ms < 0:
        return 0
    held = now - waiting_since_ms
    if held < MIN_STOP_HOLD_MS:
        return 1
    # A stop sign anywhere but the centre is only a stop sign: serve the
    # mandatory hold and go. There is no junction to arbitrate for.
    if waiting_at_centre == 0:
        return 0
    # Bounded patience. Every hold below this line is a yield to the partner,
    # and a partner that has stopped transmitting mid-transaction would
    # otherwise keep this cop parked in the junction for the rest of the run.
    if held >= MAX_YIELD_MS:
        return 0
    if now - partner_last_ms > RADIO_STALE_MS:
        # A one-cop test has no partner to wait for. Once a partner has ever
        # been heard, however, radio silence is not permission to enter.
        if partner_ever_seen == 0:
            return 0
        return 1
    if partner_mode == MODE_CROSS:
        return 1
    if partner_mode == MODE_WAIT:
        if DE_HEAD[partner_de] == NODE_CENTRE:
            # Earlier fixed mission-relative arrival wins. Treat arrivals
            # within 300 ms as simultaneous, using lower ID as the tie-break.
            if partner_wait_token + ARRIVAL_TIE_TOKENS < waiting_token:
                return 1
            token_difference = partner_wait_token - waiting_token
            if token_difference < 0:
                token_difference = -token_difference
            if (token_difference <= ARRIVAL_TIE_TOKENS
                    and partner_id < my_id):
                return 1
    return 0


def poll_distance(now: number):
    global next_distance_poll_ms, distance_ahead_cm
    if ENABLE_ULTRASONIC == 0:
        distance_ahead_cm = 999
        return
    if now < next_distance_poll_ms:
        return
    next_distance_poll_ms = now + DISTANCE_POLL_MS
    reading = hal_read_distance_cm()
    if reading > 0:
        distance_ahead_cm = reading
    else:
        distance_ahead_cm = 999


def outer_coordinate_cm(de: number, fraction: number):
    if de == 0:
        return fraction * DE_LEN_CM[0]
    if de == 2:
        return DE_LEN_CM[0] + fraction * DE_LEN_CM[2]
    if de == 4:
        return (DE_LEN_CM[0] + DE_LEN_CM[2]
                + fraction * DE_LEN_CM[4])
    if de == 6:
        return (DE_LEN_CM[0] + DE_LEN_CM[2] + DE_LEN_CM[4]
                + fraction * DE_LEN_CM[6])
    return -1


def outer_gap_cm(now: number):
    mine = outer_coordinate_cm(current_de, edge_fraction())
    theirs = outer_coordinate_cm(partner_de, partner_frac)
    if mine < 0 or theirs < 0:
        return 999
    if now - partner_last_ms > RADIO_STALE_MS:
        return 999
    perimeter = DE_LEN_CM[0] + DE_LEN_CM[2] + DE_LEN_CM[4] + DE_LEN_CM[6]
    gap = theirs - mine
    if gap < 0:
        gap = gap + perimeter
    # More than half a lap away is the car behind, not the car ahead.
    if gap > perimeter / 2:
        return 999
    return gap


def desired_speed_cm_s(now: number):
    # Everything below this point can only ever LOWER the target, so the
    # slowest of the posted limit, the stop-sign braking profile and the gap
    # controller wins. Nothing here can make the car exceed the posted limit.
    #
    # The base limit is the map zone: 14 cm/s on the outer rim, 8 cm/s on the
    # inner spokes. M4's posted sign multiplies whichever applies.
    target = NORMAL_LIMIT_CM_S
    if current_de >= 8:
        target = SLOW_LIMIT_CM_S
    if speed_zone_until_ms >= 0:
        target = target * SPEED_ZONE_LAMBDA
        if target < SPEED_ZONE_MIN_CM_S:
            target = SPEED_ZONE_MIN_CM_S

    if waiting_since_ms >= 0:
        return 0

    # A partner that WAS being heard and has gone quiet leaves this cop at its
    # blindest, so it must not keep running at the full posted limit. A cop
    # that has never heard anybody -- a one-cop test -- is unaffected.
    if partner_ever_seen == 1 and now - partner_last_ms > RADIO_STALE_MS:
        if target > RADIO_FAILSAFE_CM_S:
            target = RADIO_FAILSAFE_CM_S

    # Safety net on every track, including the inner spokes, where the gap
    # controller below does not run. Should never fire during a healthy run.
    if ENABLE_ULTRASONIC == 1 and distance_ahead_cm <= ESTOP_CM:
        return 0

    # M3: slow for a stop sign anywhere on the track, not just on the two
    # centre approaches. approaching_sign() decides when, and which of the two
    # calibration modes is in force.
    if approaching_sign() == 1:
        if target > STOP_APPROACH_CM_S:
            target = STOP_APPROACH_CM_S

    # Odometry fallback for the centre approaches only, where the edge length
    # says where the stop line is even if glare hides the sign.
    if signed_centre_approach() == 1 and sign_armed == 1:
        if edge_remaining_cm() <= STOP_TARGET_CM + 15:
            if target > STOP_APPROACH_CM_S:
                target = STOP_APPROACH_CM_S

    # M2: proportional gap control on the outer road. Radio is primary -- it
    # sees the partner around corners and through the cusps, where the
    # ultrasonic reads nothing -- and the ultrasonic can only ever make the
    # estimate smaller, so losing it degrades to radio-only, not to a crash.
    #
    # The law is centred on GAP_TARGET_CM: at exactly the target gap it
    # commands the posted limit, which is what the car ahead is doing, so the
    # spacing HOLDS. Inside the target it commands less and the gap opens;
    # outside it the clamp keeps it at the posted limit and the gap closes at
    # cruise. Convergence is monotone from both sides. The previous three-level
    # law stopped dead at the bottom of the tolerance band instead, which
    # produced stop-and-go rather than a held gap.
    if current_de < 8:
        gap_cm = outer_gap_cm(now)
        if ENABLE_ULTRASONIC == 1 and distance_ahead_cm <= GAP_SENSOR_MAX_CM:
            if distance_ahead_cm < gap_cm:
                gap_cm = distance_ahead_cm
        if gap_cm <= GAP_STOP_CM:
            return 0
        if gap_cm < GAP_SENSOR_MAX_CM:
            gap_target = target + GAP_KP_CM_S_PER_CM * (gap_cm - GAP_TARGET_CM)
            if gap_target < target:
                target = gap_target
            if target < 0:
                target = 0
    return target


# ---- Program --------------------------------------------------------------

basic.show_string("M")
hal_init()
hal_stop()
hal_pick_identity()

# Ready barrier: wait for a partner when it is present, but automatically start
# after two seconds for the requested one-cop line-following test.
basic.show_string("R")
ready_seen_ms = -1
ready_done = 0
ready_start_ms = input.running_time()
while ready_done == 0:
    ready_now_ms = input.running_time()
    drain_radio(ready_now_ms)
    broadcast_state(ready_now_ms, 0)
    if ready_seen_ms < 0 and ready_now_ms - partner_last_ms <= RADIO_STALE_MS:
        ready_seen_ms = ready_now_ms
    if ready_seen_ms >= 0 and ready_now_ms - ready_seen_ms >= 1500:
        ready_done = 1
    if ready_now_ms - ready_start_ms >= SOLO_START_TIMEOUT_MS:
        ready_done = 1
    if hal_button_a() == 1 and hal_button_b() == 1:
        ready_done = 1
    basic.pause(50)

basic.show_icon(IconNames.YES)
basic.pause(500)
basic.clear_screen()
mission_start_ms = input.running_time()

while True:
    now_ms = input.running_time()
    update_odometry(now_ms)

    # A pivot only puts the nose onto the exit road. Keep broadcasting CENTRE
    # OCCUPIED until odometry says the complete 12 cm body plus margin has
    # travelled out of the junction.
    if (crossing_centre == 1 and centre_exit_start_cm >= 0
            and DE_TAIL[current_de] == NODE_CENTRE):
        if odometer_cm - centre_exit_start_cm >= CENTRE_CLEAR_CM:
            crossing_centre = 0
            centre_exit_start_cm = -1

    drain_radio(now_ms)
    poll_camera(now_ms)
    update_speed_zone(now_ms)
    poll_distance(now_ms)
    broadcast_state(now_ms, 0)

    # M3 stop line, ANYWHERE on the track. The camera decides; on the two
    # centre approaches graph odometry is a second chance if glare hides the
    # sign during the final metre.
    if waiting_since_ms < 0 and sign_armed == 1:
        reached_line = at_sign_line()
        if signed_centre_approach() == 1:
            if edge_remaining_cm() <= STOP_TARGET_CM:
                reached_line = 1
        if reached_line == 1:
            waiting_since_ms = now_ms
            waiting_at_centre = signed_centre_approach()
            waiting_token = int(
                (waiting_since_ms - mission_start_ms) / ARRIVAL_TOKEN_MS)
            if waiting_token > 9999:
                waiting_token = 9999
            hal_stop()
            broadcast_state(now_ms, 1)

    if waiting_since_ms >= 0:
        hal_stop()
        # Edge-triggered: the display call blocks, and this loop runs every
        # 20 ms for the whole of a two-second hold.
        if waiting_shown == 0:
            waiting_shown = 1
            hal_show_waiting(1)
        if right_of_way_hold(now_ms) == 1:
            basic.pause(20)
            continue
        waiting_shown = 0
        hal_show_waiting(0)
        # One sign, one stop. It cannot fire again until the camera has
        # reported RED_CLEAR_FRAMES consecutive frames with no red in view.
        sign_armed = 0
        waiting_since_ms = -1
        if waiting_at_centre == 1:
            crossing_centre = 1
        waiting_at_centre = 0
        broadcast_state(now_ms, 1)

    target_speed_cm_s = desired_speed_cm_s(now_ms)
    update_speed_controller(target_speed_cm_s)
    maybe_log_speed(now_ms, target_speed_cm_s)
    if target_speed_cm_s <= 0:
        hal_stop()
        basic.pause(20)
        continue

    line_values = hal_read_line()

    at_intersection = is_intersection(line_values)
    if at_intersection == 1:
        junction_streak = junction_streak + 1
    else:
        junction_streak = 0
        if (odometer_cm - last_junction_cm >= MIN_JUNCTION_GAP_CM
                or now_ms - last_junction_ms >= MIN_JUNCTION_REARM_MS):
            junction_armed = 1

    if (junction_armed == 1
            and junction_streak >= INTERSECTION_CONFIRM_FRAMES):
        junction_armed = 0
        last_junction_cm = odometer_cm
        last_junction_ms = now_ms
        junction_streak = 0
        chosen_turn = choose_milestone_turn(current_de)
        next_de = TRANSITION_FLAT[current_de * 4 + chosen_turn]

        # Announce centre occupancy immediately before the blocking physical
        # turn so the waiting partner never enters during this manoeuvre.
        if DE_HEAD[current_de] == NODE_CENTRE:
            crossing_centre = 1
            broadcast_state(now_ms, 1)

        physical_turn = physical_turn_for(current_de, chosen_turn)
        hal_perform_intersection_turn(physical_turn)
        if next_de >= 0:
            current_de = next_de
            edge_start_cm = odometer_cm
        if DE_TAIL[current_de] == NODE_CENTRE:
            crossing_centre = 1
            centre_exit_start_cm = odometer_cm
        last_odom_ms = input.running_time()
        broadcast_state(last_odom_ms, 1)
    else:
        follow_white_road(line_values, now_ms, speed_pwm)

    basic.pause(10)
