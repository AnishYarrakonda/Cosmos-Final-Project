# ============================================================================
# Standalone cop patrol for Maqueen Plus V3 + micro:bit + HuskyLens.
#
# This keeps the recovered, physically verified line/sign code and adds M1-M5:
#   1. follows the bright WHITE road and recovers after losing it,
#   2. tracks a directed route with encoder distance and junction landmarks,
#   3. exchanges graph position, speed, and intent with one partner at 5 Hz,
#   4. regulates a same-route follower to a 35 +/- 5 cm radio-measured gap,
#   5. drives 500 ms, then stops two seconds for red colour ID 1,
#   6. halves speed for five seconds after green/speed colour ID 2,
#   7. completes four outer edges before taking an inner center spoke,
#   8. applies stop/yield priority and collision-safe exits at the center.
#
# The thresholds and motor behaviour come from the known-good mat test:
#   blue/navy/light-blue <= 3333
#   white road          >  3333
#
# Put HuskyLens in I2C Color Recognition mode:
#   ID 1 = red stop sign; ID 2 = green posted-speed sign.
# Set START_MODE below to FULL_PATROL for the complete route or GAP_TEST for the
# deliberate two-vehicle M2 spacing demonstration.
# ============================================================================


BASE_SPEED = 72
CORRECT_SPEED = 24
GAP_SLOW_SPEED = 42
RADIO_FAILSAFE_SPEED = 48


# This is the measured split supplied with the working mat program.
WHITE_MIN = 3333


# A blue grid mark is narrow. When all sensors briefly see blue, keep going
# straight through it instead of declaring the white road lost.
BLUE_CROSS_MS = 260


# If blue lasts longer, search in the direction where white was last seen.
SEARCH_SPEED = 54


STOP_APPROACH_DELAY_MS = 500
STOP_TIME_MS = 2000
HUSKY_POLL_MS = 250
RED_CONFIRM_FRAMES = 2
RED_CLEAR_FRAMES = 4
RED_ID = 1
# ID 1 is the true stop sign (zero speed); ID 2 is the posted slow-speed
# marker (half speed). Both are read from the same HuskyLens camera frame.
SLOW_SIGN_ID = 2
SLOW_SIGN_CONFIRM_FRAMES = 2
SLOW_SIGN_CLEAR_FRAMES = 4
SLOW_TIME_MS = 5000
POSTED_HALF_SPEED = 36


# Two-robot radio. Both robots use this exact program and select UP/DN at boot.
RADIO_GROUP = 23
BROADCAST_MS = 200
RADIO_STALE_MS = 5000
SOLO_START_TIMEOUT_MS = 2000
RADIO_INBOX_MAX = 12
# Commands from test_home.py. Explicit PAUSE and RESUME messages are repeated
# by the remote, so a duplicated packet can never accidentally toggle twice.
REMOTE_PAUSE_UP = 2000000101
REMOTE_RESUME_UP = 2000000102
REMOTE_PAUSE_DN = 2000000111
REMOTE_RESUME_DN = 2000000112


# Startup mode. CENTER_PATROL is the agreed measured starting reference:
#   UP: axle 3 cm north of origin, pointing north (CENTER->TOP, edge 9).
#   DN: axle 3 cm south of origin, pointing south (CENTER->BOTTOM, edge 10).
# SIDE_PATROL is retained as an optional placement matching the video:
#   UP: axle centered on LEFT junction, pointing north (LEFT->TOP, edge 6).
#   DN: axle centered on RIGHT junction, pointing south (RIGHT->BOTTOM, edge 2).
# GAP_TEST puts both on TOP->RIGHT, with C1 35 cm ahead of C2.
START_SIDE_PATROL = 0
START_CENTER_PATROL = 1
START_GAP_TEST = 2
START_MODE = START_CENTER_PATROL


# Measured physical map, in centimetres along the WHITE-line centreline.
# Origin is the centre of the four-way junction. The default side profile
# starts at the left/right outer junctions; START_CENTER_PATROL uses the older
# positions 3 cm north/south of the origin.
#
# The Maqueen V3 speed block already reports cm/s.  WHEEL_DIAMETER_CM is kept
# as a calibration reference only: do NOT multiply a cm/s reading by the wheel
# circumference again.
WHEEL_DIAMETER_CM = 4.35
WHEEL_CIRCUMFERENCE_CM = 13.6659
# Measured center-to-center distance between the drive wheels. A 90-degree
# in-place turn therefore rolls each wheel about pi*track/4 = 7.07 cm.
WHEEL_TRACK_CM = 9.0
WHEEL_OUTSIDE_WIDTH_CM = 10.0
TURN_90_WHEEL_TRAVEL_CM = 7.0686
# The 11 cm chassis plus the 0.5 cm forward HuskyLens bracket is the collision
# and drawing envelope. The previously measured rear overhang remains 2 cm,
# making the front envelope 9.5 cm ahead of the axle. Crucially, the line
# sensor row is only 5.5 cm ahead of the axle.
ROBOT_WIDTH_CM = 10.0
ROBOT_CHASSIS_LENGTH_CM = 11.0
HUSKYLENS_OVERHANG_CM = 0.5
ROBOT_LENGTH_CM = ROBOT_CHASSIS_LENGTH_CM + HUSKYLENS_OVERHANG_CM
AXLE_TO_REAR_CM = 2.0
AXLE_TO_FRONT_CM = ROBOT_LENGTH_CM - AXLE_TO_REAR_CM
AXLE_TO_CENTER_CM = AXLE_TO_FRONT_CM - ROBOT_LENGTH_CM / 2
LINE_SENSOR_TO_AXLE_CM = 5.5
START_OFFSET_FROM_ORIGIN_CM = 3.0
LONG_STRAIGHT_CM = 35.0
QUARTER_ARC_CM = 5.0 * 3.14159265
SHORT_STRAIGHT_CM = 12.0
HORIZONTAL_SPOKE_CM = 30.5
OUTER_EDGE_CM = (LONG_STRAIGHT_CM + SHORT_STRAIGHT_CM
                 + 2 * QUARTER_ARC_CM)


# Directed track graph. Nodes: TOP=0, RIGHT=1, BOTTOM=2, LEFT=3, CENTER=4.
# Each edge is an exact measured road length.  A confirmed physical junction
# is a landmark and hard-resets progress on the next edge, so encoder slip can
# only affect the short distance BETWEEN two junctions.
TURN_LEFT = 0
TURN_STRAIGHT = 1
TURN_RIGHT = 2
NODE_TOP = 0
NODE_RIGHT = 1
NODE_BOTTOM = 2
NODE_LEFT = 3
NODE_CENTER = 4


TRANSITION_FLAT = [
    -1, 2, 12, 1, 8, 7, -1, 0,
    -1, 4, 11, 3, 12, 1, -1, 2,
    -1, 6, 15, 5, 11, 3, -1, 4,
    -1, 0, 8, 7, 15, 5, -1, 6,
    13, 10, 14, 9, 7, -1, 0, 8,
    3, -1, 4, 11, 14, 9, 13, 10,
    10, 14, 9, 13, 1, -1, 2, 12,
    5, -1, 6, 15, 9, 13, 10, 14
]
DE_HEAD = [
    1, 0, 2, 1, 3, 2, 0, 3,
    4, 0, 2, 4, 4, 1, 3, 4
]
DE_TAIL = [
    0, 1, 1, 2, 2, 3, 3, 0,
    0, 4, 4, 2, 1, 4, 4, 3
]
DE_LEN_CM = [
    OUTER_EDGE_CM, OUTER_EDGE_CM, OUTER_EDGE_CM, OUTER_EDGE_CM,
    OUTER_EDGE_CM, OUTER_EDGE_CM, OUTER_EDGE_CM, OUTER_EDGE_CM,
    LONG_STRAIGHT_CM, LONG_STRAIGHT_CM,
    LONG_STRAIGHT_CM, LONG_STRAIGHT_CM,
    HORIZONTAL_SPOKE_CM, HORIZONTAL_SPOKE_CM,
    HORIZONTAL_SPOKE_CM, HORIZONTAL_SPOKE_CM
]
# Shortest measured road distance between each pair of graph nodes. This
# allows proximity checks to work on the same road, opposite-direction roads,
# and two different approaches to the center intersection. Row/column order:
# TOP, RIGHT, BOTTOM, LEFT, CENTER.
NODE_DISTANCE_CM = [
    0, 65.5, 70, 65.5, 35,
    65.5, 0, 65.5, 61, 30.5,
    70, 65.5, 0, 65.5, 35,
    65.5, 61, 65.5, 0, 30.5,
    35, 30.5, 35, 30.5, 0
]
SIDE_PATROL_TURN = [
    1, 1, 1, 1, 1, 1, 1, 1,
    0, 2, 2, 0, 0, 2, 2, 0
]


# Position robustness. Wheel-rate integration provides continuous progress.
# Every confirmed junction advances the graph and resets the edge origin.
ODOM_POLL_MS = 100
ODOM_MAX_STEP_MS = 300
ODOM_MAX_SPEED_CM_S = 60
ODOM_CONFIDENCE_DECAY_PER_CM = 0.20
ODOM_INVALID_SAMPLE_PENALTY = 3
POSITION_CONFIDENCE_MIN = 50
ENABLE_TURNS = 1
INTERSECTION_WHITE_COUNT = 4
INTERSECTION_CONFIRM_FRAMES = 3
# After a body-length of travel, a confirmed broad-white landmark can be the
# next junction. This is the earlier permissive behavior used on the mat.
JUNCTION_EXPECT_MIN_CM = 12
MIN_JUNCTION_GAP_CM = 15
MIN_JUNCTION_REARM_MS = 1500
INTERSECTION_CENTER_MS = 450
INTERSECTION_ENTRY_SPEED = 54
TURN_SPEED = 42
# The broad center '+' needs a stronger pivot than the outer junctions.
# Both motors receive this magnitude in opposite directions; neither is
# deliberately locked or set to zero.
CENTER_TURN_SPEED = 66
CENTER_TURN_MIN_MS = 900
MIN_TURN_MS = 180
MAX_TURN_MS = 3000
TURN_ROAD_CONFIRM = 3
TURN_SETTLE_MS = 100
JUNCTION_CLEAR_MS = 220
JUNCTION_EXIT_CM = AXLE_TO_REAR_CM + 2

# The two outer transitions that curve inward toward the middle horizontal
# roads can present both a straight-looking centre reading and the correct
# side branch at once. Begin favouring the mapped branch only in the final
# part of that measured edge, and only when its outer sensor sees white.
CURVE_ASSIST_LEAD_CM = 20


# M2 gap keeping. Radio graph position is primary; no exact mat dimensions or
# ultrasonic sensor are required. The controller only acts on the outer loop.
GAP_TARGET_CM = 35
GAP_TOLERANCE_CM = 5
GAP_STOP_CM = 25
GAP_ACTIVE_MAX_CM = 80
GAP_KP_PWM_PER_CM = 2
GAP_SPEED_MATCH_PWM_PER_CM_S = 2

# Audible position-debug alarm. Both robots compute shortest road-network
# distance from their exchanged AXLE positions. Opposing robots can each
# project 8 cm forward, so the urgent threshold is two front overhangs.
PROXIMITY_ALERT_CM = 24
PROXIMITY_URGENT_CM = 2 * AXLE_TO_FRONT_CM
PROXIMITY_TONE_HZ = 523
PROXIMITY_URGENT_TONE_HZ = 880


# M5 radio modes and right-of-way timing.
MODE_DRIVE = 1
MODE_WAIT = 2
MODE_CROSS = 3
ARRIVAL_TOKEN_MS = 100
ARRIVAL_TIE_TOKENS = 3
MAX_YIELD_MS = 8000
CENTER_CLEAR_CM = 22
CENTER_CLEAR_MIN_MS = 1500
EXIT_LINE_CONFIRM_FRAMES = 3
PARTNER_STATE_CONFIRM_PACKETS = 3


last_correction = 1
both_blue_since = -1
next_husky_poll = 0
red_seen_count = 0
red_clear_count = 0
sign_armed = 1
slow_sign_seen_count = 0
slow_sign_clear_count = 0
slow_sign_armed = 1
slow_until_ms = 0


# Identity, encoder odometry, and graph position.
my_id = 0
partner_id = 1
position_cm = 0
measured_speed_cm_s = 0
position_confidence = 100
last_odom_ms = 0
next_odom_poll_ms = 0
last_left_command = 0
last_right_command = 0
lap_count = 0
current_de = 9
edge_start_cm = 0
outer_edges_completed = 0
turn_exit_distance_cm = 0


# Intersection state.
intersection_streak = 0
intersection_armed = 0
last_intersection_ms = -10000
last_intersection_cm = 0


# M5 stop/yield/crossing state.
waiting_since_ms = -1
waiting_token = 0
waiting_at_center = 0
mission_start_ms = 0
center_permission_granted = 0
crossing_center = 0
center_exit_start_cm = -1
center_enter_ms = -1
exit_line_reacquired = 0
exit_line_streak = 0


# Radio state. The receive callback only queues numbers; parsing happens in
# the main loop so the callback remains short and cannot interrupt steering.
radio_inbox = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
radio_inbox_n = 0
last_broadcast_ms = -10000
partner_de = 10
partner_fraction = 0
partner_speed_cm_s = 0
partner_position_confidence = 0
partner_mode = MODE_DRIVE
partner_wait_token = 0
partner_state_streak = 0
partner_last_ms = -10000
partner_ever_seen = 0
proximity_tone_hz = 0
remote_paused = 0
remote_pause_displayed = 0
pending_stop_at_ms = -1
pending_stop_is_center = 0
stop_until_ms = 0




def on_received_number(received_number: number):
    global radio_inbox_n, remote_paused
    if received_number == REMOTE_PAUSE_UP:
        if my_id == 0:
            remote_paused = 1
        return
    if received_number == REMOTE_RESUME_UP:
        if my_id == 0:
            remote_paused = 0
        return
    if received_number == REMOTE_PAUSE_DN:
        if my_id == 1:
            remote_paused = 1
        return
    if received_number == REMOTE_RESUME_DN:
        if my_id == 1:
            remote_paused = 0
        return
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
    values = []
    values.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.LEFT))
    values.append(maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.RIGHT))
    return values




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




def hal_sign_visible(sign_id: number):
    if huskylens.is_appear(
            sign_id,
            HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        return 1
    return 0




# ---- Identity, graph odometry, radio, and route control ------------------


def pick_identity():
    global my_id, partner_id, current_de, partner_de
    global position_cm, edge_start_cm, outer_edges_completed
    global position_confidence


    candidate = 0
    if START_MODE == START_GAP_TEST:
        basic.show_string("C1")
    else:
        basic.show_string("UP")
    while input.button_is_pressed(Button.B) == False:
        if input.button_is_pressed(Button.A):
            candidate = (candidate + 1) % 2
            if START_MODE == START_GAP_TEST:
                if candidate == 0:
                    basic.show_string("C1")
                else:
                    basic.show_string("C2")
            else:
                if candidate == 0:
                    basic.show_string("UP")
                else:
                    basic.show_string("DN")
            while input.button_is_pressed(Button.A):
                basic.pause(10)
        basic.pause(20)
    while input.button_is_pressed(Button.B):
        basic.pause(10)


    my_id = candidate
    partner_id = 1 - candidate
    position_cm = 0
    position_confidence = 100
    outer_edges_completed = 0


    if START_MODE == START_GAP_TEST:
        current_de = 0
        partner_de = 0
        if my_id == 0:
            # C1 is physically and virtually 35 cm ahead on TOP->RIGHT.
            edge_start_cm = -GAP_TARGET_CM
        else:
            edge_start_cm = 0
    elif START_MODE == START_CENTER_PATROL:
        # position_cm is the accumulated encoder distance.  An edge start
        # 3 cm behind it makes this robot report 3 cm of progress from the
        # centre landmark immediately, matching its marked physical pose.
        edge_start_cm = -START_OFFSET_FROM_ORIGIN_CM
        if my_id == 0:
            current_de = 9
            partner_de = 10
        else:
            current_de = 10
            partner_de = 9
    else:
        # SIDE_PATROL: put each DRIVE AXLE directly over the horizontal
        # centerline's outer junction. UP is on the left and points north;
        # DN is on the right and points south. Those are the exact incoming
        # edges seen in the supplied video.
        edge_start_cm = 0
        if my_id == 0:
            current_de = 6
            partner_de = 2
        else:
            current_de = 2
            partner_de = 6




def update_odometry(now: number):
    global position_cm, measured_speed_cm_s
    global last_odom_ms, next_odom_poll_ms
    global position_confidence


    if last_odom_ms == 0:
        last_odom_ms = now
        next_odom_poll_ms = now
        return
    if now < next_odom_poll_ms:
        return


    elapsed_ms = now - last_odom_ms
    last_odom_ms = now
    next_odom_poll_ms = now + ODOM_POLL_MS
    if elapsed_ms > ODOM_MAX_STEP_MS:
        elapsed_ms = ODOM_MAX_STEP_MS


    command_total = abs(last_left_command) + abs(last_right_command)
    command_forward = last_left_command + last_right_command
    if command_total <= 0 or command_forward <= 0:
        measured_speed_cm_s = 0
        return


    wheel_speeds = hal_read_wheel_speeds()
    average_speed = (abs(wheel_speeds[0]) + abs(wheel_speeds[1])) / 2
    if average_speed < 0 or average_speed > ODOM_MAX_SPEED_CM_S:
        position_confidence = (
            position_confidence - ODOM_INVALID_SAMPLE_PENALTY)
        if position_confidence < 0:
            position_confidence = 0
        return


    # The V3 extension reports each wheel's speed magnitude in cm/s. Apply
    # the commanded direction to each measured wheel independently, then use
    # differential-drive center velocity (left + right) / 2. This remains
    # correct when one wheel reverses during a line-following correction.
    left_signed_speed = abs(wheel_speeds[0])
    right_signed_speed = abs(wheel_speeds[1])
    if last_left_command < 0:
        left_signed_speed = -left_signed_speed
    elif last_left_command == 0:
        left_signed_speed = 0
    if last_right_command < 0:
        right_signed_speed = -right_signed_speed
    elif last_right_command == 0:
        right_signed_speed = 0
    instant_speed = (left_signed_speed + right_signed_speed) / 2
    if instant_speed < 0:
        instant_speed = 0
    if measured_speed_cm_s <= 0:
        measured_speed_cm_s = instant_speed
    else:
        measured_speed_cm_s = (
            measured_speed_cm_s * 0.6 + instant_speed * 0.4)
    distance_step = instant_speed * elapsed_ms / 1000
    position_cm = position_cm + distance_step
    position_confidence = (
        position_confidence
        - distance_step * ODOM_CONFIDENCE_DECAY_PER_CM)
    if position_confidence < 0:
        position_confidence = 0




def edge_fraction():
    progress = position_cm - edge_start_cm
    value = progress / DE_LEN_CM[current_de]
    if value < 0:
        value = 0
    if value > 0.99:
        value = 0.99
    return value




def learn_completed_edge_length():
    # The taped measurements above are the map authority.  Never let wheel
    # slip, a partial turn, or a missed first sensor sample rewrite them.
    return




def snap_to_confirmed_junction():
    global position_cm, position_confidence


    # The broad five-sensor reading is the physical landmark at the end of
    # current_de.  Snap encoder distance to that known point.  The subsequent
    # edge gets its own origin, making every junction a fresh localization
    # reference rather than accumulating lap-to-lap drift.
    position_cm = edge_start_cm + DE_LEN_CM[current_de]
    position_confidence = 100




def is_intersection(line_values: List[number]):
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




def intersection_is_expected():
    # Restore the earlier tolerant rule: after the robot has cleared its last
    # junction by a body length, a confirmed broad line may be the next one.
    if position_cm - edge_start_cm >= JUNCTION_EXPECT_MIN_CM:
        return 1
    return 0


def timed_motor_motion(left: number, right: number, duration_ms: number):
    # Short slices let a remote pause stop fixed-time motion within about
    # 20 ms. Time spent paused does not consume the maneuver.
    remaining_ms = duration_ms
    while remaining_ms > 0:
        if remote_paused == 1:
            hal_stop()
            basic.pause(10)
        else:
            slice_ms = 20
            if remaining_ms < slice_ms:
                slice_ms = remaining_ms
            hal_motors(left, right)
            basic.pause(slice_ms)
            remaining_ms = remaining_ms - slice_ms
    hal_stop()




def perform_intersection_turn(turn: number):
    global turn_exit_distance_cm
    center_turn = is_center_approach()
    hal_stop()
    basic.pause(TURN_SETTLE_MS)


    # Restore the earlier permissive, time-based intersection transaction.
    timed_motor_motion(
        INTERSECTION_ENTRY_SPEED,
        INTERSECTION_ENTRY_SPEED,
        INTERSECTION_CENTER_MS)
    basic.pause(TURN_SETTLE_MS)


    if turn == TURN_STRAIGHT:
        timed_motor_motion(
            INTERSECTION_ENTRY_SPEED,
            INTERSECTION_ENTRY_SPEED,
            JUNCTION_CLEAR_MS)
        turn_exit_distance_cm = JUNCTION_EXIT_CM
        return 1


    direction = -1
    if turn == TURN_RIGHT:
        direction = 1
    turn_start = input.running_time()
    centered_count = 0
    saw_blue = 0
    road_found = 0


    while input.running_time() - turn_start < MAX_TURN_MS:
        if remote_paused == 1:
            hal_stop()
            pause_started_ms = input.running_time()
            while remote_paused == 1:
                basic.pause(10)
            turn_start = (
                turn_start + input.running_time() - pause_started_ms)
        active_turn_speed = TURN_SPEED
        if center_turn == 1:
            active_turn_speed = CENTER_TURN_SPEED
        if direction < 0:
            hal_motors(-active_turn_speed, active_turn_speed)
        else:
            hal_motors(active_turn_speed, -active_turn_speed)


        elapsed = input.running_time() - turn_start
        turn_values = hal_read_line()
        if center_turn == 1:
            # The middle sensor can remain white throughout the broad '+', so
            # blue-first cannot be required here. Wait through the early part
            # of the pivot, then accept three narrow centered exit readings.
            if (elapsed >= CENTER_TURN_MIN_MS
                    and is_intersection(turn_values) == 0
                    and is_white(turn_values[2]) == 1):
                centered_count = centered_count + 1
                if centered_count >= TURN_ROAD_CONFIRM:
                    road_found = 1
                    break
            else:
                centered_count = 0
        elif elapsed >= MIN_TURN_MS:
            if is_white(turn_values[2]) == 0:
                saw_blue = 1
                centered_count = 0
            elif saw_blue == 1:
                centered_count = centered_count + 1
                if centered_count >= TURN_ROAD_CONFIRM:
                    road_found = 1
                    break
            else:
                centered_count = 0
        basic.pause(10)


    hal_stop()
    basic.pause(TURN_SETTLE_MS)
    timed_motor_motion(
        INTERSECTION_ENTRY_SPEED,
        INTERSECTION_ENTRY_SPEED,
        JUNCTION_CLEAR_MS)
    turn_exit_distance_cm = JUNCTION_EXIT_CM
    return road_found




def physical_turn_for(de: number, logical_turn: number):
    # TOP and BOTTOM are printed as cusps. Logically continuing around the
    # outside is straight, but physically the clockwise route pivots left.
    if logical_turn == TURN_STRAIGHT:
        if de == 2 or de == 6:
            return TURN_LEFT
        if de == 1 or de == 5:
            return TURN_RIGHT
    return logical_turn




def road_to_center_turn(de: number):
    turn = TURN_LEFT
    while turn <= TURN_RIGHT:
        out = TRANSITION_FLAT[de * 4 + turn]
        if out >= 0 and DE_HEAD[out] == NODE_CENTER:
            return turn
        turn = turn + 1
    return -1




def choose_route_turn(de: number):
    global outer_edges_completed, lap_count


    # Arriving on the rim from CENTER starts a fresh complete outer lap.
    if DE_TAIL[de] == NODE_CENTER and DE_HEAD[de] != NODE_CENTER:
        outer_edges_completed = 0
        return SIDE_PATROL_TURN[de]


    # Complete all four outer edges before entering the center.
    if de < 8:
        outer_edges_completed = outer_edges_completed + 1
        if outer_edges_completed >= 4:
            into_center = road_to_center_turn(de)
            if into_center >= 0:
                lap_count = lap_count + 1
                return into_center
        return SIDE_PATROL_TURN[de]


    # At CENTER, take a deterministic legal exit. The first legal turn sends
    # the opposite TOP/BOTTOM approaches toward different sides of the mat.
    if DE_HEAD[de] == NODE_CENTER:
        turn = TURN_LEFT
        while turn <= TURN_RIGHT:
            out = TRANSITION_FLAT[de * 4 + turn]
            if out >= 0:
                blocked = 0
                if (partner_mode == MODE_WAIT
                        and DE_HEAD[partner_de] == NODE_CENTER
                        and out == (partner_de ^ 1)):
                    blocked = 1
                if blocked == 0:
                    return turn
            turn = turn + 1
    return SIDE_PATROL_TURN[de]




def is_center_approach():
    if DE_HEAD[current_de] == NODE_CENTER:
        return 1
    return 0




def packet_sender(message: number):
    return int(message / 1000000000) % 10




def packet_de(message: number):
    return int(message / 10000000) % 100




def packet_fraction(message: number):
    return (int(message / 100000) % 100) / 99




def packet_payload(message: number):
    return int(message / 10) % 10000




def packet_mode(message: number):
    return message % 10




def pack_state():
    fraction_percent = int(edge_fraction() * 99)
    mode = MODE_DRIVE
    speed_tenths = int(measured_speed_cm_s * 10)
    if speed_tenths < 0:
        speed_tenths = 0
    if speed_tenths > 999:
        speed_tenths = 999
    confidence_bucket = int(position_confidence / 10)
    if confidence_bucket < 0:
        confidence_bucket = 0
    if confidence_bucket > 9:
        confidence_bucket = 9
    payload = confidence_bucket * 1000 + speed_tenths
    if waiting_since_ms >= 0:
        mode = MODE_WAIT
        payload = waiting_token
    elif crossing_center == 1:
        mode = MODE_CROSS


    # ID(1), directed edge(2), fraction(2), payload(4), mode(1).
    # Maximum 1,159,999,993 is safely below signed 32-bit radio limits.
    return (my_id * 1000000000 + current_de * 10000000
            + fraction_percent * 100000 + payload * 10 + mode)




def broadcast_state(now: number, force: number):
    global last_broadcast_ms
    if force == 0 and now - last_broadcast_ms < BROADCAST_MS:
        return
    last_broadcast_ms = now
    hal_radio_send(pack_state())




def drain_radio(now: number):
    global partner_de, partner_fraction, partner_speed_cm_s
    global partner_mode, partner_wait_token, partner_last_ms
    global partner_position_confidence, partner_state_streak
    global partner_ever_seen


    while True:
        message = hal_radio_recv()
        if message < 0:
            return
        if packet_sender(message) != partner_id:
            continue


        received_de = packet_de(message)
        received_fraction = packet_fraction(message)
        received_payload = packet_payload(message)
        received_mode = packet_mode(message)
        if received_de < 0 or received_de >= len(DE_HEAD):
            continue
        if received_fraction < 0 or received_fraction > 1:
            continue
        if received_mode < MODE_DRIVE or received_mode > MODE_CROSS:
            continue
        if received_payload < 0 or received_payload > 9999:
            continue


        received_speed_tenths = received_payload % 1000
        received_confidence_bucket = int(received_payload / 1000)
        if received_mode != MODE_WAIT:
            if received_speed_tenths > ODOM_MAX_SPEED_CM_S * 10:
                continue
            if received_confidence_bucket < 0:
                continue
            if received_confidence_bucket > 9:
                continue


        same_state = 0
        if received_mode == partner_mode and received_de == partner_de:
            same_state = 1
            if (received_mode == MODE_WAIT
                    and received_payload != partner_wait_token):
                same_state = 0
        if same_state == 1:
            partner_state_streak = partner_state_streak + 1
            if partner_state_streak > PARTNER_STATE_CONFIRM_PACKETS:
                partner_state_streak = PARTNER_STATE_CONFIRM_PACKETS
        else:
            partner_state_streak = 1


        partner_de = received_de
        partner_fraction = received_fraction
        partner_mode = received_mode
        if received_mode == MODE_WAIT:
            partner_wait_token = received_payload
            partner_position_confidence = 100
        else:
            partner_speed_cm_s = received_speed_tenths / 10
            partner_position_confidence = received_confidence_bucket * 10
        partner_last_ms = now
        partner_ever_seen = 1




def node_distance_cm(first_node: number, second_node: number):
    return NODE_DISTANCE_CM[first_node * 5 + second_node]




def believed_partner_distance_cm(now: number):
    # Distance is between the two tracked drive-axle positions along the
    # measured road network. Return a large sentinel if radio data is absent.
    if partner_ever_seen == 0:
        return 999
    if now - partner_last_ms > RADIO_STALE_MS:
        return 999


    my_fraction = edge_fraction()
    their_fraction = partner_fraction
    my_length = DE_LEN_CM[current_de]
    their_length = DE_LEN_CM[partner_de]
    best = 999


    # If both directed edges describe the same physical piece of road, use
    # the direct along-road separation as one candidate. Reverse-direction
    # fractions must be mirrored into this robot's edge orientation.
    if current_de == partner_de:
        best = abs(my_fraction - their_fraction) * my_length
    elif current_de == (partner_de ^ 1):
        mirrored_fraction = 1 - their_fraction
        best = abs(my_fraction - mirrored_fraction) * my_length


    my_to_tail = my_fraction * my_length
    my_to_head = (1 - my_fraction) * my_length
    their_to_tail = their_fraction * their_length
    their_to_head = (1 - their_fraction) * their_length


    candidate = (my_to_tail
                 + node_distance_cm(
                     DE_TAIL[current_de], DE_TAIL[partner_de])
                 + their_to_tail)
    if candidate < best:
        best = candidate
    candidate = (my_to_tail
                 + node_distance_cm(
                     DE_TAIL[current_de], DE_HEAD[partner_de])
                 + their_to_head)
    if candidate < best:
        best = candidate
    candidate = (my_to_head
                 + node_distance_cm(
                     DE_HEAD[current_de], DE_TAIL[partner_de])
                 + their_to_tail)
    if candidate < best:
        best = candidate
    candidate = (my_to_head
                 + node_distance_cm(
                     DE_HEAD[current_de], DE_HEAD[partner_de])
                 + their_to_head)
    if candidate < best:
        best = candidate
    return best




def update_proximity_tone(now: number):
    global proximity_tone_hz
    distance = believed_partner_distance_cm(now)
    desired_tone_hz = 0
    if distance <= PROXIMITY_URGENT_CM:
        desired_tone_hz = PROXIMITY_URGENT_TONE_HZ
    elif distance <= PROXIMITY_ALERT_CM:
        desired_tone_hz = PROXIMITY_TONE_HZ


    # ring_tone is nonblocking, so radio, line following, and intersection
    # arbitration continue normally while the alarm is audible.
    if desired_tone_hz != proximity_tone_hz:
        proximity_tone_hz = desired_tone_hz
        if proximity_tone_hz == 0:
            music.stop_all_sounds()
        else:
            music.ring_tone(proximity_tone_hz)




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
    theirs = outer_coordinate_cm(partner_de, partner_fraction)
    if mine < 0 or theirs < 0:
        return 999
    if now - partner_last_ms > RADIO_STALE_MS:
        return 999
    perimeter = (
        DE_LEN_CM[0] + DE_LEN_CM[2] + DE_LEN_CM[4] + DE_LEN_CM[6])
    gap = theirs - mine
    if gap < 0:
        gap = gap + perimeter
    if gap > perimeter / 2:
        return 999
    return gap




def gap_control_speed(now: number):
    # A single-robot test is allowed to patrol normally. Radio loss after a
    # partner has been seen reduces speed until packets return.
    if partner_ever_seen == 1 and now - partner_last_ms > RADIO_STALE_MS:
        return RADIO_FAILSAFE_SPEED
    if position_confidence < POSITION_CONFIDENCE_MIN:
        return RADIO_FAILSAFE_SPEED
    if (partner_ever_seen == 1
            and partner_position_confidence < POSITION_CONFIDENCE_MIN):
        return RADIO_FAILSAFE_SPEED


    gap = outer_gap_cm(now)
    if gap > GAP_ACTIVE_MAX_CM:
        return BASE_SPEED
    if gap <= GAP_STOP_CM:
        return 0
    if (partner_speed_cm_s <= 1
            and gap <= GAP_TARGET_CM + GAP_TOLERANCE_CM):
        return 0


    requested = BASE_SPEED + int(
        GAP_KP_PWM_PER_CM * (gap - GAP_TARGET_CM))
    requested = requested + int(
        GAP_SPEED_MATCH_PWM_PER_CM_S
        * (partner_speed_cm_s - measured_speed_cm_s))
    if requested > BASE_SPEED:
        requested = BASE_SPEED
    if requested < GAP_SLOW_SPEED:
        requested = GAP_SLOW_SPEED
    return requested




def right_of_way_hold(now: number):
    if waiting_since_ms < 0:
        return 0
    held = now - waiting_since_ms
    if held < STOP_TIME_MS:
        return 1
    if waiting_at_center == 0:
        return 0


    # Position or radio uncertainty is never permission to enter. A true solo
    # test may proceed, but once a partner has been heard this is fail-safe.
    if position_confidence < POSITION_CONFIDENCE_MIN:
        return 1
    if now - partner_last_ms > RADIO_STALE_MS:
        if partner_ever_seen == 0:
            return 0
        return 1
    if partner_mode == MODE_CROSS:
        return 1


    # A partner approaching or clearing the center is treated as occupying the
    # conflict zone even if a control-mode packet was missed.
    if DE_HEAD[partner_de] == NODE_CENTER and partner_fraction >= 0.50:
        if partner_mode != MODE_WAIT:
            return 1
    if DE_TAIL[partner_de] == NODE_CENTER and partner_fraction < 0.80:
        return 1
    if (partner_position_confidence < POSITION_CONFIDENCE_MIN
            and partner_mode != MODE_WAIT):
        return 1


    if partner_mode == MODE_WAIT and DE_HEAD[partner_de] == NODE_CENTER:
        if partner_state_streak < PARTNER_STATE_CONFIRM_PACKETS:
            return 1
        if partner_wait_token + ARRIVAL_TIE_TOKENS < waiting_token:
            return 1
        difference = partner_wait_token - waiting_token
        if difference < 0:
            difference = -difference
        if difference <= ARRIVAL_TIE_TOKENS and partner_id < my_id:
            return 1
    return 0




# ---- White-road follower --------------------------------------------------


def is_white(value: number):
    if value > WHITE_MIN:
        return 1
    return 0


def expected_curve_bias(line_values: List[number]):
    # -1 = guide left, +1 = guide right, 0 = ordinary proven follower.
    # These are the directed outer edges where physical_turn_for() already
    # expects a bend, not the diagonal that visually looks straight.
    remaining = DE_LEN_CM[current_de] - (position_cm - edge_start_cm)
    if remaining > CURVE_ASSIST_LEAD_CM:
        return 0
    if current_de == 2 or current_de == 6:
        if is_white(line_values[0]) == 1 or is_white(line_values[1]) == 1:
            return -1
    if current_de == 1 or current_de == 5:
        if is_white(line_values[4]) == 1 or is_white(line_values[3]) == 1:
            return 1
    return 0




def follow_white_road(left_raw: number, middle_raw: number,
                      right_raw: number, now: number,
                      requested_speed: number, curve_bias: number):
    global last_correction, both_blue_since


    drive_speed = requested_speed
    if drive_speed > BASE_SPEED:
        drive_speed = BASE_SPEED
    if drive_speed < POSTED_HALF_SPEED:
        drive_speed = POSTED_HALF_SPEED
    correction_speed = int(drive_speed / 3)
    search_speed = int(drive_speed * 3 / 4)


    left_white = is_white(left_raw)
    middle_white = is_white(middle_raw)
    right_white = is_white(right_raw)


    # The map and the outer sensor must both agree before this override runs.
    # That lets the car take the inward curve at the ambiguous loop merge
    # without changing normal line following anywhere else on the mat.
    if curve_bias < 0:
        both_blue_since = -1
        last_correction = -1
        hal_motors(-correction_speed, drive_speed)
        return
    if curve_bias > 0:
        both_blue_since = -1
        last_correction = 1
        hal_motors(drive_speed, -correction_speed)
        return


    # Normally M sees white while L1 and R1 see blue.
    if middle_white == 1:
        both_blue_since = -1
        hal_motors(drive_speed, drive_speed)
        return
    if left_white == 1:
        both_blue_since = -1
        last_correction = -1
        hal_motors(-correction_speed, drive_speed)
        return
    if right_white == 1:
        both_blue_since = -1
        last_correction = 1
        hal_motors(drive_speed, -correction_speed)
        return


    # All three sensors see blue. A short event is a blue grid mark crossing
    # the white route, so continue forward through it.
    if both_blue_since < 0:
        both_blue_since = now
    if now - both_blue_since <= BLUE_CROSS_MS:
        hal_motors(drive_speed, drive_speed)
        return


    # Blue lasting longer means the route was lost. Repeat the most recent
    # correction until one of the sensors finds white again.
    if last_correction < 0:
        hal_motors(-search_speed, search_speed)
    else:
        hal_motors(search_speed, -search_speed)




# ---- Stop-sign detector ---------------------------------------------------


def stop_sign_triggered(now: number):
    global next_husky_poll, red_seen_count, red_clear_count, sign_armed
    global slow_sign_seen_count, slow_sign_clear_count
    global slow_sign_armed, slow_until_ms


    if now < next_husky_poll:
        return 0
    next_husky_poll = now + HUSKY_POLL_MS


    # One I2C request supplies the result used for both learned colour IDs.
    huskylens.request()


    if hal_sign_visible(SLOW_SIGN_ID) == 1:
        slow_sign_clear_count = 0
        if slow_sign_armed == 1:
            slow_sign_seen_count = slow_sign_seen_count + 1
            if slow_sign_seen_count >= SLOW_SIGN_CONFIRM_FRAMES:
                slow_sign_seen_count = 0
                slow_sign_armed = 0
                slow_until_ms = now + SLOW_TIME_MS
    else:
        slow_sign_seen_count = 0
        if slow_sign_armed == 0:
            slow_sign_clear_count = slow_sign_clear_count + 1
            if slow_sign_clear_count >= SLOW_SIGN_CLEAR_FRAMES:
                slow_sign_clear_count = 0
                slow_sign_armed = 1


    if hal_sign_visible(RED_ID) == 1:
        red_clear_count = 0
        if sign_armed == 1:
            red_seen_count = red_seen_count + 1
            if red_seen_count >= RED_CONFIRM_FRAMES:
                red_seen_count = 0
                sign_armed = 0
                return 1
        return 0


    red_seen_count = 0
    if sign_armed == 0:
        red_clear_count = red_clear_count + 1
        if red_clear_count >= RED_CLEAR_FRAMES:
            red_clear_count = 0
            sign_armed = 1
    return 0




# ---- Program --------------------------------------------------------------


basic.show_string("M")
hal_init()
hal_stop()
pick_identity()


# Start together when both robots are present, but allow a one-robot line or
# turning test to begin automatically after SOLO_START_TIMEOUT_MS.
basic.show_string("R")
ready_since_ms = -1
ready_start_ms = input.running_time()
ready_done = 0
while ready_done == 0:
    ready_now_ms = input.running_time()
    drain_radio(ready_now_ms)
    broadcast_state(ready_now_ms, 0)
    if ready_now_ms - partner_last_ms <= RADIO_STALE_MS:
        if ready_since_ms < 0:
            ready_since_ms = ready_now_ms
        if ready_now_ms - ready_since_ms >= 1000:
            ready_done = 1
    if ready_now_ms - ready_start_ms >= SOLO_START_TIMEOUT_MS:
        ready_done = 1
    basic.pause(20)


basic.show_icon(IconNames.YES)
basic.pause(500)
basic.clear_screen()
last_odom_ms = input.running_time()
mission_start_ms = last_odom_ms
last_intersection_ms = last_odom_ms
last_intersection_cm = position_cm


while True:
    now_ms = input.running_time()
    update_odometry(now_ms)


    # Keep broadcasting CROSS until the complete body has cleared the center.
    if (crossing_center == 1 and center_exit_start_cm >= 0
            and DE_TAIL[current_de] == NODE_CENTER):
        if (position_cm - center_exit_start_cm >= CENTER_CLEAR_CM
                and now_ms - center_enter_ms >= CENTER_CLEAR_MIN_MS
                and exit_line_reacquired == 1):
            crossing_center = 0
            center_exit_start_cm = -1
            center_enter_ms = -1
            broadcast_state(now_ms, 1)


    drain_radio(now_ms)
    broadcast_state(now_ms, 0)
    update_proximity_tone(now_ms)


    if remote_paused == 1:
        hal_stop()
        if remote_pause_displayed == 0:
            led.plot(2, 2)
            remote_pause_displayed = 1
        basic.pause(10)
        continue
    if remote_pause_displayed == 1:
        basic.clear_screen()
        remote_pause_displayed = 0


    if (stop_sign_triggered(now_ms) == 1
            and pending_stop_at_ms < 0
            and waiting_since_ms < 0
            and now_ms >= stop_until_ms):
        pending_stop_at_ms = now_ms + STOP_APPROACH_DELAY_MS
        pending_stop_is_center = is_center_approach()


    # Keep line-following during the 500 ms red-sign approach. At a center
    # approach the resulting hold becomes the M5 right-of-way transaction.
    if pending_stop_at_ms >= 0 and now_ms >= pending_stop_at_ms:
        pending_stop_at_ms = -1
        if pending_stop_is_center == 1:
            waiting_since_ms = now_ms
            waiting_at_center = 1
            waiting_token = int(
                (waiting_since_ms - mission_start_ms) / ARRIVAL_TOKEN_MS)
            if waiting_token > 9999:
                waiting_token = 9999
            broadcast_state(now_ms, 1)
        else:
            stop_until_ms = now_ms + STOP_TIME_MS
        pending_stop_is_center = 0


    # Ordinary red signs stop for two seconds without blocking radio/camera.
    if now_ms < stop_until_ms:
        hal_stop()
        basic.pause(10)
        continue


    # A center stop holds for at least two seconds, then applies first-arrival
    # priority. Near-simultaneous arrivals use lower cop ID as the tie-break.
    if waiting_since_ms >= 0:
        hal_stop()
        if right_of_way_hold(now_ms) == 1:
            basic.pause(10)
            continue
        waiting_since_ms = -1
        waiting_at_center = 0
        center_permission_granted = 1
        crossing_center = 1
        broadcast_state(now_ms, 1)


    line_values = hal_read_line()


    at_intersection = is_intersection(line_values)
    if (crossing_center == 1
            and DE_TAIL[current_de] == NODE_CENTER):
        if (at_intersection == 0
                and is_white(line_values[2]) == 1):
            exit_line_streak = exit_line_streak + 1
            if exit_line_streak >= EXIT_LINE_CONFIRM_FRAMES:
                exit_line_reacquired = 1
        else:
            exit_line_streak = 0


    if at_intersection == 1:
        if (intersection_armed == 1
                and intersection_is_expected() == 1):
            intersection_streak = intersection_streak + 1
    else:
        intersection_streak = 0
        if (position_cm - last_intersection_cm >= MIN_JUNCTION_GAP_CM
                or now_ms - last_intersection_ms
                >= MIN_JUNCTION_REARM_MS):
            intersection_armed = 1


    if (intersection_armed == 1
            and intersection_streak >= INTERSECTION_CONFIRM_FRAMES):
        # A confirmed physical red sign owns its requested 500 ms approach.
        # Do not let the odometry/junction fallback stop it prematurely.
        if (is_center_approach() == 1
                and center_permission_granted == 0
                and pending_stop_at_ms >= 0):
            intersection_streak = 0
            requested_speed = gap_control_speed(now_ms)
            if (now_ms < slow_until_ms
                    and requested_speed > POSTED_HALF_SPEED):
                requested_speed = POSTED_HALF_SPEED
            if requested_speed <= 0:
                hal_stop()
            else:
                follow_white_road(
                    line_values[1], line_values[2], line_values[3],
                    now_ms, requested_speed,
                    expected_curve_bias(line_values))
            basic.pause(10)
            continue


        # Camera glare cannot authorize entering the center. If the physical
        # red sign was missed, the broad center junction itself is the fallback
        # stop line and still runs the same radio right-of-way transaction.
        if (is_center_approach() == 1
                and center_permission_granted == 0):
            intersection_streak = 0
            waiting_since_ms = now_ms
            waiting_at_center = 1
            waiting_token = int(
                (waiting_since_ms - mission_start_ms) / ARRIVAL_TOKEN_MS)
            if waiting_token > 9999:
                waiting_token = 9999
            hal_stop()
            broadcast_state(now_ms, 1)
            basic.pause(10)
            continue


        intersection_armed = 0
        intersection_streak = 0
        last_intersection_ms = now_ms
        last_intersection_cm = position_cm


        chosen_turn = choose_route_turn(current_de)
        next_de = TRANSITION_FLAT[current_de * 4 + chosen_turn]
        if DE_HEAD[current_de] == NODE_CENTER:
            crossing_center = 1
            broadcast_state(now_ms, 1)


        physical_turn = physical_turn_for(current_de, chosen_turn)
        turn_success = perform_intersection_turn(physical_turn)
        if turn_success == 1 and next_de >= 0:
            # This is the authoritative landmark correction.  Do it only
            # after the physical turn found the intended white exit, so the
            # radio state can never claim a road the robot did not acquire.
            snap_to_confirmed_junction()
            current_de = next_de
            edge_start_cm = position_cm
            # perform_intersection_turn already moved the axle onto the new
            # road. Preserve that measured exit distance instead of silently
            # placing the axle back at the junction after every turn.
            position_cm = position_cm + turn_exit_distance_cm
            if DE_TAIL[current_de] == NODE_CENTER:
                # The robot has acquired an exit from the centre.  It keeps
                # broadcasting CROSS until it is physically clear and the
                # white line is reacquired away from the junction.
                crossing_center = 1
                center_exit_start_cm = position_cm
                center_enter_ms = input.running_time()
                exit_line_reacquired = 0
                exit_line_streak = 0
        else:
            # Do not invent a new graph pose after a failed pivot.  Slow down
            # and keep the current edge state so the partner conservatively
            # treats this robot as uncertain rather than entering the centre.
            position_confidence = 0
            hal_stop()
            basic.show_icon(IconNames.NO)
            basic.pause(250)
            basic.clear_screen()
        center_permission_granted = 0
        last_odom_ms = input.running_time()
        broadcast_state(last_odom_ms, 1)
        basic.pause(10)
        continue


    requested_speed = gap_control_speed(now_ms)
    if now_ms < slow_until_ms and requested_speed > POSTED_HALF_SPEED:
        requested_speed = POSTED_HALF_SPEED
    if requested_speed <= 0:
        hal_stop()
    else:
        follow_white_road(
            line_values[1], line_values[2], line_values[3],
            now_ms, requested_speed,
            expected_curve_bias(line_values))


    basic.pause(10)
