# ============================================================================
# Four-robot hard-coded Pursuit City vehicle program.
#
# Flash this SAME file onto all four Maqueen Plus V2 robots.  At boot, press A
# to cycle through C1, C2, R1, R2 and press B to confirm.
#
# Required MakeCode extensions:
#   https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#   https://github.com/DFRobot/pxt-DFRobot_HuskyLens
#
# HuskyLens Color Recognition:
#   ID 1 = red stop sign
#   ID 2 = green speed-limit sign
# ============================================================================

RADIO_GROUP = 37

COP_NORTH = 0
COP_SOUTH = 1
ROBBER_WEST = 2
ROBBER_EAST = 3

# Laptop -> robot: COMMAND_BASE + target * 100 + action.
COMMAND_BASE = 1600000000
ACTION_FORWARD = 1
ACTION_LEFT = 2
ACTION_RIGHT = 3
ACTION_STOP = 4
ACTION_BANK_WEST = 5
ACTION_BANK_EAST = 6
ACTION_CAPTURE = 7
ACTION_ESCAPE_STRAIGHT = 8
ACTION_ESCAPE_LEFT = 9
ACTION_ESCAPE_RIGHT = 10
ACTION_UTURN = 11
ACTION_SLOW = 12
ACTION_RESET_ODOM = 13
ACTION_SIGNS_ON = 14
ACTION_SIGNS_OFF = 15
ACTION_TURN_LEFT_90 = 16
ACTION_TURN_RIGHT_90 = 17
ACTION_FACE_WEST = 18
COMMAND_TIMEOUT_MS = 700

# Robot -> laptop status packet:
# STATUS_BASE + id*10,000,000 + action*100,000 + state*10,000
#             + done*1,000 + odometer_tenths
STATUS_BASE = 100000000
STATUS_ID_FACTOR = 10000000
STATUS_ACTION_FACTOR = 100000
STATUS_STATE_FACTOR = 10000
STATUS_DONE_FACTOR = 1000
STATUS_BROADCAST_MS = 220

STATE_STOPPED = 0
STATE_DRIVE = 1
STATE_SIGN_STOP = 2
STATE_SLOW = 3
STATE_SPECIAL = 4

# The previously proven three-sensor white-line follower.
WHITE_MIN = 3333
BASE_SPEED = 72
SLOW_SPEED = 42
POSTED_SPEED = 36
SEARCH_SPEED = 54
BLUE_CROSS_MS = 260

# Sign behavior.
HUSKY_POLL_MS = 200
RED_ID = 1
GREEN_ID = 2
SIGN_CONFIRM_FRAMES = 2
SIGN_CLEAR_FRAMES = 4
STOP_TRIGGER_WIDTH_PX = 25
SPEED_TRIGGER_WIDTH_PX = 20
STOP_APPROACH_MS = 500
STOP_HOLD_MS = 2000
SPEED_LIMIT_MS = 5000
BRAKE_WIDTH_PX = 35

# Bank acquisition.  The sensor bar is 5.5 cm ahead of the wheel axle.
BANK_SEARCH_SPEED = 60
BANK_SEARCH_MAX_MS = 6000
BANK_DARK_CONFIRM_FRAMES = 3
BANK_LINE_CONFIRM_FRAMES = 3
BANK_CENTER_MS = 650
BANK_PIVOT_SPEED = 66
BANK_TURN_MS = 1150

# Special demonstration maneuvers.
CAPTURE_SOUND_MS = 3000
CAPTURE_TONE_HZ = 523
ESCAPE_TURN_MS = 900
ESCAPE_DRIVE_MS = 1800
ESCAPE_SPEED = 72
UTURN_MS = 1800
UTURN_SPEED = 66
INTERSECTION_TURN_MS = 1220
INTERSECTION_CLEAR_MS = 450
INTERSECTION_TURN_SPEED = 66
INTERSECTION_CLEAR_SPEED = 60

# The opening west turn has its own guarded handoff. It pivots exactly once,
# then moves forward and gently centers on the new westbound white line. Normal
# lost-line search is not allowed to reverse this turn before M sees white.
FACE_WEST_MIN_REACQUIRE_MS = 350
FACE_WEST_MAX_REACQUIRE_MS = 1800
FACE_WEST_CONFIRM_FRAMES = 3
FACE_WEST_FORWARD_SPEED = 48
FACE_WEST_INNER_SPEED = 18

# Encoder odometer.  It is diagnostic only; line sensors and the hard-coded
# checkpoints are the route authority.
ODOM_POLL_MS = 100
ODOM_MAX_STEP_MS = 300
ODOM_MAX_SPEED_CM_S = 60

my_id = 0
command_action = ACTION_STOP
last_command_ms = -10000
last_left_command = 0
last_right_command = 0
last_correction = 1
all_blue_since = -1

odometer_cm = 0
last_odom_ms = 0
next_odom_ms = 0
measured_speed_cm_s = 0

signs_enabled = 1
next_husky_ms = 0
red_seen = 0
red_clear = 0
red_armed = 1
green_seen = 0
green_clear = 0
green_armed = 1
red_width_px = 0
pending_stop_ms = -1
stop_until_ms = 0
slow_until_ms = 0

special_phase = 0
special_started_ms = 0
special_done = 0
face_west_confirm = 0
bank_confirm = 0
bank_dark_confirm = 0
bank_seen_dark = 0
capture_until_ms = 0
last_status_ms = -10000


def is_target_command(value: number):
    if value >= COMMAND_BASE and value < COMMAND_BASE + 500:
        return 1
    return 0


def clear_sign_state():
    global red_seen, red_clear, red_armed, green_seen, green_clear
    global green_armed, red_width_px, pending_stop_ms, stop_until_ms
    global slow_until_ms
    red_seen = 0
    red_clear = 0
    red_armed = 1
    green_seen = 0
    green_clear = 0
    green_armed = 1
    red_width_px = 0
    pending_stop_ms = -1
    stop_until_ms = 0
    slow_until_ms = 0


def begin_action(action: number, now: number):
    global command_action, special_phase, special_started_ms, special_done
    global face_west_confirm
    global bank_confirm, bank_dark_confirm, bank_seen_dark, capture_until_ms
    command_action = action
    special_phase = 0
    special_started_ms = now
    special_done = 0
    face_west_confirm = 0
    bank_confirm = 0
    bank_dark_confirm = 0
    bank_seen_dark = 0
    capture_until_ms = 0
    if action == ACTION_CAPTURE:
        capture_until_ms = now + CAPTURE_SOUND_MS
        music.ring_tone(CAPTURE_TONE_HZ)


def on_received_number(received_number: number):
    global last_command_ms, odometer_cm, signs_enabled
    if is_target_command(received_number) == 0:
        return
    packed = received_number - COMMAND_BASE
    target = int(packed / 100)
    action = packed % 100
    if target != my_id:
        return

    now = input.running_time()
    if action == ACTION_RESET_ODOM:
        odometer_cm = 0
        return
    if action == ACTION_SIGNS_ON:
        signs_enabled = 1
        return
    if action == ACTION_SIGNS_OFF:
        signs_enabled = 0
        clear_sign_state()
        return

    last_command_ms = now
    if action != command_action:
        begin_action(action, now)


radio.on_received_number(on_received_number)


def show_candidate(candidate: number):
    if candidate == COP_NORTH:
        basic.show_string("C1")
    elif candidate == COP_SOUTH:
        basic.show_string("C2")
    elif candidate == ROBBER_WEST:
        basic.show_string("R1")
    else:
        basic.show_string("R2")


def choose_identity():
    global my_id
    candidate = 0
    show_candidate(candidate)
    while input.button_is_pressed(Button.B) == False:
        if input.button_is_pressed(Button.A):
            candidate = (candidate + 1) % 4
            show_candidate(candidate)
            while input.button_is_pressed(Button.A):
                basic.pause(10)
        basic.pause(20)
    while input.button_is_pressed(Button.B):
        basic.pause(10)
    my_id = candidate
    # Visible confirmation before any camera initialization can delay startup.
    show_candidate(my_id)
    basic.show_icon(IconNames.YES)
    basic.pause(700)


def is_white(value: number):
    if value > WHITE_MIN:
        return 1
    return 0


def set_motors(left: number, right: number):
    global last_left_command, last_right_command
    last_left_command = left
    last_right_command = right

    left_direction = maqueenPlusV2.MyEnumDir.FORWARD
    left_speed = left
    if left_speed < 0:
        left_direction = maqueenPlusV2.MyEnumDir.BACKWARD
        left_speed = -left_speed

    right_direction = maqueenPlusV2.MyEnumDir.FORWARD
    right_speed = right
    if right_speed < 0:
        right_direction = maqueenPlusV2.MyEnumDir.BACKWARD
        right_speed = -right_speed

    maqueenPlusV2.control_motor(
        maqueenPlusV2.MyEnumMotor.LEFT_MOTOR,
        left_direction,
        left_speed)
    maqueenPlusV2.control_motor(
        maqueenPlusV2.MyEnumMotor.RIGHT_MOTOR,
        right_direction,
        right_speed)


def stop_motors():
    global last_left_command, last_right_command
    last_left_command = 0
    last_right_command = 0
    maqueenPlusV2.control_motor_stop(
        maqueenPlusV2.MyEnumMotor.ALL_MOTOR)


def update_odometry(now: number):
    global last_odom_ms, next_odom_ms, odometer_cm, measured_speed_cm_s
    if last_odom_ms == 0:
        last_odom_ms = now
        next_odom_ms = now
        return
    if now < next_odom_ms:
        return
    elapsed_ms = now - last_odom_ms
    last_odom_ms = now
    next_odom_ms = now + ODOM_POLL_MS
    if elapsed_ms > ODOM_MAX_STEP_MS:
        elapsed_ms = ODOM_MAX_STEP_MS
    if last_left_command <= 0 or last_right_command <= 0:
        measured_speed_cm_s = 0
        return
    left_speed = maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.LEFT)
    right_speed = maqueenPlusV2.read_real_time_speed(
        maqueenPlusV2.DirectionType2.RIGHT)
    average_speed = (abs(left_speed) + abs(right_speed)) / 2
    if average_speed > ODOM_MAX_SPEED_CM_S:
        return
    measured_speed_cm_s = average_speed
    odometer_cm = odometer_cm + average_speed * elapsed_ms / 1000


def poll_signs(now: number):
    global next_husky_ms, red_seen, red_clear, red_armed, red_width_px
    global green_seen, green_clear, green_armed
    global pending_stop_ms, slow_until_ms
    if signs_enabled == 0 or my_id >= ROBBER_WEST:
        return
    if now < next_husky_ms:
        return
    next_husky_ms = now + HUSKY_POLL_MS
    huskylens.request()

    if huskylens.is_appear(
            RED_ID, HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        red_clear = 0
        red_seen = red_seen + 1
        red_width_px = huskylens.reade_box(RED_ID, Content1.WIDTH)
        if (red_armed == 1
                and red_seen >= SIGN_CONFIRM_FRAMES
                and red_width_px >= STOP_TRIGGER_WIDTH_PX):
            red_armed = 0
            pending_stop_ms = now + STOP_APPROACH_MS
    else:
        red_seen = 0
        red_width_px = 0
        if red_armed == 0:
            red_clear = red_clear + 1
            if red_clear >= SIGN_CLEAR_FRAMES:
                red_clear = 0
                red_armed = 1

    if huskylens.is_appear(
            GREEN_ID, HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        green_clear = 0
        green_seen = green_seen + 1
        green_width_px = huskylens.reade_box(GREEN_ID, Content1.WIDTH)
        if (green_armed == 1
                and green_seen >= SIGN_CONFIRM_FRAMES
                and green_width_px >= SPEED_TRIGGER_WIDTH_PX):
            green_armed = 0
            slow_until_ms = now + SPEED_LIMIT_MS
    else:
        green_seen = 0
        if green_armed == 0:
            green_clear = green_clear + 1
            if green_clear >= SIGN_CLEAR_FRAMES:
                green_clear = 0
                green_armed = 1


def requested_speed(now: number):
    speed = BASE_SPEED
    if command_action == ACTION_SLOW:
        speed = SLOW_SPEED
    if red_width_px >= BRAKE_WIDTH_PX and speed > SLOW_SPEED:
        speed = SLOW_SPEED
    if now < slow_until_ms and speed > POSTED_SPEED:
        speed = POSTED_SPEED
    return speed


def read_three_white():
    values = [0, 0, 0]
    values[0] = is_white(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_L1))
    values[1] = is_white(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_M))
    values[2] = is_white(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_R1))
    return values


def follow_line(now: number, speed: number):
    global last_correction, all_blue_since
    values = read_three_white()
    left_white = values[0]
    middle_white = values[1]
    right_white = values[2]
    correction = int(speed / 3)
    turn_inner = int(speed * 4 / 9)

    if left_white == 1 and middle_white == 0:
        all_blue_since = -1
        last_correction = -1
        set_motors(-correction, speed)
        return
    if right_white == 1 and middle_white == 0:
        all_blue_since = -1
        last_correction = 1
        set_motors(speed, -correction)
        return

    if middle_white == 1:
        all_blue_since = -1
        if command_action == ACTION_LEFT:
            last_correction = -1
            set_motors(turn_inner, speed)
        elif command_action == ACTION_RIGHT:
            last_correction = 1
            set_motors(speed, turn_inner)
        else:
            set_motors(speed, speed)
        return

    if all_blue_since < 0:
        all_blue_since = now
    if now - all_blue_since <= BLUE_CROSS_MS:
        if command_action == ACTION_LEFT:
            set_motors(turn_inner, speed)
        elif command_action == ACTION_RIGHT:
            set_motors(speed, turn_inner)
        else:
            set_motors(speed, speed)
        return

    search_direction = last_correction
    if command_action == ACTION_LEFT:
        search_direction = -1
    elif command_action == ACTION_RIGHT:
        search_direction = 1
    if search_direction < 0:
        set_motors(-SEARCH_SPEED, SEARCH_SPEED)
    else:
        set_motors(SEARCH_SPEED, -SEARCH_SPEED)


def run_bank_join(now: number, turn_right: number):
    global special_phase, special_started_ms, special_done
    global bank_confirm, bank_dark_confirm, bank_seen_dark
    values = read_three_white()
    white_count = values[0] + values[1] + values[2]

    if special_phase == 0:
        set_motors(BANK_SEARCH_SPEED, BANK_SEARCH_SPEED)

        # The robber begins on a yellow building, which is also bright to the
        # line sensors.  It must leave that yellow surface and see dark blue
        # before a later bright reading is accepted as the actual white road.
        if white_count == 0:
            bank_dark_confirm = bank_dark_confirm + 1
            if bank_dark_confirm >= BANK_DARK_CONFIRM_FRAMES:
                bank_seen_dark = 1
        elif bank_seen_dark == 1:
            if values[1] == 1 or white_count >= 2:
                bank_confirm = bank_confirm + 1
            else:
                bank_confirm = 0

        if bank_seen_dark == 1 and bank_confirm >= BANK_LINE_CONFIRM_FRAMES:
            special_phase = 1
            special_started_ms = now
        elif now - special_started_ms >= BANK_SEARCH_MAX_MS:
            stop_motors()
            special_done = 1
        return

    if special_phase == 1:
        set_motors(BANK_SEARCH_SPEED, BANK_SEARCH_SPEED)
        if now - special_started_ms >= BANK_CENTER_MS:
            special_phase = 2
            special_started_ms = now
        return

    if special_phase == 2:
        if turn_right == 1:
            set_motors(BANK_PIVOT_SPEED, -BANK_PIVOT_SPEED)
        else:
            set_motors(-BANK_PIVOT_SPEED, BANK_PIVOT_SPEED)
        if now - special_started_ms >= BANK_TURN_MS:
            special_phase = 3
            special_done = 1
        return

    follow_line(now, BASE_SPEED)


def run_escape(now: number, turn_direction: number):
    global special_phase, special_started_ms, special_done
    if special_phase == 0 and turn_direction != 0:
        if turn_direction < 0:
            set_motors(-BANK_PIVOT_SPEED, BANK_PIVOT_SPEED)
        else:
            set_motors(BANK_PIVOT_SPEED, -BANK_PIVOT_SPEED)
        if now - special_started_ms >= ESCAPE_TURN_MS:
            special_phase = 1
            special_started_ms = now
        return
    if special_phase == 0:
        special_phase = 1
        special_started_ms = now
    if special_phase == 1:
        set_motors(ESCAPE_SPEED, ESCAPE_SPEED)
        if now - special_started_ms >= ESCAPE_DRIVE_MS:
            special_phase = 2
            special_done = 1
            stop_motors()
        return
    stop_motors()


def run_uturn(now: number):
    global special_done
    if special_done == 1:
        follow_line(now, BASE_SPEED)
        return
    set_motors(UTURN_SPEED, -UTURN_SPEED)
    if now - special_started_ms >= UTURN_MS:
        special_done = 1
        follow_line(now, BASE_SPEED)


def run_intersection_turn(now: number, turn_direction: number):
    global special_done, last_correction, all_blue_since
    if special_done == 1:
        follow_line(now, BASE_SPEED)
        return
    # This maneuver deliberately overrides normal line correction. A weak
    # steering bias can be pulled straight by the old line; a measured pivot
    # cannot. Once 90 degrees is complete, the proven follower takes over.
    elapsed = now - special_started_ms
    if elapsed < INTERSECTION_TURN_MS:
        if turn_direction < 0:
            set_motors(-INTERSECTION_TURN_SPEED, INTERSECTION_TURN_SPEED)
        else:
            set_motors(INTERSECTION_TURN_SPEED, -INTERSECTION_TURN_SPEED)
        return

    # Drive fully off the old cross before normal correction can see its
    # perpendicular branch and steer the robot back toward the old heading.
    if elapsed < INTERSECTION_TURN_MS + INTERSECTION_CLEAR_MS:
        set_motors(INTERSECTION_CLEAR_SPEED, INTERSECTION_CLEAR_SPEED)
        return

    if special_done == 0:
        special_done = 1
        last_correction = turn_direction
        all_blue_since = now - BLUE_CROSS_MS - 1
    follow_line(now, BASE_SPEED)


def run_face_west(now: number, turn_direction: number):
    global special_done, face_west_confirm, last_correction, all_blue_since
    elapsed = now - special_started_ms

    # Phase 1: one uninterrupted measured 90-degree pivot. Nothing in the line
    # follower can change direction during this part.
    if elapsed < INTERSECTION_TURN_MS:
        if turn_direction < 0:
            set_motors(-INTERSECTION_TURN_SPEED, INTERSECTION_TURN_SPEED)
        else:
            set_motors(INTERSECTION_TURN_SPEED, -INTERSECTION_TURN_SPEED)
        return

    # Phase 2: move onto the westbound branch. When a side sensor sees white,
    # use forward-only steering toward it; never counter-pivot or turn around.
    values = read_three_white()
    left_white = values[0]
    middle_white = values[1]
    right_white = values[2]

    if middle_white == 1:
        face_west_confirm = face_west_confirm + 1
        set_motors(FACE_WEST_FORWARD_SPEED, FACE_WEST_FORWARD_SPEED)
    else:
        face_west_confirm = 0
        if left_white == 1 and right_white == 0:
            set_motors(FACE_WEST_INNER_SPEED, FACE_WEST_FORWARD_SPEED)
        elif right_white == 1 and left_white == 0:
            set_motors(FACE_WEST_FORWARD_SPEED, FACE_WEST_INNER_SPEED)
        else:
            # A short blue gap is handled by continuing forward, as requested.
            set_motors(FACE_WEST_FORWARD_SPEED, FACE_WEST_FORWARD_SPEED)

    reacquire_elapsed = elapsed - INTERSECTION_TURN_MS
    if (reacquire_elapsed >= FACE_WEST_MIN_REACQUIRE_MS
            and face_west_confirm >= FACE_WEST_CONFIRM_FRAMES):
        last_correction = turn_direction
        all_blue_since = -1
        special_done = 1
        return

    # Do not drive blindly forever if the mat or starting placement is wrong.
    # Remain at the stage barrier without acknowledging: the controller must
    # never start the loop unless this cop's middle sensor actually found white.
    if reacquire_elapsed >= FACE_WEST_MAX_REACQUIRE_MS:
        stop_motors()


def current_state(now: number):
    if now < stop_until_ms:
        return STATE_SIGN_STOP
    if command_action == ACTION_CAPTURE:
        return STATE_SPECIAL
    if (command_action == ACTION_BANK_WEST
            or command_action == ACTION_BANK_EAST
            or command_action == ACTION_ESCAPE_STRAIGHT
            or command_action == ACTION_ESCAPE_LEFT
            or command_action == ACTION_ESCAPE_RIGHT
            or command_action == ACTION_UTURN
            or command_action == ACTION_TURN_LEFT_90
            or command_action == ACTION_TURN_RIGHT_90
            or command_action == ACTION_FACE_WEST):
        return STATE_SPECIAL
    if command_action == ACTION_STOP:
        return STATE_STOPPED
    if now - last_command_ms > COMMAND_TIMEOUT_MS:
        return STATE_STOPPED
    if (command_action == ACTION_SLOW
            or now < slow_until_ms
            or red_width_px >= BRAKE_WIDTH_PX):
        return STATE_SLOW
    return STATE_DRIVE


def broadcast_status(now: number):
    global last_status_ms
    # A small identity-dependent period keeps four simultaneous transmitters
    # from repeatedly colliding in the same radio time slot.
    if now - last_status_ms < STATUS_BROADCAST_MS + my_id * 17:
        return
    last_status_ms = now
    odometer_tenths = int(odometer_cm * 10)
    if odometer_tenths < 0:
        odometer_tenths = 0
    if odometer_tenths > 999:
        odometer_tenths = 999
    message = (STATUS_BASE
               + my_id * STATUS_ID_FACTOR
               + command_action * STATUS_ACTION_FACTOR
               + current_state(now) * STATUS_STATE_FACTOR
               + special_done * STATUS_DONE_FACTOR
               + odometer_tenths)
    radio.send_number(message)


def on_forever():
    global pending_stop_ms, stop_until_ms, special_done
    now = input.running_time()
    update_odometry(now)
    poll_signs(now)
    broadcast_status(now)

    if pending_stop_ms >= 0 and now >= pending_stop_ms:
        pending_stop_ms = -1
        stop_until_ms = now + STOP_HOLD_MS
    if now < stop_until_ms:
        stop_motors()
        return
    if now - last_command_ms > COMMAND_TIMEOUT_MS:
        music.stop_all_sounds()
        stop_motors()
        return

    if command_action == ACTION_STOP:
        music.stop_all_sounds()
        stop_motors()
    elif command_action == ACTION_BANK_WEST:
        run_bank_join(now, 1)
    elif command_action == ACTION_BANK_EAST:
        run_bank_join(now, 0)
    elif command_action == ACTION_CAPTURE:
        stop_motors()
        if capture_until_ms > 0 and now >= capture_until_ms:
            music.stop_all_sounds()
            special_done = 1
    elif command_action == ACTION_ESCAPE_STRAIGHT:
        music.stop_all_sounds()
        run_escape(now, 0)
    elif command_action == ACTION_ESCAPE_LEFT:
        music.stop_all_sounds()
        run_escape(now, -1)
    elif command_action == ACTION_ESCAPE_RIGHT:
        music.stop_all_sounds()
        run_escape(now, 1)
    elif command_action == ACTION_UTURN:
        run_uturn(now)
    elif command_action == ACTION_TURN_LEFT_90:
        run_intersection_turn(now, -1)
    elif command_action == ACTION_TURN_RIGHT_90:
        run_intersection_turn(now, 1)
    elif command_action == ACTION_FACE_WEST:
        if my_id == COP_NORTH:
            run_face_west(now, -1)
        else:
            run_face_west(now, 1)
    else:
        speed = requested_speed(now)
        follow_line(now, speed)


maqueenPlusV2.i2c_init()
radio.set_group(RADIO_GROUP)
radio.set_transmit_power(7)
stop_motors()
choose_identity()
# Only cops need physical sign recognition.  This lets both robbers boot and
# select an identity even when they have no HuskyLens connected.
if my_id < ROBBER_WEST:
    huskylens.init_i2c()
    huskylens.init_mode(protocolAlgorithm.ALGORITHM_COLOR_RECOGNITION)
basic.show_icon(IconNames.YES)
basic.forever(on_forever)
