# ============================================================================
# Two-cop hard-coded patrol robot.
#
# Flash this same file onto BOTH Maqueen robots. At boot choose UP or DN:
#   UP = A-state 0, starts at (0, +3 cm), facing north.
#   DN = A-state 1, starts at (0, -3 cm), facing south.
# Press B to confirm. The laptop micro:bit runs the route and traffic phases.
#
# Required MakeCode extensions:
#   https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20
#   https://github.com/DFRobot/pxt-DFRobot_HuskyLens
#
# HuskyLens Color Recognition training:
#   ID 1 = red STOP sign
#   ID 2 = green SPEED sign
# ============================================================================

RADIO_GROUP = 37

# Laptop -> robot target commands. These are deliberately outside the robot
# status packet range. A command is COMMAND_BASE + target * 10 + action.
COMMAND_BASE = 1600000000
ACTION_FORWARD = 1
ACTION_LEFT = 2
ACTION_RIGHT = 3
ACTION_STOP = 4
ACTION_FORMATION_ON = 5
ACTION_FORMATION_OFF = 6
ACTION_RESET_ODOM = 7
COMMAND_TIMEOUT_MS = 650

# Robot -> robot status packet fields:
# sender(1) | state(1) | odometer_tenths(7) | marker(1)
STATUS_DRIVE = 1
STATUS_STOPPED = 2
STATUS_SLOW = 3
STATUS_BROADCAST_MS = 200

# Proven white-line follower calibration.
WHITE_MIN = 3333
BASE_SPEED = 72
POSTED_SPEED = 36
FORMATION_SLOW_SPEED = 42
CORRECTION_SPEED = 24
TURN_INNER_SPEED = 32
BLUE_CROSS_MS = 260
SEARCH_SPEED = 54

# Corner signs are sensed by HuskyLens, then handled autonomously.
HUSKY_POLL_MS = 200
RED_ID = 1
GREEN_ID = 2
SIGN_CONFIRM_FRAMES = 2
SIGN_CLEAR_FRAMES = 4
STOP_APPROACH_MS = 500
STOP_HOLD_MS = 2000
SPEED_LIMIT_MS = 5000
BRAKE_WIDTH_PX = 35

# M2 radio gap controller. DN is the follower after the laptop enables
# formation. Tune DN_START_DELAY_STEPS in laptop.py so this reads 35 cm.
GAP_TARGET_CM = 35
GAP_TOLERANCE_CM = 5
GAP_STOP_CM = 25
GAP_VALID_MAX_CM = 150
PARTNER_STALE_MS = 1200

# Odometer integrates the Maqueen V2 real-time wheel-speed blocks.
ODOM_POLL_MS = 100
ODOM_MAX_STEP_MS = 300
ODOM_MAX_SPEED_CM_S = 60

my_id = 0
partner_id = 1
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

formation_enabled = 0
partner_odometer_cm = 0
partner_state = STATUS_STOPPED
partner_last_ms = -10000
partner_seen = 0
last_status_ms = -10000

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


def is_target_command(value: number):
    if value >= COMMAND_BASE and value < COMMAND_BASE + 100:
        return 1
    return 0


def on_received_number(received_number: number):
    global command_action, last_command_ms, formation_enabled
    global odometer_cm, partner_odometer_cm, partner_state
    global partner_last_ms, partner_seen

    if is_target_command(received_number) == 1:
        target = int((received_number - COMMAND_BASE) / 10)
        action = received_number % 10
        if target != my_id:
            return
        if action == ACTION_FORMATION_ON:
            formation_enabled = 1
        elif action == ACTION_FORMATION_OFF:
            formation_enabled = 0
        elif action == ACTION_RESET_ODOM:
            odometer_cm = 0
        elif (action == ACTION_FORWARD
                or action == ACTION_LEFT
                or action == ACTION_RIGHT
                or action == ACTION_STOP):
            command_action = action
            last_command_ms = input.running_time()
        return

    # Status messages from the other robot never reach COMMAND_BASE.
    sender = int(received_number / 1000000000) % 10
    if sender != partner_id:
        return
    received_state = int(received_number / 100000000) % 10
    if (received_state < STATUS_DRIVE
            or received_state > STATUS_SLOW):
        return
    odometer_tenths = int(received_number / 10) % 10000000
    partner_odometer_cm = odometer_tenths / 10
    partner_state = received_state
    partner_last_ms = input.running_time()
    partner_seen = 1


radio.on_received_number(on_received_number)


def choose_identity():
    global my_id, partner_id
    candidate = 0
    basic.show_string("U")
    while input.button_is_pressed(Button.B) == False:
        if input.button_is_pressed(Button.A):
            candidate = (candidate + 1) % 2
            if candidate == 0:
                basic.show_string("U")
            else:
                basic.show_string("D")
            while input.button_is_pressed(Button.A):
                basic.pause(10)
        basic.pause(20)
    while input.button_is_pressed(Button.B):
        basic.pause(10)
    my_id = candidate
    partner_id = 1 - my_id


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
    if now < next_husky_ms:
        return
    next_husky_ms = now + HUSKY_POLL_MS
    huskylens.request()

    if huskylens.is_appear(
            RED_ID, HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        red_clear = 0
        red_seen = red_seen + 1
        red_width_px = huskylens.reade_box(RED_ID, Content1.WIDTH)
        if red_armed == 1 and red_seen >= SIGN_CONFIRM_FRAMES:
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
        if green_armed == 1 and green_seen >= SIGN_CONFIRM_FRAMES:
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
    # Red signs have a two-stage brake before the actual stop.
    if red_width_px >= BRAKE_WIDTH_PX and speed > FORMATION_SLOW_SPEED:
        speed = FORMATION_SLOW_SPEED
    if now < slow_until_ms and speed > POSTED_SPEED:
        speed = POSTED_SPEED

    # M2: DN follows UP after the controller has deliberately put both cars
    # onto the same outer route. Radio odometry regulates the measured gap.
    if (my_id == 1 and formation_enabled == 1
            and partner_seen == 1
            and now - partner_last_ms <= PARTNER_STALE_MS):
        gap_cm = partner_odometer_cm - odometer_cm
        if gap_cm >= 0 and gap_cm <= GAP_VALID_MAX_CM:
            if gap_cm <= GAP_STOP_CM:
                return 0
            if gap_cm < GAP_TARGET_CM - GAP_TOLERANCE_CM:
                if speed > FORMATION_SLOW_SPEED:
                    speed = FORMATION_SLOW_SPEED
            elif gap_cm <= GAP_TARGET_CM + GAP_TOLERANCE_CM:
                if speed > 54:
                    speed = 54
    return speed


def follow_line(now: number, speed: number):
    global last_correction, all_blue_since
    left_raw = maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_L1)
    middle_raw = maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_M)
    right_raw = maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_R1)

    left_white = is_white(left_raw)
    middle_white = is_white(middle_raw)
    right_white = is_white(right_raw)
    correction = int(speed / 3)
    turn_inner = int(speed * 4 / 9)

    # Physical line corrections always take precedence over an operator bias.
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


def current_status(now: number):
    if (command_action == ACTION_STOP
            or now - last_command_ms > COMMAND_TIMEOUT_MS
            or now < stop_until_ms):
        return STATUS_STOPPED
    if now < slow_until_ms:
        return STATUS_SLOW
    return STATUS_DRIVE


def broadcast_status(now: number):
    global last_status_ms
    if now - last_status_ms < STATUS_BROADCAST_MS:
        return
    last_status_ms = now
    odometer_tenths = int(odometer_cm * 10)
    if odometer_tenths < 0:
        odometer_tenths = 0
    if odometer_tenths > 9999999:
        odometer_tenths = 9999999
    message = (my_id * 1000000000
               + current_status(now) * 100000000
               + odometer_tenths * 10 + 1)
    radio.send_number(message)


def on_forever():
    global pending_stop_ms, stop_until_ms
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
    if (command_action == ACTION_STOP
            or now - last_command_ms > COMMAND_TIMEOUT_MS):
        stop_motors()
        return
    speed = requested_speed(now)
    if speed <= 0:
        stop_motors()
        return
    follow_line(now, speed)


maqueenPlusV2.i2c_init()
radio.set_group(RADIO_GROUP)
radio.set_transmit_power(7)
huskylens.init_i2c()
huskylens.init_mode(protocolAlgorithm.ALGORITHM_COLOR_RECOGNITION)
stop_motors()
choose_identity()
basic.clear_screen()
basic.forever(on_forever)
