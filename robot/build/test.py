# ============================================================================
# Standalone cop patrol for Maqueen Plus V3 + micro:bit + HuskyLens.
#
# This is the recovered minimal working version. It only:
#   1. follows the bright WHITE road,
#   2. ignores short blue grid marks that cross the road,
#   3. stops for two seconds when HuskyLens sees learned red colour ID 1,
#   4. repeats forever.
#
# The thresholds and motor behaviour come from the known-good mat test:
#   blue/navy/light-blue <= 3333
#   white road          >  3333
#
# Put HuskyLens in I2C mode and teach the red stop sign as colour ID 1.
# ============================================================================

BASE_SPEED = 60
CORRECT_SPEED = 20

# This is the measured split supplied with the working mat program.
WHITE_MIN = 3333

# A blue grid mark is narrow. When all sensors briefly see blue, keep going
# straight through it instead of declaring the white road lost.
BLUE_CROSS_MS = 260

# If blue lasts longer, search in the direction where white was last seen.
SEARCH_SPEED = 45

STOP_TIME_MS = 2000
HUSKY_POLL_MS = 250
RED_CONFIRM_FRAMES = 2
RED_CLEAR_FRAMES = 4
RED_ID = 1

last_correction = 1
both_blue_since = -1
next_husky_poll = 0
red_seen_count = 0
red_clear_count = 0
sign_armed = 1


# ---- Hardware calls -------------------------------------------------------

def hal_init():
    maqueenPlusV2.i2c_init()
    basic.show_string("H")
    huskylens.init_i2c()
    huskylens.init_mode(protocolAlgorithm.ALGORITHM_COLOR_RECOGNITION)


def hal_read_line():
    values = []
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_L1))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_M))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_R1))
    return values


def hal_motors(left: number, right: number):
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
    maqueenPlusV2.control_motor_stop(maqueenPlusV2.MyEnumMotor.ALL_MOTOR)


def hal_red_visible():
    huskylens.request()
    if huskylens.is_appear(
            RED_ID,
            HUSKYLENSResultType_t.HUSKYLENS_RESULT_BLOCK):
        return 1
    return 0


# ---- White-road follower --------------------------------------------------

def is_white(value: number):
    if value > WHITE_MIN:
        return 1
    return 0


def follow_white_road(left_raw: number, middle_raw: number,
                      right_raw: number, now: number):
    global last_correction, both_blue_since

    left_white = is_white(left_raw)
    middle_white = is_white(middle_raw)
    right_white = is_white(right_raw)

    # Normally M sees white while L1 and R1 see blue.
    if middle_white == 1:
        both_blue_since = -1
        hal_motors(BASE_SPEED, BASE_SPEED)
        return

    # White moved under L1: correct left.
    if left_white == 1:
        both_blue_since = -1
        last_correction = -1
        hal_motors(-CORRECT_SPEED, BASE_SPEED)
        return

    # White moved under R1: correct right.
    if right_white == 1:
        both_blue_since = -1
        last_correction = 1
        hal_motors(BASE_SPEED, -CORRECT_SPEED)
        return

    # All three sensors see blue. A short event is a blue grid mark crossing
    # the white route, so continue forward through it.
    if both_blue_since < 0:
        both_blue_since = now
    if now - both_blue_since <= BLUE_CROSS_MS:
        hal_motors(BASE_SPEED, BASE_SPEED)
        return

    # Blue lasting longer means the route was lost. Repeat the most recent
    # correction until one of the sensors finds white again.
    if last_correction < 0:
        hal_motors(-SEARCH_SPEED, SEARCH_SPEED)
    else:
        hal_motors(SEARCH_SPEED, -SEARCH_SPEED)


# ---- Stop-sign detector ---------------------------------------------------

def stop_sign_triggered(now: number):
    global next_husky_poll, red_seen_count, red_clear_count, sign_armed

    if now < next_husky_poll:
        return 0
    next_husky_poll = now + HUSKY_POLL_MS

    if hal_red_visible() == 1:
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

hal_stop()
basic.show_string("M")
hal_init()
basic.show_icon(IconNames.YES)
basic.pause(500)
basic.clear_screen()

while True:
    now_ms = input.running_time()

    if stop_sign_triggered(now_ms) == 1:
        hal_stop()
        basic.show_string("S")
        basic.pause(STOP_TIME_MS)
        basic.clear_screen()
    else:
        line_values = hal_read_line()
        follow_white_road(
            line_values[0], line_values[1], line_values[2], now_ms)

    basic.pause(10)
