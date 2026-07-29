# ============================================================================
# Standalone cop patrol for Maqueen Plus V3 + micro:bit + HuskyLens.
#
# This keeps the recovered, physically verified line/sign code and adds:
#   1. follows the bright WHITE road,
#   2. ignores short blue grid marks that cross the road,
#   3. drives 500 ms, then stops two seconds for learned red colour ID 1,
#   4. tracks outer-loop position from measured wheel speed,
#   5. re-anchors position when it sees a broad white intersection,
#   6. exchanges sequenced position packets with one partner at 5 Hz,
#   7. regulates the following robot to a 35 +/- 5 cm radio-measured gap,
#   8. halves speed for five seconds after learned colour ID 2 is detected.
#
# The thresholds and motor behaviour come from the known-good mat test:
#   blue/navy/light-blue <= 3333
#   white road          >  3333
#
# Put HuskyLens in I2C mode and teach the red stop sign as colour ID 1.
# ============================================================================

BASE_SPEED = 60
CORRECT_SPEED = 20
GAP_SLOW_SPEED = 35
RADIO_FAILSAFE_SPEED = 40

# This is the measured split supplied with the working mat program.
WHITE_MIN = 3333

# A blue grid mark is narrow. When all sensors briefly see blue, keep going
# straight through it instead of declaring the white road lost.
BLUE_CROSS_MS = 260

# If blue lasts longer, search in the direction where white was last seen.
SEARCH_SPEED = 45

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
POSTED_HALF_SPEED = 30

# Two-robot radio. Both robots use this exact program and select UP/DN at boot.
RADIO_GROUP = 23
BROADCAST_MS = 200
RADIO_STALE_MS = 1000
RADIO_INBOX_MAX = 12
PACKET_TYPE_POSITION = 1

# Outer-loop model. The four measured quarters are currently equal. Position
# uses the center-intersection UP launch as virtual zero.
OUTER_SEGMENT_CM = 73.22
OUTER_PERIMETER_CM = 292.88

# Center-intersection start:
#   C1 / UP points away from the center toward the two upper buildings.
#   C2 / DN points away from the center toward the two lower buildings.
# They physically begin back-to-back on the center vertical white line.
#
# Their virtual coordinates start half a lap apart because they leave the
# intersection in opposite directions. This prevents the radio gap controller
# from falsely treating the two back-to-back robots as an immediate collision.
C1_START_POSITION_CM = 0
C2_START_POSITION_CM = OUTER_PERIMETER_CM / 2

# Position robustness. Wheel-rate integration supplies continuous position;
# a confirmed broad-white intersection can remove up to 18 cm of accumulated
# drift by snapping to the nearest quarter-lap landmark.
ODOM_POLL_MS = 100
ODOM_MAX_STEP_MS = 300
ODOM_MAX_SPEED_CM_S = 60
INTERSECTION_CONFIRM_FRAMES = 3
INTERSECTION_CLEAR_FRAMES = 3
INTERSECTION_REARM_MS = 1000
LANDMARK_SNAP_MAX_CM = 18

# M2 stated spacing: 35 +/- 5 cm. Hysteresis prevents NORMAL/SLOW chatter
# when quantised radio positions hover on one boundary.
GAP_TARGET_CM = 35
GAP_TOLERANCE_CM = 5
GAP_STOP_CM = 25
GAP_STOP_RELEASE_CM = 30
GAP_SLOW_ENTER_CM = 32
GAP_NORMAL_RESUME_CM = 38
GAP_ACTIVE_MAX_CM = 80
GAP_MODE_NORMAL = 0
GAP_MODE_SLOW = 1
GAP_MODE_STOP = 2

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

# Identity and local position.
my_id = 0
partner_id = 1
position_cm = C1_START_POSITION_CM
measured_speed_cm_s = 0
last_odom_ms = 0
next_odom_poll_ms = 0
last_left_command = 0
last_right_command = 0
lap_count = 0

# Intersection landmark state.
intersection_streak = 0
intersection_clear_streak = 0
intersection_armed = 1
last_intersection_ms = -10000

# Radio state. The receive callback only queues numbers; parsing happens in
# the main loop so the callback remains short and cannot interrupt steering.
radio_inbox = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
radio_inbox_n = 0
radio_sequence = 0
last_broadcast_ms = -10000
partner_position_cm = 0
partner_speed_cm_s = 0
partner_last_ms = -10000
partner_last_sequence = -1
gap_mode = GAP_MODE_NORMAL
pending_stop_at_ms = -1
stop_until_ms = 0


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
    values = []
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_L1))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_M))
    values.append(maqueenPlusV2.read_line_sensor_data(
        maqueenPlusV2.MyEnumLineSensor.SENSOR_R1))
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


# ---- Identity, odometry, and radio position -------------------------------

def pick_identity():
    global my_id, partner_id, position_cm
    candidate = 0
    basic.show_string("UP")
    while input.button_is_pressed(Button.B) == False:
        if input.button_is_pressed(Button.A):
            candidate = (candidate + 1) % 2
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
    if my_id == 0:
        position_cm = C1_START_POSITION_CM
    else:
        position_cm = C2_START_POSITION_CM


def update_odometry(now: number):
    global position_cm, measured_speed_cm_s
    global last_odom_ms, next_odom_poll_ms, lap_count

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
        return

    # One wheel reverses during a correction. Only the forward component of
    # measured wheel travel is distance along the road.
    forward_ratio = command_forward / command_total
    instant_speed = average_speed * forward_ratio
    if measured_speed_cm_s <= 0:
        measured_speed_cm_s = instant_speed
    else:
        measured_speed_cm_s = (
            measured_speed_cm_s * 0.6 + instant_speed * 0.4)

    position_cm = position_cm + instant_speed * elapsed_ms / 1000
    while position_cm >= OUTER_PERIMETER_CM:
        position_cm = position_cm - OUTER_PERIMETER_CM
        lap_count = lap_count + 1


def circular_position_error(a: number, b: number):
    difference = abs(a - b)
    if difference > OUTER_PERIMETER_CM / 2:
        difference = OUTER_PERIMETER_CM - difference
    return difference


def update_intersection_landmark(line_values: List[number], now: number):
    global position_cm, intersection_streak, intersection_clear_streak
    global intersection_armed, last_intersection_ms

    all_white = 0
    if (is_white(line_values[0]) == 1
            and is_white(line_values[1]) == 1
            and is_white(line_values[2]) == 1):
        all_white = 1

    if all_white == 1:
        intersection_clear_streak = 0
        if intersection_armed == 1:
            intersection_streak = intersection_streak + 1
    else:
        intersection_streak = 0
        intersection_clear_streak = intersection_clear_streak + 1
        if (intersection_clear_streak >= INTERSECTION_CLEAR_FRAMES
                and now - last_intersection_ms >= INTERSECTION_REARM_MS):
            intersection_armed = 1

    if (intersection_armed == 1
            and intersection_streak >= INTERSECTION_CONFIRM_FRAMES):
        intersection_armed = 0
        intersection_streak = 0
        last_intersection_ms = now

        # Avoid int(number) here. MakeCode can incorrectly translate this
        # particular rounding expression to TypeScript parseInt(number),
        # which causes a number/string type error.
        nearest_index = 0
        if position_cm >= OUTER_SEGMENT_CM * 0.5:
            nearest_index = 1
        if position_cm >= OUTER_SEGMENT_CM * 1.5:
            nearest_index = 2
        if position_cm >= OUTER_SEGMENT_CM * 2.5:
            nearest_index = 3
        if position_cm >= OUTER_SEGMENT_CM * 3.5:
            nearest_index = 4
        nearest_position = nearest_index * OUTER_SEGMENT_CM
        if nearest_position >= OUTER_PERIMETER_CM:
            nearest_position = 0
        if (circular_position_error(
                position_cm, nearest_position) <= LANDMARK_SNAP_MAX_CM):
            position_cm = nearest_position


def packet_type(message: number):
    return int(message / 1000000000) % 10


def packet_sender(message: number):
    return int(message / 100000000) % 10


def packet_sequence(message: number):
    return int(message / 1000000) % 100


def packet_segment(message: number):
    return int(message / 100000) % 10


def packet_fraction(message: number):
    return int(message / 1000) % 100


def packet_speed_tenths(message: number):
    return message % 1000


def pack_position():
    segment = int(position_cm / OUTER_SEGMENT_CM)
    if segment < 0:
        segment = 0
    if segment > 3:
        segment = 3
    segment_start = segment * OUTER_SEGMENT_CM
    fraction = int(
        (position_cm - segment_start) / OUTER_SEGMENT_CM * 99)
    if fraction < 0:
        fraction = 0
    if fraction > 99:
        fraction = 99
    speed_tenths = int(measured_speed_cm_s * 10)
    if speed_tenths < 0:
        speed_tenths = 0
    if speed_tenths > 999:
        speed_tenths = 999

    return (PACKET_TYPE_POSITION * 1000000000
            + my_id * 100000000
            + radio_sequence * 1000000
            + segment * 100000
            + fraction * 1000
            + speed_tenths)


def broadcast_position(now: number, force: number):
    global last_broadcast_ms, radio_sequence
    if force == 0 and now - last_broadcast_ms < BROADCAST_MS:
        return
    last_broadcast_ms = now
    hal_radio_send(pack_position())
    radio_sequence = (radio_sequence + 1) % 100


def sequence_is_new(sequence: number):
    if partner_last_sequence < 0:
        return 1
    difference = (sequence - partner_last_sequence + 100) % 100
    if difference > 0 and difference <= 50:
        return 1
    return 0


def drain_radio(now: number):
    global partner_position_cm, partner_speed_cm_s
    global partner_last_ms, partner_last_sequence

    while True:
        message = hal_radio_recv()
        if message < 0:
            return
        if packet_type(message) != PACKET_TYPE_POSITION:
            continue
        if packet_sender(message) != partner_id:
            continue

        sequence = packet_sequence(message)
        if sequence_is_new(sequence) == 0:
            continue
        segment = packet_segment(message)
        fraction = packet_fraction(message)
        speed_tenths = packet_speed_tenths(message)
        if segment < 0 or segment > 3:
            continue
        if fraction < 0 or fraction > 99:
            continue
        if speed_tenths < 0 or speed_tenths > 999:
            continue

        partner_last_sequence = sequence
        partner_position_cm = (
            segment * OUTER_SEGMENT_CM
            + fraction / 99 * OUTER_SEGMENT_CM)
        partner_speed_cm_s = speed_tenths / 10
        partner_last_ms = now


def forward_gap_cm(now: number):
    if now - partner_last_ms > RADIO_STALE_MS:
        return -1
    gap = partner_position_cm - position_cm
    while gap < 0:
        gap = gap + OUTER_PERIMETER_CM
    if gap > GAP_ACTIVE_MAX_CM:
        return 999
    return gap


def gap_control_speed(now: number):
    global gap_mode
    gap = forward_gap_cm(now)

    # Missing position data cannot authorize full speed. Both robots slowing
    # together preserves their approximate spacing until radio recovers.
    if gap < 0:
        return RADIO_FAILSAFE_SPEED

    # The partner is behind or far around the loop: this robot is the leader.
    if gap > GAP_ACTIVE_MAX_CM:
        gap_mode = GAP_MODE_NORMAL
        return BASE_SPEED

    if gap_mode == GAP_MODE_STOP:
        if gap >= GAP_STOP_RELEASE_CM:
            gap_mode = GAP_MODE_SLOW
    elif gap_mode == GAP_MODE_SLOW:
        if gap <= GAP_STOP_CM:
            gap_mode = GAP_MODE_STOP
        elif gap >= GAP_NORMAL_RESUME_CM:
            gap_mode = GAP_MODE_NORMAL
    else:
        if gap <= GAP_STOP_CM:
            gap_mode = GAP_MODE_STOP
        elif gap < GAP_SLOW_ENTER_CM:
            gap_mode = GAP_MODE_SLOW

    if gap_mode == GAP_MODE_STOP:
        return 0
    if gap_mode == GAP_MODE_SLOW:
        return GAP_SLOW_SPEED
    return BASE_SPEED


# ---- White-road follower --------------------------------------------------

def is_white(value: number):
    if value > WHITE_MIN:
        return 1
    return 0


def follow_white_road(left_raw: number, middle_raw: number,
                      right_raw: number, now: number,
                      requested_speed: number):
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

    # Normally M sees white while L1 and R1 see blue.
    if middle_white == 1:
        both_blue_since = -1
        hal_motors(drive_speed, drive_speed)
        return

    # White moved under L1: correct left.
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

hal_stop()
basic.show_string("M")
hal_init()
pick_identity()

# Both robots repeatedly advertise their selected start pose. They begin only
# after receiving the partner continuously for one second, preventing one unit
# from gaining a setup-time head start. If both display R forever, they were
# accidentally assigned the same identity or their radio groups do not match.
basic.show_string("R")
ready_since_ms = -1
while ready_since_ms < 0 or (
        input.running_time() - ready_since_ms < 1000):
    ready_now_ms = input.running_time()
    drain_radio(ready_now_ms)
    broadcast_position(ready_now_ms, 0)
    if ready_now_ms - partner_last_ms <= RADIO_STALE_MS:
        if ready_since_ms < 0:
            ready_since_ms = ready_now_ms
    else:
        ready_since_ms = -1
    basic.pause(20)

basic.show_icon(IconNames.YES)
basic.pause(500)
basic.clear_screen()
last_odom_ms = input.running_time()

while True:
    now_ms = input.running_time()
    update_odometry(now_ms)
    drain_radio(now_ms)
    broadcast_position(now_ms, 0)

    if (stop_sign_triggered(now_ms) == 1
            and pending_stop_at_ms < 0
            and now_ms >= stop_until_ms):
        pending_stop_at_ms = now_ms + STOP_APPROACH_DELAY_MS

    # Keep line-following during the 500 ms approach, then begin the hold.
    if pending_stop_at_ms >= 0 and now_ms >= pending_stop_at_ms:
        pending_stop_at_ms = -1
        stop_until_ms = now_ms + STOP_TIME_MS

    # Non-blocking stop: line motion halts, but odometry and 5 Hz radio remain
    # alive throughout the two-second sign hold.
    if now_ms < stop_until_ms:
        hal_stop()
        basic.pause(10)
        continue

    line_values = hal_read_line()
    update_intersection_landmark(line_values, now_ms)
    requested_speed = gap_control_speed(now_ms)
    if now_ms < slow_until_ms and requested_speed > POSTED_HALF_SPEED:
        requested_speed = POSTED_HALF_SPEED
    if requested_speed <= 0:
        hal_stop()
    else:
        follow_white_road(
            line_values[0], line_values[1], line_values[2],
            now_ms, requested_speed)

    basic.pause(10)
