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
# How long the follower will keep driving on its last course when all three
# sensors read not-white, before giving up and spinning in place to search.
# Raised from 260. At speed 72 that was only about 2.3 cm of gap tolerance, so
# any junction gap, blue box or crack wider than that put the robot into a
# search spin -- which is the one manoeuvre guaranteed to lose a line that was
# only a centimetre ahead. Driving straight across a gap is almost always
# better than rotating on it. 500 ms is about 4.4 cm.
BLUE_CROSS_MS = 500

# Sign behavior.
HUSKY_POLL_MS = 200
RED_ID = 1
GREEN_ID = 2
SIGN_CONFIRM_FRAMES = 2
SIGN_CLEAR_FRAMES = 4
STOP_TRIGGER_WIDTH_PX = 25
SPEED_TRIGGER_WIDTH_PX = 20
STOP_APPROACH_MS = 1000
# Every confirmed red-sign encounter during patrol stops for exactly 3 seconds.
STOP_HOLD_MS = 3000
SPEED_LIMIT_MS = 5000
BRAKE_WIDTH_PX = 35

# Bank acquisition.  The sensor bar is 5.5 cm ahead of the wheel axle.
BANK_SEARCH_SPEED = 60
BANK_SEARCH_MAX_MS = 6000
BANK_DARK_CONFIRM_FRAMES = 3
BANK_LINE_CONFIRM_FRAMES = 3
# At motor 60, about 0.75 seconds advances the axle by the measured 5.5 cm
# sensor-to-wheel offset after the sensor first reaches the road.
BANK_CENTER_MS = 750
BANK_PIVOT_SPEED = 66
# Both robbers turn out of the bank on this same pivot -- R1 right, R2 left.
# At the measured 13.5 ms per degree it was 1220 ms, about 90.4 degrees, and
# both were coming out fractionally short and starting their run already off
# the line. 1300 ms is about 96 degrees: slightly past square, which the
# follower can correct back, whereas short of square it leaves the line.
BANK_TURN_MS = 1300

# Special demonstration maneuvers.
CAPTURE_SOUND_MS = 3000
CAPTURE_TONE_HZ = 523
ESCAPE_TURN_MS = 900
ESCAPE_DRIVE_MS = 1800
ESCAPE_SPEED = 72
# Measured rate: 260 degrees / 2.6 seconds at motor 89. Scaled to motor 66,
# a 180-degree pivot is about 2430 ms.
UTURN_MS = 2430
UTURN_SPEED = 66
INTERSECTION_TURN_MS = 1220
# The LEFT intersection pivot alone, at the measured 13.5 ms per degree. C2's
# turn onto the eastbound south road was landing slightly under square, so this
# is about 7 degrees harder than the shared value above.
#
# This is safe to tune in isolation because ACTION_TURN_LEFT_90 is used exactly
# once in the whole demonstration -- C2 at the south fork. C2's origin pivot is
# a RIGHT turn and FACE_WEST has its own path, so neither is affected. Keep it
# under TURN_90_COMMAND_MS - INTERSECTION_CLEAR_MS (1800 - 450 = 1350) or the
# controller's block expires before the robot is clear of the old cross.
INTERSECTION_TURN_LEFT_MS = 1320
INTERSECTION_CLEAR_MS = 450
INTERSECTION_TURN_SPEED = 66
ON_TRACK_CONFIRM_FRAMES = 3
# Raised from 1200, then from 2000. A pivot at the ORIGIN happens inside the
# blue box of a four-way crossing, so the robot must drive all the way out of
# the box at ON_TRACK_GUIDE_SPEED before any line exists to reacquire. 1200 ms
# was not enough reach for that, and a robot that fails here stops permanently
# and never acknowledges, which also means its queue never advances.
#
# 2000 ms was still not enough for R2's bank exit, which is the longest reach of
# any of them: it pivots off the bank and has to cover the gap to the road
# before white appears. When that reacquire times out, run_bank_join() stops
# without ever confirming the line, the controller advances on its grace timer,
# and R2 starts its route from wherever it happened to stop -- not on the road.
# That is why R2 first appeared to do nothing after leaving the bank and then
# drove off the mat: it was never on the line to follow in the first place.
#
# This is a ceiling on a search, not a delay: a successful reacquire exits the
# moment the middle sensor confirms, so raising it cannot slow down a robot that
# is working. It only gives a struggling one more room. The cap is the
# controller's patience -- BANK_ACK_GRACE_MS allows 11 s total for a bank join,
# and 6000 search + 750 centre + 1300 pivot + 2500 here is 10.55 s.
ON_TRACK_REACQUIRE_MAX_MS = 2500
ON_TRACK_GUIDE_SPEED = 42
ON_TRACK_GUIDE_INNER_SPEED = 18

# Opening west-line acquisition. The 1220 ms pivot comes from the measured
# 260 degrees in 2.6 seconds at motor 89, scaled to motor 66:
# 90 / (260 / 2.6 * 66 / 89) = about 1215 ms.
#
# This handoff deliberately cannot steer opposite the commanded opening turn:
# C1 may go straight or left; C2 may go straight or right. That prevents a
# side-sensor glimpse of the other fork from producing a right-then-left C1.
FACE_WEST_MIN_REACQUIRE_MS = 350
FACE_WEST_MAX_REACQUIRE_MS = 1800
FACE_WEST_CONFIRM_FRAMES = 3
FACE_WEST_FORWARD_SPEED = 48
FACE_WEST_INNER_SPEED = 18
# Trim subtracted from C2's FACE_WEST pivot only, at 13.5 ms per degree.
# It is 0 because the pivot was never the problem: C2 kept overshooting even
# while this was removing 7.4 degrees from its turn. The rotation was being
# picked up BEFORE the pivot, by the line follower's search spin, which
# last_correction now handles per identity. Leave this at 0 unless the pivot
# itself is measurably wrong with the robot stationary and square.
FACE_WEST_C2_TRIM_MS = 0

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
special_line_confirm = 0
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
    global special_line_confirm, face_west_confirm
    global bank_confirm, bank_dark_confirm, bank_seen_dark, capture_until_ms
    command_action = action
    special_phase = 0
    special_started_ms = now
    special_done = 0
    special_line_confirm = 0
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
    global my_id, last_correction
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

    # Mirrored opening steering bias. follow_line no longer spins to search
    # under a plain FORWARD, so this no longer decides where a lost-line
    # rotation lands -- that whole failure mode is gone. It is kept mirrored so
    # the two cops stay handed the same way as their routes if the search ever
    # comes back: C1 turns counter-clockwise to reach west, C2 clockwise.
    if my_id == COP_NORTH:
        last_correction = 1
    elif my_id == COP_SOUTH:
        last_correction = -1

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

    # A commanded turn suppresses the OPPOSITE-side correction, exactly the way
    # run_face_west() has always worked. Without this, a LEFT command is undone
    # the instant the right sensor catches a road that continues straight
    # through a junction: the follower corrects right, the turn never develops,
    # and the robot leaves on the wrong branch. That is the whole reason a bias
    # could not pick C1's branch at the west node. Suppressing one side lets
    # ordinary line following take a junction, so no pivot is needed for it.
    steer_left_ok = 1
    steer_right_ok = 1
    if command_action == ACTION_LEFT:
        steer_right_ok = 0
    elif command_action == ACTION_RIGHT:
        steer_left_ok = 0

    if left_white == 1 and right_white == 1 and middle_white == 0:
        # Both outer sensors on white with a gap between them: the bar is
        # straddling a crossing, not drifting off a line. The left-hand test
        # below used to win this case outright and jerk the robot hard left no
        # matter what was commanded, which is one source of a cop turning
        # sharply for no visible reason. Hold the commanded course instead.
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

    if left_white == 1 and middle_white == 0 and steer_left_ok == 1:
        all_blue_since = -1
        last_correction = -1
        set_motors(-correction, speed)
        return
    if right_white == 1 and middle_white == 0 and steer_right_ok == 1:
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

    # Only the suppressed side still sees white. The robot is on a road, so this
    # is not a lost line -- it is the outside edge of the turn that was just
    # commanded. Hold the commanded arc and do NOT start the blue-gap clock,
    # which would otherwise time out into a search while white was visible the
    # whole time.
    if left_white == 1 or right_white == 1:
        all_blue_since = -1
        if command_action == ACTION_LEFT:
            last_correction = -1
            set_motors(turn_inner, speed)
        else:
            last_correction = 1
            set_motors(speed, turn_inner)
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

    # The line is gone for longer than a blue crossing. Only spin to search
    # when the route has actually commanded a branch. Under a plain FORWARD
    # there is no branch to find, so spinning cannot help: it only rotates the
    # robot off its heading before the next measured pivot. That is what put a
    # small pre-FACE_WEST rotation into C2 at the opening fork -- and because
    # the two cops searched in opposite directions, C1 reacquired white almost
    # at once while C2 kept turning away. Coasting straight instead keeps the
    # lost-line behavior identical for both cops.
    # This is a spin in place, and it must stay one. It was briefly softened to
    # a tight forward arc on the theory that a spin is too sharp -- but at every
    # junction where the road ENDS (the east end, the south intersection) this
    # spin IS the turn. Softening it cost C2 its right turn at the east end: it
    # under-turned, drifted onto the north branch, and looked like it had turned
    # left. The sharp cop turn that prompted the change was a hardcoded
    # turn_left_90() pivot, not this.
    if command_action == ACTION_LEFT:
        set_motors(-SEARCH_SPEED, SEARCH_SPEED)
    elif command_action == ACTION_RIGHT:
        set_motors(SEARCH_SPEED, -SEARCH_SPEED)
    else:
        set_motors(speed, speed)


def guide_forward_to_middle(allowed_direction: number):
    # Sensor-guided handoff used immediately after a measured pivot.
    # allowed_direction: -1 = left/straight, 0 = either, 1 = right/straight.
    # Wheels remain forward during correction so an old cross-line cannot make
    # the robot reverse its intended turn.
    global special_line_confirm
    values = read_three_white()
    left_white = values[0]
    middle_white = values[1]
    right_white = values[2]

    if middle_white == 1:
        special_line_confirm = special_line_confirm + 1
        set_motors(ON_TRACK_GUIDE_SPEED, ON_TRACK_GUIDE_SPEED)
    else:
        special_line_confirm = 0
        if (left_white == 1 and right_white == 0
                and allowed_direction <= 0):
            set_motors(ON_TRACK_GUIDE_INNER_SPEED, ON_TRACK_GUIDE_SPEED)
        elif (right_white == 1 and left_white == 0
                and allowed_direction >= 0):
            set_motors(ON_TRACK_GUIDE_SPEED, ON_TRACK_GUIDE_INNER_SPEED)
        else:
            set_motors(ON_TRACK_GUIDE_SPEED, ON_TRACK_GUIDE_SPEED)

    if special_line_confirm >= ON_TRACK_CONFIRM_FRAMES:
        return 1
    return 0


def run_bank_join(now: number, turn_right: number):
    global special_phase, special_started_ms, special_done
    global special_line_confirm
    global bank_confirm, bank_dark_confirm, bank_seen_dark
    values = read_three_white()
    white_count = values[0] + values[1] + values[2]

    if special_phase == 9:
        stop_motors()
        return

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
            special_phase = 9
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
            special_started_ms = now
            special_line_confirm = 0
        return

    if special_done == 1:
        # Hold the positively acquired line until the synchronized bank-launch
        # stage ends. Later travel is explicitly queued by the controller.
        stop_motors()
        return
    if now - special_started_ms >= ON_TRACK_REACQUIRE_MAX_MS:
        stop_motors()
        return
    if guide_forward_to_middle(0) == 1:
        special_done = 1
        return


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
    global special_done, last_correction, all_blue_since
    if special_done == 1:
        follow_line(now, BASE_SPEED)
        return
    elapsed = now - special_started_ms
    if elapsed < UTURN_MS:
        set_motors(UTURN_SPEED, -UTURN_SPEED)
        return
    if elapsed >= UTURN_MS + ON_TRACK_REACQUIRE_MAX_MS:
        stop_motors()
        return
    if guide_forward_to_middle(0) == 1:
        special_done = 1
        last_correction = 1
        all_blue_since = -1


def run_intersection_turn(now: number, turn_direction: number):
    global special_done, last_correction, all_blue_since
    if special_done == 1:
        follow_line(now, BASE_SPEED)
        return
    # A measured pivot chooses the requested branch. Immediately afterward,
    # the three line sensors guide the forward handoff and must confirm white.
    elapsed = now - special_started_ms
    pivot_ms = INTERSECTION_TURN_MS
    if turn_direction < 0:
        pivot_ms = INTERSECTION_TURN_LEFT_MS
    if elapsed < pivot_ms:
        if turn_direction < 0:
            set_motors(-INTERSECTION_TURN_SPEED, INTERSECTION_TURN_SPEED)
        else:
            set_motors(INTERSECTION_TURN_SPEED, -INTERSECTION_TURN_SPEED)
        return

    after_pivot_ms = elapsed - pivot_ms
    if after_pivot_ms >= ON_TRACK_REACQUIRE_MAX_MS:
        stop_motors()
        return

    line_confirmed = guide_forward_to_middle(0)
    if (after_pivot_ms >= INTERSECTION_CLEAR_MS
            and line_confirmed == 1):
        special_done = 1
        last_correction = turn_direction
        all_blue_since = -1


def run_face_west(now: number, turn_direction: number):
    global special_done, face_west_confirm, last_correction, all_blue_since
    elapsed = now - special_started_ms

    # Phase 1: one uninterrupted measured 90-degree pivot. For C1,
    # turn_direction is always -1 (left). No line reading can reverse it.
    # C2 (turn_direction > 0) was overshooting, so its pivot is trimmed.
    pivot_ms = INTERSECTION_TURN_MS
    if turn_direction > 0:
        pivot_ms = pivot_ms - FACE_WEST_C2_TRIM_MS

    if elapsed < pivot_ms:
        if turn_direction < 0:
            set_motors(-INTERSECTION_TURN_SPEED, INTERSECTION_TURN_SPEED)
        else:
            set_motors(INTERSECTION_TURN_SPEED, -INTERSECTION_TURN_SPEED)
        return

    # Once acknowledged, keep rolling gently forward until the controller
    # advances both cops together.
    if special_done == 1:
        set_motors(FACE_WEST_FORWARD_SPEED, FACE_WEST_FORWARD_SPEED)
        return

    # Phase 2: acquire the westbound branch without ever steering opposite the
    # opening turn. C1 ignores a right-only glimpse; C2 ignores a left-only
    # glimpse. Either robot may continue straight across a short blue gap.
    values = read_three_white()
    left_white = values[0]
    middle_white = values[1]
    right_white = values[2]

    if middle_white == 1:
        face_west_confirm = face_west_confirm + 1
        set_motors(FACE_WEST_FORWARD_SPEED, FACE_WEST_FORWARD_SPEED)
    else:
        face_west_confirm = 0
        if turn_direction < 0 and left_white == 1:
            # C1: gentle left correction only.
            set_motors(FACE_WEST_INNER_SPEED, FACE_WEST_FORWARD_SPEED)
        elif turn_direction > 0 and right_white == 1:
            # C2: gentle right correction only.
            set_motors(FACE_WEST_FORWARD_SPEED, FACE_WEST_INNER_SPEED)
        else:
            set_motors(FACE_WEST_FORWARD_SPEED, FACE_WEST_FORWARD_SPEED)

    reacquire_elapsed = elapsed - pivot_ms
    if (reacquire_elapsed >= FACE_WEST_MIN_REACQUIRE_MS
            and face_west_confirm >= FACE_WEST_CONFIRM_FRAMES):
        last_correction = turn_direction
        all_blue_since = -1
        special_done = 1
        return

    # A misplaced robot stops at the synchronization barrier instead of
    # driving blindly or acknowledging a line it never acquired.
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
