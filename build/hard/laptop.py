# ============================================================================
# Two-cop deterministic M1-M5 patrol demonstration sender.
#
# Flash this onto the plain micro:bit connected to the laptop. Edit only the
# timing constants or calibrated_lap() if the physical mat needs adjustment.
# The two Maqueen robots keep hard/robot.py flashed permanently.
#
# A: start the full demonstration
# B: emergency stop both cops
# ============================================================================

RADIO_GROUP = 37
COMMAND_BASE = 1600000000

UP = 0
DN = 1
ACTION_FORWARD = 1
ACTION_LEFT = 2
ACTION_RIGHT = 3
ACTION_STOP = 4
ACTION_FORMATION_ON = 5
ACTION_FORMATION_OFF = 6
ACTION_RESET_ODOM = 7

# Calibrated manual building blocks from the successful one-cop route.
FORWARD_STEP_MS = 500
TURN_STEP_MS = 180
STOP_STEP_MS = 500
SEND_EVERY_MS = 100

# DN begins later so UP reaches the same clockwise outer route first. Tune
# this one value on the mat until DN settles about 35 cm behind UP.
DN_START_DELAY_STEPS = 24
FORMATION_AFTER_MS = 14000
FORMATION_REPEAT_MS = 1200

# M5 center transaction: both wait, UP clears the conflict zone, then DN.
CENTER_STOP_MS = 2200
CENTER_TURN_MS = 900
CENTER_EXIT_MS = 1800
CENTER_CLEAR_MS = 400

# MakeCode cannot infer the type of an empty list.  These numeric placeholder
# entries make each queue a number[]; the scheduler always starts at index 1.
up_actions = [ACTION_STOP]
up_durations = [0]
down_actions = [ACTION_STOP]
down_durations = [0]
up_index = 1
down_index = 1
up_step_started_ms = 0
down_step_started_ms = 0
route_running = 0
cancel_requested = 0
formation_sent = 0
formation_started_ms = -1


def command_message(target: number, action: number):
    return COMMAND_BASE + target * 10 + action


def send_target(target: number, action: number):
    radio.send_number(command_message(target, action))


def send_pair(up_action: number, down_action: number):
    send_target(UP, up_action)
    send_target(DN, down_action)


def add_step(target: number, action: number, duration_ms: number):
    if target == UP:
        up_actions.append(action)
        up_durations.append(duration_ms)
    else:
        down_actions.append(action)
        down_durations.append(duration_ms)


# ---- The four reusable hard-code functions --------------------------------

def moving_forward(target: number):
    add_step(target, ACTION_FORWARD, FORWARD_STEP_MS)


def turning_left(target: number):
    add_step(target, ACTION_LEFT, TURN_STEP_MS)


def turning_right(target: number):
    add_step(target, ACTION_RIGHT, TURN_STEP_MS)


def stopping(target: number):
    add_step(target, ACTION_STOP, STOP_STEP_MS)


def repeat_forward(target: number, count: number):
    index = 0
    while index < count:
        moving_forward(target)
        index = index + 1


def repeat_left(target: number, count: number):
    index = 0
    while index < count:
        turning_left(target)
        index = index + 1


def repeat_right(target: number, count: number):
    index = 0
    while index < count:
        turning_right(target)
        index = index + 1


def repeat_stop(target: number, count: number):
    index = 0
    while index < count:
        stopping(target)
        index = index + 1


def calibrated_lap(target: number):
    # This is the successful physical sequence supplied for a cop starting at
    # (0, +3). DN is a 180-degree rotation, so it uses the same local calls.
    repeat_forward(target, 2)
    turning_left(target)
    moving_forward(target)
    turning_right(target)
    repeat_forward(target, 2)
    turning_left(target)
    moving_forward(target)
    turning_right(target)

    # The initial two-second hold is a stable checkpoint before the outer lap.
    repeat_stop(target, 4)
    repeat_right(target, 5)
    repeat_forward(target, 10)

    # Eight measured rounded-corner sections around the outer yellow ring.
    section = 0
    while section < 8:
        repeat_right(target, 2)
        repeat_forward(target, 2)
        section = section + 1

    repeat_forward(target, 4)
    # This final stop is the center-approach stop line before M5.
    repeat_stop(target, 4)
    repeat_forward(target, 6)


def build_routes():
    # This is called once at startup.  Keep the numeric placeholder at index 0
    # so MakeCode continues to know these are number arrays.
    calibrated_lap(UP)
    # DN waits while UP reaches the common clockwise outer route, then follows
    # the same measured route and demonstrates radio gap keeping.
    repeat_stop(DN, DN_START_DELAY_STEPS)
    calibrated_lap(DN)


def action_at(target: number, now: number):
    global up_index, down_index, up_step_started_ms, down_step_started_ms
    if target == UP:
        while (up_index < len(up_actions)
                and now - up_step_started_ms >= up_durations[up_index]):
            up_step_started_ms = up_step_started_ms + up_durations[up_index]
            up_index = up_index + 1
        if up_index >= len(up_actions):
            return ACTION_STOP
        return up_actions[up_index]

    while (down_index < len(down_actions)
            and now - down_step_started_ms >= down_durations[down_index]):
        down_step_started_ms = (
            down_step_started_ms + down_durations[down_index])
        down_index = down_index + 1
    if down_index >= len(down_actions):
        return ACTION_STOP
    return down_actions[down_index]


def routes_finished():
    if up_index < len(up_actions):
        return 0
    if down_index < len(down_actions):
        return 0
    return 1


def send_pair_for(up_action: number, down_action: number, duration_ms: number):
    started_ms = input.running_time()
    while (input.running_time() - started_ms < duration_ms
            and cancel_requested == 0):
        send_pair(up_action, down_action)
        basic.pause(SEND_EVERY_MS)


def center_transaction():
    # M5: both cars are stopped at the center approach. UP owns the first
    # arrival/tie-break, crosses and clears; DN then gets the same transaction.
    send_pair_for(ACTION_STOP, ACTION_STOP, CENTER_STOP_MS)
    send_pair_for(ACTION_RIGHT, ACTION_STOP, CENTER_TURN_MS)
    send_pair_for(ACTION_FORWARD, ACTION_STOP, CENTER_EXIT_MS)
    send_pair_for(ACTION_STOP, ACTION_STOP, CENTER_CLEAR_MS)
    send_pair_for(ACTION_STOP, ACTION_RIGHT, CENTER_TURN_MS)
    send_pair_for(ACTION_STOP, ACTION_FORWARD, CENTER_EXIT_MS)
    send_pair_for(ACTION_STOP, ACTION_STOP, STOP_STEP_MS)


def run_demo():
    global route_running, cancel_requested, up_index, down_index
    global up_step_started_ms, down_step_started_ms
    global formation_sent, formation_started_ms
    if route_running == 1:
        return

    route_running = 1
    cancel_requested = 0
    formation_sent = 0
    started_ms = input.running_time()
    up_step_started_ms = started_ms
    down_step_started_ms = started_ms
    up_index = 1
    down_index = 1
    send_target(UP, ACTION_RESET_ODOM)
    send_target(DN, ACTION_RESET_ODOM)

    while routes_finished() == 0 and cancel_requested == 0:
        now = input.running_time()
        send_pair(action_at(UP, now), action_at(DN, now))

        # Enable M2 once both paths have converged onto the outer loop. The
        # robot firmware uses radio odometry to slow/stop DN behind UP.
        if now - started_ms >= FORMATION_AFTER_MS:
            if formation_sent == 0:
                formation_sent = 1
                formation_started_ms = now
            if now - formation_started_ms <= FORMATION_REPEAT_MS:
                send_target(UP, ACTION_FORMATION_ON)
                send_target(DN, ACTION_FORMATION_ON)
        basic.pause(SEND_EVERY_MS)

    if cancel_requested == 0:
        center_transaction()
    send_pair(ACTION_STOP, ACTION_STOP)
    route_running = 0


def emergency_stop():
    global cancel_requested
    cancel_requested = 1
    count = 0
    while count < 6:
        send_pair(ACTION_STOP, ACTION_STOP)
        basic.pause(30)
        count = count + 1


build_routes()
radio.set_group(RADIO_GROUP)
radio.set_transmit_power(7)
input.on_button_pressed(Button.A, run_demo)
input.on_button_pressed(Button.B, emergency_stop)
basic.show_string("A")
