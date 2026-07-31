# ============================================================================
# Four-robot hard-coded Pursuit City demonstration controller.
#
# Flash onto the plain micro:bit connected to the laptop.
# A = run the complete demonstration
# B = emergency-stop all four robots
#
# No Maqueen or HuskyLens extension is needed on this micro:bit.
# ============================================================================

RADIO_GROUP = 37

COP_NORTH = 0
COP_SOUTH = 1
ROBBER_WEST = 2
ROBBER_EAST = 3
N_ROBOTS = 4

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

STATUS_BASE = 100000000
STATUS_ID_FACTOR = 10000000
STATUS_ACTION_FACTOR = 100000
STATUS_STATE_FACTOR = 10000
STATUS_DONE_FACTOR = 1000
STATE_STOPPED = 0
STATE_DRIVE = 1
STATE_SIGN_STOP = 2
STATE_SLOW = 3
STATE_SPECIAL = 4

SEND_EVERY_MS = 100
INTER_PACKET_MS = 8
ROBOT_STALE_MS = 1200
# Do not begin a four-robot choreographed route until all four distinct
# identities have confirmed that they are radio-online.
STARTUP_WAIT_MS = 6000
SPECIAL_ACK_GRACE_MS = 2000

# Proven movement blocks from the successful one-cop physical route.
FORWARD_STEP_MS = 500
TURN_STEP_MS = 180
STOP_STEP_MS = 500

# Measured-map route building blocks.  These are deliberately grouped here so
# a physical trial changes a count, not the radio or safety logic.
CENTER_SPOKE_STEPS = 7
LONG_SECTION_STEPS = 8
SHORT_SECTION_STEPS = 3
CURVE_BIAS_STEPS = 2
WEST_TO_CENTER_STEPS = 6

BANK_JOIN_MS = 8000
PATROL_YIELD_MS = 2200
CENTER_POSITION_MS = 350
# 1220 ms pivot plus 450 ms driving clear of the old cross, with margin for
# radio scheduling. The robot acknowledges completion before this advances.
TURN_90_COMMAND_MS = 1800
# The west-turn action acknowledges only after each cop's middle sensor has
# reacquired white. This is the minimum scheduler time; the special-action
# acknowledgement can extend it automatically when a cop needs longer.
FACE_WEST_COMMAND_MS = 1400
CAPTURE_MS = 3000
ESCAPE_MS = 2200
UTURN_COMMAND_MS = 1900
CENTER_WAIT_MS = 1200
FINAL_HOLD_MS = 1000

# The four MakeCode number-array queues.  Index 0 is a typed placeholder.
c1_actions = [ACTION_STOP]
c1_durations = [0]
c2_actions = [ACTION_STOP]
c2_durations = [0]
r1_actions = [ACTION_STOP]
r1_durations = [0]
r2_actions = [ACTION_STOP]
r2_durations = [0]

heard_ms = [-10000, -10000, -10000, -10000]
heard_action = [ACTION_STOP, ACTION_STOP, ACTION_STOP, ACTION_STOP]
heard_state = [STATE_STOPPED, STATE_STOPPED, STATE_STOPPED, STATE_STOPPED]
heard_done = [0, 0, 0, 0]
heard_odom_tenths = [0, 0, 0, 0]

route_running = 0
cancel_requested = 0


def command_message(target: number, action: number):
    return COMMAND_BASE + target * 100 + action


def send_target(target: number, action: number):
    radio.send_number(command_message(target, action))


def send_four(c1_action: number, c2_action: number,
              r1_action: number, r2_action: number):
    send_target(COP_NORTH, c1_action)
    basic.pause(INTER_PACKET_MS)
    send_target(COP_SOUTH, c2_action)
    basic.pause(INTER_PACKET_MS)
    send_target(ROBBER_WEST, r1_action)
    basic.pause(INTER_PACKET_MS)
    send_target(ROBBER_EAST, r2_action)


def send_all(action: number):
    send_four(action, action, action, action)


def on_received_number(received_number: number):
    if (received_number < STATUS_BASE
            or received_number >= STATUS_BASE + N_ROBOTS * STATUS_ID_FACTOR):
        return
    packed = received_number - STATUS_BASE
    sender = int(packed / STATUS_ID_FACTOR)
    if sender < 0 or sender >= N_ROBOTS:
        return
    fields = packed - sender * STATUS_ID_FACTOR
    action = int(fields / STATUS_ACTION_FACTOR)
    state = int(fields / STATUS_STATE_FACTOR) % 10
    done = int(fields / STATUS_DONE_FACTOR) % 10
    odometer_tenths = fields % STATUS_DONE_FACTOR
    heard_ms[sender] = input.running_time()
    heard_action[sender] = action
    heard_state[sender] = state
    heard_done[sender] = done
    heard_odom_tenths[sender] = odometer_tenths


radio.on_received_number(on_received_number)


def reset_routes():
    global c1_actions, c1_durations, c2_actions, c2_durations
    global r1_actions, r1_durations, r2_actions, r2_durations
    c1_actions = [ACTION_STOP]
    c1_durations = [0]
    c2_actions = [ACTION_STOP]
    c2_durations = [0]
    r1_actions = [ACTION_STOP]
    r1_durations = [0]
    r2_actions = [ACTION_STOP]
    r2_durations = [0]


def add_step(target: number, action: number, duration_ms: number):
    if target == COP_NORTH:
        c1_actions.append(action)
        c1_durations.append(duration_ms)
    elif target == COP_SOUTH:
        c2_actions.append(action)
        c2_durations.append(duration_ms)
    elif target == ROBBER_WEST:
        r1_actions.append(action)
        r1_durations.append(duration_ms)
    else:
        r2_actions.append(action)
        r2_durations.append(duration_ms)


# ---- Reusable movement calls ----------------------------------------------

def moving_forward(target: number):
    add_step(target, ACTION_FORWARD, FORWARD_STEP_MS)


def turning_left(target: number):
    add_step(target, ACTION_LEFT, TURN_STEP_MS)


def turning_right(target: number):
    add_step(target, ACTION_RIGHT, TURN_STEP_MS)


def turn_left_90(target: number):
    add_step(target, ACTION_TURN_LEFT_90, TURN_90_COMMAND_MS)


def turn_right_90(target: number):
    add_step(target, ACTION_TURN_RIGHT_90, TURN_90_COMMAND_MS)


def face_west(target: number):
    # The SAME command is sent to both cops. Robot identity selects the local
    # turn: C1 turns left from north; C2 turns right from south.
    add_step(target, ACTION_FACE_WEST, FACE_WEST_COMMAND_MS)


def stopping(target: number):
    add_step(target, ACTION_STOP, STOP_STEP_MS)


def repeat_action(target: number, action: number,
                  duration_ms: number, count: number):
    index = 0
    while index < count:
        add_step(target, action, duration_ms)
        index = index + 1


def repeat_forward(target: number, count: number):
    repeat_action(target, ACTION_FORWARD, FORWARD_STEP_MS, count)


def repeat_left(target: number, count: number):
    repeat_action(target, ACTION_LEFT, TURN_STEP_MS, count)


def repeat_right(target: number, count: number):
    repeat_action(target, ACTION_RIGHT, TURN_STEP_MS, count)


def repeat_stop(target: number, count: number):
    repeat_action(target, ACTION_STOP, STOP_STEP_MS, count)


def curve_right(target: number):
    repeat_right(target, CURVE_BIAS_STEPS)
    repeat_forward(target, 2)


def curve_left(target: number):
    repeat_left(target, CURVE_BIAS_STEPS)
    repeat_forward(target, 2)


def pad_stop(target: number, duration_ms: number):
    add_step(target, ACTION_STOP, duration_ms)


# ---- Route definitions -----------------------------------------------------

def cop_drive_to_end(target: number):
    # No steering command is queued before this completes. C1 travels north
    # and C2 travels south from their center start positions.
    repeat_forward(target, CENTER_SPOKE_STEPS)


def cop_complete_west_loop(target: number):
    # This begins only after the synchronized FACE_WEST barrier. Both cops are
    # already facing the west side of the mat.
    # These are the proven loop movement blocks. C1 traverses northwest and C2
    # mirrors it through southwest. Both finish at the west-middle blue
    # checkpoint, already facing east toward the center.
    repeat_forward(target, 10)

    section = 0
    while section < 8:
        if target == COP_NORTH:
            repeat_right(target, 2)
        else:
            repeat_left(target, 2)
        repeat_forward(target, 2)
        section = section + 1

    repeat_forward(target, 4)


def cop_merge_to_center(target: number):
    # Both cops are at the west-middle checkpoint before this phase starts.
    # C1 enters the shared center road first; C2 waits, then follows in line.
    if target == COP_SOUTH:
        pad_stop(target, PATROL_YIELD_MS)
    repeat_forward(target, WEST_TO_CENTER_STEPS)

    # At the center C1 clears north and C2 clears south, ending back-to-back.
    if target == COP_NORTH:
        turn_left_90(target)
    else:
        turn_right_90(target)
    add_step(target, ACTION_FORWARD, CENTER_POSITION_MS)


def robber_two_loop_chunk(target: number):
    # One repeatable clockwise northeast-loop chunk.
    repeat_forward(target, LONG_SECTION_STEPS)
    curve_right(target)
    repeat_forward(target, SHORT_SECTION_STEPS)
    curve_right(target)
    repeat_forward(target, LONG_SECTION_STEPS)
    curve_right(target)
    repeat_forward(target, SHORT_SECTION_STEPS)
    curve_right(target)


def build_patrol_to_ends_stage():
    reset_routes()
    cop_drive_to_end(COP_NORTH)
    cop_drive_to_end(COP_SOUTH)


def build_face_west_stage():
    reset_routes()
    # One shared synchronized command. The robots choose opposite local wheel
    # pivots so both noses point physically west.
    face_west(COP_NORTH)
    face_west(COP_SOUTH)


def build_patrol_loop_stage():
    reset_routes()
    # Both begin their mirrored west loops on the same scheduler tick.
    cop_complete_west_loop(COP_NORTH)
    cop_complete_west_loop(COP_SOUTH)


def build_patrol_merge_stage():
    reset_routes()
    # The previous stage is a barrier: both are now at the blue checkpoint.
    # C1 takes priority onto the shared center line and C2 follows behind.
    cop_merge_to_center(COP_NORTH)
    cop_merge_to_center(COP_SOUTH)


def build_breakout_stage():
    reset_routes()
    pad_stop(COP_NORTH, BANK_JOIN_MS)
    pad_stop(COP_SOUTH, BANK_JOIN_MS)
    # Side-by-side launch: both move south together, then turn away from one
    # another when their sensors acquire the same white road.
    add_step(ROBBER_WEST, ACTION_BANK_WEST, BANK_JOIN_MS)
    add_step(ROBBER_EAST, ACTION_BANK_EAST, BANK_JOIN_MS)


def build_first_deploy_stage():
    reset_routes()

    # C1 takes the northwest/west route to become the stopped roadblock.
    repeat_forward(COP_NORTH, CENTER_SPOKE_STEPS)
    turn_left_90(COP_NORTH)
    repeat_forward(COP_NORTH, LONG_SECTION_STEPS + 2)
    curve_left(COP_NORTH)
    repeat_forward(COP_NORTH, LONG_SECTION_STEPS)

    # C2 takes the south approach and waits behind R1.
    repeat_forward(COP_SOUTH, CENTER_SPOKE_STEPS)
    turn_right_90(COP_SOUTH)
    repeat_forward(COP_SOUTH, LONG_SECTION_STEPS - 2)

    # R1 enters the southwest loop but stops short of the roadblock.
    repeat_forward(ROBBER_WEST, LONG_SECTION_STEPS)
    curve_right(ROBBER_WEST)
    repeat_forward(ROBBER_WEST, SHORT_SECTION_STEPS)

    # R2 enters and keeps circulating around the northeast loop.
    turn_left_90(ROBBER_EAST)
    robber_two_loop_chunk(ROBBER_EAST)


def build_first_close_stage():
    reset_routes()
    # R1 is now stationary in the capture zone. Both cops approach it: C1 from
    # ahead as the roadblock and C2 from behind. R1 is never commanded toward
    # either cop during the closing movement.
    repeat_forward(COP_NORTH, 4)
    repeat_forward(COP_SOUTH, 6)
    pad_stop(ROBBER_WEST, 6 * FORWARD_STEP_MS)
    robber_two_loop_chunk(ROBBER_EAST)


def build_first_capture_stage():
    reset_routes()
    pad_stop(COP_NORTH, CAPTURE_MS + ESCAPE_MS)
    pad_stop(COP_SOUTH, CAPTURE_MS + ESCAPE_MS)
    add_step(ROBBER_WEST, ACTION_CAPTURE, CAPTURE_MS)
    add_step(ROBBER_WEST, ACTION_ESCAPE_STRAIGHT, ESCAPE_MS)
    robber_two_loop_chunk(ROBBER_EAST)


def build_first_center_return_stage():
    reset_routes()
    # C1 moves first through the center while C2 holds.
    add_step(COP_NORTH, ACTION_UTURN, UTURN_COMMAND_MS)
    repeat_forward(COP_NORTH, LONG_SECTION_STEPS)
    turn_right_90(COP_NORTH)
    repeat_forward(COP_NORTH, CENTER_SPOKE_STEPS)
    pad_stop(COP_SOUTH, UTURN_COMMAND_MS
             + (LONG_SECTION_STEPS + CENTER_SPOKE_STEPS) * FORWARD_STEP_MS
             + TURN_90_COMMAND_MS
             + CENTER_WAIT_MS)
    robber_two_loop_chunk(ROBBER_EAST)


def build_second_center_return_stage():
    reset_routes()
    pad_stop(COP_NORTH, UTURN_COMMAND_MS
             + (LONG_SECTION_STEPS + CENTER_SPOKE_STEPS) * FORWARD_STEP_MS
             + TURN_90_COMMAND_MS)
    add_step(COP_SOUTH, ACTION_UTURN, UTURN_COMMAND_MS)
    repeat_forward(COP_SOUTH, LONG_SECTION_STEPS)
    turn_left_90(COP_SOUTH)
    repeat_forward(COP_SOUTH, CENTER_SPOKE_STEPS)
    robber_two_loop_chunk(ROBBER_EAST)


def build_second_deploy_stage():
    reset_routes()
    # C1 takes the north/east route ahead of R2.
    repeat_forward(COP_NORTH, CENTER_SPOKE_STEPS)
    turn_right_90(COP_NORTH)
    repeat_forward(COP_NORTH, LONG_SECTION_STEPS)
    curve_right(COP_NORTH)

    # C2 takes the opposite approach and becomes the trailing cop.
    repeat_forward(COP_SOUTH, CENTER_SPOKE_STEPS)
    turn_left_90(COP_SOUTH)
    repeat_forward(COP_SOUTH, LONG_SECTION_STEPS - 2)

    robber_two_loop_chunk(ROBBER_EAST)


def build_second_close_stage():
    reset_routes()
    # Same pincer rule as the first capture: R2 holds while both cops close.
    repeat_forward(COP_NORTH, 4)
    repeat_forward(COP_SOUTH, 6)
    pad_stop(ROBBER_EAST, 6 * FORWARD_STEP_MS)


def build_second_capture_stage():
    reset_routes()
    pad_stop(COP_NORTH, CAPTURE_MS + ESCAPE_MS)
    pad_stop(COP_SOUTH, CAPTURE_MS + ESCAPE_MS)
    add_step(ROBBER_EAST, ACTION_CAPTURE, CAPTURE_MS)
    add_step(ROBBER_EAST, ACTION_ESCAPE_STRAIGHT, ESCAPE_MS)


# ---- Queue scheduler -------------------------------------------------------

def queue_length(target: number):
    if target == COP_NORTH:
        return len(c1_actions)
    if target == COP_SOUTH:
        return len(c2_actions)
    if target == ROBBER_WEST:
        return len(r1_actions)
    return len(r2_actions)


def queue_action(target: number, index: number):
    if target == COP_NORTH:
        return c1_actions[index]
    if target == COP_SOUTH:
        return c2_actions[index]
    if target == ROBBER_WEST:
        return r1_actions[index]
    return r2_actions[index]


def queue_duration(target: number, index: number):
    if target == COP_NORTH:
        return c1_durations[index]
    if target == COP_SOUTH:
        return c2_durations[index]
    if target == ROBBER_WEST:
        return r1_durations[index]
    return r2_durations[index]


def is_special(action: number):
    if (action == ACTION_BANK_WEST
            or action == ACTION_BANK_EAST
            or action == ACTION_CAPTURE
            or action == ACTION_ESCAPE_STRAIGHT
            or action == ACTION_ESCAPE_LEFT
            or action == ACTION_ESCAPE_RIGHT
            or action == ACTION_UTURN
            or action == ACTION_TURN_LEFT_90
            or action == ACTION_TURN_RIGHT_90
            or action == ACTION_FACE_WEST):
        return 1
    return 0


def clock_scale(target: number, now: number):
    if now - heard_ms[target] > ROBOT_STALE_MS:
        return 1000
    if heard_state[target] == STATE_SIGN_STOP:
        return 0
    if heard_state[target] == STATE_SLOW:
        # Green signs command 36 instead of the normal 72.
        return 500
    return 1000


def step_finished(target: number, action: number,
                  elapsed_ms: number, duration_ms: number, now: number):
    if elapsed_ms < duration_ms:
        return 0
    if is_special(action) == 0:
        return 1
    if (now - heard_ms[target] <= ROBOT_STALE_MS
            and heard_action[target] == action
            and heard_done[target] == 1):
        return 1
    # This is a hard choreography barrier. Never begin the west loops because
    # a timer expired: both cops must positively acknowledge middle-on-white.
    if action == ACTION_FACE_WEST:
        return 0
    if elapsed_ms >= duration_ms + SPECIAL_ACK_GRACE_MS:
        return 1
    return 0


def run_routes(stage_number: number):
    indices = [1, 1, 1, 1]
    elapsed = [0, 0, 0, 0]
    last_tick = input.running_time()
    active = 1
    basic.show_number(stage_number)

    while active == 1 and cancel_requested == 0:
        now = input.running_time()
        delta = now - last_tick
        last_tick = now
        if delta > 300:
            delta = 300
        active = 0
        actions_now = [ACTION_STOP, ACTION_STOP, ACTION_STOP, ACTION_STOP]
        target = 0
        while target < N_ROBOTS:
            if indices[target] < queue_length(target):
                active = 1
                action = queue_action(target, indices[target])
                duration = queue_duration(target, indices[target])
                elapsed[target] = (elapsed[target]
                                   + delta * clock_scale(target, now) / 1000)
                if step_finished(
                        target, action, elapsed[target], duration, now) == 1:
                    elapsed[target] = 0
                    indices[target] = indices[target] + 1
                    if indices[target] < queue_length(target):
                        action = queue_action(target, indices[target])
                    else:
                        action = ACTION_STOP
                actions_now[target] = action
            target = target + 1
        send_four(actions_now[0], actions_now[1],
                  actions_now[2], actions_now[3])
        basic.pause(SEND_EVERY_MS)

    send_all(ACTION_STOP)
    basic.pause(250)


def send_config_all(action: number):
    started_ms = input.running_time()
    while (input.running_time() - started_ms < 700
            and cancel_requested == 0):
        send_all(action)
        basic.pause(SEND_EVERY_MS)


def all_robots_online(now: number):
    target = 0
    while target < N_ROBOTS:
        if now - heard_ms[target] > ROBOT_STALE_MS:
            return 0
        target = target + 1
    return 1


def arm_and_check_robots():
    started_ms = input.running_time()
    while (input.running_time() - started_ms < STARTUP_WAIT_MS
            and cancel_requested == 0):
        send_all(ACTION_STOP)
        now = input.running_time()
        if all_robots_online(now) == 1:
            basic.show_icon(IconNames.YES)
            return 1
        basic.pause(SEND_EVERY_MS)
    basic.show_string("E")
    return 0


def hold_all(duration_ms: number):
    started_ms = input.running_time()
    while (input.running_time() - started_ms < duration_ms
            and cancel_requested == 0):
        send_all(ACTION_STOP)
        basic.pause(SEND_EVERY_MS)


def run_demo():
    global route_running, cancel_requested
    if route_running == 1:
        return
    route_running = 1
    cancel_requested = 0

    if arm_and_check_robots() == 0:
        route_running = 0
        return

    # Do not let a sign interrupt the initial straight or the synchronized
    # west-facing turn. Traffic-sign behavior begins on the actual patrol loop.
    send_config_all(ACTION_SIGNS_OFF)
    send_config_all(ACTION_RESET_ODOM)

    # 1A: both drive straight first—C1 north and C2 south. There is no turn in
    # either queue until both have completed this phase.
    build_patrol_to_ends_stage()
    run_routes(1)
    if cancel_requested == 1:
        route_running = 0
        return

    # 1B: after the barrier, both execute one synchronized FACE_WEST command.
    # C1 turns local-left and C2 local-right, so they physically turn west
    # together. Each clears the old cross before line following resumes.
    build_face_west_stage()
    run_routes(1)
    if cancel_requested == 1:
        route_running = 0
        return

    # 1C: traffic rules are active only for the mirrored patrol loops.
    send_config_all(ACTION_SIGNS_ON)
    build_patrol_loop_stage()
    run_routes(1)
    if cancel_requested == 1:
        route_running = 0
        return

    # Keep signs from interrupting the deliberately timed center merge.
    send_config_all(ACTION_SIGNS_OFF)

    # 1D: C1 enters the shared center road first. C2 yields, follows in line,
    # and the two make opposite center turns to stage back-to-back.
    build_patrol_merge_stage()
    run_routes(1)
    if cancel_requested == 1:
        route_running = 0
        return
    hold_all(CENTER_WAIT_MS)
    if cancel_requested == 1:
        route_running = 0
        return

    # 2: simultaneous side-by-side bank launch; R1 goes west and R2 goes east.
    build_breakout_stage()
    run_routes(2)
    if cancel_requested == 1:
        route_running = 0
        return

    # 3-4: deploy and close the southwest pincer.
    build_first_deploy_stage()
    run_routes(3)
    if cancel_requested == 1:
        route_running = 0
        return
    build_first_close_stage()
    run_routes(4)
    if cancel_requested == 1:
        route_running = 0
        return

    # 5: R1 sounds for three seconds and drives straight off the west edge.
    build_first_capture_stage()
    run_routes(5)
    if cancel_requested == 1:
        route_running = 0
        return

    # 6-7: cops pass through the center one at a time while R2 loops northeast.
    build_first_center_return_stage()
    run_routes(6)
    if cancel_requested == 1:
        route_running = 0
        return
    build_second_center_return_stage()
    run_routes(7)
    if cancel_requested == 1:
        route_running = 0
        return

    # 8-9: deploy and close the northeast pincer.
    build_second_deploy_stage()
    run_routes(8)
    if cancel_requested == 1:
        route_running = 0
        return
    build_second_close_stage()
    run_routes(9)
    if cancel_requested == 1:
        route_running = 0
        return

    # 10: R2 sounds and drives straight off the east edge.
    build_second_capture_stage()
    run_routes(10)
    if cancel_requested == 1:
        route_running = 0
        return
    hold_all(FINAL_HOLD_MS)
    basic.show_icon(IconNames.YES)
    route_running = 0


def emergency_stop():
    global cancel_requested
    cancel_requested = 1
    count = 0
    while count < 12:
        send_all(ACTION_STOP)
        basic.pause(40)
        count = count + 1
    basic.show_icon(IconNames.NO)


radio.set_group(RADIO_GROUP)
radio.set_transmit_power(7)
input.on_button_pressed(Button.A, run_demo)
input.on_button_pressed(Button.B, emergency_stop)
basic.show_string("A")
