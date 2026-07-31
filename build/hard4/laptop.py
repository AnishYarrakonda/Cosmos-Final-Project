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
# Opening sensor travel:
# north/south junction distance - 3 cm axle offset - 5.5 cm sensor overhang
# = 26.5 cm.  At the measured speed near motor 72 this is about 3.0 seconds.
# Keeping this separate from CENTER_SPOKE_STEPS prevents the opening cop from
# entering the fork under the ordinary follower and briefly choosing east.
OPENING_TO_END_STEPS = 6
# Blocks removed from C2's opening run only. At 1 it stopped short of the fork
# and could not reacquire the line afterwards, so it is back to 0 and C2 now
# mirrors C1 exactly. One block is 500 ms, about 4.4 cm, which turned out to be
# a coarser step than this adjustment wants: 6 blocks put C2 slightly into the
# fork and 5 left it short of one. If the pre-pivot rotation returns, the
# adjustment needed is a fraction of a block, not a whole one.
C2_OPENING_TRIM_STEPS = 0
LONG_SECTION_STEPS = 8
SHORT_SECTION_STEPS = 3
CURVE_BIAS_STEPS = 2
WEST_TO_CENTER_STEPS = 6
# The route reaches the west merge after four curve sections.
# WEST_SAFE_HOLD_SECTIONS is how many of them are completed BEFORE the shared
# stage-1C hold. It was 0, so both cops stopped mid-arc on the NW/SW corners,
# a long way short of the junction. Three of the four sections now run before
# the hold, so they stop just off the end of the curve. Only the last section
# plus the final approach stays in the individually released queue, which is
# still enough that C1 and C2 never make the merge approach simultaneously.
WEST_TOTAL_SECTIONS_TO_MERGE = 4
# This is the COARSE control over where the hold lands. One section is about
# 1.6 s of real motion once scheduler overshoot is counted, against 0.54 s for
# a single forward block, so this is the knob to move first. Three sections
# stopped both cops past the first meeting point at the west intersection.
WEST_SAFE_HOLD_SECTIONS = 2
# Straight westbound blocks before the curve sections begin. This is the fine
# adjustment for where the stage-1C hold lands: one block is 500 ms, about
# 4.4 cm. Two steps of it are only about a tenth of the pre-hold travel, which
# is why trimming it from 10 to 8 alone was barely visible on the mat.
WEST_HOLD_FORWARD_STEPS = 8
# C2 overshoots the west meeting point further than C1 does, so it gives up one
# extra block before the hold. C1 is not affected by this.
C2_HOLD_TRIM_STEPS = 1
WEST_RELEASE_APPROACH_STEPS = 4
# The junction itself sits inside a blue box. Blue reads as not-white on all
# three sensors, and after BLUE_CROSS_MS the robot picks its branch from the
# last steering command; with no command it falls back to last_correction,
# which starts right and therefore always favors C2 over C1. These extra
# biased blocks keep the correct command in force for the whole crossing.
# This tracks WEST_HOLD_FORWARD_STEPS: the released queue is fixed-length, so
# every block the hold moves earlier is a block later that the robot reaches
# the box. The hold came back two blocks, so this went up by two.
WEST_MERGE_BIAS_EXTRA_STEPS = 4

# Both cops were leaving the middle horizontal well before they had actually
# travelled it. These two counts hold them on that road longer without adding a
# single STOP:
#   - extra straight line-following blocks on the horizontal, then
#   - biased line-following blocks that lean the robot toward its turn side
#     while the three sensors still hold the white road.
HORIZONTAL_EXTRA_STEPS = 4
INTERSECTION_LEAN_STEPS = 3
# Extra biased blocks held just PAST the east branch, so the cop is not pulled
# back onto the opposite curve while it settles onto its new road. Applies to
# both cops: C1 leaving north and C2 leaving south are the same manoeuvre in
# opposite directions. It was named C1_NORTH_HOLD_STEPS while only C1 got it,
# which is exactly the asymmetry that sent C2 left at this junction.
EAST_BRANCH_HOLD_STEPS = 2
# Blocks by which C2's east-branch bias starts EARLIER than C1's. C2 was
# reaching the branch while it was still inside its plain FORWARD run across
# the horizontal, so nothing was commanded at the moment it mattered: it
# coasted into the blue box, its left sensor found the north road, and the
# outer-sensor correction took it left. Its right bias then arrived a couple of
# seconds after the branch had already gone by.
#
# This is a legitimate offset, not a break in the mirroring, and it is the same
# kind of difference as C2_LAP_TRIM_MS: the two cops' approaches to this branch
# are not the same length, so one shared block count cannot put the bias in
# force at the right moment for both. cop_merge_to_center() removes exactly
# these blocks from C2's straight run, so the total block count is unchanged
# and only the TIMING of the bias moves.
#
# This is the knob if C2 still turns late: one block is 500 ms, so four is
# about two seconds of real time once scheduler overshoot is counted.
C2_EAST_BIAS_EARLY_STEPS = 4

BANK_JOIN_MS = 8000
# How long past BANK_JOIN_MS the controller will wait for a robber's bank-join
# acknowledgement before giving up on it and advancing the queue anyway. This
# exists so one lost radio packet cannot freeze all four robots forever.
BANK_ACK_GRACE_MS = 3000
# The beat between the end of patrol and the start of pursuit. Patrol used to
# end with the cops simply stopping and the robbers leaving the bank much
# later. Now everything holds for exactly this long, and then the pursuit stage
# and the robber breakout begin on the same tick.
PURSUIT_HANDOFF_MS = 2000

# Pursuit starts with both cops stopped nose to nose at the west intersection,
# C1 on the north side facing south and C2 on the south side facing north.
# FORWARD for either one drives it straight into the other, so C1 taking right
# of way is a collision constraint, not just choreography.
#
# Their heading here is the same as during the patrol merge, so turning east
# onto the middle horizontal is the same biased move that already works: left
# for C1, right for C2. No pivot is used.
# Every pursuit junction turn uses the SAME block count as the proven patrol
# merge turn, because it is the same manoeuvre at the same kind of junction:
# arrive on one road, leave on a perpendicular one, under bias alone. This was
# 4, half the proven value, and the bias expired while the cop was still inside
# the blue box -- at which point the follower stops using the route and picks a
# branch from last_correction instead. That is what made the cops leave the
# junction on arbitrary roads.
PURSUIT_TURN_BIAS_STEPS = WEST_RELEASE_APPROACH_STEPS + WEST_MERGE_BIAS_EXTRA_STEPS
# Leaving the WEST intersection is its own case and does NOT use the count
# above. Both cops now stop exactly on the limit line, short of the junction,
# so they first roll straight into the blue box and only then bias. With the
# full 8-block bias applied from a standing start, the turn itself used about
# two blocks and the remaining six kept steering C1 north while it was already
# tracking east, walking it off the horizontal around the midpoint.
PURSUIT_WEST_APPROACH_STEPS = 2
PURSUIT_WEST_TURN_BIAS_STEPS = 5
# Both cops use this same count now, and both take this junction under line
# following. C1 used to need extra blocks here, and then a pivot, because its
# turn was being actively cancelled: the west node is a T, but the outer loop
# runs straight through it from C1's heading -- down the northwest curve, on
# out the southwest curve -- so C1's right sensor kept finding that road and
# the follower kept correcting right against the commanded left turn. Piling on
# more bias blocks could not win that fight, and the pivot that did win it made
# C1 snap round sharply instead of following the road.
#
# follow_line() now suppresses the opposite-side correction while a turn is
# commanded, so the cause is gone and the compensation goes with it.
# Long enough for C1's turn off the junction to finish before C2 moves at all.
PURSUIT_YIELD_MS = 5000
# The west junction to the east intersection is both halves of the horizontal.
PURSUIT_EAST_TOTAL_STEPS = WEST_TO_CENTER_STEPS * 2
# The cops get a head start on the robbers. C1 has the whole middle horizontal
# to cross before it can block the east side, and R2 would otherwise be past
# the southeast corner before the box is set.
#
# Cut by 2000: at 5000 R2 was leaving the bank so late that it was still in
# C2's way when C2 came east along the south road, rather than being ahead of
# it and boxed in.
ROBBER_RELEASE_DELAY_MS = 3000
# R1 gets no delay at all. It leaves the bank westward along the south road,
# which is the exact stretch C2 later turns onto at the south fork, so any wait
# leaves it parked in C2's way. It has to be clear of that junction before C2
# arrives, and C2 does not reach it for about seventeen seconds.
ROBBER_ONE_RELEASE_DELAY_MS = 0
# R1 then simply keeps line following west for the rest of the stage instead of
# stopping after a few blocks. One long FORWARD action, no corners.
ROBBER_ONE_RUN_MS = 20000
# The pincer on R2 in the southeast. C1 comes down the east side; C2 comes down
# the center spoke and then east along the south road. Both stop and hold.
PURSUIT_C1_SOUTH_STEPS = 6
# C1's east-intersection approach. Same seven blocks C2 uses at this junction
# during patrol, but split 2+5 instead of 4+3. C1 arrives here EARLIER in its
# queue than patrol C2 does -- 2 straight plus 7 bias off the west junction
# covers more ground than C2's 8 bias -- so with a 4-block straight lead-in the
# branch went by while nothing was commanded and C1 could not complete the
# curve. Starting the bias sooner and holding it longer fixes that without
# adding travel.
PURSUIT_C1_EAST_APPROACH_STEPS = 2
# Raised 5 -> 8. C1 was coming round the bend correctly and then running out of
# bias partway through it: the lean ended, the next blocks were plain FORWARD,
# and it left the curve on a tangent straight off the mat instead of continuing
# round toward the robber. This is a long bend, not a sharp branch, so the bias
# has to stay commanded for the whole of it. PURSUIT_C1_SOUTH_STEPS came down
# 8 -> 6 to compensate, since biased blocks still cover ground.
PURSUIT_C1_EAST_LEAN_STEPS = 8
# C2 has to sit exactly on the origin when its right pivot fires, otherwise the
# pivot happens off the crossing and there is no southbound branch to pick up.
# This is longer than WEST_TO_CENTER_STEPS because the biased blocks leaving
# the west junction cover much less ground than straight ones, so the plain
# half-horizontal count left C2 short of the center.
PURSUIT_C2_TO_ORIGIN_STEPS = WEST_TO_CENTER_STEPS + 2
# Fine trim on top of the block count above. The pivot has to fire ON the
# origin: short of it there is no southbound branch under the sensors, past it
# the pivot happens off the crossing entirely.
#
# Measured history, at the ~8.8 cm/s travel speed: 0 pivoted short of the
# crossing, 750 (6.6 cm) ran past it and turned late, 375 (3.3 cm) was close but
# still about an inch long. 125 is 1.1 cm, roughly an inch earlier again.
#
# 0 is the floor here. If C2 still pivots late at 0, the next lever is dropping
# a block from PURSUIT_C2_TO_ORIGIN_STEPS, which is a coarse 4.4 cm step, so
# expect to add some of this trim back afterwards.
PURSUIT_C2_ORIGIN_EXTRA_MS = 125
# Origin to the south fork reuses the opening's OPENING_TO_END_STEPS count,
# because C2 comes out of the origin pivot in the same pose it starts the run
# in. The two are not quite identical: at the start C2's axle is at (0, -3 cm),
# already three centimetres down the spoke, while the pivot leaves it on
# (0, 0). Reusing the count therefore overshoots the fork by roughly that much,
# and this takes it back off the final block instead of dropping a whole
# 4.4 cm block. At the measured ~8.8 cm/s, 100 ms is about 0.9 cm.
#
# Both bounds are measured: no trim at all (3000 ms of leg) was slightly too
# far, and a 250 ms trim (2750 ms) left C2 short of the fork. 125 ms puts the
# leg at 2875 ms, the midpoint.
PURSUIT_C2_SOUTH_TRIM_MS = 125
PURSUIT_C2_EAST_STEPS = 8
# R2's whole run after the bank: a short dash away from it, and then it stops
# and stays stopped for the rest of the stage. That standstill is R2 caught.
#
# Slow blocks are half-clocked, so three of them is about three seconds of real
# motion covering roughly 15 cm -- enough to read as a break for it without
# taking R2 anywhere near the cops. R2 previously had fourteen blocks here,
# which drove it up the east side into C1 coming down: about 25 cm of overlap
# on a 78 cm quadrant, so it finished the run pushing against a stopped cop.
R2_ESCAPE_STEPS = 3
# C2 stays at the upstream holding point while C1 completes the remaining
# west-merge approach and clears onto the horizontal road.
PATROL_YIELD_MS = 12000
# At the east end each cop receives one uninterrupted normal FORWARD action.
# Normal FORWARD always uses the line follower, so this block is what carries
# the cop around the east curve, onto its new side road, and around its own
# oval back to the west intersection.
#
# This value is C1's lap. Each 1000 ms is about 8.8 cm.
# Both bounds are now measured: at 17400 C1 stopped in the middle of the west
# junction, and at 16200 it stopped short of the limit line, still on the arc
# coming down into the junction -- which then ate its pursuit turn, because the
# approach and bias blocks were spent finishing the curve instead of crossing
# the box, leaving nothing commanded at the branch. 16800 is the midpoint.
POST_INTERSECTION_STRAIGHT_MS = 16800
# Milliseconds removed from C2's lap only. C2 lands on the limit line exactly
# where it should at POST_INTERSECTION_STRAIGHT_MS - C2_LAP_TRIM_MS = 15600 ms,
# so this trim moves in lockstep with C1's lap above to hold C2 at that proven
# number: it went 600 -> 1200 when C1's lap went 16200 -> 16800. Change it
# whenever C1's lap changes, or C2 moves too.
#
# The two values differ because the north and south ovals are not the same
# length, so one shared lap time cannot suit both. This is not a mirroring
# fault: everything in stage 1D after C1 takes right of way is mirrored, and
# C2 actually starts that stage one block BEHIND C1.
#
# Cut 1200 -> 600 alongside C2_EAST_BIAS_EARLY_STEPS. Those four blocks moved
# from straight to biased, and a biased block covers less ground: under a right
# bias the wheels run 72 and 32, averaging about 72% of a straight block. Four
# blocks at 28% short is roughly 4.9 cm, which is about 600 ms of lap. Without
# this C2 would stop short of the limit line, and stopping short on the arc is
# what previously ate its pursuit turn. If C2 now overshoots the limit line,
# put this back up before touching anything else.
C2_LAP_TRIM_MS = 600
# 1220 ms pivot plus 450 ms driving clear of the old cross, with margin for
# radio scheduling. The robot acknowledges completion before this advances.
TURN_90_COMMAND_MS = 1800
# The calibrated opening pivot is followed by a guarded, forward-only line
# handoff. Completion requires three middle-sensor white confirmations.
FACE_WEST_COMMAND_MS = 1600
CAPTURE_MS = 3000
ESCAPE_MS = 2200
# The measured pivot rate gives about 2430 ms for 180 degrees at motor 66.
# The robot then positively reacquires the line before acknowledging.
UTURN_COMMAND_MS = 2600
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


def lean_left(target: number, count: number):
    # A travel-length LEFT block. The follower still owns the outer sensors, so
    # this is line following that leans left, not a pivot.
    repeat_action(target, ACTION_LEFT, FORWARD_STEP_MS, count)


def lean_right(target: number, count: number):
    repeat_action(target, ACTION_RIGHT, FORWARD_STEP_MS, count)


def repeat_slow(target: number, count: number):
    # Travel-length blocks at the reduced motor speed. This still runs the full
    # three-sensor follower -- it is line following, just slower, which gives
    # the follower more correction cycles per centimetre travelled.
    repeat_action(target, ACTION_SLOW, FORWARD_STEP_MS, count)


def repeat_stop(target: number, count: number):
    repeat_action(target, ACTION_STOP, STOP_STEP_MS, count)


def curve_right(target: number):
    # Biased for the whole corner. This used to be 360 ms of bias followed by
    # 1000 ms of straight FORWARD, so roughly three quarters of every corner was
    # driven straight ahead -- which walks a robber off the outside of the bend.
    # Same defect, and same fix, as the cops' west-loop curve sections. The
    # total duration is unchanged.
    repeat_right(target, CURVE_BIAS_STEPS)
    lean_right(target, 2)


def curve_left(target: number):
    repeat_left(target, CURVE_BIAS_STEPS)
    lean_left(target, 2)


def pad_stop(target: number, duration_ms: number):
    add_step(target, ACTION_STOP, duration_ms)


# ---- Route definitions -----------------------------------------------------

def cop_drive_to_end(target: number):
    # No steering command is queued before this completes. C1 travels north
    # and C2 travels south from their center start positions. The calibrated
    # block count puts the forward sensor bar AT the fork without driving
    # through it. Driving through it used to make C2 rotate before the pause,
    # because the follower spun to search once the fork hid the line. The
    # search is now gated on an explicit LEFT/RIGHT command in robot.py, so a
    # plain FORWARD coasts straight through instead of rotating.
    opening_steps = OPENING_TO_END_STEPS
    if target == COP_SOUTH:
        opening_steps = opening_steps - C2_OPENING_TRIM_STEPS
    repeat_forward(target, opening_steps)


def cop_complete_west_loop(target: number):
    # This begins only after the synchronized FACE_WEST barrier. Both cops are
    # already facing the west side of the mat.
    # These are the proven loop movement blocks. C1 traverses northwest and C2
    # mirrors it through southwest. They stop at conservative upstream holding
    # points before either can enter the shared west merge.
    hold_steps = WEST_HOLD_FORWARD_STEPS
    if target == COP_SOUTH:
        hold_steps = hold_steps - C2_HOLD_TRIM_STEPS
    repeat_forward(target, hold_steps)

    section = 0
    while section < WEST_SAFE_HOLD_SECTIONS:
        # A curve section is now biased for its whole length. It used to be
        # 360 ms of bias followed by 1000 ms of straight FORWARD, so only about
        # a quarter of each arc was actually steered and the rest was left to
        # the follower's own fallback. The total duration is unchanged.
        if target == COP_NORTH:
            # Facing west on the north edge: left bends C1 south around NW.
            repeat_left(target, 2)
            lean_left(target, 2)
        else:
            # Facing west on the south edge: right bends C2 north around SW.
            repeat_right(target, 2)
            lean_right(target, 2)
        section = section + 1


def cop_finish_west_approach_after_release(target: number):
    # This function is called only after C1 is authorized or after C2's yield.
    # It contains every remaining section before the west merge plus the old
    # four-block final approach. The two cops never run it at the same time.
    section = WEST_SAFE_HOLD_SECTIONS
    while section < WEST_TOTAL_SECTIONS_TO_MERGE:
        if target == COP_NORTH:
            repeat_left(target, 2)
            lean_left(target, 2)
        else:
            repeat_right(target, 2)
            lean_right(target, 2)
        section = section + 1

    # The final approach used to be plain FORWARD, and it is the part that
    # actually carries the cop into the blue box at the junction. With no
    # steering command in force there, the follower chose the branch from
    # last_correction instead of from the route, which is why C1 under-turned
    # and C2 never did. The approach is now biased toward each cop's own
    # branch, and the bias is held for a couple of extra blocks so it is still
    # in force while the robot is inside the box.
    if target == COP_NORTH:
        lean_left(target, WEST_RELEASE_APPROACH_STEPS
                  + WEST_MERGE_BIAS_EXTRA_STEPS)
    else:
        lean_right(target, WEST_RELEASE_APPROACH_STEPS
                   + WEST_MERGE_BIAS_EXTRA_STEPS)


def cop_take_east_curve(target: number):
    # The proven east-end handling, factored out so pursuit can reuse the exact
    # same movement that already works at the end of patrol. The caller is
    # responsible for having driven the cop up to the east approach first.
    # Nothing here is a pivot. Both cops stay under the three-sensor follower
    # for the whole east end; only the bias differs.
    # MIRRORED. Both cops get the SAME number of biased blocks, applied from
    # the same point, differing only in direction: C1 leans left and leaves the
    # east end heading NORTH, C2 leans right and leaves heading SOUTH.
    #
    # C2 used to get a shorter, later bias -- four plain FORWARD blocks and then
    # only three right-biased ones. That is what sent it left. The east node is
    # a road-ENDS junction, so all three sensors go blue there, and the search
    # that picks a branch is gated on a commanded LEFT or RIGHT. During those
    # four uncommanded blocks nothing steered C2 at all: it coasted into the
    # box, drifted, its left sensor caught the north road, and the outer-sensor
    # correction pulled it hard left. C1 never had that window because its bias
    # started immediately. The fix is to give C2 C1's approach exactly.
    #
    # The bias is deliberately in force well BEFORE the branch, through it, and
    # for a moment on the far side, so the road can never commit the cop to a
    # curve before the route has said which way to go.
    branch_steps = (HORIZONTAL_EXTRA_STEPS
                    + INTERSECTION_LEAN_STEPS
                    + EAST_BRANCH_HOLD_STEPS)
    if target == COP_NORTH:
        lean_left(target, branch_steps)
    else:
        # C2 arrives at this branch EARLIER along its queue than C1 does, so its
        # bias starts C2_EAST_BIAS_EARLY_STEPS sooner. cop_merge_to_center()
        # takes the same number of blocks off C2's straight run across the
        # horizontal, so this moves the turn forward in time without adding any
        # travel. See the constant for why this is an offset and not a break in
        # the mirroring.
        lean_right(target, branch_steps + C2_EAST_BIAS_EARLY_STEPS)

    # One solid 18-second line-followed block then carries each cop down its
    # new side road -- C1 north, C2 south -- and around its own oval back to
    # the west intersection. C2's lap is trimmed so both stop on the limit line
    # rather than one of them rolling into the junction.
    lap_ms = POST_INTERSECTION_STRAIGHT_MS
    if target == COP_SOUTH:
        lap_ms = lap_ms - C2_LAP_TRIM_MS
    add_step(target, ACTION_FORWARD, lap_ms)


def cop_merge_to_center(target: number):
    # Both cops begin at conservative upstream holding points. C1 receives the
    # rest of the merge approach immediately; C2 receives nothing but STOP
    # until the full twelve-second yield has expired.
    if target == COP_SOUTH:
        pad_stop(target, PATROL_YIELD_MS)

    cop_finish_west_approach_after_release(target)

    # Once merged eastbound, traverse both 30.5 cm halves of the horizontal.
    # C2 gives up the last few straight blocks so that cop_take_east_curve()
    # can have its right bias already in force when it reaches the branch. The
    # blocks are moved, not removed: the total count is identical for both cops.
    straight_steps = WEST_TO_CENTER_STEPS * 2
    if target == COP_SOUTH:
        straight_steps = straight_steps - C2_EAST_BIAS_EARLY_STEPS
    repeat_forward(target, straight_steps)
    cop_take_east_curve(target)


def robber_one_loop_chunk(target: number):
    # R1 circulates the southwest loop traveling north on its west side, so
    # every rounded corner is a right line-following bias. This is the mirror
    # of robber_two_loop_chunk and has exactly the same duration, which keeps
    # the two robber queues balanced inside a stage.
    repeat_forward(target, LONG_SECTION_STEPS)
    curve_right(target)
    repeat_forward(target, SHORT_SECTION_STEPS)
    curve_right(target)
    repeat_forward(target, LONG_SECTION_STEPS)
    curve_right(target)
    repeat_forward(target, SHORT_SECTION_STEPS)
    curve_right(target)


def robber_two_loop_chunk(target: number):
    # R2 enters the northeast loop traveling north on its east side. Every
    # rounded corner is therefore a left line-following bias.
    repeat_forward(target, LONG_SECTION_STEPS)
    curve_left(target)
    repeat_forward(target, SHORT_SECTION_STEPS)
    curve_left(target)
    repeat_forward(target, LONG_SECTION_STEPS)
    curve_left(target)
    repeat_forward(target, SHORT_SECTION_STEPS)
    curve_left(target)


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
    # Both begin together and stop at matching conservative upstream holding
    # points before either is allowed near the shared west intersection.
    cop_complete_west_loop(COP_NORTH)
    cop_complete_west_loop(COP_SOUTH)


def build_patrol_merge_stage():
    reset_routes()
    # Both are at upstream holds. C1 alone completes the merge approach; C2
    # waits twelve seconds, then follows the same mirrored path.
    cop_merge_to_center(COP_NORTH)
    cop_merge_to_center(COP_SOUTH)


def cop_turn_east_off_west_intersection(target: number):
    # Both cops are stopped nose to nose at the west intersection. C1 has right
    # of way and turns east onto the middle horizontal first; C2 cannot move
    # until C1 is off the junction, because C2's only forward direction is
    # straight through where C1 is standing.
    if target == COP_SOUTH:
        pad_stop(target, PURSUIT_YIELD_MS)

    # Both cops stop exactly on the limit line, which is short of the junction,
    # so bias applied from a standing start would steer them before they have
    # anything to turn onto. Roll straight into the blue box first.
    repeat_forward(target, PURSUIT_WEST_APPROACH_STEPS)

    # Then the turn east onto the middle horizontal, under LINE FOLLOWING for
    # both cops -- left bias for C1, right bias for C2, same block count. There
    # is no pivot here. A measured pivot was tried and it is what made C1 snap
    # round sharply instead of tracking the road.
    #
    # The reason a bias under-turned here before was in the follower, not in
    # this count: C1's right sensor kept catching the outer loop continuing
    # straight south through the junction, and the resulting right correction
    # cancelled the commanded left turn. follow_line() now suppresses the
    # opposite-side correction whenever a turn is commanded, so the bias is no
    # longer fought and the two cops need the same number of blocks again.
    if target == COP_NORTH:
        lean_left(target, PURSUIT_WEST_TURN_BIAS_STEPS)
    else:
        lean_right(target, PURSUIT_WEST_TURN_BIAS_STEPS)


def cop_one_pursuit_route():
    # C1 blocks the east side. It crosses the entire middle horizontal, turns
    # SOUTH at the east intersection, runs down the east side and holds.
    cop_turn_east_off_west_intersection(COP_NORTH)
    repeat_forward(COP_NORTH, PURSUIT_EAST_TOTAL_STEPS)

    # Turn RIGHT / south at the east intersection. Same total approach length
    # C2 uses at this junction during patrol, but with the bias starting sooner
    # because C1 reaches the branch earlier in its queue. A nine-block sustained
    # lean steered far too hard and drove C1 off the road; a 4-block straight
    # lead-in let the branch pass with nothing commanded and C1 never came round
    # the curve. This is between the two.
    repeat_forward(COP_NORTH, PURSUIT_C1_EAST_APPROACH_STEPS)
    lean_right(COP_NORTH, PURSUIT_C1_EAST_LEAN_STEPS)

    repeat_forward(COP_NORTH, PURSUIT_C1_SOUTH_STEPS)


def cop_two_pursuit_route():
    # C2 blocks the south road. It follows C1 east only as far as the center
    # cross, then cuts down the center spoke and comes at the southeast corner
    # from the west, so R2 is enclosed between the two cops.
    cop_turn_east_off_west_intersection(COP_SOUTH)
    repeat_forward(COP_SOUTH, PURSUIT_C2_TO_ORIGIN_STEPS)
    # A part block of extra approach. C2 was pivoting a few inches short of the
    # crossing, and a whole 4.4 cm block is a coarser correction than that wants.
    add_step(COP_SOUTH, ACTION_FORWARD, PURSUIT_C2_ORIGIN_EXTRA_MS)

    # The origin is a FOUR-WAY crossing: the east-west horizontal runs straight
    # through it. The middle sensor therefore never loses white here, so the
    # follower just keeps tracking the horizontal and a right bias is overridden
    # the moment the outer sensors correct. Bias can only choose a branch where
    # the road ENDS and all three sensors go blue. Turning south at the origin
    # consequently has to be the measured pivot.
    turn_right_90(COP_SOUTH)

    # Coming out of that pivot C2 is at the center facing south, which is
    # essentially its pose at the start of the whole run, so this leg reuses the
    # opening's calibrated block count. It is NOT identical though: at the start
    # C2's axle sits at (0, -3 cm), already three centimetres down the spoke,
    # whereas here it pivots on (0, 0). The opening count therefore overshoots
    # the fork slightly, and PURSUIT_C2_SOUTH_TRIM_MS takes that back off the
    # last block rather than dropping a whole 4.4 cm block.
    repeat_forward(COP_SOUTH, OPENING_TO_END_STEPS - 1)
    add_step(COP_SOUTH, ACTION_FORWARD,
             FORWARD_STEP_MS - PURSUIT_C2_SOUTH_TRIM_MS)

    # At the fork, turn LEFT onto the eastbound south road. Same measured
    # intersection pivot the opening uses, but C1's left direction rather than
    # C2's usual right. A bias cannot be used here: it under-turned and left C2
    # continuing straight instead of taking the branch.
    turn_left_90(COP_SOUTH)

    # The eastbound run is slow for the same reason R2's is: C2 was drifting off
    # the south road to its right after this turn. Half speed gives the follower
    # about twice as many corrections per centimetre, which is the only lever
    # available for tracking accuracy on a straight.
    repeat_slow(COP_SOUTH, PURSUIT_C2_EAST_STEPS)


def build_pursuit_stage():
    reset_routes()

    # ---- Cops --------------------------------------------------------------
    # Queued first because they leave immediately. Neither is given anything
    # after its blocking position, so both simply hold there: once a queue is
    # exhausted the scheduler sends that robot ACTION_STOP for the rest of the
    # stage. That standstill IS the box.
    cop_one_pursuit_route()
    cop_two_pursuit_route()

    # ---- Robbers -----------------------------------------------------------
    # The robbers stay in the bank for ROBBER_RELEASE_DELAY_MS so the cops can
    # get across the horizontal before R2 is loose. Their routes are otherwise
    # untouched and are left to run on their own.
    # R1 leaves the bank immediately, turns right out of it, and then just keeps
    # line following west for the rest of the stage. It used to wait and then
    # stop after a few blocks, which parked it on the very stretch of south road
    # C2 turns onto at the south fork and blocked C2 out of its turn. One long
    # FORWARD action, no corners: every version with a corner walked it off the
    # mat, and a robot that keeps moving cannot block a junction.
    pad_stop(ROBBER_WEST, ROBBER_ONE_RELEASE_DELAY_MS)
    add_step(ROBBER_WEST, ACTION_BANK_WEST, BANK_JOIN_MS)
    add_step(ROBBER_WEST, ACTION_FORWARD, ROBBER_ONE_RUN_MS)

    pad_stop(ROBBER_EAST, ROBBER_RELEASE_DELAY_MS)
    add_step(ROBBER_EAST, ACTION_BANK_EAST, BANK_JOIN_MS)

    # A short dash and then nothing. The bank join itself already pivots R2 left
    # onto the road; these few blocks are the visible break for it, and then its
    # queue ENDS, so the scheduler holds it at ACTION_STOP for the rest of the
    # stage while the cops close. That standstill is R2 being caught.
    #
    # It is deliberately short. R2 used to be given fourteen slow blocks, which
    # carried it right up the east side into C1 coming the other way -- about
    # 25 cm of overlap on a 78 cm quadrant, so R2 spent the last seconds of the
    # run driving into a stationary cop. Stopping it here removes that entirely.
    #
    # ACTION_SLOW is the same three-sensor follower at half speed, so R2 is line
    # following the whole way; it just gets roughly twice as many correction
    # cycles per centimetre, which is what keeps it on the line out of the bank.
    repeat_slow(ROBBER_EAST, R2_ESCAPE_STEPS)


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

    # From the bank to either outer side road is only 8.4/8.5 cm. R1 takes the
    # short west approach, bends right/north, then uses the long vertical side.
    repeat_forward(ROBBER_WEST, SHORT_SECTION_STEPS)
    curve_right(ROBBER_WEST)
    repeat_forward(ROBBER_WEST, LONG_SECTION_STEPS)

    # R2 takes the mirrored short east approach, turns north at the east-side
    # road, and keeps circulating around the northeast loop.
    repeat_forward(ROBBER_EAST, SHORT_SECTION_STEPS)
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


def requires_line_ack(action: number):
    # These actions happen on, or join, the white road. A timer is never enough
    # to advance them; the robot must report middle-sensor reacquisition.
    if (action == ACTION_BANK_WEST
            or action == ACTION_BANK_EAST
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
    # On-track special maneuvers stop at their barrier if white was not found.
    # Capture/escape may still use their bounded timers because escape is the
    # one intentional movement away from the road and off the field.
    if requires_line_ack(action) == 1:
        # The bank join is the one line-ack barrier that is allowed to give up.
        # It is the only such action a robber runs, and it happens away from
        # both cops. Without this escape a single lost ack packet stalls the
        # whole stage: run_routes() never sees the queue advance, so all four
        # robots sit at ACTION_STOP indefinitely with nothing on the display to
        # say why. Every patrol barrier keeps its original unbounded wait.
        # The intersection pivots are bounded for the same reason. A pivot that
        # cannot reacquire the line stops the robot permanently AND leaves its
        # queue stuck, so run_routes() never sees the stage finish and every
        # other robot runs out of route while that one sits there. Advancing on
        # the timer at least lets the robot try to line-follow its way out and
        # lets the demonstration continue.
        if (action == ACTION_BANK_WEST
                or action == ACTION_BANK_EAST
                or action == ACTION_TURN_LEFT_90
                or action == ACTION_TURN_RIGHT_90):
            if elapsed_ms >= duration_ms + BANK_ACK_GRACE_MS:
                return 1
        # FACE_WEST and the U-turn keep their unbounded wait: those are patrol
        # synchronization barriers where proceeding blind is worse than halting.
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

    # Both patrol queues are complete at safe upstream holding points, so any
    # unequal sign delay has been absorbed. Disable signs before releasing C1.
    send_config_all(ACTION_SIGNS_OFF)

    # 1D: C1 enters first and C2 follows after twelve seconds. Each traverses the
    # full middle horizontal and then simply keeps line following around the
    # east end for one uninterrupted 18-second FORWARD action. There is no
    # pivot there; the steering bias alone selects the branch, so C1 ends up
    # northbound and C2 southbound.
    build_patrol_merge_stage()
    run_routes(1)
    if cancel_requested == 1:
        route_running = 0
        return

    # 2: patrol is over. One short deliberate beat, then pursuit begins and the
    # robbers leave the bank on the same tick. Signs are already disabled and
    # stay disabled: the robbers never obey them and pursuit is not patrol.
    hold_all(PURSUIT_HANDOFF_MS)
    if cancel_requested == 1:
        route_running = 0
        return

    # One stage, not two: the cops' whole approach is a single uninterrupted
    # queue, so there is no barrier partway through it that could strand them
    # mid-road. They reach their blocking positions, run out of queue, and the
    # scheduler holds them at ACTION_STOP while the robbers keep running.
    build_pursuit_stage()
    run_routes(2)
    if cancel_requested == 1:
        route_running = 0
        return

    # The close and capture stages stop here. The COP half of every builder
    # below still assumes both cops begin at the center facing north and south,
    # which is not where this route leaves them, so none of them are called
    # yet. Their ROBBER half is still valid, because the robbers do start from
    # the bank exactly as those builders assume.
    basic.show_icon(IconNames.YES)
    route_running = 0
    return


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
