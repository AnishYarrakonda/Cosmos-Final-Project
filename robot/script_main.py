# ============================================================================
# robot/script_main.py -- the hardcoded backup demo. ONE program, all four cars.
#
# The adaptive stack (cop_main / robber_main / rules.py) decides what to do from
# where it thinks it is. This one does not decide anything. script.py says what
# to do and for how long, the base station says when the clock starts, and the
# line follower steers. Nothing here asks the robot where it is, so nothing here
# can be wrong about where it is -- which is the entire point, because the
# odometry that answers that question is what stopped being trustworthy.
#
# WHAT IS AND IS NOT HARDCODED
#   hardcoded: every speed, every duration, every turn direction  (script.py)
#   live:      steering (line follower), pivot termination (line sensor),
#              obstacle stop (ultrasonic), start instant (radio)
#
# The live parts are all SAFETY or ACCURACY, never route. A robot that loses the
# road still turns where the script says; it just finds the road again first.
#
# ROLE PICK, at boot, before anything moves:
#   A cycles  COP 1 -> COP 2 -> ROB 1 -> ROB 2 -> COP 1 ...
#   B locks it in and sends HELLO to the base.
# The display shows 1 2 3 4 for the four roles so two people setting up four
# cars can see at a glance that nobody picked the same one twice.
#
# THEN THE BARRIER: the car sits still until the base broadcasts PHASE. Four
# independent stopwatches would make a choreography meaningless -- every car
# zeroes the same clock off the same packet, and every step boundary from then
# on is measured against it.
#
# BASE CONTROLS, unchanged from base_main.py:
#   A       start (PHASE)            B    HALT / RESUME (freeze, resumable)
#   A+B     ALLSTOP (terminal)
#
# HALT freezes the SCRIPT CLOCK, not just the motors. Freezing the wheels while
# the clock ran on would resume the demo several steps further along than the
# car actually is, which is worse than not freezing at all.
# ============================================================================

# ---- role, and the clock ---------------------------------------------------

my_role = 0
role_locked = 0
my_radio_id = 0

# The shared clock. script_t0 is the hal_millis() reading at which the base
# said go; everything downstream is (now - script_t0), never an accumulator.
# A running sum of loop periods drifts, and every timing claim in this program
# rests on this one subtraction being exact.
script_t0 = 0
started = 0
finished = 0

# HALT bookkeeping. The freeze is ONE mechanism: on RESUME the clock's origin is
# slid forward by however long the freeze lasted, so (now - script_t0) picks up
# at exactly the step it was in. There is deliberately no second "frozen script
# time" variable -- the main loop never reads the clock while halted, so a
# stored reading would be write-only state that looked load-bearing and was not.
halted = 0
halt_began = 0

allstopped = 0
cur_step = -1

# ---- follower state --------------------------------------------------------

last_correction = 1
both_blue_since = -1

# ---- pivot state -----------------------------------------------------------
# A pivot is sensor-terminated but TIME-BOXED: it swings until the bar
# reacquires the road, and then holds still for whatever is left of the step.
# Terminating early keeps the heading honest; keeping the step's full duration
# keeps the four clocks together. Doing only the first would desynchronise the
# meet, and doing only the second is the blind timed pivot this replaces.
pivot_step = -1
pivot_done = 0
pivot_saw_dark = 0
pivot_confirm = 0

# ---- e-stop ----------------------------------------------------------------
# Latched with hysteresis. The script clock keeps running through an e-stop:
# the car loses that time and does not get it back. A car that quietly made up
# lost ground afterwards would be somewhere other than where the script says.
estop = 0
next_estop_ms = 0


def clamp_pct(v: number):
    if v > FOLLOW_MAX_PCT:
        return FOLLOW_MAX_PCT
    if v < FOLLOW_MIN_PCT:
        return FOLLOW_MIN_PCT
    return v


def follow_step(vals: List[number], now: number, pct: number):
    """One non-blocking pass of the white-road follower. Writes no position.

    Same five patterns as patrol_main.follow_white_road, in percent instead of
    raw PWM. L1 / M / R1 are sensors 1 / 2 / 3 of five:
        010 straight   110 soft left   100 hard left
                       011 soft right  001 hard right
    """
    global last_correction, both_blue_since

    if pct <= 0:
        hal_stop()
        return

    straight = clamp_pct(pct)
    soft = int(straight * FOLLOW_SOFT_NUM / FOLLOW_SOFT_DEN)

    left = vals[1]
    middle = vals[2]
    right = vals[3]

    if left == 0 and middle == 1 and right == 0:
        both_blue_since = -1
        hal_motors(straight, straight)
        return
    if left == 1 and middle == 1 and right == 0:
        both_blue_since = -1
        last_correction = -1
        hal_motors(soft, straight)
        return
    if left == 1 and middle == 0 and right == 0:
        both_blue_since = -1
        last_correction = -1
        hal_motors(0, straight)
        return
    if left == 0 and middle == 1 and right == 1:
        both_blue_since = -1
        last_correction = 1
        hal_motors(straight, soft)
        return
    if left == 0 and middle == 0 and right == 1:
        both_blue_since = -1
        last_correction = 1
        hal_motors(straight, 0)
        return

    # A wide or well-centred road lights L1/M/R1 together, and so does a
    # junction. Neither is a reason to steer, so drive straight through.
    if middle == 1:
        both_blue_since = -1
        hal_motors(straight, straight)
        return
    if left == 1 and right == 1:
        both_blue_since = -1
        hal_motors(straight, straight)
        return

    # Nothing under the bar. A short gap is a mat grid mark crossing the road --
    # coast, do not react to one missing sample. A long one is a lost line, and
    # the recovery is a slow in-place search in the last direction that worked.
    if both_blue_since < 0:
        both_blue_since = now
    if now - both_blue_since <= BLUE_CROSS_MS:
        hal_motors(straight, straight)
        return
    if last_correction < 0:
        hal_motors(0 - FOLLOW_SEARCH_PCT, FOLLOW_SEARCH_PCT)
    else:
        hal_motors(FOLLOW_SEARCH_PCT, 0 - FOLLOW_SEARCH_PCT)


def pivot_start(idx: number):
    """Arm a pivot. Called once, on the pass that first enters a PIVOT step."""
    global pivot_step, pivot_done, pivot_saw_dark, pivot_confirm
    pivot_step = idx
    pivot_done = 0
    pivot_saw_dark = 0
    pivot_confirm = 0


def pivot_step_run(sign: number, into_ms: number, span_ms: number,
                   vals: List[number]):
    """One pass of a sensor-terminated pivot. Returns 1 while still swinging.

    The sensor is ignored for the first PIVOT_CONFIRM_FROM_PCT of the swing.
    At the start of a turn the bar is still over the road being LEFT, so an
    early confirm would stop the pivot before it had turned anywhere -- the
    car would sit at the junction pointing the way it came, and every step
    after it would be driven in the wrong direction.
    """
    global pivot_done, pivot_saw_dark, pivot_confirm

    if pivot_done == 1:
        hal_stop()
        return 0

    if sign >= 0:
        hal_motors(PIVOT_PCT, 0 - PIVOT_PCT)
    else:
        hal_motors(0 - PIVOT_PCT, PIVOT_PCT)

    if into_ms * 100 < span_ms * PIVOT_CONFIRM_FROM_PCT:
        return 1

    if vals[2] == 0:
        pivot_saw_dark = 1
        pivot_confirm = 0
    elif pivot_saw_dark == 1:
        pivot_confirm = pivot_confirm + 1
        if pivot_confirm >= PIVOT_CONFIRM_SAMPLES:
            pivot_done = 1
            hal_stop()
            return 0
    return 1


def script_now(now: number):
    """Reading on the shared clock.

    A subtraction, never an accumulator. Summing loop periods drifts -- after
    7100 passes at 10 ms the sum is not 71000 -- and every timing claim in this
    program rests on this one line being exact.
    """
    return now - script_t0


def apply_step(idx: number, into_ms: number, now: number, vals: List[number]):
    """Drive whatever step idx says, given how far into it we are."""
    kind = step_kind(my_role, idx)
    arg = step_arg(my_role, idx)

    if kind == KIND_FOLLOW:
        follow_step(vals, now, arg)
        return
    if kind == KIND_CREEP:
        # No steering. A creep exists to put the wheel axis on a junction the
        # bar has already crossed, and the bar is past the line by then, so
        # anything the follower did with it would be a correction toward a road
        # that is no longer under the sensors.
        pct = clamp_pct(arg)
        hal_motors(pct, pct)
        return
    if kind == KIND_PIVOT:
        if pivot_step != idx:
            pivot_start(idx)
        pivot_step_run(arg, into_ms, step_ms(my_role, idx), vals)
        return
    # HOLD and DONE are both "motors off". They are separate kinds because DONE
    # means the run is over for this car and HOLD does not.
    hal_stop()


def lights_for_step(idx: number):
    kind = step_kind(my_role, idx)
    if kind == KIND_DONE:
        hal_set_rgb(255, 0, 0)
        return
    if kind == KIND_HOLD:
        hal_set_rgb(255, 255, 0)
        return
    if my_role == ROLE_COP1 or my_role == ROLE_COP2:
        hal_set_rgb(0, 0, 255)
    else:
        hal_set_rgb(0, 255, 0)


# ---- setup -----------------------------------------------------------------

def show_role():
    hal_show_number(my_role + 1)


def pick_role():
    """A cycles, B locks. Blocks until B -- nothing moves before a role exists."""
    global my_role, role_locked, my_radio_id

    show_role()
    while role_locked == 0:
        if hal_button_a():
            while hal_button_a():
                hal_pause(10)
            my_role = my_role + 1
            if my_role >= N_ROLES:
                my_role = 0
            show_role()
        if hal_button_b():
            while hal_button_b():
                hal_pause(10)
            role_locked = 1
        hal_pause(20)

    my_radio_id = my_role
    hal_show_ok()
    hal_pause(300)
    hal_clear_display()
    hal_radio_send(pack_hello(my_radio_id, 0))


def wait_for_go():
    """Sit still until the base starts the clock. Everything is on this packet."""
    global script_t0, started
    while started == 0:
        m = hal_radio_recv()
        if m != -1:
            if msg_type(m) == TYPE_PHASE:
                # Zero the clock and LEAVE. Falling through to the poll pause
                # below would spend the first 20 ms of the demo standing here,
                # so every car would begin its first leg already 20 ms behind
                # its own clock -- small, constant, and entirely avoidable.
                script_t0 = hal_millis()
                started = 1
                hal_clear_display()
                return
            if msg_type(m) == TYPE_ALLSTOP:
                return
        # A cop that lost its base can still be started by hand.
        if hal_button_a():
            while hal_button_a():
                hal_pause(10)
            script_t0 = hal_millis()
            started = 1
            hal_clear_display()
            return
        hal_pause(20)
    hal_clear_display()


def handle_radio():
    # script_t0 is REBOUND on resume, so it has to be declared here too.
    global halted, halt_began, allstopped, script_t0
    m = hal_radio_recv()
    while m != -1:
        t = msg_type(m)
        if t == TYPE_ALLSTOP:
            allstopped = 1
            return
        if t == TYPE_HALT:
            if halted == 0:
                halted = 1
                halt_began = hal_millis()
        elif t == TYPE_RESUME:
            if halted == 1:
                halted = 0
                # Slide the origin forward by the length of the freeze. The
                # script resumes at the step it was in, not several steps on.
                script_t0 = script_t0 + (hal_millis() - halt_began)
        m = hal_radio_recv()


def check_estop(now: number):
    """Latched obstacle stop, polled at ESTOP_POLL_MS rather than every pass.

    The ultrasonic read blocks for tens of milliseconds. Calling it every
    LOOP_MS would spend the loop inside the sensor and leave the line follower
    correcting a few times a second, which on a mat with 90-degree crossings is
    how a car walks off the road. Between pings the last verdict stands.

    A reading of 0 means "nothing in range" on this sensor, not "touching".
    """
    global estop, next_estop_ms

    if now < next_estop_ms:
        return estop
    next_estop_ms = now + ESTOP_POLL_MS

    gap_cm = hal_read_distance_cm()
    if estop == 0:
        if gap_cm > 0 and gap_cm <= ESTOP_CM:
            estop = 1
    else:
        if gap_cm <= 0 or gap_cm >= ESTOP_CLEAR_CM:
            estop = 0
    return estop


# ---- main ------------------------------------------------------------------

def script_main():
    global cur_step, finished

    hal_init_common()
    pick_role()
    wait_for_go()

    while True:
        now = hal_millis()
        handle_radio()

        if allstopped == 1:
            hal_stop()
            hal_set_rgb(255, 0, 0)
            hal_show_fail()
            return

        if halted == 1:
            hal_stop()
            hal_set_rgb(255, 255, 0)
            hal_pause(LOOP_MS)
            continue

        t = script_now(now)
        idx = step_at(my_role, t)

        if idx == -1:
            if finished == 0:
                finished = 1
                hal_stop()
                hal_set_rgb(0, 0, 0)
                hal_show_ok()
            hal_pause(LOOP_MS)
            continue

        # Bring-up brake. -1 runs the whole timeline; any other value stops the
        # car the moment it would enter the step after that one, which is how a
        # 71 s demo gets built and checked five seconds at a time instead of
        # being debugged all at once on the floor.
        if STOP_AFTER_STATE >= 0 and idx > STOP_AFTER_STATE:
            hal_stop()
            hal_show_number(STOP_AFTER_STATE)
            hal_pause(LOOP_MS)
            continue

        if idx != cur_step:
            cur_step = idx
            lights_for_step(idx)
            hal_log("step " + str(idx) + " t=" + str(t))

        vals = hal_read_line()

        if check_estop(now) == 1:
            # Stopped, but the clock is NOT stopped. See the note at the top.
            hal_stop()
            hal_set_rgb(255, 0, 0)
            hal_pause(LOOP_MS)
            continue

        into = t - step_start_ms(my_role, idx)
        apply_step(idx, into, now, vals)
        hal_pause(LOOP_MS)


script_main()
