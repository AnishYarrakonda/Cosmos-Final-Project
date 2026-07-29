# ============================================================================
# robot/drive.py -- line following, junction detection, and position.
#
# Shared by cop_main and robber_main; the base station does not include it
# because it never moves.
#
# HOW A ROBOT KNOWS WHERE IT IS
# -----------------------------
# Position is (my_de, my_frac): which road, and how far along it.
#
#   at boot     the operator declares the starting road on the buttons
#   at junction my_de = TRANSITION[my_de][turn], my_frac = 0   <-- HARD RESET
#   in between  wheel-speed feedback is integrated into distance / road length
#
# Junctions are absolute landmarks. Position snaps back to an exactly known
# value every 2-6 seconds, so error cannot accumulate across the mat -- the
# worst it can ever be is one road's worth, and then it is gone.
#
# Maqueen exposes wheel speed rather than cumulative ticks. Integrating that
# measured rate is valid odometry; junction detection then snaps accumulated
# drift back to zero every road. If speed feedback is temporarily unavailable,
# the commanded nominal speed is the bounded fallback for that sample.
# ============================================================================

my_de = 0
my_frac = 0.0
edge_start_ms = 0
last_error_sign = 1
last_line_error = 0.0
filtered_line_error = 0.0
lost_line_start = -1
both_blue_since = -1
is_lost = 0
pending_turn = 1          # TURN_STRAIGHT
cmd_speed_idx = 2         # SPD_CRUISE

#: Inches driven along the CURRENT road, integrated. See update_position.
edge_in = 0.0
#: When the integrator was last paid out. Distinct from edge_start_ms, which is
#: when the road was entered and never moves.
pos_last_ms = 0

#: Junction detection is deaf until BOTH of these say it may listen again: the
#: bar has read "no junction" at least once since the last one, and enough time
#: has passed to have driven clear of it.
junction_seen_clear = 1
junction_deaf_until_ms = 0
junction_streak = 0

# Encoder sample shared by odometry and closed-loop speed control.
next_odom_read_ms = 0
last_measured_speed_in_s = 0.0
new_speed_sample = 0
speed_control_pct = 30.0


def declare_start(default_de: number):
    """Boot-time placement. Button A cycles the candidate starting road and
    shows its number; button B locks it in. This is the one absolute position
    fix the robot ever gets, so it is worth the two seconds it costs.

    The mat should be marked with tape at each start road so 'de 0' means the
    same thing every run.
    """
    cand = default_de
    hal_show_number(cand)
    locked = 0
    while locked == 0:
        if hal_button_a():
            cand = (cand + 1) % N_DIRECTED
            hal_show_number(cand)
            while hal_button_a():
                hal_pause(10)
        if hal_button_b():
            locked = 1
            while hal_button_b():
                hal_pause(10)
        hal_pause(20)
    anchor_at(cand, 0.0)
    hal_show_ok()


def set_cmd_speed(idx: number):
    """Record what the wheels were just told to do.

    Every stop in the program goes through here, because the position estimate
    is paid out at the CURRENTLY COMMANDED speed and a stop that does not say so
    is credited as driving. A cop held at a four-way stop for a second was
    getting seven inches up the road for it.
    """
    global cmd_speed_idx
    cmd_speed_idx = idx


def update_position():
    """Integrate the V3 wheel-speed encoders and snap back at every junction.

    Exact road dimensions are not required to drive: the line and junction
    sensors own physical motion. Lengths only convert measured distance to the
    radio fraction used for planning between landmarks.
    """
    global my_frac, is_lost, edge_in, pos_last_ms
    global next_odom_read_ms, last_measured_speed_in_s, new_speed_sample
    now = hal_millis()
    dt = now - pos_last_ms
    pos_last_ms = now
    if dt < 0:
        dt = 0
    if dt > POS_MAX_STEP_MS:
        dt = POS_MAX_STEP_MS
    if now >= next_odom_read_ms:
        next_odom_read_ms = now + ODOM_POLL_MS
        speeds = hal_read_wheel_speeds()
        average_cm_s = (abs(speeds[0]) + abs(speeds[1])) / 2.0
        magnitude = abs(hal_last_left_pct) + abs(hal_last_right_pct)
        forward = hal_last_left_pct + hal_last_right_pct
        ratio = 0.0
        if magnitude > 0 and forward > 0:
            ratio = forward / magnitude
        last_measured_speed_in_s = average_cm_s * ratio / 2.54
        new_speed_sample = 1
    distance_speed = last_measured_speed_in_s
    if (abs(hal_last_left_pct) + abs(hal_last_right_pct) <= 0
            or hal_last_left_pct + hal_last_right_pct <= 0):
        distance_speed = 0.0
    edge_in = edge_in + (dt / 1000.0) * distance_speed

    L = DE_LEN[my_de]
    if L <= 0.0:
        my_frac = 0.0
    else:
        f = edge_in / L
        if f < 0.0:
            f = 0.0
        if f > 1.0:
            f = 1.0
        my_frac = f
    if edge_in > L * LOST_EDGE_FACTOR:
        is_lost = 1
    else:
        is_lost = 0


def speed_pct_for_command():
    """Encoder feedback that turns a policy speed index into motor percent."""
    global speed_control_pct, new_speed_sample
    if cmd_speed_idx == SPD_STOP:
        speed_control_pct = 0
        new_speed_sample = 0
        return 0
    if speed_control_pct < SPEED_PCT_MIN:
        speed_control_pct = SPEED_PCT[cmd_speed_idx]
    if new_speed_sample == 1:
        error_cm_s = (
            SPEEDS[cmd_speed_idx] - last_measured_speed_in_s) * 2.54
        speed_control_pct = speed_control_pct + SPEED_KP_PCT * error_cm_s
        new_speed_sample = 0
    if speed_control_pct < SPEED_PCT_MIN:
        speed_control_pct = SPEED_PCT_MIN
    if speed_control_pct > SPEED_PCT_MAX:
        speed_control_pct = SPEED_PCT_MAX
    return speed_control_pct


def anchor_at(de: number, frac: number):
    """Hard-reset the estimate: this road, this far along, as of now.

    Called at every junction and after every re-entry onto the line. The whole
    localization scheme rests on this happening every few seconds -- error
    cannot accumulate across the mat because it is thrown away this often.
    """
    global my_de, my_frac, edge_in, edge_start_ms, pos_last_ms
    my_de = de
    my_frac = frac
    edge_in = frac * DE_LEN[de]
    edge_start_ms = hal_millis()
    pos_last_ms = edge_start_ms


def bar_on_junction(line_vals: List[number]):
    """Broad printed junction: at least four of the five sensors see white."""
    i = 0
    count = 0
    while i < NUM_LINE_SENSORS:
        if line_vals[i] == 1:
            count = count + 1
        i = i + 1
    if count >= 4:
        return 1
    return 0


def at_junction(line_vals: List[number]):
    """Is this a NEW junction?

    A pivot swings the car without moving it off the crossing, so a robot that
    has just turned is still standing on the tape that told it to turn. Read
    naively, one junction is detected on every pass of the main loop: it turns,
    reads the same all-five, turns again, and stays there pivoting on one square
    of tape until somebody picks it up.

    Two conditions to re-arm, because either alone breaks. Time alone is wrong
    when the car is crawling and takes longer than the timeout to clear a wide
    crossing. Clearance alone is wrong when a pivot leaves the bar half on the
    band, flickering, and re-arms on a single dropout.
    """
    global junction_seen_clear, junction_streak
    raw = bar_on_junction(line_vals)
    if raw == 0:
        junction_streak = 0
        junction_seen_clear = 1
        return 0
    if junction_seen_clear == 0:
        return 0
    if hal_millis() < junction_deaf_until_ms:
        return 0
    junction_streak = junction_streak + 1
    if junction_streak >= JUNCTION_CONFIRM_FRAMES:
        junction_streak = 0
        return 1
    return 0


def line_is_lost(line_vals: List[number]):
    i = 0
    while i < NUM_LINE_SENSORS:
        if line_vals[i] == 1:
            return 0
        i = i + 1
    return 1


def line_error(line_vals: List[number]):
    """Weighted centroid of the lit sensors. Positive means the line is to the
    right, so the robot should steer right."""
    total = 0.0
    count = 0
    i = 0
    while i < NUM_LINE_SENSORS:
        if line_vals[i] == 1:
            total = total + (i - 2)
            count = count + 1
        i = i + 1
    if count == 0:
        return 0.0
    return total / count


def pivot_in_place(sign: number, ms: number):
    """Swing the nose without going anywhere. sign +1 turns right, -1 turns left.

    Settle first. The car arrives at a crossing still rolling, and starting a
    pivot against that momentum puts the sensor bar somewhere other than over
    the junction when the wheels start to counter-rotate.
    """
    hal_stop()
    hal_pause(JUNCTION_BRAKE_MS)
    if sign >= 0:
        hal_motors(PIVOT_RECOVERY_PCT, -PIVOT_RECOVERY_PCT)
    else:
        hal_motors(-PIVOT_RECOVERY_PCT, PIVOT_RECOVERY_PCT)
    hal_pause(ms)
    hal_stop()


def physical_turn_for(de: number, logical_turn: number):
    # The Four-Loop print pinches at TOP and BOTTOM. Continuing around the rim
    # is logically straight in the graph but physically a cusp pivot.
    if logical_turn == TURN_STRAIGHT:
        if de == 2 or de == 6:
            return TURN_LEFT
        if de == 1 or de == 5:
            return TURN_RIGHT
    return logical_turn


def sensor_pivot(turn: number):
    """Pivot until the middle sensor leaves the old road and finds the exit."""
    direction = -1
    if turn == TURN_RIGHT:
        direction = 1
    started = hal_millis()
    saw_blue = 0
    centred = 0
    while hal_millis() - started < SENSOR_TURN_MAX_MS:
        if direction < 0:
            hal_motors(0 - SENSOR_TURN_PCT, SENSOR_TURN_PCT)
        else:
            hal_motors(SENSOR_TURN_PCT, 0 - SENSOR_TURN_PCT)
        elapsed = hal_millis() - started
        vals = hal_read_line()
        if elapsed >= SENSOR_TURN_MIN_MS:
            if vals[2] == 0:
                saw_blue = 1
                centred = 0
            elif saw_blue == 1:
                centred = centred + 1
                if centred >= SENSOR_TURN_CONFIRM:
                    break
        hal_pause(10)
    hal_stop()


def take_junction(turn: number):
    """EXECUTE a turn, then re-anchor the position estimate. This is the moment
    all accumulated timing error is discarded.

    The execution half of this used to be missing. take_junction updated my_de
    and returned, and the line follower carried straight on -- so a cop that had
    decided to turn right drove through the junction believing it had turned,
    and every position it broadcast from then on was wrong. It cannot round a
    corner by following the line either: there is no curve to follow, the two
    roads cross at ninety degrees. A pivot is the only way through, and it costs
    TURN_90_MS of standing still. The simulator charges exactly this.
    """
    global junction_seen_clear, junction_deaf_until_ms
    out = turn_result(my_de, turn)
    if out == -1:
        turn = first_legal_turn(my_de)
        out = turn_result(my_de, turn)
    if out == -1:
        return
    physical_turn = physical_turn_for(my_de, turn)

    # Move the axle, rather than only the forward sensor bar, into the crossing.
    hal_stop()
    hal_pause(JUNCTION_BRAKE_MS)
    hal_motors(JUNCTION_ENTRY_PCT, JUNCTION_ENTRY_PCT)
    hal_pause(JUNCTION_CENTER_MS)
    hal_stop()

    if physical_turn == TURN_RIGHT or physical_turn == TURN_LEFT:
        sensor_pivot(physical_turn)
    elif physical_turn == TURN_UTURN:
        pivot_in_place(1, UTURN_PIVOT_MS)
    anchor_at(out, 0.0)
    # Standing on the crossing we just took. Deaf until we have driven off it.
    junction_seen_clear = 0
    junction_deaf_until_ms = hal_millis() + JUNCTION_CLEAR_MS


def do_uturn():
    """Pivot in place, then treat the reversed road as freshly entered from the
    far end -- which is exactly where we now are.

    The same physical spot, walked the other way, so the fraction mirrors: 0.3
    of the way along becomes 0.7 of the way along the reverse. The old version
    backdated a timestamp to fake this, which only worked while the estimate was
    a straight-line extrapolation from one; the integrator can just be told.
    """
    rev = DE_REVERSE[my_de]
    back = 1.0 - my_frac
    pivot_in_place(1, UTURN_PIVOT_MS)
    if back < 0.0:
        back = 0.0
    if back > 1.0:
        back = 1.0
    anchor_at(rev, back)


def join_from_bank(exit_de: number):
    """Drive forward until the real white road is found, then turn onto it."""
    global junction_seen_clear, junction_deaf_until_ms
    sign = BANK_EXIT_TURN_SIGN
    if exit_de != BANK_DE:
        sign = -sign

    started = hal_millis()
    confirmed = 0
    while hal_millis() - started < BANK_SEARCH_MAX_MS:
        hal_motors(JUNCTION_ENTRY_PCT, JUNCTION_ENTRY_PCT)
        vals = hal_read_line()
        white_count = 0
        i = 0
        while i < NUM_LINE_SENSORS:
            if vals[i] == 1:
                white_count = white_count + 1
            i = i + 1
        if white_count >= 2:
            confirmed = confirmed + 1
            if confirmed >= BANK_LINE_CONFIRM_FRAMES:
                break
        else:
            confirmed = 0
        hal_pause(10)
    if confirmed < BANK_LINE_CONFIRM_FRAMES:
        hal_stop()
        return 0

    # The sensor bar reaches the road before the axle.
    hal_motors(JUNCTION_ENTRY_PCT, JUNCTION_ENTRY_PCT)
    hal_pause(JUNCTION_CENTER_MS)
    hal_stop()
    if sign >= 0:
        sensor_pivot(TURN_RIGHT)
    else:
        sensor_pivot(TURN_LEFT)

    frac = BANK_FRAC
    if exit_de != BANK_DE:
        # Same physical spot walked the other way, so the fraction mirrors.
        frac = 1.0 - BANK_FRAC
    anchor_at(exit_de, frac)
    # Sitting across the road with the whole bar on tape. Same deafness a
    # junction gets, for the same reason.
    junction_seen_clear = 0
    junction_deaf_until_ms = hal_millis() + JUNCTION_CLEAR_MS
    return 1


def follow_line(line_vals: List[number], speed_pct: number):
    """Smoothed five-sensor centroid for the white road on navy."""
    global last_error_sign, last_line_error, filtered_line_error
    global lost_line_start, both_blue_since
    now = hal_millis()
    vals = hal_read_line_analog()
    weighted = 0.0
    total = 0.0
    i = 0
    while i < NUM_LINE_SENSORS:
        w = vals[i] - WHITE_MIN
        if w < 0:
            w = 0
        weighted = weighted + (i - 2) * w
        total = total + w
        i = i + 1

    if total >= LINE_MIN_SIGNAL:
        lost_line_start = -1
        both_blue_since = -1
        measured = weighted / total
        filtered_line_error = (
            filtered_line_error * (1.0 - LINE_FILTER_NEW)
            + measured * LINE_FILTER_NEW)
        last_line_error = filtered_line_error
        if filtered_line_error > 0.05:
            last_error_sign = 1
        elif filtered_line_error < -0.05:
            last_error_sign = -1
        correction = ANALOG_KP * filtered_line_error
        left = speed_pct + correction
        right = speed_pct - correction
        maximum = speed_pct + 8
        if maximum > SPEED_PCT_MAX:
            maximum = SPEED_PCT_MAX
        if left < SPEED_PCT_MIN:
            left = SPEED_PCT_MIN
        if right < SPEED_PCT_MIN:
            right = SPEED_PCT_MIN
        if left > maximum:
            left = maximum
        if right > maximum:
            right = maximum
        hal_motors(left, right)
        return

    # Thin blue grid stripe: keep the previous heading long enough to cross it.
    if both_blue_since < 0:
        both_blue_since = now
    if now - both_blue_since <= BLUE_CROSS_MS:
        hal_motors(speed_pct, speed_pct)
        return

    # True loss: slow pivot toward the most recent side of the road.
    if lost_line_start < 0:
        lost_line_start = now
    if last_error_sign >= 0:
        hal_motors(SENSOR_TURN_PCT, 0 - SENSOR_TURN_PCT)
    else:
        hal_motors(0 - SENSOR_TURN_PCT, SENSOR_TURN_PCT)
