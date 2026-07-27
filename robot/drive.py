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
#   in between  my_frac = elapsed time * nominal speed / road length
#
# Junctions are absolute landmarks. Position snaps back to an exactly known
# value every 2-6 seconds, so error cannot accumulate across the mat -- the
# worst it can ever be is one road's worth, and then it is gone.
#
# There is deliberately NO encoder in any of this. The Maqueen extension has no
# cumulative tick counter; the nearest thing, read_real_time_speed, is a RATE,
# and an earlier version of this project differenced it and divided by a ticks
# constant, which computes an acceleration and calls it a distance. Rather than
# fix that arithmetic, the whole dependency is gone.
# ============================================================================

my_de = 0
my_frac = 0.0
edge_start_ms = 0
last_error_sign = 1
lost_line_start = -1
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
    """Integrate distance along the current road, and notice if we are lost.

    THIS INTEGRATES; IT DOES NOT EXTRAPOLATE. The first version computed
    frac = (now - edge_start) * SPEEDS[current] / L, which is only correct if
    the robot has been doing the current speed for the whole road. It has not:
    it slows for corners, halts for a stop sign, holds at the hub, and stops
    dead for a wreck. Two consequences, both silent and both bad:

      * a second spent stationary at the stop line was still paid out as seven
        inches of road, so the position broadcast to everyone else ran ahead of
        the car and kept running
      * the moment cop_speed returned SPD_STOP the whole product went to zero
        and the estimate JUMPED BACK to the start of the road -- the robot
        announced, over the radio, that it had teleported backwards

    Integrating at the speed actually commanded during each interval has neither
    failure. The step is capped so a slow loop -- a HuskyLens read is tens of
    milliseconds -- cannot be paid out as inches nobody drove.

    LOST is now measured in distance rather than time, for the same reason: a
    robot that spent thirty seconds waiting for a blocked lane to clear has not
    missed a junction, it has been standing still.
    """
    global my_frac, is_lost, edge_in, pos_last_ms
    now = hal_millis()
    dt = now - pos_last_ms
    pos_last_ms = now
    if dt < 0:
        dt = 0
    if dt > POS_MAX_STEP_MS:
        dt = POS_MAX_STEP_MS
    edge_in = edge_in + (dt / 1000.0) * SPEEDS[cmd_speed_idx]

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
    """Raw sensor answer: all five over tape at once.

    That is what a crossing looks like from underneath -- the road you are on
    plus the road going across it, and the bar is wide enough to see both. It is
    also what a full-width bar of tape looks like, which is why each of the four
    T-junctions on the loop needs a short stub of tape on the OUTSIDE, opposite
    its spoke. Without one, a robot driving round the loop sees the spoke join
    from one side only, three sensors light instead of five, and it goes past the
    junction without ever knowing it was there. Nothing else re-anchors position,
    so that one missing inch of tape loses the whole demo.
    """
    i = 0
    while i < NUM_LINE_SENSORS:
        if line_vals[i] == 0:
            return 0
        i = i + 1
    return 1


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
    global junction_seen_clear
    raw = bar_on_junction(line_vals)
    if raw == 0:
        junction_seen_clear = 1
        return 0
    if junction_seen_clear == 0:
        return 0
    if hal_millis() < junction_deaf_until_ms:
        return 0
    return 1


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
    if turn == TURN_RIGHT:
        pivot_in_place(1, TURN_90_MS)
    elif turn == TURN_LEFT:
        pivot_in_place(-1, TURN_90_MS)
    elif turn == TURN_UTURN:
        pivot_in_place(1, UTURN_PIVOT_MS)
    else:
        # Straight on. Still settle, so the crossing is read once and not three
        # times as the bar clears it, but there is nothing to swing.
        hal_stop()
        hal_pause(JUNCTION_BRAKE_MS)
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
    """Drive off the building, onto the line, and TURN TO FACE THE WAY CHOSEN.

    The robber is parked on the bank with its nose pointing at the road, so
    driving forward puts it ACROSS the road, not along it. The turn is not
    optional and it was missing: the first version drove forward, declared
    itself on directed edge `exit_de`, and handed over to the line follower --
    which found five sensors on tape at once, called it a junction, and turned
    at random. Whichever way it ended up facing, the position it broadcast said
    otherwise, and every cop planned against a robber that was not there.

    Which way to swing depends only on how the car was parked, so it is one
    configured sign rather than something derived from a drawing.
    """
    global junction_seen_clear, junction_deaf_until_ms
    sign = BANK_EXIT_TURN_SIGN
    if exit_de != BANK_DE:
        sign = -sign
    set_cmd_speed(SPD_CRUISE)
    hal_motors(SPEED_PCT[SPD_CRUISE], SPEED_PCT[SPD_CRUISE])
    hal_pause(BANK_EXIT_MS)
    pivot_in_place(sign, TURN_90_MS)
    frac = BANK_FRAC
    if exit_de != BANK_DE:
        # Same physical spot walked the other way, so the fraction mirrors.
        frac = 1.0 - BANK_FRAC
    anchor_at(exit_de, frac)
    # Sitting across the road with the whole bar on tape. Same deafness a
    # junction gets, for the same reason.
    junction_seen_clear = 0
    junction_deaf_until_ms = hal_millis() + JUNCTION_CLEAR_MS


def follow_line(line_vals: List[number], speed_pct: number):
    """Proportional steering. Returns nothing; commands the motors directly."""
    global last_error_sign, lost_line_start
    now = hal_millis()

    if line_is_lost(line_vals):
        if lost_line_start == -1:
            lost_line_start = now
        if now - lost_line_start > LOST_LINE_MS:
            # Sweep back toward whichever side the line was last seen on.
            if last_error_sign >= 0:
                hal_motors(PIVOT_RECOVERY_PCT, -PIVOT_RECOVERY_PCT)
            else:
                hal_motors(-PIVOT_RECOVERY_PCT, PIVOT_RECOVERY_PCT)
            return
        hal_motors(speed_pct, speed_pct)
        return

    lost_line_start = -1
    err = line_error(line_vals)
    if err >= 0.0:
        last_error_sign = 1
    else:
        last_error_sign = -1

    turn_term = KP * err
    left = speed_pct + turn_term
    right = speed_pct - turn_term
    if left > 100:
        left = 100
    if left < -100:
        left = -100
    if right > 100:
        right = 100
    if right < -100:
        right = -100
    hal_motors(left, right)
