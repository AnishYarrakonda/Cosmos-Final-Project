# ============================================================================
# robot/cop_main.py -- the cop program. Flash to BOTH cop micro:bits.
#
# At boot, button A picks which cop this is (0 or 1) and then which road it is
# standing on; button B locks each choice in. Two units, one program.
#
# WHAT THIS FILE DOES AND DOES NOT DECIDE
# ---------------------------------------
# It does not decide where to go. Every turn and every speed comes out of
# rules.py, which is the same file the simulator measured. This file's job is
# to keep an accurate picture of the world, hand it to rules.py, and carry out
# the answer without driving into anything.
#
# THE SHOW HAS TWO MODES AND A BUTTON
# -----------------------------------
# SETUP until the base speaks, then PATROL -- two fixed circuits through the
# hub, stopping at the two directional red signs -- for as long as the operator
# lets it run. The pursuit button on the base flips everyone to PURSUIT at
# once: sirens on, signs ignored, robbers armed. The base can also HALT and
# RESUME the whole show (freeze in place, radio stays alive) without ending it;
# ALLSTOP still ends it for good.
#
# THE CAMERA IS FOR THE STOP SIGN AND NOTHING ELSE
# ------------------------------------------------
# The HuskyLens runs COLOR_RECOGNITION and answers exactly one question: is
# there red in front of me. It is never used to find, identify or track another
# robot, and it is not consulted at all during PURSUIT.
#
# That is not a limitation being worked around, it is the design. Every robot
# broadcasts its own road and position 5 times a second on the shared radio
# group, so this cop already knows where all three other vehicles are, to better
# accuracy than a camera could tell it and without needing line of sight. A
# camera that can only see forwards, only a few feet, and only what is not
# hidden behind a building has nothing to add to that.
#
# PRIORITY ORDER, highest first. The order is the safety argument:
#   1. all-stop from the base station, or both buttons     -- the kill switch
#   2. HALT from the base                                  -- frozen, resumable
#   3. SETUP: hold still until the base starts the show
#   4. emergency stop on the ultrasonic                    -- about to hit something
#   5. stop sign + right-of-way at any signed junction, PATROL only
#   6. blocked-lane recovery                               -- something is not moving
#   7. line following + junction handling                  -- ordinary driving
# ============================================================================

MY_ID = ID_COP_1
PARTNER_ID = ID_COP_2

phase = PHASE_SETUP
running = 1
halted = 0

# World model, indexed by robot id. w_ok folds "still in play" together with
# "heard from recently"; on the mat those are different failures with the same
# consequence, and planning around a unit you cannot hear is how a chase turns
# into a ghost hunt.
w_de = [0, 0, 0, 0]
w_frac = [0.0, 0.0, 0.0, 0.0]
w_active = [1, 1, 1, 1]
w_last_ms = [-100000, -100000, -100000, -100000]
w_ok = [0, 0, 0, 0]
#: How long each robot says it has been waiting at a stop line, in WAIT_TOK_MS
#: units, straight off its position broadcasts. Right-of-way is decided by
#: comparing these -- relative durations, so no two clocks ever need agreeing.
w_wait = [0, 0, 0, 0]
w_arrival = [0, 0, 0, 0]
#: 1 where a robber is CAPTURED and lying in the road. A corpse never moves, so
#: no staleness applies: once the base says a robber is out, where it is stays true.
w_dead = [0, 0, 0, 0]

last_bcast_ms = 0
last_hello_ms = -10000
blocked_since_ms = -1
avoid_edge = -1
avoid_until_ms = 0
stop_sign_lockout_ms = 0
#: When this cop came to rest at a stop line, or -1 when it is not at one.
#: The hold is timed from the moment it is STOPPED, not from the moment the sign
#: came into view -- otherwise most of the "one second stop" is spent braking.
stopped_at_line_ms = -1
stopped_arrival_token = 0
pursuit_pause_until_ms = -1
mission_start_ms = -1
next_husky_poll_ms = 0
red_distance_in = BIG
red_visible = 0


def pick_identity():
    """Button A cycles COP 1 / COP 2, button B confirms."""
    global MY_ID, PARTNER_ID
    cand = 0
    hal_show_string("C1")
    locked = 0
    while locked == 0:
        if hal_button_a():
            cand = (cand + 1) % 2
            if cand == 0:
                hal_show_string("C1")
            else:
                hal_show_string("C2")
            while hal_button_a():
                hal_pause(10)
        if hal_button_b():
            locked = 1
            while hal_button_b():
                hal_pause(10)
        hal_pause(20)
    MY_ID = cand
    if MY_ID == ID_COP_1:
        PARTNER_ID = ID_COP_2
    else:
        PARTNER_ID = ID_COP_1


def refresh_world():
    """Rebuild w_ok from activity and recency, then drop in our own truth.

    A robot always trusts itself more than the radio, so the self slot is
    overwritten from local state after the incoming packets are folded in.
    """
    now = hal_millis()
    i = 0
    while i < N_ROBOTS:
        fresh = 0
        if now - w_last_ms[i] <= STALE_MS:
            fresh = 1
        if w_active[i] == 1 and fresh == 1:
            w_ok[i] = 1
        else:
            w_ok[i] = 0
        i = i + 1
    w_de[MY_ID] = my_de
    w_frac[MY_ID] = my_frac
    w_ok[MY_ID] = 1
    w_last_ms[MY_ID] = now


def drain_radio():
    global phase, running, halted, pursuit_pause_until_ms, mission_start_ms
    while True:
        m = hal_radio_recv()
        if m == -1:
            return
        t = msg_type(m)
        # DIAGNOSTIC: every packet that lands, of any type.
        hal_log("cop " + str(MY_ID) + " rx type=" + str(t) + " id=" + str(msg_id(m)) + " raw=" + str(m))
        if t == TYPE_STATE:
            rid = msg_id(m)
            if rid != MY_ID and rid < N_ROBOTS:
                w_de[rid] = msg_a(m)
                w_frac[rid] = msg_b(m) / 99.0
                w_active[rid] = msg_active(m)
                w_wait[rid] = msg_wait(m)
                w_last_ms[rid] = hal_millis()
        elif t == TYPE_PHASE:
            # Phase codes only ever go UP. The radio is unacknowledged and
            # unordered, so a PATROL packet that arrives late must not be
            # able to drop this cop back out of the chase.
            if msg_a(m) > phase:
                phase = msg_a(m)
                if phase == PHASE_PATROL and mission_start_ms < 0:
                    mission_start_ms = hal_millis()
                if phase == PHASE_PURSUIT:
                    pursuit_pause_until_ms = (
                        hal_millis() + COP_PURSUIT_PAUSE_MS)
                hal_log("cop " + str(MY_ID) + " phase=" + str(phase))
        elif t == TYPE_WAIT:
            rid = msg_id(m)
            if rid != MY_ID and rid < N_ROBOTS:
                w_arrival[rid] = msg_wait_arrival(m)
        elif t == TYPE_CAPTURED:
            rid = msg_a(m)
            if rid < N_ROBOTS:
                w_active[rid] = 0
                # And it is now a road closure. w_active going to 0 makes it stop
                # being a target; w_dead makes it start being an obstacle, and
                # those are different facts. Without the second one every routing
                # function was blind to the wreck and drove into it.
                if rid >= ID_ROB_1:
                    w_dead[rid] = 1
        elif t == TYPE_ALLSTOP:
            running = 0
        elif t == TYPE_HALT:
            halted = 1
        elif t == TYPE_RESUME:
            halted = 0


def maybe_broadcast():
    global last_bcast_ms
    now = hal_millis()
    if now - last_bcast_ms >= BROADCAST_MS:
        last_bcast_ms = now
        tok = 0
        if stopped_at_line_ms >= 0:
            tok = 1
        hal_radio_send(pack_state(MY_ID, my_de, my_frac, 1, tok))
        if stopped_at_line_ms >= 0:
            hal_radio_send(pack_wait_arrival(MY_ID, stopped_arrival_token))


def show_phase_colour():
    if phase == PHASE_PURSUIT:
        hal_set_rgb(0, 0, 255)      # blue lights: pursuing
    else:
        hal_set_rgb(0, 255, 0)      # green: routine patrol


def poll_stop_camera(now: number):
    global next_husky_poll_ms, red_distance_in, red_visible
    if now < next_husky_poll_ms:
        return
    next_husky_poll_ms = now + HUSKY_POLL_MS
    width = hal_poll_red_width()
    if width >= SIGN_MIN_WIDTH_PX:
        red_visible = 1
        red_distance_in = SIGN_CAL_K / width
    else:
        red_visible = 0
        red_distance_in = BIG


# ---------------------------------------------------------------- boot

hal_init_common()
# Hold B while powering on for the line-sensor self-test. First thing to run on
# a mat nobody has driven on: it is how LINE_TAPE_VALUE gets settled, and how you
# find a junction with no full-width bar of tape across it. Checked BEFORE
# pick_identity, which ends by waiting for B to come up again.
if hal_button_b():
    hal_line_self_test()
hal_init_camera()
pick_identity()
if MY_ID == ID_COP_1:
    declare_start(COP_1_START_DE)
else:
    declare_start(COP_2_START_DE)
hal_radio_send(pack_hello(MY_ID, my_de))
hal_log("cop " + str(MY_ID) + " up, group=" + str(RADIO_GROUP) + ", tx hello de=" + str(my_de))
hal_clear_display()


# ----------------------------------------------------------- main loop

while True:
    drain_radio()

    # POSITION AND VOICE FIRST, BEFORE ANY DECISION TO BAIL OUT.
    #
    # Both of these used to sit below the emergency stop, so a robot held up by
    # anything went silent. Two seconds of that and STALE_MS drops it out of
    # every other unit's world model AND out of the base station's capture test:
    # a robber pinned nose to nose against a cop could not be arrested, because
    # as far as the referee was concerned it was no longer on the mat.
    #
    # update_position has to run every pass for a different reason -- it
    # integrates at the speed last commanded, so a pass that skips it and then
    # stops the wheels credits the stopped time to whatever the wheels were
    # doing before.
    update_position()
    refresh_world()
    maybe_broadcast()
    now = hal_millis()

    # ---- 1. kill switch -----------------------------------------------
    if running == 0 or (hal_button_a() and hal_button_b()):
        set_cmd_speed(SPD_STOP)
        hal_stop()
        # White, not red. Every cop on this mat is carrying a camera that has
        # been taught that red means STOP SIGN, and a stopped robot showing red
        # lights is a stop sign to the one behind it. The sign is the only red
        # object in the city.
        hal_set_rgb(255, 255, 255)
        hal_show_fail()
        hal_pause(50)
        continue

    # ---- 2. HALT from the base: frozen, resumable -----------------------
    # The wheels stop; the position estimate and the broadcasts above carry on,
    # so a resumed show does not restart from a two-second-stale world model
    # and the base never loses sight of a frozen robot. Known blind spot: a
    # HALT arriving mid-pivot lands after the pivot's blocking pause finishes,
    # up to ~900 ms late. White lights, same as the kill switch -- the one red
    # thing in this city is the sign.
    if halted == 1:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 255, 255)
        hal_show_string("H")
        hal_pause(50)
        continue

    # ---- 3. SETUP: the show has not started -----------------------------
    # Hold still and re-offer the HELLO once a second until the base answers
    # with any phase broadcast. A one-shot HELLO at boot meant a base powered
    # on after the robots counted nobody, forever.
    if phase == PHASE_SETUP:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        if now - last_hello_ms >= 1000:
            last_hello_ms = now
            hal_radio_send(pack_hello(MY_ID, my_de))
            hal_log("cop " + str(MY_ID) + " tx hello (retry)")
        hal_pause(50)
        continue

    # Pursuit head start. The cop freezes exactly where the button found it,
    # but position broadcasts above stay live while the robbers leave the bank.
    if (phase == PHASE_PURSUIT
            and now < pursuit_pause_until_ms):
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(0, 0, 255)
        hal_pause(20)
        continue

    dist_cm = hal_read_distance_cm()

    if (phase == PHASE_PATROL and SIGN_ON_DE[my_de] == 1
            and now > stop_sign_lockout_ms):
        poll_stop_camera(now)

    # ---- 4. emergency stop ---------------------------------------------
    if dist_cm > 0 and dist_cm < ESTOP_DIST_CM:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 255, 255)
        if blocked_since_ms < 0:
            blocked_since_ms = now
        continue

    # ---- 5. stop sign + right-of-way, PATROL only -----------------------
    # Signs stand at junctions; the robot's own position estimate says when it
    # has reached a signed line (at_sign_line), and the camera confirms the red
    # on the approach below. If the camera is dead the cop still stops at the
    # line, still yields by the wait-token rule and still crosses -- a dead
    # camera costs the visible sign reaction and nothing else.
    #
    # During PURSUIT this whole rung is skipped: sirens. The lockout stops the
    # sign just crossed re-arming as the robot pulls away from it.
    stop_line_reached = at_sign_line(my_de, my_frac)
    if red_visible == 1 and red_distance_in <= STOP_LINE_IN:
        stop_line_reached = 1
    if (phase == PHASE_PATROL and now > stop_sign_lockout_ms
            and stop_line_reached == 1):
        if stopped_at_line_ms < 0:
            set_cmd_speed(SPD_STOP)
            hal_stop()
            stopped_at_line_ms = now
            stopped_arrival_token = int(
                (now - mission_start_ms) / ARRIVAL_TOKEN_MS)
        held = now - stopped_at_line_ms
        if right_of_way_hold_fixed(
                MY_ID, w_de, w_frac, w_ok, w_wait, w_arrival,
                held, stopped_arrival_token) == 1:
            set_cmd_speed(SPD_STOP)
            hal_stop()
            hal_set_rgb(255, 255, 0)
            continue
        # Cleared to cross: my stop is served and the junction is mine.
        stop_sign_lockout_ms = now + STOP_SIGN_LOCKOUT_MS
        stopped_at_line_ms = -1
    else:
        stopped_at_line_ms = -1

    # THE ONLY PLACE THE CAMERA IS USED: confirm the sign on a signed approach.
    # Amber lights say "sign seen". When the block-width API is captured this is
    # also where width -> distance will refine the braking point (SIGN_CAL_K).
    if phase == PHASE_PATROL and now > stop_sign_lockout_ms:
        if SIGN_ON_DE[my_de] == 1:
            if dist_to_next_node(my_de, my_frac) <= SIGN_VIS_IN:
                if red_visible == 1:
                    hal_set_rgb(255, 255, 0)

    # ---- 6. blocked lane ------------------------------------------------
    # NOT INSIDE A SIGNED JUNCTION'S BOX. The whole point of a four-way stop is
    # that two cars come to a halt facing the same square of tape and one of
    # them waits; treating that as a blocked lane and turning round is exactly
    # the wrong reading of the situation, and it turned the centrepiece of the
    # demo into two cops driving away from each other. Rule 5 owns this region
    # and already has a rule for who goes first.
    if phase == PHASE_PATROL and in_sign_zone(my_de, my_frac) == 1:
        blocked_since_ms = -1
    elif dist_cm > 0 and dist_cm < COLLISION_AVOID_CM:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 100, 0)
        if blocked_since_ms < 0:
            blocked_since_ms = now
        if now - blocked_since_ms >= BLOCKED_UTURN_MS:
            # Give up on this road and remember WHICH one it was. Turning round
            # without remembering just sends the robot back into the same
            # obstacle; in simulation that produced 76 U-turns in a single run
            # and a second chase that never happened.
            avoid_edge = DE_EDGE[my_de]
            avoid_until_ms = now + REROUTE_HOLD_MS
            do_uturn()
            blocked_since_ms = -1
        continue
    else:
        blocked_since_ms = -1

    if now >= avoid_until_ms:
        avoid_edge = -1

    # Roads that are shut. hard_mask is the closures a captured robber has
    # caused and is never dropped; bar_mask adds this robot's own reroute bar,
    # which is only a preference.
    bars = block_bars(w_de, w_frac, w_dead, avoid_edge)
    # Junction distances, re-solved with the closed roads taken out. Five nodes,
    # so this is cheap, and without it every route computed below would happily
    # run through a road with a wrecked robot lying in it.
    set_open_roads(corpse_bars(w_de, w_frac, w_dead))

    # ---- 7. drive --------------------------------------------------------
    target = choose_target(w_de, w_frac, w_ok)
    set_cmd_speed(policy_cop_speed(
        MY_ID, w_de, w_frac, w_ok, w_dead, target, phase))
    if phase == PHASE_PATROL and my_de < 8:
        if dist_cm > 0 and dist_cm <= GAP_HOLD_IN * 2.54:
            set_cmd_speed(SPD_STOP)
        elif dist_cm > 0 and dist_cm < GAP_SLOW_IN * 2.54:
            if cmd_speed_idx > SPD_SLOW:
                set_cmd_speed(SPD_SLOW)
    # Approach shaping for a signed junction: FAST -> CRUISE -> SLOW so the
    # stop at the line is a stop and not a skid. Position-based; the camera
    # ranging refines it once calibrated.
    if phase == PHASE_PATROL and now > stop_sign_lockout_ms:
        sdist = BIG
        if SIGN_ON_DE[my_de] == 1:
            sdist = dist_to_next_node(my_de, my_frac)
            if red_visible == 1 and red_distance_in < sdist:
                sdist = red_distance_in
        cap = sign_speed_cap(phase, sdist)
        if cap != -1 and cap < cmd_speed_idx:
            set_cmd_speed(cap)
    if is_lost == 1:
        # Missed a junction. Crawl and say so, rather than carry on confidently
        # from a position estimate that is already wrong. Set through
        # set_cmd_speed and not just on the motors: the integrator is paid out
        # at the COMMANDED speed, and a crawl the estimate does not know about
        # is a robot that thinks it is a road ahead of where it is.
        set_cmd_speed(SPD_SLOW)
        # Do not scroll "?" here: show_string blocks the control loop while
        # the character animates, exactly when steering needs its fastest
        # updates. The serial position log still exposes the lost estimate.
    if cmd_speed_idx == SPD_STOP:
        hal_stop()
        hal_pause(20)
        continue
    speed_pct = speed_pct_for_command()

    line_vals = hal_read_line()
    if at_junction(line_vals):
        # take_junction does the settle AND the pivot. It used to do neither: the
        # pause was here and the turn itself was never executed, so a cop that
        # decided to turn in at the intersection drove straight past it while
        # broadcasting a position on the spoke.
        pending_turn = policy_cop_turn(
            MY_ID, w_de, w_frac, w_ok, w_dead, target, phase, bars)
        take_junction(pending_turn)
        hal_motors(speed_pct, speed_pct)
        show_phase_colour()
        continue

    follow_line(line_vals, speed_pct)
    show_phase_colour()
