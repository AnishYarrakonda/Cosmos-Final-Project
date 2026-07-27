# ============================================================================
# robot/robber_main.py -- the robber program. Flash to BOTH robber micro:bits.
#
# Button A picks which robber this is (1 or 2), button B locks it in. The
# starting road is not asked for: both robbers start at the bank, and the bank
# is a fixed place.
#
# THE ROBBER STARTS ON THE BUILDING, NOT ON THE ROAD.
# Park it against the bank building with its nose pointing at the line. It sits
# there through the whole patrol phase and does not broadcast a position,
# because until it is on the line it is not in the game -- it is not a target,
# it cannot be captured, and above all it is not an obstacle. Two robots parked
# on a single-lane line-follow track are a wall, and in simulation the patrol
# cops drove straight into them.
#
# THE BUTTON ARMS; THE ROBBER PICKS THE MOMENT.
# The PURSUIT broadcast is a person pressing the button on the base. It does
# NOT launch the robbers -- when it did, the moment it fired kept having a
# patrol car about 9 in from the bank, and the first robber out was arrested
# within seconds, every run. An armed robber watches the radio and leaves when
# the bank's own road has real usable space down it (rules.robber_breakout),
# or when patience runs out so the show cannot stall. Both robbers run the
# same test about the same building on the same broadcasts, so they leave
# together, the way the bank job is supposed to look.
#
# Stop signs: the robber does NOT obey them, and has no camera. It is only ever
# on the road during PURSUIT and a getaway car does not queue at a four-way stop.
# It used to obey them in every phase, on the theory that a rule the cops ignore
# is what lets an equal-speed chase end -- but the simulator never modelled it,
# so every capture rate this project has ever quoted was measured WITHOUT that
# advantage. Deleting the rule makes the two agree.
# ============================================================================

MY_ID = ID_ROB_1
PARTNER_ID = ID_ROB_2

phase = PHASE_SETUP
running = 1
halted = 0
halt_started_ms = -1
on_track = 0
captured = 0

#: -1 until the pursuit broadcast arms this robber; then the arming time, so
#: patience can be measured. Shifted forward across a HALT, because time spent
#: frozen by the operator is not time spent waiting for a gap in traffic.
armed_since_ms = -1
clear_streak = 0

w_de = [0, 0, 0, 0]
w_frac = [0.0, 0.0, 0.0, 0.0]
w_active = [1, 1, 1, 1]
w_last_ms = [-100000, -100000, -100000, -100000]
w_ok = [0, 0, 0, 0]
w_wait = [0, 0, 0, 0]
#: 1 where a robber is CAPTURED and lying in the road. A corpse never moves, so
#: no staleness applies: once the base says a robber is out, where it is stays true.
w_dead = [0, 0, 0, 0]

last_bcast_ms = 0
last_hello_ms = -10000
blocked_since_ms = -1
avoid_edge = -1
avoid_until_ms = 0


def pick_identity():
    global MY_ID, PARTNER_ID
    cand = 0
    hal_show_string("R1")
    locked = 0
    while locked == 0:
        if hal_button_a():
            cand = (cand + 1) % 2
            if cand == 0:
                hal_show_string("R1")
            else:
                hal_show_string("R2")
            while hal_button_a():
                hal_pause(10)
        if hal_button_b():
            locked = 1
            while hal_button_b():
                hal_pause(10)
        hal_pause(20)
    if cand == 0:
        MY_ID = ID_ROB_1
        PARTNER_ID = ID_ROB_2
    else:
        MY_ID = ID_ROB_2
        PARTNER_ID = ID_ROB_1


def refresh_world():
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
    global phase, running, halted, captured
    while True:
        m = hal_radio_recv()
        if m == -1:
            return
        t = msg_type(m)
        hal_log("robber " + str(MY_ID) + " rx type=" + str(t) + " id=" + str(msg_id(m)) + " raw=" + str(m))
        if t == TYPE_STATE:
            rid = msg_id(m)
            if rid != MY_ID and rid < N_ROBOTS:
                w_de[rid] = msg_a(m)
                w_frac[rid] = msg_b(m) / 99.0
                w_active[rid] = msg_active(m)
                w_wait[rid] = msg_wait(m)
                w_last_ms[rid] = hal_millis()
        elif t == TYPE_PHASE:
            # Phase codes only ever go UP, same as the cop. The radio is
            # unacknowledged and unordered; a stale PATROL packet arriving
            # mid-chase used to be assigned unconditionally here, parking a
            # running robber in the road until the next PURSUIT re-broadcast.
            if msg_a(m) > phase:
                phase = msg_a(m)
                hal_log("robber " + str(MY_ID) + " phase=" + str(phase))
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
            if rid == MY_ID:
                captured = 1
        elif t == TYPE_ALLSTOP:
            running = 0
        elif t == TYPE_HALT:
            halted = 1
        elif t == TYPE_RESUME:
            halted = 0


def maybe_broadcast():
    """Silent until on the line. An off-track robber that broadcast a position
    would be treated as a live target by both cops, which is the opposite of
    what 'still in the bank' means."""
    global last_bcast_ms
    if on_track == 0:
        return
    now = hal_millis()
    if now - last_bcast_ms >= BROADCAST_MS:
        last_bcast_ms = now
        active = 1
        if captured == 1:
            active = 0
        hal_radio_send(pack_state(MY_ID, my_de, my_frac, active, 0))


def leave_the_bank(exit_de: number):
    """Pull off the building and onto the line.

    exit_de says which way round to join the road, and it is chosen before the
    wheels move because the swing out of the building IS the choice of
    direction -- there is no second chance until the next junction, and by then
    a car coming the other way has arrived.

    The driving half, including the 90 degree pivot that actually points the car
    down the road, is join_from_bank in drive.py.
    """
    global on_track
    hal_set_rgb(255, 255, 0)
    join_from_bank(exit_de)
    on_track = 1


# ---------------------------------------------------------------- boot

hal_init_common()
# NO CAMERA. The robber does not stop for the sign and never looks at anything
# else, so initialising a HuskyLens it will not use only adds an I2C device that
# can hang the boot if it is not plugged in. Hold B while powering on to run the
# line-sensor self-test instead -- that is the one thing worth checking here, and
# it is checked before pick_identity, which ends by waiting for B to come up.
if hal_button_b():
    hal_line_self_test()
pick_identity()
anchor_at(BANK_DE, BANK_FRAC)
hal_radio_send(pack_hello(MY_ID, my_de))
hal_log("robber " + str(MY_ID) + " up, group=" + str(RADIO_GROUP) + ", tx hello de=" + str(my_de))
hal_show_ok()
hal_clear_display()


# ----------------------------------------------------------- main loop

while True:
    drain_radio()
    now = hal_millis()

    # Book-keeping for a HALT that just ended: time spent frozen must not count
    # toward breakout patience, or a long pause would launch the robbers the
    # instant the show resumed.
    if halted == 0 and halt_started_ms >= 0:
        if armed_since_ms >= 0:
            armed_since_ms = armed_since_ms + (now - halt_started_ms)
        halt_started_ms = -1

    if running == 0 or (hal_button_a() and hal_button_b()):
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(0, 0, 0)
        hal_show_fail()
        hal_pause(50)
        continue

    # ---- caught: stop where you are and stay put -----------------------
    # Deliberately stays on the track as a physical obstacle. The cops have a
    # reroute rule for exactly this, and a stalled robber in the road is part
    # of what makes the second chase interesting.
    #
    # LIGHTS OFF, NOT RED. A wreck lying in the road with its LEDs on red is a
    # stop sign as far as a HuskyLens running colour recognition is concerned,
    # and the cops that have to drive past it are the ones carrying the camera.
    # Nothing on a robot is allowed to be red on this mat except the sign.
    if captured == 1:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(0, 0, 0)
        hal_show_fail()
        maybe_broadcast()
        hal_pause(50)
        continue

    # ---- HALT from the base: frozen, resumable --------------------------
    # Wheels stop; an on-track robber keeps broadcasting so the base never
    # loses it. An armed robber does NOT accumulate patience while frozen (see
    # the book-keeping above) and cannot break out mid-halt.
    if halted == 1:
        if halt_started_ms < 0:
            halt_started_ms = now
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 255, 255)
        hal_show_string("H")
        if on_track == 1:
            update_position()
            maybe_broadcast()
        hal_pause(50)
        continue

    # ---- still on the building -----------------------------------------
    # PURSUIT arms; the robber chooses. Every pass while armed it refreshes the
    # world from the radio and asks rules.robber_breakout_clear about the BANK:
    # BREAKOUT_STREAK consecutive clear reads -- or BREAKOUT_PATIENCE_MS of
    # waiting -- and it commits, picking its direction with robber_exit_de at
    # that same instant. Paused at 200 ms per pass to match the 5 Hz decision
    # cadence the simulator measures this gate at.
    if on_track == 0:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 255, 0)
        refresh_world()
        if phase == PHASE_PURSUIT:
            if armed_since_ms < 0:
                armed_since_ms = now
            if robber_breakout_clear(w_de, w_frac, w_ok) == 1:
                clear_streak = clear_streak + 1
            else:
                clear_streak = 0
            if robber_breakout(clear_streak, now - armed_since_ms) == 1:
                leave_the_bank(robber_exit_de(MY_ID, w_de, w_frac, w_ok))
            else:
                hal_pause(200)
        else:
            if phase == PHASE_SETUP and now - last_hello_ms >= 1000:
                # Re-offer the HELLO until the base is heard from. A one-shot
                # at boot meant a base powered on late counted nobody, forever.
                last_hello_ms = now
                hal_radio_send(pack_hello(MY_ID, my_de))
                hal_log("robber " + str(MY_ID) + " tx hello (retry)")
            hal_pause(50)
        continue

    # Position and voice first, before any bail-out. A robber that goes quiet
    # while it is pinned against a cop drops out of the base station's capture
    # test after STALE_MS and cannot be arrested at all.
    update_position()
    refresh_world()
    maybe_broadcast()

    dist_cm = hal_read_distance_cm()

    if dist_cm > 0 and dist_cm < ESTOP_DIST_CM:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 100, 0)
        if blocked_since_ms < 0:
            blocked_since_ms = now
        continue

    # ---- stop signs: the robber does NOT stop --------------------------
    # It is only ever on the road during PURSUIT, and a getaway car does not
    # queue at a four-way stop. This used to obey the sign in every phase, on
    # the theory that giving the robbers a rule the cops ignore is what lets an
    # equal-speed chase end. The simulator never modelled it, so every measured
    # capture rate was taken WITHOUT that advantage -- the rule was buying the
    # cops something the numbers on this project have never claimed. Deleting it
    # makes the two agree, and the cops still take both robbers.
    #
    # The robber therefore has no use for its HuskyLens at all.

    if dist_cm > 0 and dist_cm < COLLISION_AVOID_CM:
        set_cmd_speed(SPD_STOP)
        hal_stop()
        hal_set_rgb(255, 100, 0)
        if blocked_since_ms < 0:
            blocked_since_ms = now
        if now - blocked_since_ms >= BLOCKED_UTURN_MS:
            avoid_edge = DE_EDGE[my_de]
            avoid_until_ms = now + REROUTE_HOLD_MS
            do_uturn()
            blocked_since_ms = -1
        continue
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

    set_cmd_speed(robber_speed(MY_ID, w_de, w_frac, w_ok, w_dead, phase))
    if is_lost == 1:
        set_cmd_speed(SPD_SLOW)
        hal_show_string("?")
    speed_pct = SPEED_PCT[cmd_speed_idx]

    line_vals = hal_read_line()
    if at_junction(line_vals):
        # take_junction does the settle AND the pivot. It used to do neither --
        # the pause was here and the turn was never executed at all.
        pending_turn = robber_turn(MY_ID, w_de, w_frac, w_ok, w_dead, phase, bars)
        take_junction(pending_turn)
        hal_motors(speed_pct, speed_pct)
        hal_set_rgb(255, 0, 255)
        continue

    follow_line(line_vals, speed_pct)
    hal_set_rgb(255, 0, 255)
