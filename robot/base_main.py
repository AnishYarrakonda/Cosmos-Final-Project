# ============================================================================
# robot/base_main.py -- the 5th micro:bit. The referee and the conductor.
#
# This unit does not move. It owns three things that must have exactly one
# owner, or four robots will disagree about the state of the game:
#
#   THE PHASE     SETUP until the operator starts the show; PATROL until the
#                 operator decides the bank job happens; then PURSUIT. Both
#                 edges are BUTTON PRESSES -- patrol has no lap quota and no
#                 timeout, it runs until A is pressed
#   THE CAPTURE   it alone evaluates the capture rule and announces the result
#   THE FREEZE    button B toggles HALT/RESUME -- every robot freezes in place
#                 with its radio alive, and carries on where it left off
#   THE KILL      buttons A+B broadcast an all-stop that every robot obeys,
#                 and that nothing can undo short of a power cycle
#
# No robot ever declares its own capture. That is the point of centralising it:
# a robber cannot think it is free while a cop thinks it is caught.
#
# The PURSUIT press ARMS the robbers rather than launching them -- they pick
# their own moment via rules.robber_breakout, so pressing at a "bad" time is
# safe. Press it when the show has patrolled long enough.
#
# OPERATING IT
#   1. place all four robots, set their ids, press B on each
#   2. the display counts how many have said hello (wait for 4)
#   3. press A here to start the patrol
#   4. press A again to raise the alarm (arm the robbers, start the pursuit)
#   5. press B at any time to freeze everything; B again to resume
#   6. press A+B at any time to stop everything, permanently
#
# The display shows the phase letter, then the number of robbers caught.
# Note on the combos: A+B is checked first, but two fingers never land in the
# same millisecond -- a slightly early B may toggle a freeze in the same breath
# as the kill. The kill still wins on the next pass, which is what matters.
# ============================================================================

phase = PHASE_SETUP
start_ms = 0
running = 0
halted = 0

w_de = [0, 0, 0, 0]
w_frac = [0.0, 0.0, 0.0, 0.0]
w_active = [1, 1, 1, 1]
w_last_ms = [-100000, -100000, -100000, -100000]
w_ok = [0, 0, 0, 0]
w_wait = [0, 0, 0, 0]

hello_seen = [0, 0, 0, 0]
in_range_since = [0, 0, 0, 0]   # when the capture test first went true
captured_flag = [0, 0, 0, 0]
n_caught = 0
last_phase_ms = 0
last_halt_ms = 0


def refresh_world():
    """A robot not heard from within STALE_MS is dropped from the capture test.

    This matters more here than anywhere else. Without it, a unit that browns
    out leaves a ghost frozen at its last position, and a ghost sitting inside
    the capture radius would let the base declare a capture that never
    physically happened.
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


def drain_radio():
    while True:
        m = hal_radio_recv()
        if m == -1:
            return
        t = msg_type(m)
        rid = msg_id(m)
        # DIAGNOSTIC: every packet that lands, of any type. If nothing ever
        # shows up here with the console open, the base is not hearing the
        # radio at all -- a group mismatch or a dead radio, not a logic bug.
        hal_log("rx type=" + str(t) + " id=" + str(rid))
        if t == TYPE_STATE:
            if rid < N_ROBOTS:
                w_de[rid] = msg_a(m)
                w_frac[rid] = msg_b(m) / 99.0
                w_active[rid] = msg_active(m)
                w_wait[rid] = msg_wait(m)
                w_last_ms[rid] = hal_millis()
        elif t == TYPE_HELLO:
            if rid < N_ROBOTS:
                hello_seen[rid] = 1


def hello_count():
    n = 0
    i = 0
    while i < N_ROBOTS:
        n = n + hello_seen[i]
        i = i + 1
    return n


def broadcast_phase():
    """Re-sent every second, not once. Radio is unacknowledged, and a robot
    that missed the single PURSUIT packet would sit in the bank for the rest of
    the demo with nothing to correct it."""
    global last_phase_ms
    now = hal_millis()
    if now - last_phase_ms >= 1000:
        last_phase_ms = now
        packet = pack_phase(phase)
        hal_radio_send(packet)
        hal_log("base tx phase=" + str(phase) + " raw=" + str(packet))


def check_captures():
    """The capture rule, evaluated in exactly one place.

    Both cops inside CAPTURE_RADIUS_IN of the same robber, held continuously
    for CAPTURE_HOLD_MS. The hold is the debounce: positions arrive over an
    unacknowledged link, and one corrupted packet must not be allowed to end a
    robber's run.
    """
    global n_caught
    now = hal_millis()
    r = ID_ROB_1
    while r <= ID_ROB_2:
        if captured_flag[r] == 1:
            r = r + 1
        else:
            if capture_test(w_de, w_frac, w_ok, r) == 1:
                if in_range_since[r] == 0:
                    in_range_since[r] = now
                if now - in_range_since[r] >= CAPTURE_HOLD_MS:
                    captured_flag[r] = 1
                    w_active[r] = 0
                    n_caught = n_caught + 1
                    # Sent three times. This is the one message whose loss
                    # would leave a caught robber still driving.
                    hal_radio_send(pack_captured(r))
                    hal_pause(30)
                    hal_radio_send(pack_captured(r))
                    hal_pause(30)
                    hal_radio_send(pack_captured(r))
                    hal_show_number(n_caught)
            else:
                in_range_since[r] = 0
            r = r + 1


# ---------------------------------------------------------------- boot

# hal_init_base, NOT hal_init_common: the base is a bare micro:bit, and the
# Maqueen i2c_init inside hal_init_common blocks forever when no robot answers.
hal_init_base()
hal_log("base up, group=" + str(RADIO_GROUP))
hal_show_string("B")

# ---- wait for four robots, then for the operator ----
# The SETUP phase is broadcast once a second while waiting, so every robot can
# hear that the base is alive (and the robots keep re-offering their HELLOs
# until they hear it -- a base powered on last no longer counts nobody).
while running == 0:
    drain_radio()
    hal_show_number(hello_count())
    broadcast_phase()
    if hal_button_a():
        while hal_button_a():
            hal_pause(10)
        running = 1
        start_ms = hal_millis()
        phase = PHASE_PATROL
        hal_radio_send(pack_phase(phase))
    hal_pause(50)

hal_show_string("P")


# ----------------------------------------------------------- main loop

while True:
    drain_radio()
    now = hal_millis()

    # ---- the kill: A+B, terminal ----------------------------------------
    if hal_button_a() and hal_button_b():
        hal_radio_send(pack_allstop())
        hal_pause(30)
        hal_radio_send(pack_allstop())
        hal_show_fail()
        hal_pause(200)
        continue

    # ---- the freeze: B toggles HALT / RESUME -----------------------------
    if hal_button_b():
        while hal_button_b():
            hal_pause(10)
        if halted == 0:
            halted = 1
            hal_radio_send(pack_halt())
        else:
            halted = 0
            hal_radio_send(pack_resume())
            hal_pause(20)
            hal_radio_send(pack_resume())
            hal_pause(20)
            hal_radio_send(pack_resume())
            hal_show_string("P")
            if phase == PHASE_PURSUIT:
                hal_show_string("G")

    if halted == 1:
        # Re-send the HALT every second so a robot that missed the packet
        # freezes at most a second late. Captures are not arbitrated while the
        # show is frozen -- nothing is moving, so nothing is being caught.
        if now - last_halt_ms >= 1000:
            last_halt_ms = now
            hal_radio_send(pack_halt())
        hal_show_string("H")
        hal_pause(50)
        continue

    refresh_world()

    # ---- the alarm: A arms the robbers and starts the pursuit ------------
    # Nothing else ends the patrol. The cops lap and circuit for as long as the
    # operator wants; when A is pressed everyone is told PURSUIT at once. The
    # robbers arm and pick their own moment (rules.robber_breakout) -- the
    # button no longer launches them into whatever happens to be driving past
    # the bank, which is exactly how the old release kept dying.
    if phase == PHASE_PATROL:
        if hal_button_a():
            while hal_button_a():
                hal_pause(10)
            phase = PHASE_PURSUIT
            hal_show_string("G")
            hal_radio_send(pack_phase(phase))
            hal_pause(20)
            hal_radio_send(pack_phase(phase))
    broadcast_phase()

    # Captures are only arbitrated during the pursuit. A robber sprinting past
    # a patrol car during the show's quiet half is a near miss, not an arrest.
    if phase == PHASE_PURSUIT:
        check_captures()

    if n_caught >= 2:
        phase = PHASE_DONE
        hal_radio_send(pack_phase(phase))
        hal_pause(30)
        hal_radio_send(pack_allstop())
        hal_show_ok()
        hal_pause(500)

    hal_pause(20)
