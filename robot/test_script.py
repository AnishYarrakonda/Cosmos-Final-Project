"""Behavioural tests for the hardcoded backup demo, on a fake robot.

    python3 robot/test_script.py
    python3 -m robot.test_script

robot/test_robot.py proves the built program parses and that every name in it
resolves. That is a spelling check. It cannot notice that the clock drifts, that
a pivot spins the wrong way, that HALT loses the robot's place in the script, or
that an e-stop quietly rewinds the timeline. Those are the bugs that would
actually show up on the mat, and they are what this file is for.

So: exec script.py for the tables and constants, bolt on a fake HAL with a clock
we control, exec script_main.py on top with its entry call removed, and run the
whole 71-second demo in a few milliseconds.

The fake robot is honest about the two things that matter:

  * hal_pause ADVANCES THE CLOCK. A pause really does pass time on the robot,
    and the entire script is measured in wall-clock milliseconds, so a fake
    clock that stood still would make every duration look free.
  * the line sensor RESPONDS TO THE WHEELS. During a counter-rotation the bar
    leaves the road and finds it again, which is the only thing that ends a
    pivot. A sensor that always read "centred" would end every pivot on its
    first sample and prove nothing.

What is NOT modelled, and is not pretended to be: line-following lateral error,
wheel slip, battery sag, radio loss. This measures the PROGRAM, not the mat.

KNOWN GAP, found by fault injection on 2026-07-30. Making a CREEP steer instead
of driving straight does NOT fail this gate. The fake mat always reports the bar
centred, so the follower and a straight creep issue identical commands; telling
them apart needs a mat where the bar leaves the road at a junction, which is the
whole reason creeps exist. The distinction is real on the robot -- a creep runs
with the bar already past the line, so anything the follower did with it would
be a correction toward a road that is no longer under the sensors -- and it is
checked on the mat at build step 3, not here. Recorded rather than papered over:
a gate is only evidence for what it has been seen to catch.

Fault-injected and confirmed to FAIL on: wrong pivot direction, RESUME not
sliding the clock origin, an accumulated instead of subtracted clock, pivots
running blind to the timer, a missing pre-pivot settle, a non-wrapping role
picker, and an e-stop that stops the script clock.
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CONFIG_PATH = os.path.join(ROOT, "config", "mat_config.json")

FAILURES = []


def check(name, ok, detail=""):
    print("  %-58s %s" % (name, "PASS" if ok else "FAIL"))
    if not ok:
        FAILURES.append(name + ("  " + detail if detail else ""))


# --------------------------------------------------------------------------
# THE FAKE ROBOT
# --------------------------------------------------------------------------

# How many pivot passes the fake bar stays off the road before it reacquires.
# Long enough to clear PIVOT_CONFIRM_FROM_PCT on a 90-degree swing, so the
# confirm logic is genuinely exercised rather than short-circuited.
PIVOT_DARK_PASSES = 70


class Robot(object):
    """script.py + a fake HAL + script_main.py in one flat namespace -- which
    is exactly what the concatenated micro:bit program is."""

    def __init__(self, a_presses, packets, obstacle_at=None):
        self.ns = {}
        self.clock = 0
        # Motor commands carry the step that issued them. Bucketing them
        # afterwards by timestamp does not work: the script clock is offset
        # from the fake wall clock by however long role selection took, and a
        # 20 ms error there puts a command on the wrong side of a boundary and
        # makes a perfectly good HOLD look like it drove the wheels.
        self.cur_idx = -1
        self.motors = []          # (clock, left_pct, right_pct, step_index)
        self.step_log = []        # (clock, step_index, into_ms)
        self.t0 = None            # wall clock at the script's first pass
        # Buttons are modelled as PRESS-THEN-RELEASE, one loop pass each.
        # pick_role() debounces with `while hal_button_a(): pause`, so a fake
        # button that simply stayed True until a counter ran out would have its
        # presses eaten by the debounce and land on the wrong role.
        self.a_left = a_presses
        self.a_down = 0
        self.b_left = 1
        self.b_down = 0
        self.packets = list(packets)   # (deliver_at_ms, packet)
        self.obstacle = obstacle_at    # (from_ms, to_ms) with something in front
        self.pivot_passes = 0
        self.logs = []

        with open(os.path.join(HERE, "script.py")) as fh:
            exec(compile(fh.read(), "script.py", "exec"), self.ns)
        with open(os.path.join(HERE, "proto.py")) as fh:
            exec(compile(fh.read(), "proto.py", "exec"), self.ns)
        self._install_hal()
        with open(os.path.join(HERE, "script_main.py")) as fh:
            src = fh.read()
        # Drop the entry call; the tests drive script_main() themselves.
        assert src.rstrip().endswith("script_main()")
        src = src.rstrip()[: -len("script_main()")]
        exec(compile(src, "script_main.py", "exec"), self.ns)

    # -- fake hardware ------------------------------------------------------

    def _install_hal(self):
        ns = self.ns

        def hal_millis():
            return self.clock

        def hal_pause(ms):
            self.clock = self.clock + ms

        def hal_motors(l, r):
            self.motors.append((self.clock, l, r, self.cur_idx))
            if l * r >= 0:
                self.pivot_passes = 0
            else:
                self.pivot_passes = self.pivot_passes + 1

        def hal_stop():
            self.motors.append((self.clock, 0, 0, self.cur_idx))
            self.pivot_passes = 0

        def hal_read_line():
            # Counter-rotating wheels means a pivot is under way: the bar
            # leaves the road, then finds the next one. Anything else is
            # driving, and the fake mat keeps the car centred.
            if self.pivot_passes > 0 and self.pivot_passes <= PIVOT_DARK_PASSES:
                return [0, 0, 0, 0, 0]
            return [0, 0, 1, 0, 0]

        def hal_read_distance_cm():
            if self.obstacle is not None:
                t = self.clock
                if self.obstacle[0] <= t <= self.obstacle[1]:
                    return 5.0
            return 0.0            # 0 means nothing in range on this sensor

        def hal_radio_recv():
            for i in range(len(self.packets)):
                at, packet = self.packets[i]
                if at <= self.clock:
                    del self.packets[i]
                    return packet
            return -1

        def hal_button_a():
            if self.a_down == 1:          # released on the debounce read
                self.a_down = 0
                return False
            if self.a_left > 0:
                self.a_left = self.a_left - 1
                self.a_down = 1
                return True
            return False

        def hal_button_b():
            # B only after every A press has landed, or the role would lock
            # part way through the cycle.
            if self.b_down == 1:
                self.b_down = 0
                return False
            if self.a_left <= 0 and self.b_left > 0:
                self.b_left = self.b_left - 1
                self.b_down = 1
                return True
            return False

        def hal_log(text):
            self.logs.append((self.clock, text))

        def nothing(*a):
            return None

        ns.update({
            "hal_millis": hal_millis, "hal_pause": hal_pause,
            "hal_motors": hal_motors, "hal_stop": hal_stop,
            "hal_read_line": hal_read_line,
            "hal_read_distance_cm": hal_read_distance_cm,
            "hal_radio_recv": hal_radio_recv,
            "hal_button_a": hal_button_a, "hal_button_b": hal_button_b,
            "hal_log": hal_log,
            "hal_init_common": nothing, "hal_set_rgb": nothing,
            "hal_show_number": nothing, "hal_show_ok": nothing,
            "hal_show_fail": nothing, "hal_clear_display": nothing,
            "hal_radio_send": nothing,
        })

    # -- driving it ---------------------------------------------------------

    def run(self):
        """Run the program to completion. Bounded so a hang is a failure, not
        a wedged test process."""
        ns = self.ns
        real_apply = ns["apply_step"]
        seen = {"last": -1}

        def apply_step(idx, into_ms, now, vals):
            if self.t0 is None:
                # The TRUE origin, read off the program. Deriving it from
                # into_ms instead would take the program's own word for what
                # time it is, and a drifting clock would then look perfect --
                # into_ms stays small precisely because the drift moved the
                # boundary, not the reading.
                self.t0 = ns["script_t0"]
            if idx != seen["last"]:
                seen["last"] = idx
                # into_ms is how far into the step we already are on the FIRST
                # pass that reaches it -- i.e. exactly how late the step was
                # entered. Logging it beats reconstructing it from timestamps.
                self.step_log.append((self.clock, idx, into_ms))
            self.cur_idx = idx
            out = real_apply(idx, into_ms, now, vals)
            self.cur_idx = -1
            return out

        ns["apply_step"] = apply_step
        ns["script_main"]()
        return self


def cfg():
    with open(CONFIG_PATH) as fh:
        return json.load(fh)["scripted_demo"]


def allstop_at(ns_probe, ms):
    """An ALLSTOP packet, which is how a test run terminates."""
    return (ms, ns_probe["pack_allstop"]())


def probe_ns():
    """A throwaway namespace, just to build packets before a Robot exists."""
    ns = {}
    with open(os.path.join(HERE, "script.py")) as fh:
        exec(compile(fh.read(), "script.py", "exec"), ns)
    with open(os.path.join(HERE, "proto.py")) as fh:
        exec(compile(fh.read(), "proto.py", "exec"), ns)
    return ns


# --------------------------------------------------------------------------
# TESTS
# --------------------------------------------------------------------------

def test_tables(P):
    """The table itself, before anything drives it."""
    print("Timeline table")

    totals = [P["role_total_ms"](r) for r in range(P["N_ROLES"])]
    check("all four roles run for exactly TOTAL_MS",
          totals == [P["TOTAL_MS"]] * P["N_ROLES"], str(totals))

    # One shared clock is only meaningful if the four agree on its length.
    # Unequal totals would leave a car still driving after the demo ended.
    ok = True
    detail = ""
    for r in range(P["N_ROLES"]):
        n = P["step_count"](r)
        for i in range(n):
            if P["step_ms"](r, i) < 0:
                ok = False
                detail = "role %d step %d negative" % (r, i)
    check("no negative durations", ok, detail)

    # step_at and step_start_ms are two different walks over the same table.
    # If they ever disagree, the program drives step i with step j's elapsed
    # time -- a pivot would think it was already past its confirm threshold.
    ok = True
    detail = ""
    for r in range(P["N_ROLES"]):
        n = P["step_count"](r)
        for i in range(n):
            start = P["step_start_ms"](r, i)
            dur = P["step_ms"](r, i)
            if dur == 0:
                continue
            for t in (start, start + dur - 1):
                got = P["step_at"](r, t)
                if got != i:
                    ok = False
                    detail = "role %d t=%d wanted step %d got %d" % (r, t, i, got)
    check("step_at agrees with step_start_ms at every boundary", ok, detail)

    check("step_at is -1 exactly at TOTAL_MS",
          all(P["step_at"](r, P["TOTAL_MS"]) == -1 for r in range(P["N_ROLES"])))

    # Ranges. A percent outside 0..100 is a units bug -- feeding a raw PWM
    # number to a percent motor call is a silent 2.5x speed error.
    ok = True
    detail = ""
    for r in range(P["N_ROLES"]):
        for i in range(P["step_count"](r)):
            k = P["step_kind"](r, i)
            a = P["step_arg"](r, i)
            if k in (P["KIND_FOLLOW"], P["KIND_CREEP"]):
                if not (0 < a <= 100):
                    ok = False
                    detail = "role %d step %d pct=%d" % (r, i, a)
            elif k == P["KIND_PIVOT"]:
                if a not in (1, -1):
                    ok = False
                    detail = "role %d step %d pivot arg=%d" % (r, i, a)
    check("motor percents in 0..100, pivot args are +1/-1", ok, detail)

    # A pivot off a rolling leg starts against the car's own momentum and puts
    # the bar somewhere other than over the junction. Every pivot must be
    # preceded by a stop.
    ok = True
    detail = ""
    for r in range(P["N_ROLES"]):
        for i in range(P["step_count"](r)):
            if P["step_kind"](r, i) != P["KIND_PIVOT"]:
                continue
            if i == 0:
                continue
            prev = P["step_kind"](r, i - 1)
            if prev != P["KIND_HOLD"]:
                ok = False
                detail = "role %d step %d pivot follows kind %d" % (r, i, prev)
    check("every pivot is preceded by a settle", ok, detail)


def test_sync(P, sd):
    """The two cops must still be doing the same thing at the same time."""
    print("\nCop synchronisation")

    def first_pivot(role):
        for i in range(P["step_count"](role)):
            if P["step_kind"](role, i) == P["KIND_PIVOT"]:
                return P["step_start_ms"](role, i)
        return -1

    tlc = sd["timeline"]
    p1 = first_pivot(P["ROLE_COP1"])
    p2 = first_pivot(P["ROLE_COP2"])
    want = tlc["HUB_YIELD_COP2_MS"] - tlc["HUB_YIELD_COP1_MS"]
    check("cop 2 leaves the hub exactly its extra yield later",
          p2 - p1 == want, "got %d wanted %d" % (p2 - p1, want))

    # ARRIVAL is what has to coincide, not departure -- the whole point of the
    # four-way stop is that they get there together and then leave in turn, so
    # comparing departures would flag the yield difference as an error when it
    # IS the milestone. Walking back from the pivot: settle, creep, yield,
    # hub settle.
    tn = sd["turning"]
    creep_ms = int(round(1000.0 * tn["CREEP_CM"] / sd["speeds"]["V_SLOW"]))
    a1 = p1 - tn["JUNCTION_BRAKE_MS"] - creep_ms \
        - tlc["HUB_YIELD_COP1_MS"] - tlc["HUB_SETTLE_MS"]
    a2 = p2 - tn["JUNCTION_BRAKE_MS"] - creep_ms \
        - tlc["HUB_YIELD_COP2_MS"] - tlc["HUB_SETTLE_MS"]
    tol = sd["test"]["SYNC_TOLERANCE_MS"]
    check("both cops reach the hub inside SYNC_TOLERANCE_MS",
          abs(a2 - a1) <= tol,
          "arrivals %d and %d, %d ms apart, tolerance %d" % (a1, a2, a2 - a1, tol))

    # The circuit is a FIXED PERIOD. Cop 1's sync hold exists solely to absorb
    # cop 2's longer yield; if the two circuits ever differ the pair drifts
    # apart by that difference every lap and the four-way meet stops happening.
    n = sd["timeline"]["CIRCUITS_BEFORE_BREAKOUT"]
    circuit = sd["timeline"]["CIRCUIT_MS"]
    ok = True
    detail = ""
    for role in (P["ROLE_COP1"], P["ROLE_COP2"]):
        starts = []
        role_name = "COP1" if role == P["ROLE_COP1"] else "COP2"
        for segment in sd["segments"][role_name]:
            if segment["label"].find(" A1 runup cruise") != -1:
                starts.append(segment["_t_ms"])
        for lap in range(1, n):
            if starts[lap] - starts[lap - 1] != circuit:
                ok = False
                detail = "role %d lap %d starts %d ms after previous, not %d" % (
                    role, lap + 1, starts[lap] - starts[lap - 1], circuit)
    check("every circuit lasts exactly CIRCUIT_MS after the opening", ok, detail)


def test_role_pick(P):
    print("\nRole selection")
    ok = True
    detail = ""
    for want in range(P["N_ROLES"]):
        r = Robot(a_presses=want, packets=[])
        r.ns["pick_role"]()
        got = r.ns["my_role"]
        if got != want:
            ok = False
            detail = "%d A presses gave role %d" % (want, got)
    check("A cycles the role, B locks it", ok, detail)

    r = Robot(a_presses=P["N_ROLES"], packets=[])
    r.ns["pick_role"]()
    check("the role wraps round after the last one", r.ns["my_role"] == 0)


def test_drives_the_script(P, pk):
    """The whole demo, one role at a time."""
    print("\nDriving the script")

    for role in range(P["N_ROLES"]):
        packets = [(0, pk["pack_phase"](1)),
                   (P["TOTAL_MS"] + 2000, pk["pack_allstop"]())]
        r = Robot(a_presses=role, packets=packets).run()

        name = ["COP1", "COP2", "ROB1", "ROB2"][role]
        seen = [s[1] for s in r.step_log]
        want = list(range(P["step_count"](role)))
        check("%s visits every step, in order" % name, seen == want,
              "%d of %d steps" % (len(seen), len(want)))

        # Each step must be entered within one loop period of its scheduled
        # time. Anything worse means the clock is being accumulated somewhere
        # instead of subtracted, which is the drift this design exists to avoid:
        # a running sum of loop periods would grow this number without bound
        # over 71 seconds, and it must not grow at all.
        worst = 0
        worst_at = -1
        for at, idx, _ in r.step_log:
            late = (at - r.t0) - P["step_start_ms"](role, idx)
            if abs(late) > worst:
                worst = abs(late)
                worst_at = idx
        check("%s: no step starts more than one loop late" % name,
              worst <= P["LOOP_MS"], "worst %d ms at step %d" % (worst, worst_at))


def test_kinds_drive_the_right_wheels(P, pk):
    """A HOLD must actually hold and a pivot must actually counter-rotate."""
    print("\nWhat each step kind does to the wheels")

    role = P["ROLE_COP1"]
    packets = [(0, pk["pack_phase"](1)),
               (P["TOTAL_MS"] + 2000, pk["pack_allstop"]())]
    r = Robot(a_presses=role, packets=packets).run()

    # Every command carries the step that issued it. Commands with -1 came
    # from outside apply_step -- the halt, e-stop and finished branches -- and
    # belong to no step.
    by_step = {}
    for at, l, right, idx in r.motors:
        if idx == -1:
            continue
        by_step.setdefault(idx, []).append((l, right))

    bad_hold = []
    bad_pivot = []
    bad_follow = []
    for idx, cmds in by_step.items():
        k = P["step_kind"](role, idx)
        if k == P["KIND_HOLD"] or k == P["KIND_DONE"]:
            if any(l != 0 or rr != 0 for l, rr in cmds):
                bad_hold.append(idx)
        elif k == P["KIND_PIVOT"]:
            sign = P["step_arg"](role, idx)
            spins = [c for c in cmds if c[0] * c[1] < 0]
            if not spins:
                bad_pivot.append(idx)
            elif sign > 0 and any(l <= 0 for l, rr in spins):
                bad_pivot.append(idx)      # right turn: left wheel forward
            elif sign < 0 and any(l >= 0 for l, rr in spins):
                bad_pivot.append(idx)
        elif k == P["KIND_FOLLOW"] or k == P["KIND_CREEP"]:
            if not any(l != 0 or rr != 0 for l, rr in cmds):
                bad_follow.append(idx)

    check("HOLD and DONE steps never touch the wheels",
          not bad_hold, "steps " + str(bad_hold[:5]))
    check("PIVOT steps counter-rotate, in the commanded direction",
          not bad_pivot, "steps " + str(bad_pivot[:5]))
    check("FOLLOW and CREEP steps actually drive",
          not bad_follow, "steps " + str(bad_follow[:5]))

    # A sensor-terminated pivot stops as soon as the road is back, then waits
    # out the rest of its step. If it kept spinning to the timer it would be a
    # blind timed pivot, and the sensor would be decoration.
    early = 0
    for idx, cmds in by_step.items():
        if P["step_kind"](role, idx) != P["KIND_PIVOT"]:
            continue
        spins = sum(1 for c in cmds if c[0] * c[1] < 0)
        if spins < len(cmds):
            early = early + 1
    check("pivots terminate on the sensor and hold out the step", early > 0,
          "no pivot ended early")


def test_halt_resume(P, pk):
    """HALT must freeze the CLOCK, not just the wheels."""
    print("\nHALT / RESUME")

    role = P["ROLE_COP1"]
    freeze = 5000
    packets = [(0, pk["pack_phase"](1)),
               (10000, pk["pack_halt"]()),
               (10000 + freeze, pk["pack_resume"]()),
               (P["TOTAL_MS"] + freeze + 3000, pk["pack_allstop"]())]
    r = Robot(a_presses=role, packets=packets).run()

    seen = [s[1] for s in r.step_log]
    check("the script still visits every step across a freeze",
          seen == list(range(P["step_count"](role))),
          "%d steps" % len(seen))

    # The whole point: the run is longer by the freeze, and not by one step
    # more. Freezing the wheels while the clock ran on would resume the demo
    # several steps further along than the car actually is.
    last_at = r.step_log[-1][0]
    last_want = r.t0 + P["step_start_ms"](role, seen[-1]) + freeze
    check("RESUME picks up where it froze, not where the clock got to",
          abs(last_at - last_want) <= 2 * P["LOOP_MS"],
          "off by %d ms" % (last_at - last_want))

    # And nothing moves while frozen.
    moved = [m for m in r.motors
             if 10000 < m[0] < 10000 + freeze and (m[1] != 0 or m[2] != 0)]
    # (wall-clock window: the freeze is specified in wall clock, not script clock)
    check("the wheels are still while halted", not moved,
          "%d commands during the freeze" % len(moved))


def test_estop(P, pk):
    """An obstacle stops the wheels and does NOT stop the clock."""
    print("\nUltrasonic e-stop")

    role = P["ROLE_COP1"]
    window = (12000, 15000)
    packets = [(0, pk["pack_phase"](1)),
               (P["TOTAL_MS"] + 2000, pk["pack_allstop"]())]
    r = Robot(a_presses=role, packets=packets, obstacle_at=window).run()

    moved = [m for m in r.motors
             if window[0] + P["ESTOP_POLL_MS"] < m[0] < window[1]
             and (m[1] != 0 or m[2] != 0)]
    check("the wheels stop while something is in front", not moved,
          "%d commands with an obstacle up" % len(moved))

    # The clock keeps running through an e-stop. The car loses that time and
    # does not get it back -- a car that quietly made up lost ground afterwards
    # would be somewhere other than where the script says it is, and the two
    # cops would stop meeting at the hub because only one of them was blocked.
    #
    # "Every step still happens" is NOT enough to show this: pausing the clock
    # still visits every step, just three seconds late. What proves it is that
    # the steps AFTER the obstacle start at their original scheduled times.
    # A step SHORTER than the e-stop, and entirely inside it, is legitimately
    # never executed: the loop stops calling apply_step while the way is
    # blocked, and the clock runs on regardless, so the robot wakes up past
    # that leg. That is the intended trade -- the car loses the time and does
    # not get it back -- not a skipped instruction. Everything else must
    # still happen, in order.
    seen = [s[1] for s in r.step_log]
    swallowed = []
    for i in range(P["step_count"](role)):
        st = r.t0 + P["step_start_ms"](role, i)
        en = st + P["step_ms"](role, i)
        if st >= window[0] and en <= window[1] + P["ESTOP_POLL_MS"]:
            swallowed.append(i)
    expect = [i for i in range(P["step_count"](role)) if i not in swallowed]
    check("every step outside the obstacle still happens, in order",
          seen == expect,
          "%d steps, expected %d (%d swallowed by the e-stop: %s)"
          % (len(seen), len(expect), len(swallowed), str(swallowed)))

    # Only steps entered AFTER the obstacle clears. While the e-stop is up the
    # loop stops calling apply_step at all, so a step scheduled inside the
    # window is genuinely noticed late -- that is the robot losing time, which
    # is the intended behaviour, not a clock error. What must hold is that the
    # schedule is unshifted once it is driving again: the car does NOT get the
    # lost time back.
    worst = 0
    worst_at = -1
    for at, idx, _ in r.step_log:
        if P["step_start_ms"](role, idx) + r.t0 <= window[1] + P["ESTOP_POLL_MS"]:
            continue
        late = (at - r.t0) - P["step_start_ms"](role, idx)
        if abs(late) > worst:
            worst = abs(late)
            worst_at = idx
    check("the script clock does NOT stop for an obstacle",
          worst <= P["LOOP_MS"], "step %d off by %d ms" % (worst_at, worst))

    resumed = [m for m in r.motors if m[0] > window[1] + 200
               and (m[1] != 0 or m[2] != 0)]
    check("driving resumes once the way is clear", len(resumed) > 0)


def test_stop_after_state(P, pk):
    """The bring-up brake, which is how a 71 s demo gets built 5 s at a time."""
    print("\nSTOP_AFTER_STATE")

    role = P["ROLE_COP1"]
    cut = 4
    packets = [(0, pk["pack_phase"](1)),
               (P["TOTAL_MS"] + 2000, pk["pack_allstop"]())]
    r = Robot(a_presses=role, packets=packets)
    r.ns["STOP_AFTER_STATE"] = cut
    r.run()

    seen = [s[1] for s in r.step_log]
    check("the run stops after the nominated step",
          seen == list(range(cut + 1)), "reached " + str(seen[-1:]))

    t_cut = P["step_start_ms"](role, cut) + P["step_ms"](role, cut)
    moved = [m for m in r.motors if m[0] > r.t0 + t_cut + 2 * P["LOOP_MS"]
             and (m[1] != 0 or m[2] != 0)]
    check("nothing moves after the brake", not moved,
          "%d commands after the cut" % len(moved))


def test_allstop(P, pk):
    print("\nALLSTOP")
    role = P["ROLE_COP1"]
    packets = [(0, pk["pack_phase"](1)), (8000, pk["pack_allstop"]())]
    r = Robot(a_presses=role, packets=packets).run()
    check("ALLSTOP ends the program", r.clock < P["TOTAL_MS"],
          "ran to %d ms" % r.clock)
    check("the last thing it does is stop the wheels",
          r.motors[-1][1] == 0 and r.motors[-1][2] == 0)


def main():
    print("Hardcoded demo -- behavioural gate\n")
    P = probe_ns()
    sd = cfg()

    test_tables(P)
    test_sync(P, sd)
    test_role_pick(P)
    test_drives_the_script(P, P)
    test_kinds_drive_the_right_wheels(P, P)
    test_halt_resume(P, P)
    test_estop(P, P)
    test_stop_after_state(P, P)
    test_allstop(P, P)

    print()
    if FAILURES:
        for f in FAILURES:
            print("  failed: " + f)
        print("\nRESULT: FAIL")
        return 1
    print("RESULT: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
