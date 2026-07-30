"""Bake the scripted-demo timeline into robot/script.py.

    python3 -m sim.gen_script            -> writes robot/script.py
    python3 -m sim.gen_script --check    -> exit 1 if it is stale
    python3 -m sim.gen_script --reseed   -> recompute every ms FROM THE GEOMETRY
                                            and rewrite the config's segments

WHY THIS EXISTS
---------------
Same reason sim/gen_rules.py exists: MakeCode has no imports, so robot/script.py
cannot read config/mat_config.json. The numbers have to be flat literals in the
file that gets pasted into the editor. Hand-typing them would put a transcription
step between the tape measure and the robot, and that step is exactly where a
demo dies.

So: EDIT THE CONFIG, RERUN THIS. Never edit robot/script.py.

WHERE THE DURATIONS COME FROM
-----------------------------
config/mat_config.json -> scripted_demo.segments, and NOWHERE ELSE. One numbered
entry per leg per role, carrying its own `ms`. Those numbers are AUTHORITATIVE:
this file reads them and does not recompute them.

That is a deliberate reversal. Durations used to be distance / speed, computed
here on every run, which was right while the mat was still being taped and wrong
the moment the demo went to the floor -- the operator tunes against a real robot
on a real mat where the calibration is approximate, the battery sags, and the
line follower costs a few percent on every correction. A number that regenerates
itself out from under them is not tunable.

The geometry derivation is still here, in seed(). It is reachable ONLY through
--reseed, which rewrites the config's segments block and prints every change it
makes. Nothing regenerates a duration silently.

WHAT IT EMITS
-------------
Five parallel flat lists plus two index tables, in the dialect robot/build.py
enforces -- no tuples, no dicts, no comprehensions, no list repetition, no
module-level empty lists, every parameter annotated.

    STEP_KIND[i]  0 HOLD  1 FOLLOW  2 PIVOT  3 CREEP  4 DONE
    STEP_MS[i]    duration of step i
    STEP_ARG[i]   FOLLOW/CREEP -> motor percent;  PIVOT -> +1 right, -1 left
    ROLE_FIRST[r] index of role r's first step
    ROLE_COUNT[r] how many steps role r has

Roles: 0 COP1, 1 COP2, 2 ROB1, 3 ROB2.
"""

import argparse
import json
import os
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_PATH = os.path.join(ROOT, "config", "mat_config.json")
OUT_PATH = os.path.join(ROOT, "robot", "script.py")

KIND_HOLD = 0
KIND_FOLLOW = 1
KIND_PIVOT = 2
KIND_CREEP = 3
KIND_DONE = 4

# Index == the KIND_* constant above. These spellings are what the operator
# types in the config; the integers never appear there.
KIND_NAMES = ["hold", "follow", "pivot", "creep", "done"]

PIVOT_RIGHT = 1
PIVOT_LEFT = -1

# Role order IS the role index the robot uses: 0 COP1, 1 COP2, 2 ROB1, 3 ROB2.
ROLE_NAMES = ["COP1", "COP2", "ROB1", "ROB2"]

# Keys every segment entry must carry. Missing one is a hard error rather than
# a default, because a defaulted `ms` is a leg the operator never chose.
SEG_KEYS = ["id", "role", "kind", "arg", "ms", "label"]


def _cfg():
    with open(CONFIG_PATH) as fh:
        return json.load(fh)["scripted_demo"]


def _full_cfg():
    """The whole config. render() needs robot_tuning and radio as well, because
    the scripted program does not carry rules.py and so has nowhere else to get
    the hardware constants hal.py names."""
    with open(CONFIG_PATH) as fh:
        return json.load(fh)


def _ms(distance_cm, speed_cm_s):
    """Duration of a leg, from the geometry. SEEDING ONLY.

    Reachable only from seed(), i.e. only under --reseed. The generator's normal
    path never calls this: it reads scripted_demo.segments and takes the ms it
    finds there. If you are reading this because a duration changed and you did
    not change it, something called seed() when it should not have.
    """
    if speed_cm_s <= 0.0:
        raise ValueError("cannot drive %.3f cm at %.3f cm/s" % (distance_cm, speed_cm_s))
    return int(round(1000.0 * distance_cm / speed_cm_s))


class Steps(object):
    """Accumulates (kind, ms, arg) triples and remembers what each one was for.

    The labels never reach the robot. They exist so the gate can say WHICH leg
    is wrong rather than just that the total is off, and so a mat run can be cut
    short at a named step.
    """

    def __init__(self):
        self.kind = []
        self.ms = []
        self.arg = []
        self.label = []

    def add(self, kind, ms, arg, label):
        # A zero-length step is worse than a missing one: step_at() can never
        # return it, so it is invisible to the robot and to every gate that
        # walks the timeline, while still sitting in the table looking like a
        # leg that happens. It is always a squeezed-out budget -- "run to trap 1"
        # coming out as 0 ms because the patrol legs already used the clock --
        # and it must be a hard error, not a max(x, 0).
        if ms <= 0:
            raise ValueError(
                "%s has no duration (%d ms). Something upstream used the clock "
                "this leg needed; fix the timeline, do not clamp it." % (label, ms))
        self.kind.append(kind)
        self.ms.append(int(ms))
        self.arg.append(int(arg))
        self.label.append(label)

    def truncate_at(self, t_ms, label_suffix):
        """Break off at the first STEP BOUNDARY at or after t_ms.

        Used to end the patrol mid-circuit when the robbers move. Cutting a step
        in half instead would leave a car part-way through a pivot or half way
        along a straight and then start the next leg as if it were somewhere
        else, so the cop finishes whatever it is doing and breaks off from a
        place the script can name.
        """
        acc = 0
        for i in range(len(self.ms)):
            acc = acc + self.ms[i]
            if acc >= t_ms:
                del self.kind[i + 1:]
                del self.ms[i + 1:]
                del self.arg[i + 1:]
                del self.label[i + 1:]
                self.label[i] = self.label[i] + label_suffix
                return acc
        raise ValueError(
            "cannot break off at %d ms: the patrol is only %d ms long. Raise "
            "CIRCUITS_BEFORE_BREAKOUT." % (t_ms, acc))

    def total(self):
        return sum(self.ms)

    def pivot(self, tn, swing_ms, sign, label):
        """A pivot, with the settle that has to come before it.

        Starting a pivot against the momentum of the leg that just ended puts
        the sensor bar somewhere other than over the junction when the wheels
        begin to counter-rotate -- drive.pivot_in_place says the same thing and
        settles for the same reason. The settle is emitted as its own HOLD step
        rather than carved out of the swing, because the swing duration IS the
        yaw-rate arithmetic: shortening it to 780 ms would turn 78 degrees and
        quietly leave the robot off the road.

        Skipped when the robot is already stopped -- a settle after a HOLD
        settles nothing and only spends clock.
        """
        if len(self.kind) > 0 and self.kind[-1] != KIND_HOLD:
            self.add(KIND_HOLD, tn["JUNCTION_BRAKE_MS"], 0, label + " (settle)")
        self.add(KIND_PIVOT, swing_ms, sign, label)


def _derived(sd):
    """Everything the timeline is built out of, computed once, from the config."""
    g = sd["geometry"]
    st = sd["start"]
    rb = sd["robot"]
    d = {}
    d["long_half"] = (g["OUTER_W"] - 2.0 * g["CORNER_R"]) / 2.0
    d["short_half"] = (g["OUTER_H"] - 2.0 * g["CORNER_R"]) / 2.0
    d["quarter_lap"] = d["long_half"] + g["CORNER_ARC"] + d["short_half"]
    d["perimeter"] = 4.0 * d["quarter_lap"]

    # --- the back-to-back start at the hub ------------------------------------
    # The cops are placed rear to rear straddling the origin, COP_START_GAP_CM
    # apart, so the only thing an operator has to judge is one gap and one
    # centreline. Everything else about the start position follows from the
    # footprint, and is derived here rather than typed anywhere.
    d["cop_start_bar_y"] = (st["COP_START_GAP_CM"] / 2.0
                            + rb["REAR_BEHIND_AXIS"] + rb["BAR_AHEAD_OF_AXIS"])
    d["cop_start_run"] = g["SPOKE_NC"] - d["cop_start_bar_y"]
    if d["cop_start_run"] <= 0.0:
        raise ValueError(
            "the cops start %0.2f cm from the hub but the spoke to N is only "
            "%0.2f cm long -- there is no road left to drive out on. Narrow "
            "start.COP_START_GAP_CM." % (d["cop_start_bar_y"], g["SPOKE_NC"]))

    # The bar positions in the config are DERIVED from the gap; if somebody
    # edits one without the other, the drawing and the driving disagree about
    # where the demo starts and nothing downstream would notice.
    for key, sign in (("COP1_BAR", 1.0), ("COP2_BAR", -1.0)):
        want = sign * d["cop_start_bar_y"]
        got = st[key][1]
        if abs(got - want) > 1e-6:
            raise ValueError(
                "start.%s is [%.4f, %.4f] but COP_START_GAP_CM %.3f, "
                "robot.REAR_BEHIND_AXIS %.3f and robot.BAR_AHEAD_OF_AXIS %.3f "
                "put that bar at y = %.4f.\n"
                "  The bar positions are DERIVED from the gap -- fix %s to "
                "[0.0, %.4f], or change the gap back."
                % (key, st[key][0], got, st["COP_START_GAP_CM"],
                   rb["REAR_BEHIND_AXIS"], rb["BAR_AHEAD_OF_AXIS"], want,
                   key, want))
    return d


def _cop_circuit(sd, der, hub_yield_ms, sync_ms, margin):
    """One patrol circuit for one cop: N -> E -> C -> N. SEEDING ONLY.

    Cop 2 runs the exact 180-degree mirror (S -> W -> C -> S) and every leg is
    the same length, so both cops share this function and differ only in
    hub_yield_ms -- which is the whole point of the four-way stop.

    `margin` is seeding.APPROACH_MARGIN_MS and is added to every leg that runs
    UP TO a turn. It appears at each of those call sites and nowhere else, so
    which legs get it is visible here rather than in a post-pass.
    """
    g = sd["geometry"]
    sp = sd["speeds"]
    tn = sd["turning"]
    sg = sd["signs"]

    slow = sp["V_SLOW"]
    cruise = sp["V_CRUISE"]
    p_slow = sp["PCT_SLOW"]
    p_cruise = sp["PCT_CRUISE"]

    s = Steps()

    # --- the long straight out of N, with the green sign partway along it -----
    # Split so the speed CHANGE is visible. A car that simply starts slow does
    # not read as a car obeying a sign.
    runup = sd["timeline"]["CRUISE_RUNUP_CM"]
    s.add(KIND_FOLLOW, _ms(runup, cruise), p_cruise, "A1 runup cruise")
    s.add(KIND_FOLLOW, _ms(sg["SLOW_ZONE_CM"], slow), p_slow, "A2 green zone slow")

    # --- round the corner, then down the short side to the red sign ----------
    s.add(KIND_FOLLOW, _ms(g["CORNER_ARC"], cruise), p_cruise, "A3 corner arc")

    # The straight run south before the fillet starts, minus the stop-line
    # setback. CORNER_R is subtracted because the cop comes OFF the corner arc
    # at OUTER_H/2 - CORNER_R and the E fillet leaves the rail again at
    # +CORNER_R, so the straight between them is short_half - CORNER_R, not
    # short_half. Without that term CORNER_R is spent twice -- once here and
    # once inside FILLET_ARC below -- and A4+A6 covers 36.2 cm of a 26.2 cm
    # route. Measured in the sim: every cop overran the hub by exactly 10.0 cm
    # on every lap, and at the four-way meet the two cars closed to 0.3 cm,
    # which is not a meet, it is a collision nothing was modelling.
    #
    # + margin: this is the leg that has to put the car ON the stop line before
    # A6 curves it into the spoke. Short, and the fillet starts with the car
    # still on the rim.
    approach = der["short_half"] - g["CORNER_R"] - sg["STOP_LINE_CM"]
    s.add(KIND_FOLLOW, _ms(approach, cruise) + margin, p_cruise, "A4 approach stop line")
    s.add(KIND_HOLD, sg["STOP_HOLD_MS"], 0, "A5 red sign hold")

    # --- into the intersection: E is FILLETED, so this is a curve, not a pivot
    fillet = sg["STOP_LINE_CM"] + g["FILLET_ARC"]
    s.add(KIND_FOLLOW, _ms(fillet, slow), p_slow, "A6 fillet curve into spoke")
    s.add(KIND_FOLLOW, _ms(g["SPOKE_EC_STRAIGHT"], slow), p_slow, "A7 spoke to hub")

    # --- the hub: a SQUARE four-way, so this one really is a pivot -----------
    s.add(KIND_HOLD, sd["timeline"]["HUB_SETTLE_MS"], 0, "A8 hub settle")
    s.add(KIND_HOLD, hub_yield_ms, 0, "A9 hub yield")
    # + margin on both creeps: a creep is the leg that puts the WHEEL AXIS over
    # the junction the pivot then swings about. Expire it early and the car
    # pivots short of the crossing.
    s.add(KIND_CREEP, _ms(tn["CREEP_CM"], slow) + margin, p_slow, "A10a creep axis onto hub")
    s.pivot(tn, tn["TURN_90_MS"], PIVOT_RIGHT, "A10b pivot right out of hub")

    # --- back out to the rim and round to the start ---------------------------
    s.add(KIND_FOLLOW, _ms(g["SPOKE_NC"], slow), p_slow, "A11 spoke out to rim")
    s.add(KIND_CREEP, _ms(tn["CREEP_CM"], slow) + margin, p_slow, "A12a creep axis onto rim")
    s.pivot(tn, tn["TURN_90_MS"], PIVOT_RIGHT, "A12b pivot right onto rim")

    if sync_ms > 0:
        s.add(KIND_HOLD, sync_ms, 0, "A13 sync hold")
    return s


def _cop_role(sd, der, role, margin):
    """A cop's whole timeline: N circuits, then the pursuit. SEEDING ONLY."""
    tl = sd["timeline"]
    sp = sd["speeds"]
    tn = sd["turning"]

    yield_ms = tl["HUB_YIELD_COP1_MS"] if role == 0 else tl["HUB_YIELD_COP2_MS"]

    # The circuit is a FIXED PERIOD. Cop 2 waits longer at the hub, so Cop 1
    # absorbs the difference in a sync hold. Without this the two drift apart by
    # the yield difference every lap and stop meeting at the hub -- which is the
    # entire M5 milestone.
    bare = _cop_circuit(sd, der, yield_ms, 0, margin).total()
    sync = tl["CIRCUIT_MS"] - bare
    if sync < 0:
        # The approach margin is spent out of THIS hold -- three margined legs
        # per circuit -- so it is the first thing to look at when the sum stops
        # fitting, and the message has to say so or the operator hunts the wrong
        # number. Cop 2 hits this first: it waits longer at the hub, so its sync
        # hold is the smaller of the two and there is less slack to spend.
        raise ValueError(
            "CIRCUIT_MS (%d ms) is shorter than cop %d's circuit (%d ms), which "
            "leaves no sync hold to absorb the difference between the two cops' "
            "hub yields.\n"
            "  seeding.APPROACH_MARGIN_MS is %d ms and three legs per circuit "
            "carry it (A4, A10a, A12a), so it is costing %d ms of this budget.\n"
            "  Lower APPROACH_MARGIN_MS, raise CIRCUIT_MS, or cut a hold."
            % (tl["CIRCUIT_MS"], role + 1, bare, margin, 3 * margin))

    s = Steps()

    # --- the opening: out of the hub and onto the lobe ------------------------
    # Both cops start BACK TO BACK AT THE HUB (start.COP_START_GAP_CM) rather
    # than already standing on their rims, because a 3 cm gap straddling the hub
    # cross is something two people can set up the same way twice and a sensor
    # bar aligned on a junction by eye is not. The cost is these three legs.
    #
    # They drive APART -- COP1 north up the spoke to N, COP2 south to S -- and
    # each pivots RIGHT onto its rail, which drops it into exactly the pose the
    # circuit below starts from: COP1 at N nosed east on the UPPER lobe, COP2 at
    # S nosed west on the LOWER lobe. So the circuit itself is untouched.
    #
    # The two openings are the same length by construction (the start is an
    # exact 180-degree mirror), which is what keeps the circuits in phase. Give
    # one cop a longer opening than the other and the four-way hub meet -- the
    # whole M5 milestone -- stops happening.
    # The two cops are nose to tail at the hub with the same right-of-way
    # question they will answer at every hub meet for the rest of the run, so the
    # opening ANSWERS IT THE SAME WAY: the cop with the shorter hub yield pulls
    # out first and the other gives way by exactly the difference between their
    # yields. The one that went first then waits that difference out at the rail.
    #
    # Both cops therefore spend the same total time getting out of the hub --
    # which is what keeps the circuits in phase -- while the FIRST PIVOT of each
    # is separated by exactly the yield difference, the same signature the hub
    # meet has. Put the whole wait on one side and the pair starts 2 s out of
    # phase and never meets at the hub again.
    yield_min = min(tl["HUB_YIELD_COP1_MS"], tl["HUB_YIELD_COP2_MS"])
    yield_max = max(tl["HUB_YIELD_COP1_MS"], tl["HUB_YIELD_COP2_MS"])
    give_way = yield_ms - yield_min      # wait here before pulling out
    catch_up = yield_max - yield_ms      # wait that long at the rail instead

    rail = "top rail" if role == 0 else "bottom rail"
    way = "north up" if role == 0 else "south down"
    to_node = "N" if role == 0 else "S"
    if give_way > 0:
        s.add(KIND_HOLD, give_way, 0, "S0 give way at the hub")
    s.add(KIND_FOLLOW, _ms(der["cop_start_run"], sp["V_SLOW"]), sp["PCT_SLOW"],
          "S1 %s the spoke from the hub to %s" % (way, to_node))
    # + margin: the creep is the leg that puts the wheel axis over the junction
    # the pivot swings about, same as A10a/A12a.
    s.add(KIND_CREEP, _ms(tn["CREEP_CM"], sp["V_SLOW"]) + margin, sp["PCT_SLOW"],
          "S2a creep axis onto the %s" % rail)
    s.pivot(tn, tn["TURN_90_MS"], PIVOT_RIGHT, "S2b pivot right onto the %s" % rail)
    if catch_up > 0:
        s.add(KIND_HOLD, catch_up, 0, "S3 sync hold at the rail")

    n = tl["CIRCUITS_BEFORE_BREAKOUT"]
    for lap in range(n):
        leg = _cop_circuit(sd, der, yield_ms, sync, margin)
        for i in range(len(leg.kind)):
            s.add(leg.kind[i], leg.ms[i], leg.arg[i],
                  "L%d %s" % (lap + 1, leg.label[i]))

    # --- pursuit --------------------------------------------------------------
    # The cops keep patrolling for COP_REACT_MS after the robbers move, then
    # ABANDON THE CIRCUIT WHERE THEY STAND. The laps above are laid down as
    # whole circuits and then cut, rather than the pursuit being bolted onto the
    # end of the last one -- otherwise CIRCUITS_BEFORE_BREAKOUT silently
    # overrides COP_REACT_MS, the cops patrol on obliviously for the twelve
    # seconds it takes to finish the lap, and the run to trap 1 has no clock
    # left to happen in. (It came out at 0 ms, which is a cop declaring a
    # capture from wherever it happened to be standing.)
    #
    # The legs below are COARSE ON PURPOSE: they are the part that gets refined
    # against the mat at build steps 8 and 9, and every one of them is a plain
    # "drive fast this way for this long" that the line follower steers.
    p_fast = sp["PCT_FAST"]
    breakoff = tl["BREAKOUT_MS"] + tl["COP_REACT_MS"]
    s.truncate_at(breakoff, " [BREAK OFF]")

    # WHERE the cop breaks off is not free, and it used to be luck. Every
    # pursuit leg below assumes the cop is standing AT THE HUB when the patrol
    # ends: P1 creeps into the junction and pivots LEFT out of it, and P2 runs
    # from there. Break off anywhere else -- half way down a rail, say -- and
    # that same left pivot turns the car off the road, which is not something a
    # timed script can recover from.
    #
    # The break-off point moves whenever anything upstream of it changes length:
    # the opening legs, the margin, the yields, CIRCUIT_MS, BREAKOUT_MS. So it
    # is asserted here rather than assumed. The legs that leave the cop at or in
    # the hub are A7 (arriving), A8 (settling), A9 (yielding) and A10a (creeping
    # into the box).
    at_hub = ("A7 spoke to hub", "A8 hub settle", "A9 hub yield",
              "A10a creep axis onto hub")
    last = _base_label(s.label[-1])
    if last not in at_hub:
        raise ValueError(
            "cop %d breaks off the patrol during '%s', which is not at the hub.\n"
            "  The pursuit legs assume it is: P1 creeps into the junction and "
            "pivots out of it.\n"
            "  Break-off is BREAKOUT_MS + COP_REACT_MS = %d ms, and it lands "
            "wherever the legs before it happen to end.\n"
            "  Move it by adjusting timeline.BREAKOUT_MS or COP_REACT_MS until "
            "it falls on one of: %s."
            % (role + 1, s.label[-1], breakoff, ", ".join(at_hub)))

    if role == 0:
        # Cop 1 turns LEFT at the rim -- against the patrol direction -- to meet
        # ROB 1 head-on at the top-left. Signs are waived; this is the siren.
        # + margin, same reason as A10a/A12a: this creep is what puts the axis
        # on the rim junction the LEFT pivot swings about.
        s.add(KIND_CREEP, _ms(tn["CREEP_CM"], sp["V_FAST"]) + margin, p_fast,
              "P1 creep to rim")
        s.pivot(tn, tn["TURN_90_MS"], PIVOT_LEFT, "P1 pivot LEFT, against patrol")
        s.add(KIND_FOLLOW, tl["TRAP1_MS"] - s.total(), p_fast, "P2 run down to trap 1")
        s.add(KIND_HOLD, 1500, 0, "P3 hold trap 1")
        # Cut through the hub to the far corner for trap 2.
        s.pivot(tn, tn["UTURN_MS"], PIVOT_RIGHT, "P4 u-turn toward the hub")
        s.add(KIND_FOLLOW, tl["TRAP2_MS"] - s.total(), p_fast, "P5 cut through hub to trap 2")
    else:
        # Cop 2 stays with the patrol direction and closes from behind.
        s.add(KIND_FOLLOW, tl["TRAP1_MS"] - s.total(), p_fast, "P2 close from behind to trap 1")
        s.add(KIND_HOLD, 1500, 0, "P3 hold trap 1")
        s.add(KIND_FOLLOW, tl["TRAP2_MS"] - s.total(), p_fast, "P5 follow the rim to trap 2")

    s.add(KIND_HOLD, tl["TOTAL_MS"] - s.total(), 0, "P6 hold trap 2")
    return s


def _robber_role(sd, role, margin):
    """A robber: parked, then out of the bank, then flat out until caught.

    SEEDING ONLY.
    """
    tl = sd["timeline"]
    sp = sd["speeds"]
    tn = sd["turning"]
    bk = sd["bank"]

    is_rob1 = (role == 2)
    s = Steps()

    # Parked on the bank, motors off, for most of the show.
    s.add(KIND_HOLD, tl["BREAKOUT_MS"], 0, "B0 parked in the bank")

    # Straight south off the building. The trigger is the SENSOR BAR reaching
    # the line (BAR_TRIGGER_RUN), not the wheel axis reaching it -- the bar
    # leads the axis by robot.BAR_AHEAD_OF_AXIS.
    #
    # + margin: the pivot at the end of this leg is the one nobody can fudge --
    # a robber that swings before it is on the rim ends up off the road with no
    # line under the bar to recover onto.
    s.add(KIND_CREEP, _ms(bk["BAR_TRIGGER_RUN"], sp["V_SLOW"]) + margin, sp["PCT_SLOW"],
          "B1 south off the bank onto the line")
    if not is_rob1:
        s.add(KIND_HOLD, tl["ROB2_PIVOT_CLEAR_MS"], 0,
              "B1b ROB2 pivot clearance hold")

    # ROB 1 turns right and runs the rim clockwise; ROB 2 turns left and runs it
    # counter-clockwise. Opposite directions -- that is the split, and it is why
    # one capture does not hand the cops the other robber standing beside it.
    turn = bk["ROB1_EXIT_PIVOT"] if is_rob1 else bk["ROB2_EXIT_PIVOT"]
    s.pivot(tn, tl["ROBBER_PIVOT_MS"], turn,
            "B2 pivot %s out of the bank" % ("right/west" if is_rob1 else "left/east"))

    caught_at = tl["TRAP1_MS"] if is_rob1 else tl["TRAP2_MS"]
    s.add(KIND_FOLLOW, caught_at - s.total(), sp["PCT_FAST"], "B3 run")
    s.add(KIND_DONE, tl["TOTAL_MS"] - caught_at, 0, "B4 captured, stay put")
    return s


def seed(sd):
    """Every duration, recomputed from the mat geometry. SEEDING ONLY.

    This is where distance / speed still lives. It runs under --reseed and never
    otherwise, and --reseed prints every number it changes -- so a duration the
    operator tuned on the mat can only be overwritten deliberately and in view.
    """
    der = _derived(sd)
    margin = sd["seeding"]["APPROACH_MARGIN_MS"]
    roles = []
    roles.append(_cop_role(sd, der, 0, margin))
    roles.append(_cop_role(sd, der, 1, margin))
    roles.append(_robber_role(sd, 2, margin))
    roles.append(_robber_role(sd, 3, margin))
    return roles, der


# --------------------------------------------------------------------------
# THE READ PATH -- config -> segments -> table. No arithmetic on durations.
# --------------------------------------------------------------------------

def _seg_id(i):
    """Segment ids are PER ROLE and 1-based, so 'segment 7' means something to
    somebody standing at the mat with the config open. They are not unique
    across roles and are not meant to be: 'COP2 SEG_07' is the address."""
    return "SEG_%02d" % (i + 1)


def _check_row(role_name, i, row):
    """One segment entry, checked hard enough that a typo cannot reach a robot."""
    where = "%s segment %d" % (role_name, i + 1)
    if not isinstance(row, dict):
        raise ValueError("%s is not an object -- got %r" % (where, row))
    for k in SEG_KEYS:
        if k not in row:
            raise ValueError(
                "%s (%s) has no %r. Every segment carries all of %s; a missing "
                "one is not defaulted, because a defaulted duration is a leg "
                "nobody chose." % (where, row.get("id", "?"), k, ", ".join(SEG_KEYS)))

    if row["id"] != _seg_id(i):
        raise ValueError(
            "%s is labelled %r but it is the %d%s entry in the list, so it must "
            "be %r. The ids are positions, not names -- renumber rather than "
            "reorder, or 'segment %d' means two different legs to two people."
            % (where, row["id"], i + 1, _ordinal_suffix(i + 1), _seg_id(i), i + 1))

    if row["role"] != role_name:
        raise ValueError(
            "%s (%s) says role %r. It is in the %r list, so it is a %s segment; "
            "one of the two is a copy-paste." % (where, row["id"], row["role"],
                                                 role_name, role_name))

    if row["kind"] not in KIND_NAMES:
        raise ValueError(
            "%s (%s) has kind %r. It must be one of %s."
            % (where, row["id"], row["kind"], ", ".join(KIND_NAMES)))

    if not isinstance(row["ms"], int) or isinstance(row["ms"], bool):
        raise ValueError(
            "%s (%s) has ms %r. Durations are whole milliseconds -- the robot's "
            "clock has no fractions in it." % (where, row["id"], row["ms"]))

    if not isinstance(row["arg"], int) or isinstance(row["arg"], bool):
        raise ValueError("%s (%s) has arg %r, which is not a whole number."
                         % (where, row["id"], row["arg"]))

    kind = KIND_NAMES.index(row["kind"])
    arg = row["arg"]
    if kind == KIND_PIVOT and arg not in (PIVOT_RIGHT, PIVOT_LEFT):
        raise ValueError(
            "%s (%s) is a pivot with arg %d. A pivot's arg is +1 (right) or -1 "
            "(left) and nothing else -- it is a DIRECTION, not a speed; the "
            "speed is PIVOT_PCT." % (where, row["id"], arg))
    if kind in (KIND_FOLLOW, KIND_CREEP) and not (0 < arg <= 100):
        raise ValueError(
            "%s (%s) drives at %d percent. A %s's arg is a motor percent in "
            "1..100." % (where, row["id"], arg, row["kind"]))
    if kind in (KIND_HOLD, KIND_DONE) and arg != 0:
        raise ValueError(
            "%s (%s) is a %s with arg %d. The motors are off; the arg means "
            "nothing and must be 0." % (where, row["id"], row["kind"], arg))


def _ordinal_suffix(n):
    if 10 <= n % 100 <= 20:
        return "th"
    return {1: "st", 2: "nd", 3: "rd"}.get(n % 10, "th")


def _check_settles(role_name, s):
    """Every PIVOT is preceded by a HOLD -- the settle.

    Starting a pivot against the momentum of the leg that just ended puts the
    sensor bar somewhere other than over the junction when the wheels begin to
    counter-rotate. Steps.pivot() emits the settle during seeding; this is the
    same rule enforced on the way back IN, because the config is hand-edited now
    and deleting a 120 ms hold is a one-keystroke way to lose a turn.
    """
    for i in range(len(s.kind)):
        if s.kind[i] != KIND_PIVOT:
            continue
        if i == 0 or s.kind[i - 1] != KIND_HOLD:
            before = "nothing -- it is the first segment" if i == 0 else (
                "%s '%s' (%s)" % (_seg_id(i - 1), s.label[i - 1],
                                  KIND_NAMES[s.kind[i - 1]]))
            raise ValueError(
                "%s %s '%s' is a pivot preceded by %s.\n"
                "  Every pivot needs a settle in front of it: a hold, "
                "turning.JUNCTION_BRAKE_MS long. Pivoting straight out of a "
                "moving leg starts the swing with the bar off the junction and "
                "the car finishes the turn somewhere the script cannot name."
                % (role_name, _seg_id(i), s.label[i], before))


def _check_totals(sd, roles):
    """All four roles run for exactly TOTAL_MS, or nothing is generated.

    The robots share ONE clock -- the base station starts it for all four at
    once -- so a role that runs 400 ms long is a robot still driving while the
    other three have stopped, and there is no runtime check anywhere that would
    notice. With the durations hand-edited this WILL happen, so it fails here,
    loudly, naming the segment to put the time back into.
    """
    total = sd["timeline"]["TOTAL_MS"]
    if all(r.total() == total for r in roles):
        return

    out = ["the four roles disagree about how long the demo is.",
           "",
           "  timeline.TOTAL_MS = %d ms" % total,
           ""]
    for i, r in enumerate(roles):
        delta = r.total() - total
        note = "OK" if delta == 0 else "%+d ms" % delta
        out.append("  %-4s %2d segments  %6d ms   %s"
                   % (ROLE_NAMES[i], len(r.kind), r.total(), note))
    out.append("")
    out.append("Every robot starts on the same GO and there is no re-sync after "
               "it, so a role that")
    out.append("runs long is a car still driving after the demo is over. Put "
               "the difference back:")
    out.append("")

    for i, r in enumerate(roles):
        delta = r.total() - total
        if delta == 0:
            continue
        j = _tail_slack(r)
        if j < 0:
            out.append("  %s is %+d ms and has no trailing hold to absorb it. "
                       "Adjust the leg you just changed." % (ROLE_NAMES[i], delta))
            continue
        want = r.ms[j] - delta
        if want <= 0:
            out.append(
                "  %s is %+d ms, but its tail %s '%s' is only %d ms -- "
                "shortening it would zero the segment. Take the time out of an "
                "earlier hold instead."
                % (ROLE_NAMES[i], delta, _seg_id(j), r.label[j], r.ms[j]))
        else:
            out.append("  %s %s '%s':  ms %d -> %d   (%+d)"
                       % (ROLE_NAMES[i], _seg_id(j), r.label[j], r.ms[j], want,
                          -delta))
    raise ValueError("\n".join(out))


def _tail_slack(s):
    """Index of the trailing hold/done segment -- the one that is pure slack.

    Every role ends parked: the cops on a trap, the robbers captured. That final
    segment exists only to spend the clock down to TOTAL_MS, so it is the one
    place time can be added or removed without moving anything on the mat.
    """
    if not s.kind:
        return -1
    last = len(s.kind) - 1
    if s.kind[last] in (KIND_HOLD, KIND_DONE):
        return last
    return -1


def build(sd):
    """The four roles, read from config -> scripted_demo.segments.

    THE CONFIG'S ms VALUES ARE AUTHORITATIVE. Nothing in here computes a
    duration; the only arithmetic is the totals check.
    """
    segs = sd.get("segments")
    if not segs:
        raise ValueError(
            "config -> scripted_demo.segments is missing or empty. That block "
            "IS the timeline now.\n"
            "  Seed it from the mat geometry with: python3 -m sim.gen_script --reseed")

    roles = []
    for name in ROLE_NAMES:
        rows = segs.get(name)
        if not rows:
            raise ValueError(
                "config -> scripted_demo.segments has no %r list. All four roles "
                "run off the same clock, so all four have to be there: %s."
                % (name, ", ".join(ROLE_NAMES)))
        s = Steps()
        for i, row in enumerate(rows):
            _check_row(name, i, row)
            s.add(KIND_NAMES.index(row["kind"]), row["ms"], row["arg"], row["label"])
        _check_settles(name, s)
        roles.append(s)

    _check_totals(sd, roles)
    return roles, _derived(sd)


def _flat(roles):
    kind = []
    ms = []
    arg = []
    first = []
    count = []
    for r in roles:
        first.append(len(kind))
        count.append(len(r.kind))
        kind.extend(r.kind)
        ms.extend(r.ms)
        arg.extend(r.arg)
    return kind, ms, arg, first, count


def _fmt(name, values, per_line):
    out = [name + " = ["]
    row = []
    for i, v in enumerate(values):
        row.append(str(v))
        if len(row) == per_line or i == len(values) - 1:
            out.append("    " + ", ".join(row) + ("," if i != len(values) - 1 else ""))
            row = []
    out.append("]")
    return "\n".join(out)


def render(sd):
    roles, der = build(sd)
    kind, ms, arg, first, count = _flat(roles)
    tl = sd["timeline"]
    cfg = _full_cfg()

    lines = []
    lines.append('"""The hardcoded backup demo, as a table. GENERATED -- DO NOT EDIT.')
    lines.append("")
    lines.append("    python3 -m sim.gen_script")
    lines.append("")
    lines.append("Written by sim/gen_script.py from config/mat_config.json -> scripted_demo.")
    lines.append("Edit the config and rerun; an edit here is overwritten and, worse, makes the")
    lines.append("simulator and the robot disagree about the same demo.")
    lines.append("")
    lines.append("EVERY NUMBER IN STEP_MS IS scripted_demo.segments[ROLE][i].ms, verbatim. They")
    lines.append("are hand-tuned against the mat, one segment at a time, and nothing recomputes")
    lines.append("them -- so to make a leg longer, change that one entry and rerun.")
    lines.append("")
    lines.append("This is the whole choreography. Nothing in it asks where the robot is: line")
    lines.append("following steers, the ultrasonic stops, and this table decides everything")
    lines.append("else off one clock that the base station starts for all four robots at once.")
    lines.append("")
    lines.append("STEP_KIND  0 HOLD (motors off)  1 FOLLOW (line-follow at STEP_ARG percent)")
    lines.append("           2 PIVOT (sensor-terminated, STEP_ARG +1 right / -1 left)")
    lines.append("           3 CREEP (straight, no steering, STEP_ARG percent)")
    lines.append("           4 DONE (captured; hold position)")
    lines.append("")
    lines.append("Roles: 0 COP1, 1 COP2, 2 ROB1, 3 ROB2.")
    lines.append('"""')
    lines.append("")
    lines.append("# === CPYTHON ANNOTATION SHIM -- build.py strips this block ===")
    lines.append("number = float")
    lines.append("List = list")
    lines.append("# === END CPYTHON ANNOTATION SHIM ===")
    lines.append("")
    lines.append("# === BEGIN GENERATED TABLES ===")
    lines.append("")
    lines.append("KIND_HOLD = 0")
    lines.append("KIND_FOLLOW = 1")
    lines.append("KIND_PIVOT = 2")
    lines.append("KIND_CREEP = 3")
    lines.append("KIND_DONE = 4")
    lines.append("")
    lines.append("ROLE_COP1 = 0")
    lines.append("ROLE_COP2 = 1")
    lines.append("ROLE_ROB1 = 2")
    lines.append("ROLE_ROB2 = 3")
    lines.append("N_ROLES = 4")
    lines.append("")
    lines.append("TOTAL_MS = %d" % tl["TOTAL_MS"])
    lines.append("CIRCUIT_MS = %d" % tl["CIRCUIT_MS"])
    lines.append("BREAKOUT_MS = %d" % tl["BREAKOUT_MS"])
    lines.append("CAPTURE_RADIUS_CM = %.4f" % tl["CAPTURE_RADIUS_CM"])
    lines.append("PIVOT_PCT = %d" % sd["turning"]["PIVOT_PCT"])
    lines.append("PIVOT_TIMEOUT_MS = %d" % sd["turning"]["PIVOT_TIMEOUT_MS"])
    lines.append("JUNCTION_BRAKE_MS = %d" % sd["turning"]["JUNCTION_BRAKE_MS"])
    lines.append("PIVOT_CONFIRM_FROM_PCT = %d" % sd["turning"]["PIVOT_CONFIRM_FROM_PCT"])
    lines.append("PIVOT_CONFIRM_SAMPLES = %d" % sd["turning"]["PIVOT_CONFIRM_SAMPLES"])
    lines.append("STOP_AFTER_STATE = %d" % sd["test"]["STOP_AFTER_STATE"])
    lines.append("")

    # Follower tuning. script_main.py's follower is the only consumer.
    fo = sd["follow"]
    lines.append("FOLLOW_MIN_PCT = %d" % fo["MIN_PCT"])
    lines.append("FOLLOW_MAX_PCT = %d" % fo["MAX_PCT"])
    lines.append("FOLLOW_SOFT_NUM = %d" % fo["SOFT_NUM"])
    lines.append("FOLLOW_SOFT_DEN = %d" % fo["SOFT_DEN"])
    lines.append("FOLLOW_SEARCH_PCT = %d" % fo["SEARCH_PCT"])
    lines.append("BLUE_CROSS_MS = %d" % fo["BLUE_CROSS_MS"])
    lines.append("LOOP_MS = %d" % fo["LOOP_MS"])
    lines.append("ESTOP_CM = %.2f" % fo["ESTOP_CM"])
    lines.append("ESTOP_CLEAR_CM = %.2f" % fo["ESTOP_CLEAR_CM"])
    lines.append("ESTOP_POLL_MS = %d" % fo["ESTOP_POLL_MS"])
    lines.append("")

    # Constants hal.py and proto.py reference by name. In the adaptive programs
    # these arrive from rules.py's generated block, which build.py concatenates
    # above hal.py. The scripted program does not carry rules.py -- it has no
    # topology and no policy -- so the same values are restated here, from the
    # same config keys gen_rules.py reads. Two generators, one source; if they
    # ever disagree the config changed under one of them.
    rt = cfg["robot_tuning"]
    lines.append("MOTOR_PWM_MAX = %d" % rt["MOTOR_PWM_MAX"])
    lines.append("MOTOR_PWM_MIN = %d" % rt["MOTOR_PWM_MIN"])
    lines.append("NUM_LINE_SENSORS = %d" % rt["NUM_LINE_SENSORS"])
    lines.append("WHITE_MIN = %d" % rt["WHITE_MIN"])
    lines.append("RED_LEARNED_ID = %d" % rt["RED_LEARNED_ID"])
    lines.append("RADIO_GROUP = %d" % cfg["radio"]["RADIO_GROUP"])
    lines.append("")
    lines.append("ID_COP_1 = 0")
    lines.append("ID_COP_2 = 1")
    lines.append("ID_ROB_1 = 2")
    lines.append("ID_ROB_2 = 3")
    lines.append("ID_BASE = 4")
    lines.append("")
    lines.append(_fmt("ROLE_FIRST", first, 8))
    lines.append(_fmt("ROLE_COUNT", count, 8))
    lines.append("")
    lines.append(_fmt("STEP_KIND", kind, 20))
    lines.append("")
    lines.append(_fmt("STEP_MS", ms, 12))
    lines.append("")
    lines.append(_fmt("STEP_ARG", arg, 20))
    lines.append("")
    lines.append("# === END GENERATED TABLES ===")
    lines.append("")
    lines.append("")
    lines.append("def step_first(role: number):")
    lines.append('    """Index of role\'s first step."""')
    lines.append("    return ROLE_FIRST[role]")
    lines.append("")
    lines.append("")
    lines.append("def step_count(role: number):")
    lines.append('    """How many steps role has."""')
    lines.append("    return ROLE_COUNT[role]")
    lines.append("")
    lines.append("")
    lines.append("def step_kind(role: number, i: number):")
    lines.append("    return STEP_KIND[ROLE_FIRST[role] + i]")
    lines.append("")
    lines.append("")
    lines.append("def step_ms(role: number, i: number):")
    lines.append("    return STEP_MS[ROLE_FIRST[role] + i]")
    lines.append("")
    lines.append("")
    lines.append("def step_arg(role: number, i: number):")
    lines.append("    return STEP_ARG[ROLE_FIRST[role] + i]")
    lines.append("")
    lines.append("")
    lines.append("def step_at(role: number, t_ms: number):")
    lines.append('    """Which step role is in at t_ms on the shared clock, or -1 past the end.')
    lines.append("")
    lines.append("    Walks from the start every call rather than caching a cursor. The table")
    lines.append("    is short and this runs at loop rate, but more importantly a cursor that")
    lines.append("    drifts out of step with the clock is a whole class of bug that cannot")
    lines.append("    happen if there is no cursor.")
    lines.append('    """')
    lines.append("    acc = 0")
    lines.append("    i = 0")
    lines.append("    n = ROLE_COUNT[role]")
    lines.append("    while i < n:")
    lines.append("        acc = acc + STEP_MS[ROLE_FIRST[role] + i]")
    lines.append("        if t_ms < acc:")
    lines.append("            return i")
    lines.append("        i = i + 1")
    lines.append("    return -1")
    lines.append("")
    lines.append("")
    lines.append("def step_start_ms(role: number, i: number):")
    lines.append('    """When step i begins on the shared clock."""')
    lines.append("    acc = 0")
    lines.append("    j = 0")
    lines.append("    while j < i:")
    lines.append("        acc = acc + STEP_MS[ROLE_FIRST[role] + j]")
    lines.append("        j = j + 1")
    lines.append("    return acc")
    lines.append("")
    lines.append("")
    lines.append("def role_total_ms(role: number):")
    lines.append('    """Total scripted time for role. All four must agree."""')
    lines.append("    return step_start_ms(role, ROLE_COUNT[role])")
    lines.append("")
    return "\n".join(lines)


def labels(sd):
    """Human-readable leg names, for the gates and the sim. Never reaches the robot."""
    roles, _ = build(sd)
    out = []
    for r in roles:
        out.append(list(r.label))
    return out


# --------------------------------------------------------------------------
# --reseed: the mat geometry -> the config's segments block
#
# Everything below exists to write config/mat_config.json, never robot/script.py.
# --------------------------------------------------------------------------

SEGMENTS_README = [
    "EVERY DURATION IN THE DEMO, ONE ENTRY PER LEG. THESE ARE THE NUMBERS YOU TUNE.",
    "",
    "`ms` is how long that segment runs, in milliseconds, and it is AUTHORITATIVE --",
    "sim/gen_script.py reads it and does not recompute it. Change a number here, rerun",
    "`python3 -m sim.gen_script`, `python3 robot/build.py`, reflash. Nothing else.",
    "",
    "Segments are numbered PER ROLE from SEG_01, in the order they run, so 'COP2",
    "segment 7' is one leg and everyone at the mat means the same one by it. The id is",
    "a POSITION, not a name: if you ever add or remove a segment, renumber the rest of",
    "that role's list -- the generator refuses to build otherwise.",
    "",
    "  kind    hold    motors off, sit still",
    "          follow  line-follow at `arg` percent",
    "          creep   drive straight with NO steering, at `arg` percent. Used where",
    "                  the sensor bar is already past the line it is aiming at, so a",
    "                  follower would be correcting toward a road behind it -- and on",
    "                  the bank, where there is no line under the bar at all.",
    "          pivot   counter-rotate on the spot. `arg` is +1 RIGHT or -1 LEFT and is",
    "                  a DIRECTION, not a speed (the speed is turning.PIVOT_PCT). The",
    "                  swing ends when the sensor bar finds the new road, so `ms` here",
    "                  is a CEILING rather than the length of the turn.",
    "          done    captured; hold position to the end",
    "",
    "THE RULE YOU CAN BREAK BY ACCIDENT: each role's ms must add up to exactly",
    "timeline.TOTAL_MS. All four robots run off one clock that the base station starts",
    "once and nothing re-syncs them afterwards, so if you add 400 ms to a cop leg you",
    "must take 400 ms out of another segment IN THE SAME ROLE. The last segment of each",
    "role is a park-and-wait and exists to be spent; inside a patrol lap, the sync hold",
    "(A13) is the slack. gen_script refuses to generate when the four disagree, prints",
    "all four totals, and names the segment to adjust.",
    "",
    "Every `pivot` also needs the short `hold` in front of it -- the settle. Deleting",
    "one is refused for the same reason.",
    "",
    "`_note` says what physically happens during the segment and what changes if you",
    "make it bigger or smaller. `_t_ms` is when the segment STARTS on the shared clock.",
    "_t_ms IS A SEEDED SIGNPOST AND GOES STALE: edit any ms and every _t_ms after it in",
    "that role is wrong until the next --reseed. `python3 -m sim.gen_script` prints the",
    "live timeline and flags the stale ones, so the truth is always one command away.",
    "",
    "WHERE THESE CAME FROM: seeded once from the mat geometry -- distance / speed at",
    "the calibrated motor percents -- by `python3 -m sim.gen_script --reseed`, plus",
    "seeding.APPROACH_MARGIN_MS on every leg that runs up to a turn. THAT GEOMETRY IS",
    "RECONSTRUCTED AND ONLY PARTLY TAPED, and the seed models no line-following error,",
    "no wheel slip and no battery sag, so treat every number below as a starting point",
    "that wants a stopwatch. Re-running --reseed OVERWRITES all of them, including ones",
    "tuned at the mat. It prints every change it makes, and it is the only thing that",
    "can change them."
]

# What each leg DOES, and what moves when you change it. Keyed by the label with
# the lap prefix and the [BREAK OFF] suffix stripped, so a leg is described once
# and every lap of it gets the same note.
SEG_NOTES = {
    "S0 give way at the hub":
        "the first thing that happens: both cops are parked back to back at the "
        "hub and this one WAITS while the other pulls out. It is the same "
        "give-way the pair perform at every hub meet, staged at the start where "
        "the audience is already looking, and its length is the difference "
        "between the two HUB_YIELD values -- not a free number. Change it and "
        "the two circuits start out of phase and stop meeting at the hub.",
    "S3 sync hold at the rail":
        "the other half of the give-way above: this cop went FIRST, so it waits "
        "the same difference out at the rail before starting its lap. Both cops "
        "therefore spend exactly the same time getting out of the hub, which is "
        "what keeps the two circuits in phase. Shorten one of these two holds "
        "without shortening the other and the pair drifts apart permanently.",
    "S1 north up the spoke from the hub to N":
        "drives north up the vertical road, away from COP2, from the back-to-back "
        "start to the tee at N. LONGER = it runs further north and its nose ends up "
        "past the top rail; SHORTER = it stops short and the pivot below turns it in "
        "open road. This is the leg to change if the pair are set up further apart "
        "than start.COP_START_GAP_CM says.",
    "S1 south down the spoke from the hub to S":
        "the mirror of COP1's opening: south down the vertical road, away from COP1, "
        "to the tee at S. LONGER = it runs past the bottom rail; SHORTER = it pivots "
        "in open road. Both cops' openings must stay the SAME LENGTH or the two "
        "circuits fall out of phase and the four-way hub meet stops happening.",
    "S2a creep axis onto the top rail":
        "straight, no steering: the bar is already over the rail, so a follower would "
        "be correcting toward a road behind it. This drags the WHEEL AXIS onto the "
        "tee so the pivot swings about the junction instead of about a point short "
        "of it. IF THE CAR TURNS EARLY, RAISE THIS -- it is one of the legs carrying "
        "seeding.APPROACH_MARGIN_MS. Too long and it pivots out past the rail.",
    "S2a creep axis onto the bottom rail":
        "straight, no steering: the bar is already over the rail, so a follower would "
        "be correcting toward a road behind it. This drags the WHEEL AXIS onto the "
        "tee so the pivot swings about the junction instead of about a point short "
        "of it. IF THE CAR TURNS EARLY, RAISE THIS -- it is one of the legs carrying "
        "seeding.APPROACH_MARGIN_MS. Too long and it pivots out past the rail.",
    "S2b pivot right onto the top rail":
        "90 degrees right, nose-north to nose-east, dropping the cop onto the top "
        "rail facing the way it patrols -- exactly the pose the first lap starts "
        "from. Sensor-terminated, so this ms is a CEILING and the real swing is set "
        "by turning.PIVOT_RATE_DPS. Raise it only if the turn is timing out before "
        "the bar finds the rail.",
    "S2b pivot right onto the bottom rail":
        "90 degrees right, nose-south to nose-west, onto the bottom rail -- the "
        "mirror of COP1's, and the pose the first lap starts from. Sensor-terminated, "
        "so this ms is a CEILING, not the length of the turn.",
    "A1 runup cruise":
        "cruises out along the rail from the tee, before the green speed-limit sign. "
        "It exists so the SLOWING DOWN at A2 is visible -- a car that simply starts "
        "slow does not read as a car obeying a sign. LONGER = the cop gets further "
        "along the rail before it slows, and may still be at cruise at the corner.",
    "A2 green zone slow":
        "the posted speed-limit zone: same rail, dropped to PCT_SLOW. This is the M4 "
        "evidence, and what is graded is the visible speed CHANGE. LONGER = the cop "
        "crawls all the way into the corner arc; SHORTER = it is back at cruise "
        "before the sign is behind it and the limit looks ignored.",
    "A3 corner arc":
        "line-follows the rounded corner of the outer rectangle. Nothing is timed to "
        "a turn here -- the follower steers the curve -- so this is just how long the "
        "curve takes. LONGER = the cop is already down the next straight when A4 "
        "starts, which matters because A4 is what stops it on the line.",
    "A4 approach stop line":
        "runs down the rail to the stop line in front of the red sign. CARRIES "
        "seeding.APPROACH_MARGIN_MS. IF THE COP BRAKES BEFORE IT REACHES THE SIGN, "
        "RAISE THIS. Too long and it stops past the line, on the fillet, and A6's "
        "curve into the spine starts from the wrong place.",
    "A5 red sign hold":
        "the stop itself: motors off at the red sign. Milestone M3 is graded on this "
        "being a full stop of a visible length. LONGER = a more legible stop, and "
        "less clock for the rest of the lap -- the time comes out of A13.",
    "A6 fillet curve into spoke":
        "pulls off the stop line and follows the FILLET: the mat curves the rail into "
        "the spine here, so this is a steered curve and not a pivot. It ends at the "
        "cusp with the cop nosed along the spine, pointed at the hub. LONGER = it "
        "overruns the cusp and is already partway down the spine.",
    "A7 spoke to hub":
        "the long straight along the spine to the four-way at the centre of the mat. "
        "The longest leg in the lap, so a speed-calibration error shows up here first. "
        "LONGER = the cop rolls into or through the hub before A8 stops it -- and "
        "BOTH cops arrive here at once, so an overrun is where the two of them touch.",
    "A8 hub settle":
        "brakes and stands still at the hub line. Short on purpose: it kills momentum "
        "so the yield below is a car WAITING rather than a car still rolling.",
    "A9 hub yield":
        "the four-way transaction, milestone M5. Both cops arrive nose to nose down "
        "opposite halves of the spine; COP1's yield is short and COP2's is long, and "
        "the DIFFERENCE is what makes it obvious who goes first. Lengthening this "
        "without shortening A13 by the same amount breaks the role's total.",
    "A10a creep axis onto hub":
        "straight, no steering, into the middle of the four-way -- the bar is over "
        "the crossing already and the follower would fight it. Puts the WHEEL AXIS on "
        "the hub centre so the pivot turns about the junction. IF THE COP TURNS "
        "BEFORE IT IS IN THE INTERSECTION, RAISE THIS: it carries "
        "seeding.APPROACH_MARGIN_MS.",
    "A10b pivot right out of hub":
        "90 degrees right at the hub, off the spine and onto the vertical road -- "
        "which is how each cop leaves the meet by a DIFFERENT road from its partner. "
        "Sensor-terminated, so this ms is a ceiling. Flip the sign and the cop drives "
        "back the way it came, into its partner.",
    "A11 spoke out to rim":
        "straight up the vertical road from the hub to the tee on the rail. LONGER = "
        "the cop drives into the rail; SHORTER = it stops on the road with nothing "
        "under the bar to turn onto.",
    "A12a creep axis onto rim":
        "the same job as A10a at the far end of the spoke: wheel axis onto the tee "
        "before the pivot. Carries seeding.APPROACH_MARGIN_MS -- raise it if the cop "
        "swings before it reaches the rail.",
    "A12b pivot right onto rim":
        "90 degrees right onto the rail, which puts the cop back in exactly the pose "
        "it began the lap in. This is the segment that CLOSES the circuit. Right, "
        "always: the pair circulate one way so the patrol never manufactures a "
        "head-on.",
    "A13 sync hold":
        "SLACK, and the only slack in the lap. It pads the circuit out to "
        "timeline.CIRCUIT_MS so both cops take the same time per lap even though COP2 "
        "waits longer at the hub. THIS IS WHERE YOU TAKE TIME FROM when another leg "
        "in the same lap needs more, and where you put it back when one needs less. "
        "COP2's is the smaller of the two, so COP2 runs out of slack first.",
    "P1 creep to rim":
        "pursuit. Straight into the tee so the axis is on the junction before the "
        "left pivot below. Carries seeding.APPROACH_MARGIN_MS.",
    "P1 pivot LEFT, against patrol":
        "the siren moment: COP1 turns LEFT, against the direction it has patrolled "
        "for two laps, so it meets the robber HEAD-ON instead of chasing it. LEFT is "
        "the whole point -- arg -1. Flip it and the cop joins the chase from behind, "
        "at the same speed as the robber, and never closes.",
    "P2 run down to trap 1":
        "flat out to the first arrest. COARSE BY DESIGN: it is whatever clock is left "
        "between breaking off the patrol and timeline.TRAP1_MS, so it ABSORBS every "
        "change made upstream of it. Change a patrol leg and this shrinks by itself; "
        "change this directly and the arrest happens somewhere else on the mat.",
    "P2 close from behind to trap 1":
        "COP2 stays with the patrol direction and closes on the robber from behind, "
        "so the two cops reach trap 1 from opposite ends of the same road. Coarse, "
        "and absorbs upstream changes, exactly like COP1's P2.",
    "P3 hold trap 1":
        "both cops stand still on the first arrest, long enough that it reads as an "
        "arrest and not a near miss. It doubles as the standstill COP1's U-turn "
        "starts from, which is why there is no separate settle before P4.",
    "P4 u-turn toward the hub":
        "180 degrees -- twice the swing of every other turn, and it costs about a "
        "second standing still -- sending COP1 back through the hub to cut off the "
        "second robber. The audience can see this one; it is not bookkeeping.",
    "P5 cut through hub to trap 2":
        "COP1's run across the mat to the second arrest, through the hub rather than "
        "the long way round. Coarse: it is the clock between here and "
        "timeline.TRAP2_MS.",
    "P5 follow the rim to trap 2":
        "COP2 takes the long way round the rail to the same arrest, arriving from the "
        "other side. Coarse, same as COP1's P5.",
    "P6 hold trap 2":
        "TAIL SLACK. The cop is parked on the second arrest and this segment exists "
        "only to spend the clock down to timeline.TOTAL_MS. IT IS THE SEGMENT TO "
        "ADJUST when this role's total does not match the other three -- nothing "
        "moves on the mat when it changes.",
    "B0 parked in the bank":
        "motors off on the bank building for the whole patrol. This is what decides "
        "WHEN the robbers go, and it is set to timeline.BREAKOUT_MS -- chosen so both "
        "cops are deep in the mat and as far from the bank as a lap ever puts them. "
        "LONGER = more patrol, less chase.",
    "B1 south off the bank onto the line":
        "drives straight south off the building until the sensor bar reaches the "
        "white line. LEAVE THIS AS kind `creep`. There is no line under the bar on "
        "the bank -- the car is on the building -- so a follower here has nothing to "
        "follow and would steer on noise; the whole leg is open loop and the follower "
        "only takes over once the robber is on the road. It also carries "
        "seeding.APPROACH_MARGIN_MS, because the pivot at the end of it is the one "
        "nobody can fudge: a robber that swings before it is on the rail ends up on "
        "navy with no line to recover onto.",
    "B1b ROB2 pivot clearance hold":
        "ROB2 holds at the line until ROB1 has finished its opposite pivot and "
        "cleared the parking gap. SHORTER can make two stationary bodies overlap; "
        "LONGER reduces ROB2's B3 run by the same amount.",
    "B2 pivot right/west out of the bank":
        "swings ROB1 onto the rail heading west. ROB1 goes right/west and ROB2 goes "
        "left/east so the two run opposite ways round the mat -- which is why one "
        "arrest does not hand the cops both robbers standing side by side. arg is the "
        "direction, not the speed.",
    "B2 pivot left/east out of the bank":
        "swings ROB2 onto the rail heading east, the mirror of ROB1's exit. arg is "
        "the direction, not the speed; make both robbers turn the same way and they "
        "run the same road and get caught together.",
    "B3 run":
        "flat out along the rail until the arrest. COARSE BY DESIGN -- it is the "
        "clock between leaving the bank and this robber's trap time, so it absorbs "
        "everything upstream. The robber is not steering away from anything; the "
        "cops are timed to meet it.",
    "B4 captured, stay put":
        "TAIL SLACK, kind `done`: arrested, motors off, holds position to the end. IT "
        "IS THE SEGMENT TO ADJUST when this role's total does not match the other "
        "three."
}

SETTLE_NOTE = (
    "the settle in front of the pivot below. The wheels stop for "
    "turning.JUNCTION_BRAKE_MS so the swing begins from a standstill; pivoting "
    "straight out of a moving leg starts the turn with the bar off the junction "
    "and finishes it somewhere the script cannot name. DO NOT DELETE IT -- "
    "gen_script refuses to build a pivot with no hold in front of it. Shorter "
    "and the car is still rolling when it counter-rotates.")


def _base_label(label):
    """The label with its lap prefix and break-off suffix stripped."""
    t = label
    if len(t) > 3 and t[0] == "L" and t[1].isdigit() and t[2] == " ":
        t = t[3:]
    if t.endswith(" [BREAK OFF]"):
        t = t[:-len(" [BREAK OFF]")]
    return t


def _phase(label):
    """Where in the run this leg falls, in words, from its label."""
    if len(label) > 3 and label[0] == "L" and label[1].isdigit() and label[2] == " ":
        return ", lap " + label[1]
    if label.startswith("S1 ") or label.startswith("S2"):
        return ", opening"
    if label.startswith("P"):
        return ", pursuit"
    return ""


def _note_for(role_name, label):
    """The operator-facing note for one segment: role, where, what, and what
    moves if you change it."""
    head = role_name + _phase(label) + " -- "
    base = _base_label(label)
    if base.endswith(" (settle)"):
        return head + SETTLE_NOTE
    body = SEG_NOTES.get(base)
    if body is None:
        # Never silently emit a segment with no explanation: the notes are the
        # point of the block, and a new leg with none is a leg the operator has
        # to guess at under time pressure.
        raise ValueError(
            "no note written for leg %r (%s). Add one to SEG_NOTES in "
            "sim/gen_script.py -- say what physically happens and what changes "
            "when the duration goes up or down." % (base, label))
    return head + body


def _render_segments_block(roles):
    """The whole `segments` block as config JSON text, laid out in columns.

    Written as text rather than json.dump()ed because the layout IS the feature:
    one line of aligned data per segment with its note hanging underneath, so a
    duration can be found and changed at the mat without reading the file.
    """
    i4, i6, i8 = "    ", "      ", "        "
    out = [i4 + '"segments": {', i6 + '"_README": [']
    for i, line in enumerate(SEGMENTS_README):
        out.append(i8 + json.dumps(line) + ("," if i != len(SEGMENTS_README) - 1 else ""))
    out.append(i6 + "],")

    for r, name in enumerate(ROLE_NAMES):
        s = roles[r]
        out.append(i6 + '"%s": [' % name)
        t = 0
        for i in range(len(s.kind)):
            head = ('{"id": "%s", "role": "%s", "kind": %-9s "arg": %3d, '
                    '"ms": %6d, "_t_ms": %6d, "label": %s,'
                    % (_seg_id(i), name, '"%s",' % KIND_NAMES[s.kind[i]],
                       s.arg[i], s.ms[i], t, json.dumps(s.label[i])))
            out.append(i8 + head)
            out.append(i8 + ' "_note": %s}%s'
                       % (json.dumps(_note_for(name, s.label[i])),
                          "," if i != len(s.kind) - 1 else ""))
            t = t + s.ms[i]
        out.append(i6 + "]" + ("," if r != len(ROLE_NAMES) - 1 else ""))
    out.append(i4 + "}")
    return "\n".join(out)


def _splice(text, key, block):
    """Replace the `key` object in the raw config text with `block`.

    A textual splice, not a json.dump of the whole file: every other block in
    mat_config.json is hand-laid-out and a round trip through json would
    reformat all of it, burying this change in a thousand-line diff.
    """
    needle = '"%s": {' % key
    at = text.find(needle)
    if at < 0:
        raise ValueError(
            "config/mat_config.json has no %r block to replace. Add "
            '`"%s": {},` inside scripted_demo and rerun.' % (key, key))
    i = at + len(needle) - 1
    depth = 0
    in_str = False
    esc = False
    while i < len(text):
        c = text[i]
        if in_str:
            if esc:
                esc = False
            elif c == "\\":
                esc = True
            elif c == '"':
                in_str = False
        elif c == '"':
            in_str = True
        elif c == "{":
            depth = depth + 1
        elif c == "}":
            depth = depth - 1
            if depth == 0:
                break
        i = i + 1
    if depth != 0:
        raise ValueError("unbalanced braces after %r in config/mat_config.json" % key)
    line_start = text.rfind("\n", 0, at) + 1
    return text[:line_start] + block + text[i + 1:]


def _reseed():
    """Recompute every duration from the geometry and rewrite the config.

    Prints every number it changes. A seeded value silently replacing one the
    operator measured on the mat is the failure this whole arrangement exists to
    prevent, so --reseed is loud by construction.
    """
    sd = _cfg()
    roles, der = seed(sd)
    old = sd.get("segments") or {}

    print("RESEEDING config -> scripted_demo.segments FROM THE MAT GEOMETRY.")
    print("  quarter lap %.3f cm, perimeter %.2f cm  (RECONSTRUCTED, not fully taped)"
          % (der["quarter_lap"], der["perimeter"]))
    print("  cops start %.2f cm either side of the hub (gap %.2f cm), so the opening"
          % (der["cop_start_bar_y"], sd["start"]["COP_START_GAP_CM"]))
    print("  leg runs %.2f cm out to N / S." % der["cop_start_run"])
    print("  seeding.APPROACH_MARGIN_MS = %d ms on every leg that runs up to a turn."
          % sd["seeding"]["APPROACH_MARGIN_MS"])
    print("")

    changed = 0
    for r, name in enumerate(ROLE_NAMES):
        s = roles[r]
        rows = old.get(name) or []
        print("  %-4s %2d segments, %6d ms   (was %d segments)"
              % (name, len(s.kind), s.total(), len(rows)))
        for i in range(len(s.kind)):
            was = rows[i] if i < len(rows) else None
            if was is None:
                print("    %s  NEW      %6d ms  %s" % (_seg_id(i), s.ms[i], s.label[i]))
                changed = changed + 1
                continue
            notes = []
            if was.get("ms") != s.ms[i]:
                notes.append("ms %d -> %d (%+d)"
                             % (was.get("ms", 0), s.ms[i], s.ms[i] - was.get("ms", 0)))
            if was.get("kind") != KIND_NAMES[s.kind[i]]:
                notes.append("kind %r -> %r" % (was.get("kind"), KIND_NAMES[s.kind[i]]))
            if was.get("arg") != s.arg[i]:
                notes.append("arg %r -> %d" % (was.get("arg"), s.arg[i]))
            if was.get("label") != s.label[i]:
                notes.append("label %r -> %r" % (was.get("label"), s.label[i]))
            if notes:
                print("    %s  %-40s %s" % (_seg_id(i), s.label[i], "; ".join(notes)))
                changed = changed + 1
        for i in range(len(s.kind), len(rows)):
            print("    %s  DROPPED  %s" % (_seg_id(i), rows[i].get("label")))
            changed = changed + 1

    block = _render_segments_block(roles)
    with open(CONFIG_PATH) as fh:
        text = fh.read()
    new_text = _splice(text, "segments", block)
    # Never leave a config behind that will not parse.
    json.loads(new_text)
    with open(CONFIG_PATH, "w") as fh:
        fh.write(new_text)

    print("")
    print("wrote config/mat_config.json -> scripted_demo.segments  (%d changes)" % changed)
    print("robot/script.py is now STALE -- run: python3 -m sim.gen_script")
    return 0


def _print_timeline(sd, roles):
    """The live timeline, and which _t_ms signposts in the config have drifted."""
    segs = sd.get("segments") or {}
    stale = 0
    for r, name in enumerate(ROLE_NAMES):
        s = roles[r]
        rows = segs.get(name) or []
        print("")
        print("  %s  %d segments, %d ms" % (name, len(s.kind), s.total()))
        t = 0
        for i in range(len(s.kind)):
            mark = " "
            if i < len(rows) and rows[i].get("_t_ms") != t:
                mark = "*"
                stale = stale + 1
            print("    %s %s %6d ms  %6d ms  %-6s %4d  %s"
                  % (_seg_id(i), mark, t, s.ms[i], KIND_NAMES[s.kind[i]], s.arg[i],
                     s.label[i]))
            t = t + s.ms[i]
    if stale:
        print("")
        print("  * %d segment(s) whose config _t_ms no longer matches. The times above"
              % stale)
        print("    are the truth; _t_ms is a seeded signpost that hand edits do not")
        print("    update. `--reseed` rewrites it -- and every ms with it.")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true",
                    help="exit 1 if robot/script.py is stale instead of writing it")
    ap.add_argument("--reseed", action="store_true",
                    help="recompute every duration from the mat geometry and rewrite "
                         "config -> scripted_demo.segments. OVERWRITES hand-tuned "
                         "times; prints every change it makes.")
    ap.add_argument("--timeline", action="store_true",
                    help="print the per-segment timeline after generating")
    args = ap.parse_args()

    if args.check and args.reseed:
        print("FAIL --check and --reseed do opposite things -- pick one.")
        return 2

    try:
        if args.reseed:
            return _reseed()
        sd = _cfg()
        text = render(sd)
    except ValueError as exc:
        # A config the operator has edited into an impossible state is the
        # expected failure here, not a bug, so it prints as a message rather
        # than a traceback -- and it prints the WHOLE message, because the
        # useful part is usually the last line.
        print("FAIL scripted_demo will not generate:")
        print("")
        for line in str(exc).splitlines():
            print("  " + line)
        return 1

    if args.check:
        if not os.path.exists(OUT_PATH):
            print("FAIL robot/script.py does not exist -- run python3 -m sim.gen_script")
            return 1
        with open(OUT_PATH) as fh:
            current = fh.read()
        if current != text:
            print("FAIL robot/script.py is stale -- run python3 -m sim.gen_script")
            return 1
        print("robot/script.py is up to date")
        return 0

    with open(OUT_PATH, "w") as fh:
        fh.write(text)

    roles, der = build(sd)
    print("wrote robot/script.py")
    print("  quarter lap %.3f cm, perimeter %.2f cm"
          % (der["quarter_lap"], der["perimeter"]))
    for i in range(4):
        print("  %-4s %2d steps, %6d ms"
              % (ROLE_NAMES[i], len(roles[i].kind), roles[i].total()))
    if args.timeline:
        _print_timeline(sd, roles)
    return 0


if __name__ == "__main__":
    sys.exit(main())
