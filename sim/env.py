"""The Pursuit City demo, simulated.

This is a rehearsal of a specific physical event, not a training environment.
It runs the four robots through the same two-mode show the base station will
drive on the mat -- PATROL until the operator's button, then PURSUIT -- and it
makes every decision by calling robot/rules.py, the actual file that gets
pasted into MakeCode. Nothing in here decides what a cop or a robber does; it
only decides what physics does to them afterwards. The operator is modelled as
a plain press time, deliberately without judgement: pressing at the worst
moment is safe BECAUSE the robbers gate their own breakout, and that gate is
the thing being measured.

That split is the whole point. A number measured here is a number about the
shipped policy, because there is no second copy of the policy to drift from.

    from sim.env import Demo
    r = Demo(seed=0).run()
    print(r["caught"], r["t_end"])

WHAT IS MODELLED
----------------
  * forward-Euler motion, substep-identical to dynamics.step_scalar
  * a turn as a MANOEUVRE that takes time: slow at the band, halt, settle, pivot
    in place at PIVOT_RATE_DPS, drive off. A turn is chosen on arrival and then
    costs what it costs.
  * bodies: robots block each other, and a captured robber stays on the track
  * a blocked robot gives up after BLOCKED_UTURN_S and reroutes -- and pays the
    full 180 degree pivot to do it
  * radio staleness, so a silent robot drops out of everyone's world model

WHAT IS NOT MODELLED
--------------------
  * line-following error, wheel slip, radio packet loss. Those are the reasons
    the mat will not reproduce this number exactly. Inventing noise magnitudes
    for them would look more rigorous and be less honest than saying so here.

TURNS ARE NOT FREE
------------------
This file used to teleport a robot round every corner: it arrived at a junction
at full speed, appeared on the next road facing the new way, and lost nothing.
That is not what a differential-drive car on a single line does, and it flattered
every measurement in the project -- by about half a second per turn, on a chase
that turns constantly.

The vehicle layer below now charges for it. None of it is a decision and none of
it is in rules.py: the policy says "right", and this says what "right" costs.
"""

import math
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if __package__ in (None, ""):
    sys.path.insert(0, _ROOT)
if os.path.join(_ROOT, "robot") not in sys.path:
    sys.path.insert(0, os.path.join(_ROOT, "robot"))

import random                     # noqa: E402

import rules                      # noqa: E402  -- robot/rules.py, the shipped logic
from sim import config            # noqa: E402

N_AGENTS = rules.N_ROBOTS
COPS = (rules.ID_COP_1, rules.ID_COP_2)
ROBBERS = (rules.ID_ROB_1, rules.ID_ROB_2)

PHASE_NAMES = ("SETUP", "PATROL", "PURSUIT", "DONE")

# --------------------------------------------------------------------------------
# MANOEUVRES -- what the vehicle is doing that is not "driving along a road".
#
# Recorded per agent and written into every frame, because a renderer that draws a
# car facing along its road at all times cannot show a pivot, and a pivot is the
# single most visible thing a line-following robot does.
# --------------------------------------------------------------------------------

MAN_NONE = 0        # driving
MAN_PIVOT = 1       # halted at a junction, swinging onto the new road
MAN_BANK = 2        # coming off the bank building and onto the line

#: rules.BIG is the no-such-thing sentinel; anything at or above it means
#: "there is no corpse down this road".
BIG_ROOM = rules.BIG

#: Signed yaw a turn code costs, degrees, counter-clockwise positive. Exact rather
#: than approximate: mat.TRANSITION is built from an orthogonal bearing table, so a
#: LEFT really is a quarter turn and nothing here has to sample the geometry.
#:
#: A U-turn is -180 and not +180 because drive.do_uturn drives the left wheel
#: forward and the right wheel back, which swings the nose clockwise. The renderer
#: reads the sign, so getting it wrong would spin the sprite the wrong way round.
TURN_DEG = [0.0] * 4
TURN_DEG[rules.TURN_LEFT] = 90.0
TURN_DEG[rules.TURN_STRAIGHT] = 0.0
TURN_DEG[rules.TURN_RIGHT] = -90.0
TURN_DEG[rules.TURN_UTURN] = -180.0


class Demo(object):
    """One full run of the show, from placement to both robbers caught."""

    def __init__(self, seed=0, jitter=True):
        self.rng = random.Random(seed)
        self.jitter = jitter
        self.reset()

    # ----------------------------------------------------------------- setup

    def reset(self):
        self.t = 0.0
        self.decision = 0
        # ONE phase for everyone. The old scripted timeline legitimately had
        # the two teams in different phases (cops INBOUND while robbers held);
        # the two-mode show does not, and the robbers' independence lives in
        # the breakout DECISION rather than in a phase split.
        self.phase = rules.PHASE_PATROL
        self.target = -1
        # Per-cop patrol-plan state lives in the rules module (the robots keep
        # it across their whole boot); a fresh episode is a fresh boot.
        rules.patrol_plan_reset()

        self.de = [0] * N_AGENTS
        self.s = [0.0] * N_AGENTS          # inches travelled from the tail node
        self.v = [0.0] * N_AGENTS
        self.target_v = [0.0] * N_AGENTS
        self.active = [True] * N_AGENTS
        self.pending_turn = [rules.TURN_STRAIGHT] * N_AGENTS
        self.blocked_since = [-1] * N_AGENTS
        self.corpse_hold = [False] * N_AGENTS   # stopped by a closed road
        # World model of the current decision, cached for the substep loop.
        # Filled by _decide before any physics runs; empty until then.
        self._w_de = [0] * N_AGENTS
        self._w_frac = [0.0] * N_AGENTS
        self._w_dead = [0] * N_AGENTS
        self.last_heard = [0] * N_AGENTS
        self.uturns = [0] * N_AGENTS
        self.avoid_edge = [-1] * N_AGENTS      # road this robot is currently routing around
        self.avoid_until = [0] * N_AGENTS      # decision at which that bar expires

        # Manoeuvre state: what the vehicle is physically doing that is not driving
        # forward. While man_left is positive the robot is stationary and committed
        # -- no policy decision can shorten it, because on the mat nothing can.
        self.man = [MAN_NONE] * N_AGENTS
        self.man_left = [0.0] * N_AGENTS       # seconds still to run
        self.man_total = [0.0] * N_AGENTS      # seconds it started with
        self.man_deg = [0.0] * N_AGENTS        # signed yaw this pivot sweeps
        self.pivots = [0] * N_AGENTS           # completed turns, for the measurement
        self.pivot_s = [0.0] * N_AGENTS        # seconds spent standing still turning

        # Timeline bookkeeping.
        self.stop_since = [-1] * N_AGENTS      # decision this robot STOPPED at a sign line
        self.wait_tok = [0] * N_AGENTS         # the token each robot is broadcasting
        self.sign_lockout_until = [0] * N_AGENTS  # decision the sign lockout expires
        self.clear_streak = [0] * N_AGENTS     # armed robbers: consecutive clear reads
        self.t_pursuit = None                  # when the operator pressed the button
        self.t_alarm = None                    # when the robbers actually broke out

        # Robbers start ON THE BUILDING, not on the road. This is not a detail:
        # the bank sits against the E->S arc, and two robots parked on a
        # single-lane line-follow track are a wall. Modelled the first way
        # round, the cops ran into them during the patrol lap and U-turned,
        # which is exactly what would have happened on the mat. Off-track
        # robbers block nobody, cannot be targeted, and cannot be captured;
        # they pull onto the line when the base station calls PURSUIT.
        self.on_track = [True] * N_AGENTS
        self.released = [True] * N_AGENTS
        for r in ROBBERS:
            self.on_track[r] = False
            self.released[r] = False
            # Parked INSIDE the building, at the start of the manoeuvre that will
            # bring them out onto the line. Modelled as a held manoeuvre rather than
            # as a separate "parked" state so the renderer has one thing to draw: a
            # bank exit frozen at zero progress IS a robber sitting in the bank.
            self.man[r] = MAN_BANK
            self.man_total[r] = config.BANK_EXIT_S
            self.man_left[r] = config.BANK_EXIT_S

        # Cops on their marked start junctions, facing along the outer loop.
        self.de[rules.ID_COP_1] = rules.COP_1_START_DE
        self.de[rules.ID_COP_2] = rules.COP_2_START_DE
        # A lap is "back on the road you started on". The base can see this from
        # the broadcasts without counting anything the robot has to remember.
        self.start_de = list(self.de)

        # Both robbers wait at the bank, one body-length apart -- two robots
        # cannot occupy one spot on a real mat, and a perfectly symmetric start
        # would hide any tie-breaking bug in the scatter rule.
        bank_s = rules.BANK_FRAC * rules.DE_LEN[rules.BANK_DE]
        gap = config.COLLISION_DIST
        if self.jitter:
            # Everything on this mat is placed by hand on the day, so nothing
            # starts exactly on its mark. A rehearsal that only ever begins from
            # perfect positions is not evidence about the real thing.
            #
            # The ROBBERS matter more than they look. The timeline is
            # event-driven and resynchronises: patrol ends when both cops have
            # lapped, inbound when both are back on the loop, so by the time
            # anything is being chased the cops' start error has been absorbed
            # and every run is nearly identical. Where the robbers were parked is
            # the one initial condition that survives to the chase, because it is
            # where the chase starts from.
            bank_s += self.rng.uniform(-config.BANK_PLACE_IN, config.BANK_PLACE_IN)
            gap += self.rng.uniform(0.0, config.BANK_PLACE_IN)
        L_bank = rules.DE_LEN[rules.BANK_DE]
        bank_s = min(L_bank - gap, max(gap, bank_s))
        self.de[rules.ID_ROB_1] = rules.BANK_DE
        self.de[rules.ID_ROB_2] = rules.BANK_DE
        self.s[rules.ID_ROB_1] = bank_s
        self.s[rules.ID_ROB_2] = max(0.0, bank_s - gap)

        if self.jitter:
            for c in COPS:
                L = rules.DE_LEN[self.de[c]]
                self.s[c] = self.rng.uniform(0.0, 0.15 * L)

        # When the operator presses. Not a rule the robots run -- a stand-in for
        # a human, which is why it is scattered rather than fixed. Deliberately
        # no judgement about the cops: the robbers self-gate.
        self.press_at = config.PRESS_AFTER_S
        if self.jitter and config.PRESS_JITTER_S > 0.0:
            self.press_at += self.rng.uniform(-config.PRESS_JITTER_S,
                                              config.PRESS_JITTER_S)

        self.captures = []                 # (robot_id, time) in order
        self.hold_count = [0] * N_AGENTS   # consecutive decisions inside radius
        self.frames = []
        return self

    # ------------------------------------------------------- world model view

    def frac(self, i):
        L = rules.DE_LEN[self.de[i]]
        if L <= 0.0:
            return 0.0
        return min(1.0, max(0.0, self.s[i] / L))

    def world(self):
        """The four parallel lists every rules.py entry point consumes.

        w_ok folds together "still in play" and "heard from recently". On the
        mat those are different failures with the same consequence: a unit you
        cannot hear is a unit you must not plan around.

        w_dead is separate BECAUSE of that folding. A captured robber is not in
        play, so its w_ok is 0 -- indistinguishable from a robot that has browned
        out -- and every decision function was blind to the fact that there is a
        wreck lying in one of the roads. A corpse never moves, so no staleness
        applies to it: once the base has said a robber is out, where it is stays
        true for the rest of the demo.
        """
        w_de, w_frac, w_ok, w_dead = [], [], [], []
        for i in range(N_AGENTS):
            w_de.append(self.de[i])
            w_frac.append(self.frac(i))
            fresh = (self.decision - self.last_heard[i]) <= config.STALE_DECISIONS
            ok = self.active[i] and fresh and self.on_track[i]
            w_ok.append(1 if ok else 0)
            dead = (i in ROBBERS) and (not self.active[i]) and self.on_track[i]
            w_dead.append(1 if dead else 0)
        return w_de, w_frac, w_ok, w_dead

    # -------------------------------------------------------------- decisions

    def _decide(self):
        w_de, w_frac, w_ok, w_dead = self.world()
        self.target = rules.choose_target(w_de, w_frac, w_ok)

        for i in range(N_AGENTS):
            if not self.active[i]:
                self.target_v[i] = 0.0
                continue

            # A robot nose-to-nose with something for too long stops waiting for
            # it to move. Without this a cop parks against a captured robber and
            # the second chase never happens -- the one failure mode that most
            # threatens the live demo.
            if self.blocked_since[i] >= 0:
                stuck = self.decision - self.blocked_since[i]
                if stuck >= config.BLOCKED_UTURN_DECISIONS:
                    # Remember WHICH road defeated us before turning round. A
                    # U-turn on its own just sends the robot back down the same
                    # lane into the same obstacle; measured at 76 U-turns per
                    # run and a hung second chase. Barring the road for a few
                    # seconds is what turns a retreat into a reroute.
                    self.avoid_edge[i] = rules.DE_EDGE[self.de[i]]
                    self.avoid_until[i] = self.decision + config.REROUTE_HOLD_DECISIONS
                    self._uturn(i)
                    self.blocked_since[i] = -1
                    # Deliberately NO `continue`. A U-turn made at the very start
                    # of a road lands the robot back on the junction it just left,
                    # so it needs a real turn decision this instant. Falling
                    # through with a refreshed view is what gives it one; leaving
                    # it on the placeholder STRAIGHT sent it through the junction
                    # on an arbitrary road and straight back into the jam.
                    w_de[i] = self.de[i]
                    w_frac[i] = self.frac(i)

            if self.decision >= self.avoid_until[i]:
                self.avoid_edge[i] = -1
            # Roads this robot may not enter: the ones a corpse has closed, plus
            # the one it recently gave up on. Built by rules.py so the robot and
            # the simulator cannot disagree about which roads are shut.
            bar = rules.block_bars(w_de, w_frac, w_dead, self.avoid_edge[i])
            # Re-solve junction distances with the closed roads out, so every
            # route this robot considers already knows what is shut.
            rules.set_open_roads(rules.corpse_bars(w_de, w_frac, w_dead))

            if i in ROBBERS and not self.released[i]:
                # ARMED by the button, released by its own judgement. This is a
                # parity mirror of robber_main's waiting loop: same predicate
                # (rules.robber_breakout_clear, about the BANK, so both robbers
                # get one answer), same streak hysteresis, same patience clock,
                # evaluated at the same 5 Hz cadence.
                if self.phase == rules.PHASE_PURSUIT:
                    # Tests (and any future trigger) may set the phase directly
                    # without going through the timeline; a pursuit with no
                    # recorded press is a press happening now.
                    if self.t_pursuit is None:
                        self.t_pursuit = self.t
                    if rules.robber_breakout_clear(w_de, w_frac, w_ok) == 1:
                        self.clear_streak[i] += 1
                    else:
                        self.clear_streak[i] = 0
                    armed_ms = int((self.t - self.t_pursuit) * 1000.0)
                    if rules.robber_breakout(self.clear_streak[i], armed_ms) == 1:
                        self.released[i] = True
                        # Which way it noses onto the line is chosen NOW, at the
                        # start of the exit manoeuvre, not when the manoeuvre
                        # ends: the swing out of the building is the robot
                        # committing to a direction, and the renderer has to know
                        # where the nose is going to end up to draw it getting
                        # there.
                        want = rules.robber_exit_de(i, w_de, w_frac, w_ok)
                        if want != self.de[i]:
                            L = rules.DE_LEN[self.de[i]]
                            self.de[i] = want
                            self.s[i] = min(L, max(0.0, L - self.s[i]))
                        if self.t_alarm is None:
                            self.t_alarm = self.t
                self.pending_turn[i] = rules.TURN_STRAIGHT
                self.target_v[i] = 0.0
                continue

            if i in COPS:
                turn = rules.cop_turn(i, w_de, w_frac, w_ok, w_dead, self.target, self.phase, bar)
                spd = rules.cop_speed(i, w_de, w_frac, w_ok, w_dead, self.target, self.phase)
                # The stop sign, at ANY signed junction, PATROL only. On the mat
                # the HuskyLens confirms the red; here the geometry says the same
                # thing -- an assumed IDEAL detector, deliberately not a noise
                # model, because inventing a false-negative rate would look more
                # rigorous than it is. Parity mirror of cop_main rung 5,
                # including the lockout that stops a sign just crossed from
                # re-arming as the robot pulls away.
                in_lockout = self.decision < self.sign_lockout_until[i]
                at_line = 0
                if self.phase == rules.PHASE_PATROL and not in_lockout:
                    at_line = rules.at_sign_line(w_de[i], w_frac[i])
                if at_line == 0:
                    self.stop_since[i] = -1
                    self.wait_tok[i] = 0
                elif self.stop_since[i] < 0:
                    # Start the clock when the cop has actually STOPPED, not when
                    # it first crosses the line still doing 7 in/s. Otherwise
                    # most of the "one second stop" is spent braking through it,
                    # which is not a stop and does not look like one.
                    if self.v[i] < config.BLOCKED_SPEED_IN_S:
                        self.stop_since[i] = self.decision
                held_ms = 0
                if self.stop_since[i] >= 0:
                    held_ms = int((self.decision - self.stop_since[i])
                                  * config.TAU * 1000.0)
                    self.wait_tok[i] = rules.wait_token(held_ms)
                if at_line == 1:
                    # Everyone else's token is what they broadcast LAST decision
                    # -- exactly the one-packet lag the real radio has.
                    if rules.right_of_way_hold(i, w_de, w_frac, w_ok,
                                               self.wait_tok, held_ms) == 1:
                        spd = rules.SPD_STOP
                    else:
                        self.sign_lockout_until[i] = (
                            self.decision + self._lockout_decisions())
                        self.stop_since[i] = -1
                        self.wait_tok[i] = 0
                # Approach shaping: FAST -> CRUISE -> SLOW into a signed
                # junction, so the stop at the line is a stop and not a skid.
                if self.phase == rules.PHASE_PATROL and not in_lockout:
                    sdist = rules.BIG
                    if rules.SIGN_AT_NODE[rules.DE_HEAD[w_de[i]]] == 1:
                        sdist = rules.dist_to_next_node(w_de[i], w_frac[i])
                    cap = rules.sign_speed_cap(self.phase, sdist)
                    if cap != -1 and rules.SPEEDS[cap] < rules.SPEEDS[spd]:
                        spd = cap
            else:
                turn = rules.robber_turn(i, w_de, w_frac, w_ok, w_dead, self.phase, bar)
                spd = rules.robber_speed(i, w_de, w_frac, w_ok, w_dead, self.phase)

            # A closed road stops a robot without anything ever touching it --
            # it halts a clear CORPSE_CLEAR_IN short of the wreck, which is well
            # outside the collision layer. Nothing would then arm the reroute and
            # it would sit there for the rest of the demo, which is exactly what
            # it did. Being held up by a road closure IS being blocked, so say so.
            self._w_de, self._w_frac, self._w_dead = w_de, w_frac, w_dead
            self.corpse_hold[i] = (rules.corpse_speed(w_de[i], w_frac[i], w_de,
                                                      w_frac, w_dead)
                                   == rules.SPD_STOP)
            if self.corpse_hold[i] and self.blocked_since[i] < 0:
                self.blocked_since[i] = self.decision

            self.pending_turn[i] = turn
            self.target_v[i] = rules.SPEEDS[spd]

    def _lockout_decisions(self):
        """The robot counts its sign lockout in milliseconds; the sim counts
        decisions. Same constant, rounded to the decision grid."""
        return int(round(config.STOP_SIGN_LOCKOUT_MS * config.DECISION_HZ / 1000.0))

    def _uturn(self, i):
        """Reverse in place. On the mat this is a pivot turn: the robot ends up
        at the same physical point facing the other way, which is exactly what
        swapping the directed edge and mirroring s does here.

        It also takes a full second, which it did not used to. A U-turn is the
        most expensive thing either team ever does -- 180 degrees at
        PIVOT_RATE_DPS on top of the settle -- and a free one made rerouting
        round a captured robber look cheaper than it is.
        """
        L = rules.DE_LEN[self.de[i]]
        self.de[i] = rules.DE_REVERSE[self.de[i]]
        self.s[i] = min(L, max(0.0, L - self.s[i]))
        self.pending_turn[i] = rules.TURN_STRAIGHT
        self.uturns[i] += 1
        self._begin_pivot(i, TURN_DEG[rules.TURN_UTURN])

    # ---------------------------------------------------------------- physics

    # -------------------------------------------------------------- manoeuvres

    def _begin_pivot(self, i, deg):
        """Commit to swinging the nose `deg` degrees, standing still.

        Nothing can interrupt this. That is the point: on the mat a robot that
        has begun a pivot is going to finish it, and a simulator in which the
        policy can change its mind halfway through a turn is measuring a vehicle
        nobody built.

        A STRAIGHT crossing (deg == 0) is NOT free: drive.py halts and settles
        JUNCTION_BRAKE_MS at every crossing, straight ones included, and
        NOMINAL_LAP_S has always billed for it. This used to return early and
        charge nothing, so the sim's laps ran ~0.5 s/lap faster than the model
        the config describes -- the settle is now paid here too, held at zero
        yaw so the renderer keeps the heading still.
        """
        self.v[i] = 0.0
        self.man[i] = MAN_PIVOT
        self.man_deg[i] = deg
        # Settle first, then swing. drive.py pauses for exactly these two, in
        # this order, which is why the renderer can hold the heading still for
        # the settle and only rotate for the second part.
        self.man_total[i] = (config.JUNCTION_BRAKE_S
                             + abs(deg) * config.PIVOT_S_PER_DEG)
        self.man_left[i] = self.man_total[i]
        if deg != 0.0:
            self.pivots[i] += 1
            self.pivot_s[i] += self.man_total[i]

    def _bank_spot_is_clear(self, i):
        """Is the piece of line this robber is about to join actually free?

        A robber joins the road at a known spot, and it arrives there all at
        once -- one substep it is on the building, the next it is on the tape. If
        a car happens to be sitting on that spot, the two are fully coincident
        with no approach to detect beforehand: measured, two bodies 0.14 in
        apart. Nobody pulls out of a car park into the side of a passing car, so
        it waits with its nose out until the road is clear.

        LIVE traffic only. A captured robber lying on the join spot is never
        going to move, and waiting for it parked robber 1 at the kerb for the
        remaining 124 s of an episode after robber 2 died at the bank. The
        real robot has no kerb logic at all -- it drives out, reads the wreck
        as a blocked lane and reroutes -- so the sim joining against a corpse
        (the contact layer separates them, then the blocked-lane U-turn fires)
        is the closer model, not the looser one.
        """
        for j in range(N_AGENTS):
            if j == i or not self.on_track[j] or not self.active[j]:
                continue
            if self._body_gap(i, j) < config.COLLISION_DIST:
                return False
        return True

    def _end_manoeuvre(self, i):
        if self.man[i] == MAN_BANK:
            if not self._bank_spot_is_clear(i):
                # Hold at the kerb. One more decision's worth of manoeuvre, so it
                # is re-checked next substep rather than spinning here.
                self.man_left[i] = config.DT
                return
            # Now on the white line: an obstacle, a target, and capturable. All
            # three start at the same instant, which is the one the audience can
            # see the car reach the road.
            self.on_track[i] = True
        self.man[i] = MAN_NONE
        self.man_left[i] = 0.0
        self.man_deg[i] = 0.0

    def man_progress(self, i):
        """How far through the moving part of the manoeuvre, 0..1.

        For a pivot the settle is deliberately excluded: during it the robot is
        stopped but has not started turning, and a renderer that rotated through
        the settle would show the nose swinging before the wheels do.
        """
        if self.man[i] == MAN_NONE:
            return 1.0
        total = self.man_total[i]
        if total <= 0.0:
            return 1.0
        done = total - self.man_left[i]
        if self.man[i] == MAN_PIVOT:
            spin = total - config.JUNCTION_BRAKE_S
            if spin <= 0.0:
                return 1.0
            done = done - config.JUNCTION_BRAKE_S
            total = spin
        if done <= 0.0:
            return 0.0
        if done >= total:
            return 1.0
        return done / total

    def _approach_cap(self, i, L):
        """The fastest this vehicle can actually be going right here.

        Whatever speed the policy asked for, two physical limits apply near a
        junction and neither is negotiable:

          * BAND_LEAD_IN out, the blue band is under the sensor bar. Reading a
            crossing at cruise with five thresholded sensors is not something
            this robot can do, so it drops to SLOW. Straight-through crossings
            pay only this, and roll on through.
          * if the turn it has chosen needs a pivot, it has to be STOPPED at the
            node. sqrt(2*a*d) is the fastest it can still be doing at distance d
            and come to rest in time.

        Both live here rather than in rules.py on purpose. Neither is a choice:
        the policy has already chosen the turn, and this is the vehicle telling
        it what that choice costs.
        """
        tv = self.target_v[i]

        # Come to rest a clear CORPSE_CLEAR_IN short of a wreck rather than
        # arriving at that distance still doing 9 in/s and overrunning it. Same
        # kinematic cap as the junction below: sqrt(2*a*d) is the fastest you can
        # still be going at distance d and stop in time.
        room = rules.corpse_gap_ahead(self.de[i], self.frac(i), self._w_de,
                                      self._w_frac, self._w_dead)
        if room < BIG_ROOM:
            room = room - config.CORPSE_CLEAR_IN
            if room <= 0.0:
                return 0.0
            cap = math.sqrt(2.0 * config.A_MAX * room)
            if tv > cap:
                tv = cap

        d = L - self.s[i]
        if d > config.BAND_LEAD_IN:
            return tv
        if tv > config.V_SLOW:
            tv = config.V_SLOW
        if self.pending_turn[i] == rules.TURN_STRAIGHT:
            return tv
        if d <= 0.0:
            return 0.0
        cap = math.sqrt(2.0 * config.A_MAX * d)
        if tv > cap:
            tv = cap
        return tv

    # ---------------------------------------------------------------- physics

    def _integrate(self):
        """SUBSTEP_SOURCE: this loop must stay identical to
        dynamics.step_scalar -- clamp dv, apply it to v, then advance s with the
        UPDATED v. Inlined rather than called, for speed.

        The manoeuvre branch above it is new and is NOT part of that contract:
        dynamics.step_scalar models a vehicle driving along a road, and a robot
        pivoting at a junction is not driving along anything.
        """
        dt = config.DT
        max_dv = config.A_MAX * dt
        for _ in range(config.SUBSTEPS):
            for i in range(N_AGENTS):
                if not self.active[i]:
                    continue

                if self.man_left[i] > 0.0:
                    self.v[i] = 0.0
                    # A robber in the bank is at the start of its exit manoeuvre
                    # and stays there until the alarm. Everything else counts
                    # down.
                    if self.man[i] == MAN_BANK and not self.released[i]:
                        continue
                    self.man_left[i] -= dt
                    if self.man_left[i] <= 0.0:
                        self._end_manoeuvre(i)
                    continue

                L = rules.DE_LEN[self.de[i]]
                dv = self._approach_cap(i, L) - self.v[i]
                if dv > max_dv:
                    dv = max_dv
                elif dv < -max_dv:
                    dv = -max_dv
                self.v[i] = self.v[i] + dv
                self.s[i] = self.s[i] + self.v[i] * dt

                if self.s[i] >= L:
                    self._cross(i, L)

            # Every substep, not every fourth. Checking contacts less often than
            # movement was the original corpse pass-through: a stopped robot
            # re-accelerated in the gap and crept through the obstacle a
            # fraction of an inch at a time.
            self._resolve_contacts()

    def _cross(self, i, L):
        turn = self.pending_turn[i]
        out = rules.turn_result(self.de[i], turn)
        if out == -1:
            # Whatever it actually ends up doing is what it pays for, so the
            # fallback turn has to be captured here and not just its result --
            # a policy asking for a road that does not exist and being given a
            # right-hander instead still has to swing 90 degrees.
            turn = rules.first_legal_turn(self.de[i])
            out = rules.turn_result(self.de[i], turn)
        overshoot = self.s[i] - L
        self.de[i] = out
        # Carry the overshoot onto the new road instead of dropping it, or every
        # junction would quietly steal a fraction of an inch and the lap times
        # this whole rebuild is supposed to make honest would come out short.
        self.s[i] = min(overshoot, rules.DE_LEN[out] * 0.5)
        self.blocked_since[i] = -1
        self.stop_since[i] = -1

        self._begin_pivot(i, TURN_DEG[turn])

    def _resolve_contacts(self):
        """Two bodies cannot occupy the same stretch of road.

        Separation is the GEODESIC -- distance along the roads, the same metric
        the capture rule uses -- and not "are they on the same edge".

        Same-edge-only was the bug behind two robots drawn sitting inside one
        another. Nothing was checked between robots on different roads, so a pair
        meeting AT a junction, a few inches apart on two roads that touch, were
        invisible to each other and drove straight through. Measured over the
        exported runs, the closest two robots ever came was 0.00 in: exactly
        coincident. The geodesic reduces to the old test when they share a road
        and gives the right answer through a node when they do not.
        """
        touching = [False] * N_AGENTS
        for a in range(N_AGENTS):
            if not self.on_track[a]:
                continue
            for b in range(a + 1, N_AGENTS):
                if not self.on_track[b]:
                    continue
                gap = self._body_gap(a, b)
                if gap >= config.COLLISION_DIST:
                    continue
                touching[a] = True
                touching[b] = True

                # Whoever is closing gives way. If neither is moving faster, the
                # higher id yields, so the outcome never depends on loop order.
                if not self.active[a] and not self.active[b]:
                    continue
                if not self.active[a]:
                    yielder, other = b, a
                elif not self.active[b]:
                    yielder, other = a, b
                elif self.v[a] >= self.v[b]:
                    yielder, other = a, b
                else:
                    yielder, other = b, a
                self._push_back(yielder, gap, other)

                # BOTH of them, not just whichever one gave way this substep.
                # The robot main loops arm blocked_since_ms whenever the
                # ultrasonic reads close and the wheels are not turning; they do
                # not know or care who is technically yielding, and neither
                # should this.
                #
                # Arming only the yielder left a cop and a robber pinned nose to
                # nose at a junction for 140 s: the two of them swapped the role
                # every substep as their speeds crossed, so neither was ever the
                # yielder for two decisions running and neither timer ever
                # reached the U-turn. Stopped and touching IS blocked.
                for who in (a, b):
                    if not self.active[who]:
                        continue
                    if self.v[who] >= config.BLOCKED_SPEED_IN_S:
                        continue
                    if self.blocked_since[who] < 0:
                        self.blocked_since[who] = self.decision

        # A robot with nothing against it is not blocked, whatever it was a
        # moment ago. The robot main loops clear blocked_since_ms on every pass
        # where the ultrasonic is not reading close, and this has to match them:
        # left latched until the next junction, a single substep of contact --
        # queueing behind a partner that then drove off -- armed a U-turn that
        # fired two seconds later with nothing in the way at all.
        for i in range(N_AGENTS):
            if touching[i]:
                continue
            # ...unless a closed road is what is holding it up, which is a
            # blockage with nothing touching it. Read from the flag _decide set,
            # not recomputed: this runs every substep and the world model does
            # not change inside a decision.
            if self.corpse_hold[i]:
                continue
            self.blocked_since[i] = -1

    def _body_gap(self, a, b):
        """Straight-line distance between two bodies, from topology alone.

        NOT the geodesic. Distance along the road is the right measure for the
        capture rule -- that is about reachability -- but it is the wrong one for
        two physical objects, and the difference shows up exactly where the roads
        bend. Two robots on the two arms of a right-angled junction, 2.7 in from
        the corner each, are 5.3 in apart along the road and 3.8 in apart in the
        plane. Their bodies are 4.7 in long, so they overlap on screen while the
        physics says they are comfortably clear. That is the picture Anish sent.

        No coordinates are needed to fix it: the roads on this mat meet at right
        angles, so for a pair on two roads sharing a junction the straight line is
        the hypotenuse of their two distances to it. Exact for the spokes and the
        straight sections, and conservative on the curved corners, which is the
        direction to be wrong in.
        """
        de_a, de_b = self.de[a], self.de[b]
        fa, fb = self.frac(a), self.frac(b)
        if rules.DE_EDGE[de_a] == rules.DE_EDGE[de_b]:
            return abs(rules.edge_coord(de_a, fa) - rules.edge_coord(de_b, fb))
        # Nearest junction the two of them share, if any.
        best = None
        for na in (rules.DE_TAIL[de_a], rules.DE_HEAD[de_a]):
            for nb in (rules.DE_TAIL[de_b], rules.DE_HEAD[de_b]):
                if na != nb:
                    continue
                da = fa * rules.DE_LEN[de_a]
                if na == rules.DE_HEAD[de_a]:
                    da = rules.DE_LEN[de_a] - da
                db = fb * rules.DE_LEN[de_b]
                if nb == rules.DE_HEAD[de_b]:
                    db = rules.DE_LEN[de_b] - db
                h = math.sqrt(da * da + db * db)
                if best is None or h < best:
                    best = h
        if best is not None:
            return best
        return rules.geodesic(de_a, fa, de_b, fb)

    def _away_is_forward(self, i, other):
        """Does driving forward take `i` further from `other`?

        Answered by sampling the geodesic either side of where it is, rather than
        by comparing coordinates, because the two may be on different roads and
        there is then no shared axis to compare on. One probe each way settles it
        for every case at once -- same road, adjacent roads, through the hub.
        """
        f = self.frac(i)
        eps = 0.02
        lo = max(0.0, f - eps)
        hi = min(1.0, f + eps)
        d_lo = rules.geodesic(self.de[i], lo, self.de[other], self.frac(other))
        d_hi = rules.geodesic(self.de[i], hi, self.de[other], self.frac(other))
        return d_hi >= d_lo

    def _push_back(self, i, gap, other):
        """Separate `i` from `other`: move it AWAY, along the road, until clear.

        Away is decided by which way actually increases the distance between the
        two bodies, not by which way `i` happens to be facing. That distinction
        is the whole function, and getting it wrong produced the worst-looking
        bug in the project.

        This used to reduce s -- "backwards along my own direction of travel" --
        on the reasoning that backwards is monotone and therefore cannot push a
        robot through the thing it just hit. It is monotone in s, and s is
        direction-relative, so it is not monotone in space. While the obstacle is
        AHEAD the two agree. The moment a robot U-turns, the obstacle is behind
        it, and "backwards" now points straight at it.

        What that produced, measured, on a cop stopped against a captured
        robber: the cop waits BLOCKED_UTURN_S, turns round, and is immediately
        shoved toward the corpse. Each shove closes the gap, every smaller gap
        makes the next correction larger, and it accelerates through the body and
        out the far side -- ten inches in one decision, with its speed pinned at
        zero the whole time. It then sits blocked on that side, U-turns again,
        and is shoved back through. A four-second cycle, forever, with the cop
        flicking between the two sides of the corpse.
        """
        if not self.active[i]:
            return

        away_forward = self._away_is_forward(i, other)

        # Already leaving under its own power: it is driving away and the gap is
        # opening on its own. Nothing to resolve, and resolving it anyway means
        # the thing behind is SHOVING it -- which a captured robber, sitting dead
        # in the road, cannot do. That shunt was small, a tenth of an inch at a
        # time, but it let a robot cover more ground in a decision than its own
        # top speed allows, which is the one thing this layer must never do.
        if away_forward and self.v[i] > 0.0:
            return

        need = config.COLLISION_DIST - gap
        # Separating is still moving, so it obeys the same speed limit as
        # driving. A deep overlap appears in one substep whenever a robot crosses
        # ONTO a road that already has somebody sitting near the junction -- there
        # is no contact to detect until the instant it arrives, and then there is
        # four inches of it. Resolved in full immediately, that is a body jumping
        # most of its own length in a single frame, which is the same visible
        # glitch as the pass-through even though the direction is now right.
        limit = config.V_FAST * config.DT
        if need > limit:
            need = limit

        L = rules.DE_LEN[self.de[i]]
        if away_forward:
            self.s[i] = min(L, self.s[i] + need)
        else:
            self.s[i] = max(0.0, self.s[i] - need)
        self.v[i] = 0.0

    # ---------------------------------------------------------------- capture

    def _check_captures(self):
        """Both cops inside the radius, held for CAPTURE_HOLD_S.

        The hold is the debounce that makes this survivable on hardware: the
        base station sees positions over an unacknowledged radio link, and one
        corrupted packet must not be able to end a robber's run.
        """
        # Nobody is arrested during the show's quiet half. The base only
        # arbitrates captures once the pursuit has been called, so a robber
        # near a patrol car before the alarm is a near miss, not an arrest.
        if self.phase != rules.PHASE_PURSUIT:
            for r in ROBBERS:
                self.hold_count[r] = 0
            return []

        w_de, w_frac, w_ok, w_dead = self.world()
        newly = []
        for r in ROBBERS:
            if not self.active[r]:
                continue
            if rules.capture_test(w_de, w_frac, w_ok, r) == 1:
                self.hold_count[r] += 1
            else:
                self.hold_count[r] = 0
            if self.hold_count[r] >= config.CAPTURE_HOLD_DECISIONS:
                self.active[r] = False
                self.v[r] = 0.0
                self.target_v[r] = 0.0
                self.captures.append((r, self.t))
                newly.append(r)
        return newly

    # -------------------------------------------------------------------- run

    def _advance_timeline(self):
        """PATROL until the button, then PURSUIT. That is the whole timeline.

        The press is a plain time, scattered run to run because a person does
        not press at the same instant twice. There is deliberately NO judgement
        here about where the cops are: the old simulated operator waited for
        the patrol to be clear of the bank, which quietly guaranteed the
        robbers a good start the mat could not guarantee. Now the press can
        land at the worst possible moment and the measurement still has to come
        out right -- because the robbers' own breakout gate is what keeps them
        alive, and that gate is the thing being validated.
        """
        if self.phase == rules.PHASE_PATROL:
            if self.t >= self.press_at:
                self.phase = rules.PHASE_PURSUIT
                self.t_pursuit = self.t
            return

    def step(self):
        self._advance_timeline()

        for i in range(N_AGENTS):
            if self.active[i]:
                self.last_heard[i] = self.decision

        self._decide()
        self._integrate()
        self._check_captures()

        self.decision += 1
        # Derived, never accumulated. `self.t += TAU` drifts: after 100 steps at
        # TAU=0.2 the sum lands on 19.999999999999996, so a phase boundary at
        # 20.0 was missed and fired a tick late. Everything this rebuild claims
        # about real-time lap timing rests on this clock being exact.
        self.t = self.decision * config.TAU
        return self.done()

    def done(self):
        if not any(self.active[r] for r in ROBBERS):
            return True
        return self.t >= config.EPISODE_MAX_S

    def run(self, record=False):
        if record:
            self.record_frame()
        while not self.done():
            self.step()
            if record:
                self.record_frame()

        caught = [r for r in ROBBERS if not self.active[r]]
        return {
            "caught": len(caught),
            "both": len(caught) == len(ROBBERS),
            "t_end": self.t,
            "captures": list(self.captures),
            "t_first": self.captures[0][1] if self.captures else None,
            "t_second": self.captures[1][1] if len(self.captures) > 1 else None,
            "uturns": sum(self.uturns),
            "t_pursuit": self.t_pursuit,   # the button press
            "t_alarm": self.t_alarm,       # the robbers actually leaving
            "pivots": sum(self.pivots),
            "pivot_s": sum(self.pivot_s),
        }

    # ------------------------------------------------------------- rendering

    def in_range_mask(self):
        """Per agent, a bitmask over the OPPOSING team of who is currently inside
        CAPTURE_RADIUS_IN -- by the same geodesic the capture test uses.

        Recorded so a renderer can show the capture rule being satisfied instead
        of asserting it in a caption. It has to be the geodesic and not a
        straight line: the radius is 18 in on a mat 37 in across, so a Euclidean
        circle drawn round a cop covers ground that has no road on it at all and
        would claim a reach the rule does not give.

        Costs a handful of table lookups and is only ever called from
        record_frame, so it is off the measurement path entirely.
        """
        w_de, w_frac, w_ok, w_dead = self.world()
        mask = [0] * N_AGENTS
        for ci in range(len(COPS)):
            c = COPS[ci]
            if not w_ok[c]:
                continue
            for ri in range(len(ROBBERS)):
                r = ROBBERS[ri]
                if not w_ok[r]:
                    continue
                if rules.geodesic(w_de[c], w_frac[c], w_de[r], w_frac[r]) <= \
                        rules.CAPTURE_RADIUS_IN:
                    mask[c] |= 1 << ri
                    mask[r] |= 1 << ci
        return mask

    def record_frame(self):
        """Topology only -- (de, frac), plus what the vehicle is doing with its
        nose. Converting to x/y is the renderer's job, so nothing in the physics
        path has to import matplotlib.

        `man` / `man_p` / `man_deg` are the whole of what a renderer needs to
        draw a turn. Position and heading were previously both read straight off
        (de, frac), which forces the car to face along its road at every instant
        and makes a pivot literally undrawable -- the sprite snapped from one
        bearing to the next between two frames.
        """
        self.frames.append({
            "t": self.t,
            "phase": self.phase,
            "de": list(self.de),
            "frac": [self.frac(i) for i in range(N_AGENTS)],
            "active": list(self.active),
            "on_track": list(self.on_track),
            "in_range": self.in_range_mask(),
            "man": list(self.man),
            "man_p": [self.man_progress(i) for i in range(N_AGENTS)],
            "man_deg": list(self.man_deg),
            "target": self.target,
            "caught": len([r for r in ROBBERS if not self.active[r]]),
        })
