# ============================================================================
# robot/proto.py -- the radio protocol, packed into a single micro:bit number.
#
# MakeCode's radio can send one number, so everything is packed into decimal
# digit fields. Decimal rather than bit shifts purely so a packet is readable
# on the serial monitor when something goes wrong at 9pm the night before.
#
#     T IIIIII                     -- conceptually  T | ID | A | B | C
#     msg = TYPE*10_000_000 + ID*1_000_000 + A*10_000 + B*100 + C
#
#     TYPE  1..9    message type below
#     ID    0..4    who is speaking (robots 0-3, base 4)
#     A     0..99   directed edge, phase, or captured-robot id
#     B     0..99   fraction along that edge, in percent
#     C     0..99   flags; for TYPE_STATE this is wait*10 + active, where
#                   wait is how long I have been stopped at a sign line in
#                   units of WAIT_TOK_MS, capped at 9. Relative durations,
#                   not timestamps -- five micro:bits have five clocks, but
#                   "who has waited longer" needs no shared clock at all.
#
# Widest possible value is 9*10^7 + 4*10^6 + ... < 1.0e8, which fits a 32-bit
# signed int with three orders of magnitude to spare.
#
# Unpacking uses int(m / k), never bare /. In CPython / is float division and
# 1.0 == TYPE_STATE is True but (m / 10000000) % 10 is a float remainder that
# almost never lands exactly on an integer -- the whole radio layer dies
# silently. rules.py carries the same warning for the same reason, and
# test_robot.py round-trips every packer through every unpacker in CPython so
# this cannot quietly regress.
#
# NOTHING IS ACKNOWLEDGED. Every consumer must tolerate loss, which is what the
# staleness timer in each program is for: a robot that stops being heard is
# dropped from the world model rather than left as a ghost at its last position.
# The base re-broadcasts PHASE every second and HALT every second while halted,
# so a lost one-shot costs at most a second, not the show.
# ============================================================================

TYPE_STATE = 1        # robot -> everyone: this is where I am
TYPE_PHASE = 2        # base  -> everyone: the show has moved on
TYPE_CAPTURED = 3     # base  -> everyone: robber A is out of play
TYPE_ALLSTOP = 4      # base  -> everyone: stop, now, forever (the kill switch)
TYPE_HELLO = 5        # robot -> base: I am placed and ready
TYPE_HALT = 6         # base  -> everyone: freeze where you are (resumable)
TYPE_RESUME = 7       # base  -> everyone: carry on from where you froze
TYPE_WAIT = 8         # cop -> everyone: fixed mission-relative stop arrival


def pack(mtype: number, rid: number, a: number, b: number, c: number):
    return mtype * 10000000 + rid * 1000000 + a * 10000 + b * 100 + c


def msg_type(m: number):
    return int(m / 10000000) % 10


def msg_id(m: number):
    return int(m / 1000000) % 10


def msg_a(m: number):
    return int(m / 10000) % 100


def msg_b(m: number):
    return int(m / 100) % 100


def msg_c(m: number):
    return m % 100


def msg_active(m: number):
    """TYPE_STATE only: 1 while the sender is in play and on the road."""
    return msg_c(m) % 10


def msg_wait(m: number):
    """TYPE_STATE only: how long the sender has been stopped at a sign line,
    in WAIT_TOK_MS units, capped at 9. Zero means not waiting at a line."""
    return int(msg_c(m) / 10) % 10


def pack_state(rid: number, de: number, frac: number, active: number, wait_tok: number):
    """A robot's own position. frac is 0.0..1.0 and travels as a percent, so
    the wire resolution is one hundredth of a road -- about 0.29 in on an arc,
    far finer than the position estimate itself is accurate.

    wait_tok is min(9, ms stopped at a sign line // WAIT_TOK_MS), computed by
    the sender rounding DOWN so nobody over-claims their place in the queue."""
    pct = int(frac * 99.0)
    if pct < 0:
        pct = 0
    if pct > 99:
        pct = 99
    flag = 0
    if active:
        flag = 1
    tok = wait_tok
    if tok < 0:
        tok = 0
    if tok > 9:
        tok = 9
    return pack(TYPE_STATE, rid, de, pct, tok * 10 + flag)


# TYPE_PHASE used to carry an audience selector in field B, because the old
# scripted timeline legitimately had the cops and robbers in different phases
# (cops INBOUND while robbers still held). The two-mode demo has one shared
# timeline -- robber independence is expressed by the breakout DECISION, not by
# a phase difference -- so the selector was dead logic in an untested dialect
# and it was removed. Field B is reserved (always 0). All five units are
# reflashed together, so there is no wire-compatibility concern.


def pack_phase(phase: number):
    return pack(TYPE_PHASE, ID_BASE, phase, 0, 0)


def pack_captured(robber_id: number):
    return pack(TYPE_CAPTURED, ID_BASE, robber_id, 0, 0)


def pack_allstop():
    return pack(TYPE_ALLSTOP, ID_BASE, 0, 0, 0)


def pack_halt():
    return pack(TYPE_HALT, ID_BASE, 0, 0, 0)


def pack_resume():
    return pack(TYPE_RESUME, ID_BASE, 0, 0, 0)


def pack_hello(rid: number, de: number):
    return pack(TYPE_HELLO, rid, de, 0, 0)


def pack_wait_arrival(rid: number, token: number):
    """Fixed 100 ms arrival tick, up to 27.7 hours after patrol starts."""
    t = token
    if t < 0:
        t = 0
    if t > 999999:
        t = 999999
    a = int(t / 10000) % 100
    b = int(t / 100) % 100
    c = t % 100
    return pack(TYPE_WAIT, rid, a, b, c)


def msg_wait_arrival(m: number):
    return msg_a(m) * 10000 + msg_b(m) * 100 + msg_c(m)
