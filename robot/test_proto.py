"""Round-trip tests for robot/proto.py, in CPython.

proto.py is the one file whose correctness depends on division semantics, and
it runs in two dialects: MakeCode Python on the micro:bit and CPython under the
simulator's nose. Bare / is float division in CPython, so an unpacker written
with / returns floats whose equality tests against the TYPE_* constants fail --
the radio layer dies with no error anywhere. This gate packs every message
through every unpacker and insists the answers are exact integers.

    python3 robot/test_proto.py
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

FAILURES = []


def check(name, ok, detail=""):
    print("  %-56s %s" % (name, "PASS" if ok else "FAIL"))
    if not ok:
        FAILURES.append(name + ("  " + detail if detail else ""))


def fresh_proto():
    """rules.py (for ID_BASE and friends) + proto.py in one flat namespace,
    exactly the shape of the concatenated micro:bit program."""
    ns = {}
    for fname in ("rules.py", "proto.py"):
        with open(os.path.join(HERE, fname)) as fh:
            exec(compile(fh.read(), fname, "exec"), ns)
    return ns


# --------------------------------------------------------------------------
# 1. FIELD EXTRACTION IS EXACT AND INTEGER
# --------------------------------------------------------------------------

def test_unpack_is_integer_and_exact():
    """The bug this file exists for: int(m / k) % n must give back exactly the
    digits that went in, as ints, for every field of every packable message."""
    ns = fresh_proto()
    ok = True
    for mtype in range(1, 9):
        for rid in (0, 1, 2, 3, 4):
            for a in (0, 7, 15, 99):
                for b in (0, 50, 99):
                    for c in (0, 1, 10, 91, 99):
                        m = ns["pack"](mtype, rid, a, b, c)
                        got = (ns["msg_type"](m), ns["msg_id"](m),
                               ns["msg_a"](m), ns["msg_b"](m), ns["msg_c"](m))
                        if got != (mtype, rid, a, b, c):
                            ok = False
                        for v in got:
                            # 1.0 == 1 is True in CPython, so an equality test
                            # alone would hide the float bug. Insist on int.
                            if type(v) is not int:
                                ok = False
    check("every field round-trips as an exact int", ok)


def test_type_equality_against_constants():
    """msg_type(m) == TYPE_STATE must be True by ==, the way every drain_radio
    dispatch actually tests it."""
    ns = fresh_proto()
    m = ns["pack_state"](2, 11, 0.5, 1, 3)
    check("msg_type equality dispatch works",
          ns["msg_type"](m) == ns["TYPE_STATE"]
          and ns["msg_id"](m) == 2)


def test_widest_packet_fits_32_bits():
    ns = fresh_proto()
    widest = ns["pack"](9, 4, 99, 99, 99)
    check("widest packet fits a 32-bit signed int", widest < 2147483647)


# --------------------------------------------------------------------------
# 2. STATE: FRAC, ACTIVE, WAIT TOKEN
# --------------------------------------------------------------------------

def test_state_frac_clamps():
    ns = fresh_proto()
    lo = ns["pack_state"](0, 3, -0.25, 1, 0)
    hi = ns["pack_state"](0, 3, 1.75, 1, 0)
    mid = ns["pack_state"](0, 3, 0.5, 1, 0)
    check("frac clamps to 0..99 percent",
          ns["msg_b"](lo) == 0 and ns["msg_b"](hi) == 99
          and ns["msg_b"](mid) == 49)


def test_state_active_and_wait_share_field_c():
    """C = wait*10 + active. Both must unpack independently, for every
    combination either side can produce."""
    ns = fresh_proto()
    ok = True
    for wait in range(0, 10):
        for active in (0, 1):
            m = ns["pack_state"](1, 5, 0.3, active, wait)
            if ns["msg_active"](m) != active:
                ok = False
            if ns["msg_wait"](m) != wait:
                ok = False
    check("wait token and active flag unpack independently", ok)


def test_wait_token_clamps():
    ns = fresh_proto()
    lo = ns["pack_state"](1, 5, 0.3, 1, -2)
    hi = ns["pack_state"](1, 5, 0.3, 1, 40)
    check("wait token clamps to 0..9",
          ns["msg_wait"](lo) == 0 and ns["msg_wait"](hi) == 9)


# --------------------------------------------------------------------------
# 3. THE BASE'S MESSAGES
# --------------------------------------------------------------------------

def test_base_messages_round_trip():
    ns = fresh_proto()
    phase = ns["pack_phase"](ns["PHASE_PURSUIT"])
    cap = ns["pack_captured"](3)
    stop = ns["pack_allstop"]()
    halt = ns["pack_halt"]()
    res = ns["pack_resume"]()
    hello = ns["pack_hello"](2, 7)
    check("phase/captured/allstop/halt/resume/hello round-trip",
          ns["msg_type"](phase) == ns["TYPE_PHASE"]
          and ns["msg_a"](phase) == ns["PHASE_PURSUIT"]
          and ns["msg_id"](phase) == ns["ID_BASE"]
          and ns["msg_type"](cap) == ns["TYPE_CAPTURED"]
          and ns["msg_a"](cap) == 3
          and ns["msg_type"](stop) == ns["TYPE_ALLSTOP"]
          and ns["msg_type"](halt) == ns["TYPE_HALT"]
          and ns["msg_type"](res) == ns["TYPE_RESUME"]
          and ns["msg_type"](hello) == ns["TYPE_HELLO"]
          and ns["msg_a"](hello) == 7)


def test_halt_and_resume_are_distinct_types():
    """HALT is resumable and ALLSTOP is terminal; if the two ever packed to the
    same type a stray B press would end the show for good."""
    ns = fresh_proto()
    types = [ns["msg_type"](ns["pack_allstop"]()),
             ns["msg_type"](ns["pack_halt"]()),
             ns["msg_type"](ns["pack_resume"]())]
    check("allstop, halt, resume are three distinct types",
          len(set(types)) == 3)


def test_fixed_wait_arrival_round_trip():
    ns = fresh_proto()
    packet = ns["pack_wait_arrival"](1, 543210)
    check("fixed stop-arrival timestamp round-trips",
          ns["msg_type"](packet) == ns["TYPE_WAIT"]
          and ns["msg_id"](packet) == 1
          and ns["msg_wait_arrival"](packet) == 543210)


# --------------------------------------------------------------------------
# 4. GARBAGE TOLERANCE
# --------------------------------------------------------------------------

def test_garbage_does_not_crash_unpackers():
    """A corrupted packet must unpack to SOME integers, never raise -- the
    drain loop has no try/except (the dialect does not allow one)."""
    ns = fresh_proto()
    ok = True
    for m in (0, 1, 99, 12345, 99999999, 100000000, 2147483647):
        v = (ns["msg_type"](m), ns["msg_id"](m), ns["msg_a"](m),
             ns["msg_b"](m), ns["msg_c"](m),
             ns["msg_active"](m), ns["msg_wait"](m))
        for x in v:
            if type(x) is not int or x < 0:
                ok = False
    check("garbage packets unpack without raising", ok)


def main():
    print("proto.py round-trip -- CPython\n")
    test_unpack_is_integer_and_exact()
    test_type_equality_against_constants()
    test_widest_packet_fits_32_bits()
    test_state_frac_clamps()
    test_state_active_and_wait_share_field_c()
    test_wait_token_clamps()
    test_base_messages_round_trip()
    test_halt_and_resume_are_distinct_types()
    test_fixed_wait_arrival_round_trip()
    test_garbage_does_not_crash_unpackers()
    print("\nRESULT: %s" % ("PASS" if not FAILURES else "FAIL"))
    for f in FAILURES:
        print("  failed: %s" % f)
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
