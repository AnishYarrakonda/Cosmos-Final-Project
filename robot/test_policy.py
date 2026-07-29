"""Executable checks for the strict/learned pursuit-policy boundary."""

import os

HERE = os.path.dirname(os.path.abspath(__file__))


def load():
    ns = {"number": float, "List": list}
    for name in ("rules.py", "policy_table.py", "policy.py"):
        with open(os.path.join(HERE, name)) as fh:
            exec(compile(fh.read(), name, "exec"), ns)
    return ns


def check(label, condition):
    print("  %-68s %s" % (label, "PASS" if condition else "FAIL"))
    if not condition:
        raise AssertionError(label)


def main():
    ns = load()
    w_de = [0, 4, 2, 6]
    w_frac = [0.9, 0.4, 0.6, 0.2]
    w_ok = [1, 1, 1, 1]
    w_dead = [0, 0, 0, 0]
    bars = ns["new_bars"]()
    target = ns["ID_ROB_1"]

    strict = ns["cop_turn"](
        ns["ID_COP_1"], w_de, w_frac, w_ok, w_dead,
        target, ns["PHASE_PURSUIT"], bars)
    wrapped = ns["policy_cop_turn"](
        ns["ID_COP_1"], w_de, w_frac, w_ok, w_dead,
        target, ns["PHASE_PURSUIT"], bars)
    check("strict mode delegates to the existing pursuit rule", wrapped == strict)

    key = ns["policy_state_key"](
        ns["ID_COP_1"], w_de, w_frac, w_ok, target)
    learned_action = ns["TURN_RIGHT"] * len(ns["SPEEDS"]) + ns["SPD_SLOW"]
    ns["COP_PURSUIT_POLICY_MODE"] = ns["POLICY_TABLE"]
    ns["COP_POLICY_KEYS"] = [key]
    ns["COP_POLICY_ACTIONS"] = [learned_action]
    learned_turn = ns["policy_cop_turn"](
        ns["ID_COP_1"], w_de, w_frac, w_ok, w_dead,
        target, ns["PHASE_PURSUIT"], bars)
    check("table mode selects the learned legal junction turn",
          learned_turn == ns["TURN_RIGHT"])
    check("the same learned action supplies the road speed",
          ns["policy_cop_speed"](
              ns["ID_COP_1"], w_de, w_frac, w_ok, w_dead,
              target, ns["PHASE_PURSUIT"]) == ns["SPD_SLOW"])

    ns["COP_POLICY_ACTIONS"] = [
        ns["TURN_LEFT"] * len(ns["SPEEDS"]) + ns["SPD_FAST"]]
    fallback = ns["policy_cop_turn"](
        ns["ID_COP_1"], w_de, w_frac, w_ok, w_dead,
        target, ns["PHASE_PURSUIT"], bars)
    check("illegal learned road falls back to the strict safe rule",
          fallback == strict)

    ns["COP_POLICY_ACTIONS"] = [learned_action]
    learned_out = ns["turn_result"](w_de[ns["ID_COP_1"]], ns["TURN_RIGHT"])
    barred = ns["new_bars"]()
    barred[ns["DE_EDGE"][learned_out]] = 1
    safe_strict = ns["cop_turn"](
        ns["ID_COP_1"], w_de, w_frac, w_ok, w_dead,
        target, ns["PHASE_PURSUIT"], barred)
    safe_fallback = ns["policy_cop_turn"](
        ns["ID_COP_1"], w_de, w_frac, w_ok, w_dead,
        target, ns["PHASE_PURSUIT"], barred)
    check("learned action cannot enter a safety-barred road",
          safe_fallback == safe_strict)

    with open(os.path.join(HERE, "policy.py")) as fh:
        policy_source = fh.read()
    check("RL observation uses graph IDs/buckets rather than mat dimensions",
          "DE_LEN" not in policy_source and "NODE_XY" not in policy_source)

    for build_name in ("cop.py", "robber.py"):
        with open(os.path.join(HERE, "build", build_name)) as fh:
            built = fh.read()
        check("%s contains the replaceable policy adapter" % build_name,
              "def policy_state_key" in built
              and "COP_PURSUIT_POLICY_MODE" in built)

    print("\nRESULT: PASS")


if __name__ == "__main__":
    main()
