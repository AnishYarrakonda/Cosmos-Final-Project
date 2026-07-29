# ============================================================================
# High-level policy boundary.
#
# Everything below this boundary is a decision: target, junction turn, speed.
# Everything outside it is a skill: radio, odometry, line following, braking,
# collision avoidance, bank launch, and physically executing a turn.
#
# A learned policy may only replace policy_table.py. If a state is absent or a
# learned action names an illegal road, the strict rules remain the fallback.
# ============================================================================

policy_speed_choice = -1


def policy_lookup(keys: List[number], actions: List[number], key: number):
    i = 0
    while i < len(keys):
        if keys[i] == key:
            if i < len(actions):
                return actions[i]
            return -1
        i = i + 1
    return -1


def policy_frac_bucket(frac: number):
    b = int(frac * 4)
    if b < 0:
        b = 0
    if b > 3:
        b = 3
    return b


def policy_nearest_cop(me: number, w_de: List[number],
                       w_frac: List[number], w_ok: List[number]):
    best_id = -1
    best_dist = BIG
    c = ID_COP_1
    while c <= ID_COP_2:
        if w_ok[c] == 1:
            d = geodesic(w_de[me], w_frac[me], w_de[c], w_frac[c])
            if d < best_dist:
                best_dist = d
                best_id = c
        c = c + 1
    return best_id


def policy_state_key(me: number, w_de: List[number],
                     w_frac: List[number], w_ok: List[number],
                     focus: number):
    # Compact, scale-independent graph observation. It contains road IDs and
    # quartiles, never X/Y coordinates or mat dimensions. The simulator and
    # table exporter must call this exact function.
    focus_de = N_DIRECTED
    focus_frac = 0
    if focus >= 0:
        if focus < N_ROBOTS:
            if w_ok[focus] == 1:
                focus_de = w_de[focus]
                focus_frac = policy_frac_bucket(w_frac[focus])
    partner_de = N_DIRECTED
    partner = ID_COP_1
    if me == ID_COP_1:
        partner = ID_COP_2
    elif me == ID_COP_2:
        partner = ID_COP_1
    elif me == ID_ROB_1:
        partner = ID_ROB_2
    else:
        partner = ID_ROB_1
    if w_ok[partner] == 1:
        partner_de = w_de[partner]

    key = me
    key = key * N_DIRECTED + w_de[me]
    key = key * 4 + policy_frac_bucket(w_frac[me])
    key = key * (N_DIRECTED + 1) + focus_de
    key = key * 4 + focus_frac
    key = key * (N_DIRECTED + 1) + partner_de
    return key


def policy_action_turn(action: number):
    return int(action / len(SPEEDS))


def policy_action_speed(action: number):
    return action % len(SPEEDS)


def policy_cop_turn(me: number, w_de: List[number],
                    w_frac: List[number], w_ok: List[number],
                    w_dead: List[number], target: number,
                    phase: number, bars: List[number]):
    global policy_speed_choice
    strict_turn = cop_turn(
        me, w_de, w_frac, w_ok, w_dead, target, phase, bars)
    if phase != PHASE_PURSUIT:
        policy_speed_choice = -1
        return strict_turn
    if COP_PURSUIT_POLICY_MODE != POLICY_TABLE:
        policy_speed_choice = -1
        return strict_turn
    key = policy_state_key(me, w_de, w_frac, w_ok, target)
    action = policy_lookup(COP_POLICY_KEYS, COP_POLICY_ACTIONS, key)
    if action < 0:
        policy_speed_choice = -1
        return strict_turn
    learned_turn = policy_action_turn(action)
    if learned_turn < 0 or learned_turn >= N_TURNS:
        policy_speed_choice = -1
        return strict_turn
    if turn_is_legal(w_de[me], learned_turn) == 0:
        policy_speed_choice = -1
        return strict_turn
    learned_out = turn_result(w_de[me], learned_turn)
    if turn_is_barred(learned_out, bars) == 1:
        policy_speed_choice = -1
        return strict_turn
    policy_speed_choice = policy_action_speed(action)
    return learned_turn


def policy_cop_speed(me: number, w_de: List[number],
                     w_frac: List[number], w_ok: List[number],
                     w_dead: List[number], target: number,
                     phase: number):
    strict_speed = cop_speed(
        me, w_de, w_frac, w_ok, w_dead, target, phase)
    if phase != PHASE_PURSUIT:
        return strict_speed
    if COP_PURSUIT_POLICY_MODE != POLICY_TABLE:
        return strict_speed
    if policy_speed_choice < 0:
        return strict_speed
    hazard = corpse_speed(w_de[me], w_frac[me], w_de, w_frac, w_dead)
    if hazard != -1:
        return hazard
    return policy_speed_choice


def policy_robber_turn(me: number, w_de: List[number],
                       w_frac: List[number], w_ok: List[number],
                       w_dead: List[number], phase: number,
                       bars: List[number]):
    global policy_speed_choice
    strict_turn = robber_turn(
        me, w_de, w_frac, w_ok, w_dead, phase, bars)
    if phase != PHASE_PURSUIT:
        policy_speed_choice = -1
        return strict_turn
    if ROBBER_PURSUIT_POLICY_MODE != POLICY_TABLE:
        policy_speed_choice = -1
        return strict_turn
    focus = policy_nearest_cop(me, w_de, w_frac, w_ok)
    key = policy_state_key(me, w_de, w_frac, w_ok, focus)
    action = policy_lookup(ROBBER_POLICY_KEYS, ROBBER_POLICY_ACTIONS, key)
    if action < 0:
        policy_speed_choice = -1
        return strict_turn
    learned_turn = policy_action_turn(action)
    if learned_turn < 0 or learned_turn >= N_TURNS:
        policy_speed_choice = -1
        return strict_turn
    if turn_is_legal(w_de[me], learned_turn) == 0:
        policy_speed_choice = -1
        return strict_turn
    learned_out = turn_result(w_de[me], learned_turn)
    if turn_is_barred(learned_out, bars) == 1:
        policy_speed_choice = -1
        return strict_turn
    policy_speed_choice = policy_action_speed(action)
    return learned_turn


def policy_robber_speed(me: number, w_de: List[number],
                        w_frac: List[number], w_ok: List[number],
                        w_dead: List[number], phase: number):
    strict_speed = robber_speed(me, w_de, w_frac, w_ok, w_dead, phase)
    if phase != PHASE_PURSUIT:
        return strict_speed
    if ROBBER_PURSUIT_POLICY_MODE != POLICY_TABLE:
        return strict_speed
    if policy_speed_choice < 0:
        return strict_speed
    hazard = corpse_speed(w_de[me], w_frac[me], w_de, w_frac, w_dead)
    if hazard != -1:
        return hazard
    return policy_speed_choice
