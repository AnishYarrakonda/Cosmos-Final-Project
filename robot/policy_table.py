# ============================================================================
# Replaceable pursuit-policy data.
#
# The hardware/motion/radio code never changes when a new policy is trained.
# The exporter only replaces these mode values and parallel key/action lists.
# An action is TURN * N_SPEEDS + SPEED, so it contains one junction choice and
# one requested road speed. A missing key safely falls back to rules.py.
# ============================================================================

POLICY_STRICT = 0
POLICY_TABLE = 1

# Keep STRICT until a table produced with the exact policy_state_key() encoder
# has been validated in simulation.
COP_PURSUIT_POLICY_MODE = POLICY_STRICT
ROBBER_PURSUIT_POLICY_MODE = POLICY_STRICT

# MakeCode cannot infer a type from a module-level empty list. The -1 key is an
# unreachable sentinel and therefore behaves exactly like an empty table.
COP_POLICY_KEYS = [-1]
COP_POLICY_ACTIONS = [0]
ROBBER_POLICY_KEYS = [-1]
ROBBER_POLICY_ACTIONS = [0]
