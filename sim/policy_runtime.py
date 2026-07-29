"""Load the exact MakeCode policy adapter into the laptop simulator.

Each physical micro:bit owns one policy module and therefore one remembered
speed choice.  The simulator hosts all four robots in one process, so this
wrapper swaps that tiny piece of state per robot around each policy call.
"""

import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_ROBOT = os.path.join(_ROOT, "robot")
if _ROBOT not in sys.path:
    sys.path.insert(0, _ROBOT)

import rules

_NS = dict(vars(rules))
_NS["number"] = float
_NS["List"] = list
_SPEED_CHOICES = [-1] * rules.N_ROBOTS

for _name in ("policy_table.py", "policy.py"):
    _path = os.path.join(_ROOT, "robot", _name)
    with open(_path) as _fh:
        exec(compile(_fh.read(), _path, "exec"), _NS)


def reset():
    global _SPEED_CHOICES
    _NS["policy_speed_choice"] = -1
    _SPEED_CHOICES = [-1] * rules.N_ROBOTS


def _load_choice(me):
    _NS["policy_speed_choice"] = _SPEED_CHOICES[me]


def _save_choice(me):
    _SPEED_CHOICES[me] = _NS["policy_speed_choice"]


def cop_turn(me, w_de, w_frac, w_ok, w_dead, target, phase, bars):
    _load_choice(me)
    answer = _NS["policy_cop_turn"](
        me, w_de, w_frac, w_ok, w_dead, target, phase, bars)
    _save_choice(me)
    return answer


def cop_speed(me, w_de, w_frac, w_ok, w_dead, target, phase):
    _load_choice(me)
    answer = _NS["policy_cop_speed"](
        me, w_de, w_frac, w_ok, w_dead, target, phase)
    _save_choice(me)
    return answer


def robber_turn(me, w_de, w_frac, w_ok, w_dead, phase, bars):
    _load_choice(me)
    answer = _NS["policy_robber_turn"](
        me, w_de, w_frac, w_ok, w_dead, phase, bars)
    _save_choice(me)
    return answer


def robber_speed(me, w_de, w_frac, w_ok, w_dead, phase):
    _load_choice(me)
    answer = _NS["policy_robber_speed"](
        me, w_de, w_frac, w_ok, w_dead, phase)
    _save_choice(me)
    return answer
