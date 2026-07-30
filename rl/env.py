"""Trainable four-robot Pursuit City environment.

This module is deliberately laptop-only.  It uses the physical measurements
recorded in ``build/test.py`` without importing or changing any MakeCode
build file.

The API follows the modern multi-agent reset/step shape without requiring Gym:

    env = PursuitCityRLEnv(seed=7)
    observations, info = env.reset()
    while True:
        actions = env.scripted_actions()  # replace with a learned policy
        observations, rewards, terminated, truncated, info = env.step(actions)
        if terminated or truncated:
            break

Each action is ``turn * 4 + speed``.  Turns are LEFT, STRAIGHT, RIGHT, UTURN
and speeds are STOP, SLOW, CRUISE, FAST.  A selected turn is remembered until
the robot reaches its next junction; speed is applied immediately.
"""

from __future__ import annotations

import json
import math
import os
import random
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple


RL_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = os.path.join(RL_DIR, "config.json")

COP_1, COP_2, ROBBER_1, ROBBER_2 = 0, 1, 2, 3
AGENT_IDS = (COP_1, COP_2, ROBBER_1, ROBBER_2)
COPS = (COP_1, COP_2)
ROBBERS = (ROBBER_1, ROBBER_2)
AGENT_NAMES = ("Cop 1", "Cop 2", "Robber 1", "Robber 2")

N, E, S, W, C = 0, 1, 2, 3, 4
NODE_NAMES = ("N", "E", "S", "W", "C")
EDGES = (
    (N, E),
    (E, S),
    (S, W),
    (W, N),
    (N, C),
    (C, S),
    (E, C),
    (C, W),
)
N_NODES = len(NODE_NAMES)
N_EDGES = len(EDGES)
N_DIRECTED = N_EDGES * 2

LEFT, STRAIGHT, RIGHT, UTURN = 0, 1, 2, 3
TURN_NAMES = ("LEFT", "STRAIGHT", "RIGHT", "UTURN")
STOP, SLOW, CRUISE, FAST = 0, 1, 2, 3
SPEED_NAMES = ("STOP", "SLOW", "CRUISE", "FAST")
N_TURNS = 4
N_SPEEDS = 4
N_ACTIONS = N_TURNS * N_SPEEDS

PHASE_PATROL = 0
PHASE_PURSUIT = 1
PHASE_DONE = 2
PHASE_NAMES = ("PATROL", "PURSUIT", "DONE")

MANEUVER_NONE = 0
MANEUVER_PIVOT = 1
MANEUVER_BANK = 2

# Bearings are the road tangent at each junction, not the chord between nodes.
DEPART_BEARING = (
    0, 90, 270, 0, 180, 270, 90, 180,
    270, 90, 270, 90, 180, 0, 180, 0,
)
ARRIVE_BEARING = tuple(
    (DEPART_BEARING[de ^ 1] + 180) % 360 for de in range(N_DIRECTED)
)
TURN_ANGLE_DEG = (90.0, 0.0, -90.0, 180.0)


def de_edge(de: int) -> int:
    return de >> 1


def de_reverse(de: int) -> int:
    return de ^ 1


def de_tail(de: int) -> int:
    u, v = EDGES[de_edge(de)]
    return u if (de & 1) == 0 else v


def de_head(de: int) -> int:
    u, v = EDGES[de_edge(de)]
    return v if (de & 1) == 0 else u


def de_name(de: int) -> str:
    return "%s>%s" % (NODE_NAMES[de_tail(de)], NODE_NAMES[de_head(de)])


def make_action(turn: int, speed: int) -> int:
    return turn * N_SPEEDS + speed


def action_turn(action: int) -> int:
    return int(action) // N_SPEEDS


def action_speed(action: int) -> int:
    return int(action) % N_SPEEDS


def action_name(action: int) -> str:
    if action < 0 or action >= N_ACTIONS:
        return "INVALID"
    return "%s@%s" % (TURN_NAMES[action_turn(action)], SPEED_NAMES[action_speed(action)])


def _build_transition() -> Tuple[Tuple[int, ...], ...]:
    outgoing = tuple(
        tuple(de for de in range(N_DIRECTED) if de_tail(de) == node)
        for node in range(N_NODES)
    )
    rel_to_turn = {0: STRAIGHT, 90: LEFT, 180: UTURN, 270: RIGHT}
    rows = []
    for incoming in range(N_DIRECTED):
        row = [-1] * N_TURNS
        node = de_head(incoming)
        for outgoing_de in outgoing[node]:
            relative = (DEPART_BEARING[outgoing_de] - ARRIVE_BEARING[incoming]) % 360
            row[rel_to_turn[relative]] = outgoing_de
        rows.append(tuple(row))
    return tuple(rows)


TRANSITION = _build_transition()


def legal_turns(de: int) -> Tuple[int, ...]:
    return tuple(turn for turn, out in enumerate(TRANSITION[de]) if out >= 0)


@dataclass
class RobotState:
    robot_id: int
    de: int
    progress_cm: float
    speed_cm_s: float = 0.0
    requested_speed_cm_s: float = 0.0
    speed_scale: float = 1.0
    pending_turn: int = STRAIGHT
    active: bool = True
    on_track: bool = True
    released: bool = True
    maneuver: int = MANEUVER_NONE
    maneuver_remaining_s: float = 0.0
    maneuver_total_s: float = 0.0
    maneuver_angle_deg: float = 0.0
    outer_junctions: int = 0
    stop_arrival_s: Optional[float] = None
    stop_held_s: float = 0.0
    stop_served_de: int = -1
    blocked_s: float = 0.0
    capture_hold_s: float = 0.0
    collisions: int = 0
    illegal_actions: int = 0
    distance_cm: float = 0.0
    last_action: int = field(default_factory=lambda: make_action(STRAIGHT, CRUISE))

    @property
    def team(self) -> str:
        return "cop" if self.robot_id in COPS else "robber"


class PursuitCityRLEnv:
    """Measured, continuous-position, multi-agent training environment."""

    metadata = {"name": "PursuitCity-v1", "render_modes": ("human",)}
    possible_agents = AGENT_IDS
    n_actions = N_ACTIONS

    def __init__(
        self,
        config_path: str = DEFAULT_CONFIG,
        seed: Optional[int] = None,
        train_patrol: bool = False,
        domain_randomization: bool = True,
    ):
        self.config_path = os.path.abspath(config_path)
        with open(self.config_path, encoding="utf-8") as config_file:
            self.cfg = json.load(config_file)
        self.train_patrol = bool(train_patrol)
        self.domain_randomization = bool(domain_randomization)
        self._seed = seed
        self.rng = random.Random(seed)
        self._load_constants()
        self._validate()
        self.robots: List[RobotState] = []
        self.reset(seed=seed)

    def _load_constants(self) -> None:
        map_cfg = self.cfg["map"]
        robot_cfg = self.cfg["robot"]
        motion_cfg = self.cfg["motion"]
        patrol_cfg = self.cfg["patrol"]
        pursuit_cfg = self.cfg["pursuit"]

        self.long_straight_cm = float(map_cfg["long_straight_cm"])
        self.short_straight_cm = float(map_cfg["short_straight_cm"])
        self.quarter_arc_cm = float(map_cfg["quarter_arc_length_cm"])
        self.measured_corner_radius_cm = float(
            map_cfg["measured_corner_radius_cm"]
        )
        self.horizontal_spoke_cm = float(map_cfg["horizontal_spoke_cm"])
        self.track_line_width_cm = float(map_cfg["track_line_width_cm"])
        self.building_outer_length_cm = float(
            map_cfg["building_outer_length_cm"]
        )
        self.building_outer_width_cm = float(
            map_cfg["building_outer_width_cm"]
        )
        self.building_inner_length_cm = float(
            map_cfg["building_inner_length_cm"]
        )
        self.building_inner_width_cm = float(
            map_cfg["building_inner_width_cm"]
        )
        self.building_to_south_track_gap_cm = float(
            map_cfg["building_to_south_track_gap_cm"]
        )
        self.building_to_east_track_gap_cm = float(
            map_cfg["building_to_east_track_gap_cm"]
        )
        self.building_to_west_track_gap_cm = float(
            map_cfg["building_to_west_track_gap_cm"]
        )
        self.outer_edge_cm = (
            self.long_straight_cm
            + self.short_straight_cm
            + 2.0 * self.quarter_arc_cm
        )
        self.edge_lengths_cm = (
            self.outer_edge_cm,
            self.outer_edge_cm,
            self.outer_edge_cm,
            self.outer_edge_cm,
            self.long_straight_cm,
            self.long_straight_cm,
            self.horizontal_spoke_cm,
            self.horizontal_spoke_cm,
        )
        # The supplied dimensions describe a 12 cm short section between two
        # 5*pi cm quarter-circle centerlines, while the measured center-to-side
        # spoke is 30.5 cm.  The photo-fit radius below closes that small
        # measurement mismatch exactly for rendering. Physical progress still
        # spends the full measured 5*pi cm on each curved section.
        self.track_corner_radius_cm = (
            self.horizontal_spoke_cm - self.short_straight_cm
        ) / 2.0
        self.node_xy_cm = (
            (0.0, self.long_straight_cm),
            (self.horizontal_spoke_cm, 0.0),
            (0.0, -self.long_straight_cm),
            (-self.horizontal_spoke_cm, 0.0),
            (0.0, 0.0),
        )
        self.bank_de = int(map_cfg["bank_edge"]) * 2
        self.bank_fraction = float(map_cfg["bank_fraction"])
        self.bank_first_axle_from_north_edge_cm = float(
            map_cfg["bank_first_axle_from_north_edge_cm"]
        )
        self.bank_second_axle_from_north_edge_cm = float(
            map_cfg["bank_second_axle_from_north_edge_cm"]
        )
        self.bank_heading_deg = float(map_cfg["bank_heading_deg"])

        track_half = self.track_line_width_cm / 2.0
        self.building_center_x_cm = (
            track_half
            + self.building_to_west_track_gap_cm
            + self.building_outer_width_cm / 2.0
        )
        lower_track_y = -(
            self.long_straight_cm + self.track_corner_radius_cm
        )
        self.building_south_y_cm = (
            lower_track_y
            + track_half
            + self.building_to_south_track_gap_cm
        )
        self.building_north_y_cm = (
            self.building_south_y_cm + self.building_outer_length_cm
        )
        self.bank_start_xy_cm = (
            (
                self.building_center_x_cm,
                self.building_north_y_cm
                - self.bank_first_axle_from_north_edge_cm,
            ),
            (
                self.building_center_x_cm,
                self.building_north_y_cm
                - self.bank_second_axle_from_north_edge_cm,
            ),
        )
        self.measured_bank_fraction = (
            self.long_straight_cm
            + self.quarter_arc_cm
            + (
                self.horizontal_spoke_cm
                - self.track_corner_radius_cm
                - self.building_center_x_cm
            )
        ) / self.outer_edge_cm

        self.robot_length_cm = float(robot_cfg["robot_length_cm"])
        self.robot_width_cm = float(robot_cfg["robot_width_cm"])
        self.wheel_diameter_cm = float(robot_cfg["wheel_diameter_cm"])
        self.wheel_track_cm = float(robot_cfg["wheel_track_cm"])
        self.wheel_outside_width_cm = float(
            robot_cfg["wheel_outside_width_cm"]
        )
        self.chassis_length_cm = float(robot_cfg["chassis_length_cm"])
        self.huskylens_overhang_cm = float(
            robot_cfg["huskylens_overhang_cm"]
        )
        self.line_sensor_to_axle_cm = float(
            robot_cfg["line_sensor_to_axle_cm"]
        )
        self.axle_to_front_cm = float(robot_cfg["axle_to_front_cm"])
        self.axle_to_rear_cm = float(robot_cfg["axle_to_rear_cm"])
        self.axle_to_center_cm = (
            self.axle_to_front_cm - self.robot_length_cm / 2.0
        )
        self.start_offset_cm = float(robot_cfg["start_offset_from_center_cm"])
        self.collision_distance_cm = (
            self.robot_length_cm + float(robot_cfg["collision_margin_cm"])
        )

        self.decision_hz = float(motion_cfg["decision_hz"])
        self.tau = 1.0 / self.decision_hz
        self.physics_dt = float(motion_cfg["physics_dt_s"])
        self.substeps = int(round(self.tau / self.physics_dt))
        self.acceleration_cm_s2 = float(motion_cfg["acceleration_cm_s2"])
        self.speeds_cm_s = tuple(float(v) for v in motion_cfg["speeds_cm_s"])
        self.pivot_rate_deg_s = float(motion_cfg["pivot_rate_deg_s"])
        self.junction_settle_s = float(motion_cfg["junction_settle_s"])
        self.junction_clear_s = float(motion_cfg["junction_clear_s"])
        self.bank_exit_s = float(motion_cfg["bank_exit_s"])

        self.patrol_duration_s = float(patrol_cfg["duration_s"])
        self.patrol_jitter_s = float(patrol_cfg["duration_jitter_s"])
        self.outer_before_center = int(patrol_cfg["outer_junctions_before_center"])
        self.gap_target_cm = float(patrol_cfg["gap_target_cm"])
        self.gap_tolerance_cm = float(patrol_cfg["gap_tolerance_cm"])
        self.gap_stop_cm = float(patrol_cfg["gap_stop_cm"])
        self.gap_active_max_cm = float(patrol_cfg["gap_active_max_cm"])
        self.stop_line_cm = float(patrol_cfg["stop_line_cm"])
        self.stop_hold_s = float(patrol_cfg["stop_hold_s"])
        self.center_clear_cm = float(patrol_cfg["center_clear_cm"])
        self.max_yield_s = float(patrol_cfg["max_yield_s"])

        self.cop_head_start_s = float(pursuit_cfg["cop_head_start_s"])
        self.breakout_clear_cm = float(pursuit_cfg["breakout_clear_cm"])
        self.breakout_clear_steps = int(pursuit_cfg["breakout_clear_steps"])
        self.breakout_patience_s = float(pursuit_cfg["breakout_patience_s"])
        self.capture_radius_cm = float(pursuit_cfg["capture_radius_cm"])
        self.capture_hold_s = float(pursuit_cfg["capture_hold_s"])
        self.blocked_uturn_s = float(pursuit_cfg["blocked_uturn_s"])
        self.episode_max_s = float(pursuit_cfg["episode_max_s"])

        self.node_dist_cm = self._floyd_warshall()

    def _validate(self) -> None:
        if len(self.speeds_cm_s) != N_SPEEDS or self.speeds_cm_s[0] != 0.0:
            raise ValueError("motion.speeds_cm_s must be [STOP, SLOW, CRUISE, FAST]")
        if self.substeps < 1 or abs(self.substeps * self.physics_dt - self.tau) > 1e-9:
            raise ValueError("physics_dt_s must divide the decision period exactly")
        if min(self.edge_lengths_cm) <= 0.0:
            raise ValueError("all measured road lengths must be positive")
        if self.track_corner_radius_cm <= 0.0:
            raise ValueError(
                "horizontal_spoke_cm must exceed short_straight_cm"
            )
        arc_radius = 2.0 * self.quarter_arc_cm / math.pi
        if abs(arc_radius - self.measured_corner_radius_cm) > 1e-9:
            raise ValueError(
                "quarter arc length must match the measured corner radius"
            )
        if abs(
            self.axle_to_front_cm
            + self.axle_to_rear_cm
            - self.robot_length_cm
        ) > 1e-9:
            raise ValueError(
                "axle_to_front_cm + axle_to_rear_cm must equal robot_length_cm"
            )
        if abs(
            self.chassis_length_cm
            + self.huskylens_overhang_cm
            - self.robot_length_cm
        ) > 1e-9:
            raise ValueError(
                "chassis length plus bracket overhang must equal robot length"
            )
        inferred_line_width = (
            self.horizontal_spoke_cm
            - self.building_outer_width_cm
            - self.building_to_west_track_gap_cm
            - self.building_to_east_track_gap_cm
        )
        if abs(inferred_line_width - self.track_line_width_cm) > 1e-9:
            raise ValueError(
                "building side gaps must close across the horizontal spoke"
            )
        if abs(self.bank_fraction - self.measured_bank_fraction) > 1e-6:
            raise ValueError(
                "bank_fraction must match the measured building pickup point"
            )
        if self.capture_radius_cm <= self.collision_distance_cm:
            raise ValueError("capture radius must exceed physical collision distance")
        if self.stop_line_cm >= min(self.edge_lengths_cm[4:]):
            raise ValueError("stop line must fit on the shortest center spoke")

    def _floyd_warshall(self) -> Tuple[Tuple[float, ...], ...]:
        inf = float("inf")
        dist = [[inf] * N_NODES for _ in range(N_NODES)]
        for node in range(N_NODES):
            dist[node][node] = 0.0
        for edge, (u, v) in enumerate(EDGES):
            length = self.edge_lengths_cm[edge]
            dist[u][v] = min(dist[u][v], length)
            dist[v][u] = min(dist[v][u], length)
        for k in range(N_NODES):
            for i in range(N_NODES):
                for j in range(N_NODES):
                    dist[i][j] = min(dist[i][j], dist[i][k] + dist[k][j])
        return tuple(tuple(row) for row in dist)

    def edge_length(self, de: int) -> float:
        return self.edge_lengths_cm[de_edge(de)]

    def fraction(self, robot: RobotState) -> float:
        """Drive-axle fraction used by dynamics, radio, and graph logic."""
        return min(1.0, max(0.0, robot.progress_cm / self.edge_length(robot.de)))

    def body_fraction(self, robot: RobotState) -> float:
        """Geometric body-center fraction, 3 cm ahead of the drive axle."""
        length = self.edge_length(robot.de)
        center_progress = robot.progress_cm + self.axle_to_center_cm
        return min(1.0, max(0.0, center_progress / length))

    def track_pose(
        self, de: int, fraction: float
    ) -> Tuple[float, float, float]:
        """Map graph odometry to measured mat x/y/heading.

        Position remains edge + physical progress for policy and collision
        calculations. This function is the single conversion used by the GUI,
        so the displayed robot cannot drift away from its simulated odometry.
        """
        edge = de_edge(de)
        reverse = bool(de & 1)
        canonical_fraction = 1.0 - fraction if reverse else fraction
        canonical_fraction = min(1.0, max(0.0, canonical_fraction))

        if edge < 4:
            x, y, heading = self._outer_track_pose(
                edge, canonical_fraction
            )
        else:
            u, v = EDGES[edge]
            x0, y0 = self.node_xy_cm[u]
            x1, y1 = self.node_xy_cm[v]
            x = x0 + (x1 - x0) * canonical_fraction
            y = y0 + (y1 - y0) * canonical_fraction
            heading = math.degrees(math.atan2(y1 - y0, x1 - x0))

        if reverse:
            heading = (heading + 180.0) % 360.0
        return x, y, heading

    def robot_pose(
        self, robot: RobotState
    ) -> Tuple[float, float, float]:
        """Body-center pose, including an in-progress pivot heading."""
        x, y, heading = self.track_pose(robot.de, self.body_fraction(robot))
        if (
            robot.on_track
            and robot.maneuver == MANEUVER_PIVOT
            and robot.maneuver_total_s > 0.0
        ):
            pivot_fraction = 1.0 - (
                robot.maneuver_remaining_s / robot.maneuver_total_s
            )
            pivot_fraction = min(1.0, max(0.0, pivot_fraction))
            heading = (
                heading
                - robot.maneuver_angle_deg * (1.0 - pivot_fraction)
            ) % 360.0
        return x, y, heading

    def _outer_track_pose(
        self, edge: int, fraction: float
    ) -> Tuple[float, float, float]:
        """Pose on one photographed outer quadrant at physical arc length."""
        start_node = EDGES[edge][0]
        x, y = self.node_xy_cm[start_node]
        heading = (90.0, -90.0, -90.0, 90.0)[edge]

        arc = ("arc", self.quarter_arc_cm)
        short = ("line", self.short_straight_cm)
        long = ("line", self.long_straight_cm)
        segments = (
            (arc, short, arc, long)
            if edge % 2 == 0
            else (long, arc, short, arc)
        )
        remaining = fraction * self.outer_edge_cm

        for kind, physical_length in segments:
            travel = min(physical_length, max(0.0, remaining))
            if kind == "line":
                angle = math.radians(heading)
                x += math.cos(angle) * travel
                y += math.sin(angle) * travel
            else:
                sweep = (travel / physical_length) * (math.pi / 2.0)
                angle = math.radians(heading)
                center_x = x + self.track_corner_radius_cm * math.sin(angle)
                center_y = y - self.track_corner_radius_cm * math.cos(angle)
                vector_x = x - center_x
                vector_y = y - center_y
                cosine = math.cos(-sweep)
                sine = math.sin(-sweep)
                x = center_x + vector_x * cosine - vector_y * sine
                y = center_y + vector_x * sine + vector_y * cosine
                heading -= math.degrees(sweep)

            if remaining <= physical_length:
                return x, y, heading % 360.0
            remaining -= physical_length

        # Avoid tiny accumulated trigonometric error at a graph landmark.
        end_node = EDGES[edge][1]
        end_x, end_y = self.node_xy_cm[end_node]
        return end_x, end_y, heading % 360.0

    def reset(
        self,
        seed: Optional[int] = None,
        options: Optional[Mapping[str, object]] = None,
    ) -> Tuple[Dict[int, dict], dict]:
        if seed is not None:
            self._seed = seed
            self.rng.seed(seed)
        options = dict(options or {})
        randomize = bool(options.get("domain_randomization", self.domain_randomization))
        rnd_cfg = self.cfg["randomization"]
        jitter = float(rnd_cfg["placement_jitter_cm"]) if randomize else 0.0
        low = float(rnd_cfg["speed_scale_low"]) if randomize else 1.0
        high = float(rnd_cfg["speed_scale_high"]) if randomize else 1.0

        self.time_s = 0.0
        self.step_count = 0
        self.phase = PHASE_PATROL
        self.pursuit_started_s: Optional[float] = None
        self.breakout_started_s: Optional[float] = None
        self.breakout_clear_count = 0
        self.capture_events: List[Tuple[int, float]] = []
        self.event_log: List[str] = []
        self._step_events: List[str] = []
        self._collision_ids: set[int] = set()
        self._illegal_ids: set[int] = set()
        self._new_captures: List[int] = []

        press_jitter = self.patrol_jitter_s if randomize else 0.0
        self.press_at_s = self.patrol_duration_s + self.rng.uniform(
            -press_jitter, press_jitter
        )

        c1 = RobotState(
            COP_1, 9, self.start_offset_cm + self.rng.uniform(-jitter, jitter)
        )
        c2 = RobotState(
            COP_2, 10, self.start_offset_cm + self.rng.uniform(-jitter, jitter)
        )
        bank_progress = self.bank_fraction * self.edge_length(self.bank_de)
        robber_gap = self.collision_distance_cm + self.rng.uniform(0.0, jitter)
        r1 = RobotState(
            ROBBER_1,
            self.bank_de,
            bank_progress + self.rng.uniform(-jitter, jitter),
            active=True,
            on_track=False,
            released=False,
            maneuver=MANEUVER_BANK,
            maneuver_remaining_s=self.bank_exit_s,
            maneuver_total_s=self.bank_exit_s,
        )
        r2 = RobotState(
            ROBBER_2,
            self.bank_de,
            bank_progress - robber_gap + self.rng.uniform(-jitter, jitter),
            active=True,
            on_track=False,
            released=False,
            maneuver=MANEUVER_BANK,
            maneuver_remaining_s=self.bank_exit_s,
            maneuver_total_s=self.bank_exit_s,
        )
        self.robots = [c1, c2, r1, r2]
        for robot in self.robots:
            robot.progress_cm = min(
                self.edge_length(robot.de), max(0.0, robot.progress_cm)
            )
            robot.speed_scale = self.rng.uniform(low, high)

        self._log("Patrol started")
        info = self.info()
        return self.observations(), info

    def _log(self, message: str) -> None:
        entry = "%.1fs  %s" % (self.time_s, message)
        self.event_log.append(entry)
        self._step_events.append(entry)

    def force_pursuit(self) -> None:
        if self.phase == PHASE_PATROL:
            self.phase = PHASE_PURSUIT
            self.pursuit_started_s = self.time_s
            self._log("Operator started pursuit")

    def _distance_to_endpoint(self, robot: RobotState, node: int) -> float:
        frac = self.fraction(robot)
        if node == de_tail(robot.de):
            return frac * self.edge_length(robot.de)
        if node == de_head(robot.de):
            return (1.0 - frac) * self.edge_length(robot.de)
        raise ValueError("node is not an endpoint of robot road")

    def geodesic_states(self, first: RobotState, second: RobotState) -> float:
        if de_edge(first.de) == de_edge(second.de):
            first_canonical = first.progress_cm
            second_canonical = second.progress_cm
            if first.de & 1:
                first_canonical = self.edge_length(first.de) - first_canonical
            if second.de & 1:
                second_canonical = self.edge_length(second.de) - second_canonical
            direct = abs(first_canonical - second_canonical)
        else:
            direct = float("inf")

        best = direct
        for a in (de_tail(first.de), de_head(first.de)):
            da = self._distance_to_endpoint(first, a)
            for b in (de_tail(second.de), de_head(second.de)):
                db = self._distance_to_endpoint(second, b)
                best = min(best, da + self.node_dist_cm[a][b] + db)
        return best

    def geodesic(self, first_id: int, second_id: int) -> float:
        return self.geodesic_states(self.robots[first_id], self.robots[second_id])

    def distance_from_road_start(self, de: int, target: RobotState) -> float:
        ghost = RobotState(-1, de, 0.0)
        return self.geodesic_states(ghost, target)

    def legal_action_mask(self, robot_id: int) -> List[bool]:
        robot = self.robots[robot_id]
        if not robot.active or not robot.on_track:
            return [False] * N_ACTIONS
        mask = [False] * N_ACTIONS
        for turn in legal_turns(robot.de):
            for speed in range(N_SPEEDS):
                mask[make_action(turn, speed)] = True
        return mask

    def observations(self) -> Dict[int, dict]:
        return {robot_id: self.observation(robot_id) for robot_id in AGENT_IDS}

    def observation(self, robot_id: int) -> dict:
        """Return a fixed-size vector plus the exact legal-action mask."""
        observer = self.robots[robot_id]
        phase_one_hot = [
            1.0 if self.phase == phase else 0.0
            for phase in (PHASE_PATROL, PHASE_PURSUIT, PHASE_DONE)
        ]
        vector: List[float] = phase_one_hot
        vector.extend(
            [
                min(1.0, self.time_s / self.episode_max_s),
                1.0 if robot_id in COPS else 0.0,
                robot_id / 3.0,
            ]
        )

        max_distance = max(max(row) for row in self.node_dist_cm) + max(
            self.edge_lengths_cm
        )
        max_speed = max(self.speeds_cm_s) * 1.1
        for other in self.robots:
            vector.extend(1.0 if other.de == de else 0.0 for de in range(N_DIRECTED))
            vector.extend(
                [
                    self.fraction(other),
                    min(1.0, other.speed_cm_s / max_speed),
                    1.0 if other.active else 0.0,
                    1.0 if other.on_track else 0.0,
                    1.0 if other.robot_id in COPS else 0.0,
                    1.0 if other.maneuver != MANEUVER_NONE else 0.0,
                    (
                        0.0
                        if other.robot_id == robot_id
                        else min(1.0, self.geodesic_states(observer, other) / max_distance)
                    ),
                ]
            )
        return {
            "vector": vector,
            "action_mask": self.legal_action_mask(robot_id),
            "phase": PHASE_NAMES[self.phase],
            "agent": AGENT_NAMES[robot_id],
        }

    @property
    def observation_size(self) -> int:
        return len(self.observation(COP_1)["vector"])

    def _normalise_actions(
        self, actions: Optional[Mapping[int, int] | Sequence[int]]
    ) -> Dict[int, int]:
        if actions is None:
            return self.scripted_actions()
        if isinstance(actions, Mapping):
            return {
                robot_id: int(actions.get(robot_id, self.robots[robot_id].last_action))
                for robot_id in AGENT_IDS
            }
        if len(actions) != len(AGENT_IDS):
            raise ValueError("actions must contain one action for each of four robots")
        return {robot_id: int(actions[robot_id]) for robot_id in AGENT_IDS}

    def step(
        self, actions: Optional[Mapping[int, int] | Sequence[int]] = None
    ) -> Tuple[Dict[int, dict], Dict[int, float], bool, bool, dict]:
        if self.phase == PHASE_DONE:
            raise RuntimeError("episode is done; call reset()")
        self._step_events = []
        self._collision_ids = set()
        self._illegal_ids = set()
        self._new_captures = []

        if self.phase == PHASE_PATROL and self.time_s >= self.press_at_s:
            self.force_pursuit()

        before_distance = self._team_distance()
        selected = self._normalise_actions(actions)
        self._apply_actions(selected)
        self._integrate()
        self._check_captures()

        self.step_count += 1
        self.time_s = self.step_count * self.tau
        terminated = all(not self.robots[r].active for r in ROBBERS)
        truncated = self.time_s >= self.episode_max_s
        if terminated or truncated:
            self.phase = PHASE_DONE
            self._log("Episode complete")
        rewards = self._rewards(before_distance)
        return self.observations(), rewards, terminated, truncated, self.info()

    def _team_distance(self) -> float:
        total = 0.0
        for robber_id in ROBBERS:
            robber = self.robots[robber_id]
            if not robber.active or not robber.on_track:
                continue
            total += min(
                self.geodesic_states(self.robots[cop_id], robber)
                for cop_id in COPS
                if self.robots[cop_id].active
            )
        return total

    def _apply_actions(self, selected: Mapping[int, int]) -> None:
        if self.phase == PHASE_PURSUIT:
            self._update_breakout()

        for robot in self.robots:
            if not robot.active:
                robot.requested_speed_cm_s = 0.0
                continue
            if robot.blocked_s >= self.blocked_uturn_s and robot.on_track:
                self._reverse(robot)
                # The supplied action was selected from the observation before
                # this safety-triggered reversal. Applying it to the reversed
                # road would turn an environment intervention into a spurious
                # "illegal policy action" training penalty.
                robot.requested_speed_cm_s = self.speeds_cm_s[SLOW] * robot.speed_scale
                continue

            if self.phase == PHASE_PATROL:
                if robot.robot_id in ROBBERS:
                    robot.requested_speed_cm_s = 0.0
                    continue
                action = (
                    selected[robot.robot_id]
                    if self.train_patrol
                    else self._patrol_action(robot)
                )
            else:
                if not robot.on_track:
                    robot.requested_speed_cm_s = 0.0
                    continue
                if (
                    robot.robot_id in COPS
                    and self.pursuit_started_s is not None
                    and self.time_s < self.pursuit_started_s + self.cop_head_start_s
                ):
                    robot.requested_speed_cm_s = 0.0
                    continue
                action = selected[robot.robot_id]

            action = self._safe_action(robot, action)
            robot.last_action = action
            robot.pending_turn = action_turn(action)
            speed_index = action_speed(action)
            robot.requested_speed_cm_s = (
                self.speeds_cm_s[speed_index] * robot.speed_scale
            )

            if self.phase == PHASE_PATROL and robot.robot_id in COPS:
                self._apply_patrol_safety(robot)

    def _safe_action(self, robot: RobotState, action: int) -> int:
        if action < 0 or action >= N_ACTIONS:
            self._illegal(robot)
            return make_action(self._fallback_turn(robot.de), CRUISE)
        turn = action_turn(action)
        if TRANSITION[robot.de][turn] < 0:
            self._illegal(robot)
            return make_action(self._fallback_turn(robot.de), action_speed(action))
        return action

    def _illegal(self, robot: RobotState) -> None:
        robot.illegal_actions += 1
        self._illegal_ids.add(robot.robot_id)

    def _fallback_turn(self, de: int) -> int:
        if TRANSITION[de][STRAIGHT] >= 0:
            return STRAIGHT
        return legal_turns(de)[0]

    def _patrol_action(self, robot: RobotState) -> int:
        turn = self._patrol_turn(robot)
        return make_action(turn, CRUISE)

    def _patrol_turn(self, robot: RobotState) -> int:
        edge = de_edge(robot.de)
        head = de_head(robot.de)
        if head == C:
            return STRAIGHT

        # After one complete outer circuit, take the available spoke into C.
        if edge < 4 and robot.outer_junctions >= self.outer_before_center - 1:
            for turn in legal_turns(robot.de):
                out = TRANSITION[robot.de][turn]
                if de_head(out) == C:
                    return turn

        # At a rim node, both patrol cars join/follow the clockwise outer loop.
        for turn in legal_turns(robot.de):
            out = TRANSITION[robot.de][turn]
            if de_edge(out) < 4 and (out & 1) == 0:
                return turn
        return self._fallback_turn(robot.de)

    def _apply_patrol_safety(self, robot: RobotState) -> None:
        # Radio-based gap control between the two patrol cars.
        partner_id = COP_2 if robot.robot_id == COP_1 else COP_1
        partner = self.robots[partner_id]
        gap = self.geodesic_states(robot, partner)
        if de_edge(robot.de) < 4 and de_edge(partner.de) < 4:
            if gap <= self.gap_stop_cm:
                robot.requested_speed_cm_s = 0.0
            elif gap <= self.gap_target_cm + self.gap_tolerance_cm:
                robot.requested_speed_cm_s = min(
                    robot.requested_speed_cm_s,
                    self.speeds_cm_s[SLOW] * robot.speed_scale,
                )

        # The measured directional stop approaches are N>C and S>C.
        if robot.de not in (8, 11) or robot.stop_served_de == robot.de:
            return
        remaining = self.edge_length(robot.de) - robot.progress_cm
        if remaining > self.stop_line_cm:
            return

        if robot.stop_arrival_s is None:
            robot.stop_arrival_s = self.time_s
            robot.stop_held_s = 0.0
            self._log("%s reached stop line" % AGENT_NAMES[robot.robot_id])
        robot.stop_held_s += self.tau
        robot.requested_speed_cm_s = 0.0
        if robot.stop_held_s < self.stop_hold_s:
            return

        other = self.robots[COP_2 if robot.robot_id == COP_1 else COP_1]
        other_waiting = other.stop_arrival_s is not None and other.stop_served_de != other.de
        i_win = True
        if other_waiting:
            mine = (robot.stop_arrival_s, robot.robot_id)
            theirs = (other.stop_arrival_s, other.robot_id)
            i_win = mine <= theirs

        center_occupied = (
            other.on_track
            and self._distance_to_node(other, C) <= self.center_clear_cm
            and other.stop_arrival_s is None
        )
        waited_too_long = (
            robot.stop_arrival_s is not None
            and self.time_s - robot.stop_arrival_s >= self.max_yield_s
        )
        if (i_win and not center_occupied) or waited_too_long:
            robot.stop_served_de = robot.de
            robot.stop_arrival_s = None
            robot.stop_held_s = 0.0
            robot.requested_speed_cm_s = self.speeds_cm_s[SLOW] * robot.speed_scale
            self._log("%s cleared stop" % AGENT_NAMES[robot.robot_id])

    def _distance_to_node(self, robot: RobotState, node: int) -> float:
        best = float("inf")
        for endpoint in (de_tail(robot.de), de_head(robot.de)):
            along = self._distance_to_endpoint(robot, endpoint)
            best = min(best, along + self.node_dist_cm[endpoint][node])
        return best

    def _update_breakout(self) -> None:
        if all(self.robots[r].released for r in ROBBERS):
            return
        if self.pursuit_started_s is None:
            return
        waited = self.time_s - self.pursuit_started_s
        bank_ghost = RobotState(-1, self.bank_de, self.bank_fraction * self.edge_length(self.bank_de))
        nearest_cop = min(
            self.geodesic_states(bank_ghost, self.robots[cop_id]) for cop_id in COPS
        )
        if nearest_cop >= self.breakout_clear_cm:
            self.breakout_clear_count += 1
        else:
            self.breakout_clear_count = 0
        if (
            self.breakout_clear_count < self.breakout_clear_steps
            and waited < self.breakout_patience_s
        ):
            return

        self.breakout_started_s = self.time_s
        for robber_id in ROBBERS:
            robber = self.robots[robber_id]
            robber.released = True
            robber.maneuver = MANEUVER_BANK
            robber.maneuver_total_s = self.bank_exit_s
            robber.maneuver_remaining_s = self.bank_exit_s
        self._log("Both robbers committed to bank exit")

    def _reverse(self, robot: RobotState) -> None:
        length = self.edge_length(robot.de)
        robot.de = de_reverse(robot.de)
        robot.progress_cm = length - robot.progress_cm
        robot.speed_cm_s = 0.0
        robot.pending_turn = STRAIGHT
        robot.blocked_s = 0.0
        self._begin_maneuver(robot, 180.0)
        self._log("%s rerouted with a U-turn" % AGENT_NAMES[robot.robot_id])

    def _begin_maneuver(self, robot: RobotState, angle_deg: float) -> None:
        duration = self.junction_settle_s + abs(angle_deg) / self.pivot_rate_deg_s
        robot.maneuver = MANEUVER_PIVOT
        robot.maneuver_total_s = duration
        robot.maneuver_remaining_s = duration
        robot.maneuver_angle_deg = angle_deg
        robot.speed_cm_s = 0.0

    def _integrate(self) -> None:
        max_dv = self.acceleration_cm_s2 * self.physics_dt
        collided_this_step: set[int] = set()
        for _ in range(self.substeps):
            old_pose = [(r.de, r.progress_cm) for r in self.robots]
            for robot in self.robots:
                if not robot.active:
                    continue
                if robot.maneuver_remaining_s > 0.0:
                    robot.speed_cm_s = 0.0
                    if robot.maneuver == MANEUVER_BANK and not robot.released:
                        continue
                    robot.maneuver_remaining_s -= self.physics_dt
                    if robot.maneuver_remaining_s <= 1e-9:
                        self._end_maneuver(robot)
                    continue

                target = robot.requested_speed_cm_s
                remaining = self.edge_length(robot.de) - robot.progress_cm
                if remaining <= 12.0:
                    target = min(target, self.speeds_cm_s[SLOW] * robot.speed_scale)
                    if robot.pending_turn != STRAIGHT:
                        target = min(
                            target,
                            math.sqrt(
                                max(0.0, 2.0 * self.acceleration_cm_s2 * remaining)
                            ),
                        )
                dv = target - robot.speed_cm_s
                dv = min(max_dv, max(-max_dv, dv))
                robot.speed_cm_s += dv
                step_distance = robot.speed_cm_s * self.physics_dt
                robot.progress_cm += step_distance
                robot.distance_cm += step_distance
                if robot.progress_cm >= self.edge_length(robot.de):
                    self._cross(robot)

            self._resolve_contacts(old_pose, collided_this_step)

        for robot in self.robots:
            if robot.robot_id in collided_this_step:
                robot.blocked_s += self.tau
            else:
                robot.blocked_s = 0.0
        self._collision_ids = collided_this_step

    def _end_maneuver(self, robot: RobotState) -> None:
        if robot.maneuver == MANEUVER_BANK:
            robot.on_track = True
            self._log("%s acquired the white road" % AGENT_NAMES[robot.robot_id])
        robot.maneuver = MANEUVER_NONE
        robot.maneuver_remaining_s = 0.0
        robot.maneuver_total_s = 0.0
        robot.maneuver_angle_deg = 0.0

    def _cross(self, robot: RobotState) -> None:
        old_de = robot.de
        old_length = self.edge_length(old_de)
        turn = robot.pending_turn
        out = TRANSITION[old_de][turn]
        if out < 0:
            turn = self._fallback_turn(old_de)
            out = TRANSITION[old_de][turn]
            self._illegal(robot)
        overshoot = max(0.0, robot.progress_cm - old_length)
        if de_edge(old_de) < 4:
            robot.outer_junctions += 1
        if de_edge(out) >= 4:
            robot.outer_junctions = 0
        robot.de = out
        robot.progress_cm = min(overshoot, self.edge_length(out) * 0.25)
        robot.stop_arrival_s = None
        robot.stop_held_s = 0.0
        robot.stop_served_de = -1
        self._begin_maneuver(robot, TURN_ANGLE_DEG[turn])

    def _resolve_contacts(
        self, old_pose: Sequence[Tuple[int, float]], collided: set[int]
    ) -> None:
        for first_id in AGENT_IDS:
            first = self.robots[first_id]
            if not first.on_track:
                continue
            for second_id in range(first_id + 1, len(AGENT_IDS)):
                second = self.robots[second_id]
                if not second.on_track:
                    continue
                gap = self.geodesic_states(first, second)
                if gap >= self.collision_distance_cm:
                    continue
                # The measured patrol start places the cars back-to-back, 3 cm
                # either side of the hub. Their reference point is near the
                # line sensor/axle rather than the geometric body centre. More
                # generally, an already-close pair driving apart must be
                # allowed to open the gap instead of being pinned forever.
                first_old = RobotState(first_id, old_pose[first_id][0], old_pose[first_id][1])
                second_old = RobotState(
                    second_id, old_pose[second_id][0], old_pose[second_id][1]
                )
                old_gap = self.geodesic_states(first_old, second_old)
                if gap > old_gap + 1e-9:
                    continue
                if not first.active and not second.active:
                    continue
                if not first.active:
                    yielder = second
                elif not second.active:
                    yielder = first
                elif first.speed_cm_s > second.speed_cm_s:
                    yielder = first
                elif second.speed_cm_s > first.speed_cm_s:
                    yielder = second
                else:
                    yielder = second
                old_de, old_progress = old_pose[yielder.robot_id]
                yielder.de = old_de
                yielder.progress_cm = old_progress
                yielder.speed_cm_s = 0.0
                if yielder.robot_id not in collided:
                    yielder.collisions += 1
                collided.add(first_id)
                collided.add(second_id)

    def _check_captures(self) -> None:
        if self.phase != PHASE_PURSUIT:
            return
        for robber_id in ROBBERS:
            robber = self.robots[robber_id]
            if not robber.active or not robber.on_track:
                robber.capture_hold_s = 0.0
                continue
            in_range = all(
                self.geodesic_states(self.robots[cop_id], robber)
                <= self.capture_radius_cm
                for cop_id in COPS
            )
            robber.capture_hold_s = (
                robber.capture_hold_s + self.tau if in_range else 0.0
            )
            if robber.capture_hold_s + 1e-9 >= self.capture_hold_s:
                robber.active = False
                robber.speed_cm_s = 0.0
                robber.requested_speed_cm_s = 0.0
                self.capture_events.append((robber_id, self.time_s))
                self._new_captures.append(robber_id)
                self._log("%s captured" % AGENT_NAMES[robber_id])

    def _rewards(self, before_distance: float) -> Dict[int, float]:
        reward_cfg = self.cfg["reward"]
        after_distance = self._team_distance()
        progress = (before_distance - after_distance) * float(
            reward_cfg["distance_progress"]
        )
        cop_reward = progress - float(reward_cfg["step_cost"])
        robber_reward = -progress + float(reward_cfg["survival_per_second"]) * self.tau

        capture_reward = float(reward_cfg["capture"]) * len(self._new_captures)
        cop_reward += capture_reward
        robber_reward -= capture_reward

        active_robbers = [r for r in ROBBERS if self.robots[r].active and self.robots[r].on_track]
        if len(active_robbers) == 2:
            spread = min(50.0, self.geodesic(active_robbers[0], active_robbers[1]))
            robber_reward += spread * float(reward_cfg["robber_spread"]) * self.tau

        rewards = {}
        for robot_id in AGENT_IDS:
            value = cop_reward if robot_id in COPS else robber_reward
            if robot_id in self._collision_ids:
                value -= float(reward_cfg["collision"])
            if robot_id in self._illegal_ids:
                value -= float(reward_cfg["illegal_action"])
            rewards[robot_id] = value
        return rewards

    def scripted_actions(self) -> Dict[int, int]:
        """Safe deterministic baseline for the GUI and smoke tests."""
        actions: Dict[int, int] = {}
        for robot in self.robots:
            if not robot.active or not robot.on_track:
                actions[robot.robot_id] = make_action(STRAIGHT, STOP)
                continue
            if self.phase == PHASE_PATROL:
                actions[robot.robot_id] = self._patrol_action(robot)
            elif robot.robot_id in COPS:
                actions[robot.robot_id] = self._scripted_cop_action(robot)
            else:
                actions[robot.robot_id] = self._scripted_robber_action(robot)
        return actions

    def _scripted_cop_action(self, robot: RobotState) -> int:
        targets = [
            self.robots[r]
            for r in ROBBERS
            if self.robots[r].active and self.robots[r].on_track
        ]
        if not targets:
            return make_action(self._fallback_turn(robot.de), STOP)
        target = min(targets, key=lambda r: self.geodesic_states(robot, r))
        best_turn = min(
            legal_turns(robot.de),
            key=lambda turn: self.distance_from_road_start(
                TRANSITION[robot.de][turn], target
            ),
        )
        distance = self.geodesic_states(robot, target)
        speed = CRUISE if distance < self.capture_radius_cm else FAST
        return make_action(best_turn, speed)

    def _scripted_robber_action(self, robot: RobotState) -> int:
        cops = [self.robots[c] for c in COPS if self.robots[c].active]
        partner_id = ROBBER_2 if robot.robot_id == ROBBER_1 else ROBBER_1
        partner = self.robots[partner_id]

        def score(turn: int) -> float:
            out = TRANSITION[robot.de][turn]
            ghost = RobotState(-1, out, 0.0)
            room = min(self.geodesic_states(ghost, cop) for cop in cops)
            if partner.active and partner.on_track:
                room += 0.15 * self.geodesic_states(ghost, partner)
            if turn == UTURN:
                room -= 6.0
            return room

        best_turn = max(legal_turns(robot.de), key=score)
        return make_action(best_turn, FAST)

    def info(self) -> dict:
        positions = {}
        for robot in self.robots:
            fraction = self.fraction(robot)
            x, y, heading = self.robot_pose(robot)
            positions[AGENT_NAMES[robot.robot_id]] = {
                "on_track": robot.on_track,
                "directed_edge": de_name(robot.de),
                # Keep the original API names as axle-referenced aliases.
                "progress_cm": robot.progress_cm,
                "fraction": fraction,
                "axle_progress_cm": robot.progress_cm,
                "axle_fraction": fraction,
                "body_center_progress_cm": min(
                    self.edge_length(robot.de),
                    robot.progress_cm + self.axle_to_center_cm,
                ),
                "x_cm": x,
                "y_cm": y,
                "heading_deg": heading,
            }
        return {
            "time_s": self.time_s,
            "phase": PHASE_NAMES[self.phase],
            "press_at_s": self.press_at_s,
            "pursuit_started_s": self.pursuit_started_s,
            "breakout_started_s": self.breakout_started_s,
            "captures": list(self.capture_events),
            "events": list(self._step_events),
            "measurement_source": "build/test.py",
            "outer_edge_cm": self.outer_edge_cm,
            "vertical_spoke_cm": self.edge_lengths_cm[4],
            "horizontal_spoke_cm": self.edge_lengths_cm[6],
            "positions": positions,
            "observation_size": self.observation_size,
            "n_actions": N_ACTIONS,
        }

    def summary(self) -> dict:
        return {
            "seed": self._seed,
            "time_s": round(self.time_s, 3),
            "phase": PHASE_NAMES[self.phase],
            "captures": [
                {"robot": AGENT_NAMES[robot_id], "time_s": round(t, 3)}
                for robot_id, t in self.capture_events
            ],
            "distances_cm": {
                AGENT_NAMES[r.robot_id]: round(r.distance_cm, 2) for r in self.robots
            },
            "collisions": {
                AGENT_NAMES[r.robot_id]: r.collisions for r in self.robots
            },
            "illegal_actions": {
                AGENT_NAMES[r.robot_id]: r.illegal_actions for r in self.robots
            },
        }


def run_scripted_episode(seed: int = 0, max_steps: Optional[int] = None) -> dict:
    env = PursuitCityRLEnv(seed=seed)
    steps = 0
    while True:
        _, _, terminated, truncated, _ = env.step(env.scripted_actions())
        steps += 1
        if terminated or truncated or (max_steps is not None and steps >= max_steps):
            return env.summary()


if __name__ == "__main__":
    print(json.dumps(run_scripted_episode(), indent=2))
