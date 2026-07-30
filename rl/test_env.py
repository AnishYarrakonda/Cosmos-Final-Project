"""Fast gates for the measured, trainable Pursuit City environment."""

import math
import unittest

from rl.env import (
    AGENT_IDS,
    COP_1,
    COP_2,
    CRUISE,
    N_ACTIONS,
    PHASE_PATROL,
    PHASE_PURSUIT,
    ROBBER_1,
    ROBBER_2,
    STOP,
    STRAIGHT,
    PursuitCityRLEnv,
    make_action,
)


class RLEnvironmentTests(unittest.TestCase):
    def make_env(self, seed=3):
        return PursuitCityRLEnv(seed=seed, domain_randomization=False)

    def test_measurements_match_physical_patrol_program(self):
        env = self.make_env()
        expected_outer = 35.0 + 12.0 + 2.0 * 5.0 * math.pi
        self.assertAlmostEqual(env.outer_edge_cm, expected_outer, places=6)
        self.assertAlmostEqual(env.quarter_arc_cm, 5.0 * math.pi, places=6)
        self.assertEqual(env.measured_corner_radius_cm, 10.0)
        # Rendering compresses the radius to close the independently measured
        # 30.5 cm spoke and 12 cm short section without changing road progress.
        self.assertAlmostEqual(env.track_corner_radius_cm, 9.25, places=6)
        self.assertEqual(env.edge_lengths_cm[4:6], (35.0, 35.0))
        self.assertEqual(env.edge_lengths_cm[6:8], (30.5, 30.5))
        self.assertEqual(env.wheel_diameter_cm, 4.35)
        self.assertEqual(env.wheel_track_cm, 9.0)
        self.assertEqual(env.wheel_outside_width_cm, 10.0)
        self.assertEqual(env.robot_length_cm, 11.5)
        self.assertEqual(env.robot_width_cm, 10.0)
        self.assertEqual(env.chassis_length_cm, 11.0)
        self.assertEqual(env.huskylens_overhang_cm, 0.5)
        self.assertEqual(env.line_sensor_to_axle_cm, 5.5)
        self.assertEqual(env.axle_to_front_cm, 9.5)
        self.assertEqual(env.axle_to_rear_cm, 2.0)
        self.assertEqual(env.axle_to_center_cm, 3.75)
        self.assertAlmostEqual(env.speeds_cm_s[1], 100.0 / 10.5)
        self.assertAlmostEqual(env.speeds_cm_s[2], 100.0 / 4.94)
        self.assertAlmostEqual(env.speeds_cm_s[3], 100.0 / 3.10)
        self.assertEqual(env.pivot_rate_deg_s, 100.0)

    def test_measured_building_and_bank_geometry(self):
        env = self.make_env()
        self.assertEqual(env.track_line_width_cm, 1.6)
        self.assertEqual(env.building_outer_length_cm, 27.0)
        self.assertEqual(env.building_outer_width_cm, 12.0)
        self.assertEqual(env.building_inner_length_cm, 21.5)
        self.assertEqual(env.building_inner_width_cm, 6.5)
        self.assertAlmostEqual(env.building_center_x_cm, 15.2)
        self.assertAlmostEqual(env.building_north_y_cm, -5.95)
        self.assertAlmostEqual(env.building_south_y_cm, -32.95)
        self.assertAlmostEqual(env.bank_start_xy_cm[0][0], 15.2)
        self.assertAlmostEqual(env.bank_start_xy_cm[0][1], -9.45)
        self.assertAlmostEqual(env.bank_start_xy_cm[1][1], -21.95)
        self.assertAlmostEqual(
            env.bank_fraction, env.measured_bank_fraction, places=7
        )

    def test_render_pose_uses_the_same_graph_position_as_odometry(self):
        env = self.make_env()
        expected_nodes = (
            (0.0, 35.0),
            (30.5, 0.0),
            (0.0, -35.0),
            (-30.5, 0.0),
            (0.0, 0.0),
        )
        self.assertEqual(env.node_xy_cm, expected_nodes)

        for edge, (tail, head) in enumerate(
            (
                (0, 1),
                (1, 2),
                (2, 3),
                (3, 0),
                (0, 4),
                (4, 2),
                (1, 4),
                (4, 3),
            )
        ):
            start = env.track_pose(edge * 2, 0.0)
            finish = env.track_pose(edge * 2, 1.0)
            self.assertAlmostEqual(start[0], expected_nodes[tail][0], places=7)
            self.assertAlmostEqual(start[1], expected_nodes[tail][1], places=7)
            self.assertAlmostEqual(finish[0], expected_nodes[head][0], places=7)
            self.assertAlmostEqual(finish[1], expected_nodes[head][1], places=7)

            reverse_start = env.track_pose(edge * 2 + 1, 0.0)
            reverse_finish = env.track_pose(edge * 2 + 1, 1.0)
            self.assertAlmostEqual(
                reverse_start[0], expected_nodes[head][0], places=7
            )
            self.assertAlmostEqual(
                reverse_start[1], expected_nodes[head][1], places=7
            )
            self.assertAlmostEqual(
                reverse_finish[0], expected_nodes[tail][0], places=7
            )
            self.assertAlmostEqual(
                reverse_finish[1], expected_nodes[tail][1], places=7
            )

        # N>E follows the photographed cusp, short top, outer curve, then
        # the 35 cm right-hand straight. Fractions are physical arc length,
        # not an arbitrary Bezier parameter.
        after_first_arc = env.track_pose(
            0, env.quarter_arc_cm / env.outer_edge_cm
        )
        self.assertAlmostEqual(after_first_arc[0], 9.25, places=6)
        self.assertAlmostEqual(after_first_arc[1], 44.25, places=6)
        self.assertAlmostEqual(after_first_arc[2], 0.0, places=6)

    def test_robot_pose_offsets_axle_to_geometric_body_center(self):
        env = self.make_env()
        env.reset(seed=8)
        up_pose = env.robot_pose(env.robots[COP_1])
        down_pose = env.robot_pose(env.robots[COP_2])
        # Both axles start 3 cm from the origin. Their complete-envelope
        # centers are another 3.75 cm forward.
        self.assertAlmostEqual(up_pose[0], 0.0, places=7)
        self.assertAlmostEqual(up_pose[1], 6.75, places=7)
        self.assertAlmostEqual(down_pose[0], 0.0, places=7)
        self.assertAlmostEqual(down_pose[1], -6.75, places=7)

    def test_reset_has_two_patrolling_cops_and_two_parked_robbers(self):
        env = self.make_env()
        observations, info = env.reset(seed=8)
        self.assertEqual(env.phase, PHASE_PATROL)
        self.assertTrue(env.robots[COP_1].on_track)
        self.assertTrue(env.robots[COP_2].on_track)
        self.assertFalse(env.robots[ROBBER_1].on_track)
        self.assertFalse(env.robots[ROBBER_2].on_track)
        self.assertEqual(set(observations), set(AGENT_IDS))
        self.assertEqual(info["n_actions"], N_ACTIONS)

    def test_observations_and_action_masks_are_fixed_size(self):
        env = self.make_env()
        observations, _ = env.reset()
        sizes = {len(item["vector"]) for item in observations.values()}
        self.assertEqual(sizes, {env.observation_size})
        for robot_id, item in observations.items():
            self.assertEqual(len(item["action_mask"]), N_ACTIONS)
            if robot_id in (ROBBER_1, ROBBER_2):
                self.assertFalse(any(item["action_mask"]))
            else:
                self.assertTrue(any(item["action_mask"]))

    def test_patrol_moves_and_operator_can_start_pursuit(self):
        env = self.make_env()
        for _ in range(50):
            env.step(env.scripted_actions())
        self.assertGreater(env.robots[COP_1].distance_cm, 0.0)
        self.assertGreater(env.robots[COP_2].distance_cm, 0.0)
        env.force_pursuit()
        self.assertEqual(env.phase, PHASE_PURSUIT)
        self.assertEqual(env.pursuit_started_s, env.time_s)

    def test_robbers_leave_bank_after_pursuit(self):
        env = self.make_env()
        env.force_pursuit()
        # Worst case: the 20 s breakout patience plus the measured 6.1 s
        # bank-to-line acquisition maneuver.
        for _ in range(160):
            env.step(env.scripted_actions())
        self.assertTrue(env.robots[ROBBER_1].released)
        self.assertTrue(env.robots[ROBBER_2].released)
        self.assertTrue(env.robots[ROBBER_1].on_track)
        self.assertTrue(env.robots[ROBBER_2].on_track)

    def test_capture_requires_both_cops_and_hold_time(self):
        env = self.make_env()
        env.force_pursuit()
        robber = env.robots[ROBBER_1]
        robber.on_track = True
        robber.released = True
        robber.de = 0
        robber.progress_cm = 10.0
        env.robots[COP_1].de = 7
        env.robots[COP_1].progress_cm = 10.0
        env.robots[COP_2].de = 8
        env.robots[COP_2].progress_cm = 10.0
        stop = {robot_id: make_action(STRAIGHT, STOP) for robot_id in AGENT_IDS}
        env.step(stop)
        self.assertTrue(robber.active)
        for _ in range(3):
            env.step(stop)
        self.assertFalse(robber.active)

    def test_illegal_action_falls_back_and_is_penalized(self):
        env = PursuitCityRLEnv(
            seed=3, domain_randomization=False, train_patrol=True
        )
        actions = env.scripted_actions()
        actions[COP_1] = 999
        _, rewards, _, _, _ = env.step(actions)
        self.assertEqual(env.robots[COP_1].illegal_actions, 1)
        self.assertLess(rewards[COP_1], rewards[COP_2])

    def test_seeded_rollout_is_deterministic(self):
        first = PursuitCityRLEnv(seed=42)
        second = PursuitCityRLEnv(seed=42)
        for _ in range(80):
            first.step(first.scripted_actions())
            second.step(second.scripted_actions())
        first_state = [
            (r.de, round(r.progress_cm, 8), round(r.speed_cm_s, 8))
            for r in first.robots
        ]
        second_state = [
            (r.de, round(r.progress_cm, 8), round(r.speed_cm_s, 8))
            for r in second.robots
        ]
        self.assertEqual(first_state, second_state)


if __name__ == "__main__":
    unittest.main(verbosity=2)
