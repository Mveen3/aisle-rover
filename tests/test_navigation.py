import math
import subprocess
import unittest

from aisle_rover.navigation import Mission, steer
from aisle_rover.planner import executable
from aisle_rover.world import Command, Pose, SCENARIOS, STOP, TRACK, World, odometry


class MotionTests(unittest.TestCase):
    def test_wheels_move_straight_and_spin(self):
        start = Pose(1.5, 1.5)
        self.assertEqual(odometry(start, 0.4, 0.4), Pose(1.9, 1.5))
        turned = odometry(start, -TRACK * math.pi / 4, TRACK * math.pi / 4)
        self.assertAlmostEqual(turned.yaw, math.pi / 2)
        self.assertEqual((turned.x, turned.y), (start.x, start.y))

    def test_quarter_circle_wheel_odometry(self):
        # A left turn around a one-meter radius from an east-facing start.
        left = (1 - TRACK / 2) * math.pi / 2
        right = (1 + TRACK / 2) * math.pi / 2
        pose = odometry(Pose(0, 0), left, right)
        self.assertAlmostEqual(pose.x, 1)
        self.assertAlmostEqual(pose.y, 1)
        self.assertAlmostEqual(pose.yaw, math.pi / 2)

    def test_controller_turns_before_driving_and_stops_at_waypoint(self):
        start = Pose(1.5, 1.5)
        self.assertEqual(steer(start, (1, 1)), STOP)
        self.assertEqual(steer(start, (2, 1)), Command(linear=0.8))
        turn = steer(start, (1, 2))
        self.assertEqual(turn.linear, 0)
        self.assertGreater(turn.angular, 0)

    def test_beam_observes_only_what_is_in_front_and_in_range(self):
        world = World(SCENARIOS["detour"])
        self.assertIsNone(world.forward_range())
        world.pose = Pose(3.5, 1.5)
        self.assertAlmostEqual(world.forward_range(), 0.5)
        world.pose = Pose(3.5, 1.5, math.pi)
        self.assertIsNone(world.forward_range())

    def test_body_radius_detects_contact_before_center_enters_box(self):
        world = World(SCENARIOS["detour"])
        self.assertTrue(world.touches_obstacle(Pose(3.81, 1.5)))
        self.assertFalse(world.touches_obstacle(Pose(3.79, 1.5)))

    def test_cli_distinguishes_no_path_from_invalid_input(self):
        for text, code in [("0 0 2 0\n.#.\n", 1), ("bad header\n", 2)]:
            with self.subTest(code=code):
                result = subprocess.run([executable()], input=text, text=True, capture_output=True)
                self.assertEqual(result.returncode, code)


class MissionTests(unittest.TestCase):
    def test_clear_aisle(self):
        mission = Mission("clear")
        mission.run()
        self.assertEqual(mission.nav.status, "reached")
        self.assertEqual(mission.nav.discoveries, [])
        self.assertEqual(len(mission.nav.plans), 1)
        self.assertLess(mission.summary()["goal_error_m"], 0.05)
        self.assertEqual(mission.velocity, STOP)

    def test_hidden_box_is_learned_and_detour_is_followed(self):
        mission = Mission("detour")
        box = (4, 1)
        self.assertNotIn(box, mission.nav.occupied)
        self.assertIn(box, mission.nav.plans[0])
        while not mission.nav.discoveries and mission.nav.status == "moving":
            mission.step()
        self.assertEqual(mission.nav.discoveries, [box])
        self.assertIn(box, mission.nav.occupied)
        self.assertNotIn(box, mission.nav.plans[-1])
        self.assertEqual(mission.velocity, STOP)
        mission.run()
        self.assertEqual(len(mission.nav.plans), 2)
        self.assertEqual(mission.nav.status, "reached")
        self.assertIn((4, 3), {pose.cell for pose in mission.trail})
        self.assertTrue(all(not mission.world.touches_obstacle(p) for p in mission.trail))
        self.assertLess(mission.summary()["goal_error_m"], 0.05)
        self.assertEqual(mission.velocity, STOP)

    def test_unreachable_stays_stopped(self):
        mission = Mission("blocked")
        mission.run()
        self.assertEqual(mission.nav.status, "unreachable")
        self.assertEqual(mission.nav.plans[-1], [])
        self.assertEqual(mission.nav.discoveries, [(4, 1)])
        stopped = mission.world.pose
        for _ in range(5):
            mission.step()
            self.assertEqual(mission.velocity, STOP)
            self.assertEqual(mission.world.pose, stopped)
        self.assertFalse(mission.world.touches_obstacle(stopped))
