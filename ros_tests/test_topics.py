"""Observe genuine ROS 2 messages from a second node in the same executor."""

import time
import unittest

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from aisle_rover.ros_node import RoverNode


class TopicTest(unittest.TestCase):
    def test_detour_publishes_sensor_update_new_path_and_arrival(self):
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        rover = RoverNode(period=0.004)
        self.addCleanup(rover.destroy_node)
        observer = rclpy.create_node("rover_test_observer")
        self.addCleanup(observer.destroy_node)
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        executor.add_node(observer)
        executor.add_node(rover)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        messages = {}
        subscriptions = []
        for name, kind, qos in [("map", OccupancyGrid, retained), ("path", Path, retained),
                                ("status", String, retained), ("odom", Odometry, 10),
                                ("cmd_vel", Twist, 10)]:
            messages[name] = []
            subscriptions.append(observer.create_subscription(
                kind, f"rover/{name}", messages[name].append, qos))

        # Start the mission only after every observer endpoint has discovered its writer.
        rover.timer.cancel()
        deadline = time.monotonic() + 7
        while not all(sub.get_publisher_count() for sub in subscriptions):
            self.assertLess(time.monotonic(), deadline, "DDS endpoints failed to match")
            executor.spin_once(timeout_sec=0.02)
        rover.timer.reset()
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if (messages["status"] and messages["status"][-1].data == "reached"
                    and messages["cmd_vel"] and messages["cmd_vel"][-1].linear.x == 0.0
                    and messages["odom"] and messages["odom"][-1].twist.twist.linear.x == 0.0):
                break
        self.assertEqual([msg.data for msg in messages["status"]], ["moving", "reached"])
        grids = messages["map"]
        self.assertEqual(len(grids), 2)
        box = 1 * grids[0].info.width + 4
        self.assertEqual([grid.data[box] for grid in grids], [0, 100])
        paths = [[(p.pose.position.x, p.pose.position.y) for p in msg.poses]
                 for msg in messages["path"]]
        self.assertEqual(len(paths), 2)
        self.assertIn((4.5, 1.5), paths[0])
        self.assertNotIn((4.5, 1.5), paths[1])
        self.assertIn((4.5, 3.5), paths[1])
        last = messages["odom"][-1]
        self.assertEqual((last.header.frame_id, last.child_frame_id), ("map", "base_link"))
        self.assertAlmostEqual(last.pose.pose.position.x, 7.5, delta=0.05)
        self.assertAlmostEqual(last.pose.pose.position.y, 1.5, delta=0.05)
        self.assertTrue(any(msg.linear.x > 0 for msg in messages["cmd_vel"]))
        self.assertTrue(any(abs(msg.angular.z) > 0 for msg in messages["cmd_vel"]))
        stop = messages["cmd_vel"][-1]
        self.assertEqual((stop.linear.x, stop.angular.z), (0.0, 0.0))
