"""Publish a running simulation as standard ROS 2 navigation messages."""

from math import cos, sin

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .navigation import Mission
from .world import SCENARIOS, center


class RoverNode(Node):
    def __init__(self, scenario="detour", period=0.01):
        super().__init__("aisle_rover")
        scenario = self.declare_parameter("scenario", scenario).value
        if scenario not in SCENARIOS:
            raise ValueError(f"scenario must be one of {', '.join(SCENARIOS)}")
        self.mission = Mission(scenario)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "rover/map", retained)
        self.path_pub = self.create_publisher(Path, "rover/path", retained)
        self.status_pub = self.create_publisher(String, "rover/status", retained)
        self.odom_pub = self.create_publisher(Odometry, "rover/odom", 10)
        self.cmd_pub = self.create_publisher(Twist, "rover/cmd_vel", 10)
        self.last_map_size = self.last_plan_count = -1
        self.last_status = None
        self.timer = self.create_timer(period, self.tick)

    def tick(self):
        self.mission.step()
        nav = self.mission.nav
        stamp = self.get_clock().now().to_msg()
        cmd = Twist()
        cmd.linear.x = self.mission.velocity.linear
        cmd.angular.z = self.mission.velocity.angular
        self.cmd_pub.publish(cmd)

        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = "map", "base_link"
        odom.header.stamp = stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = nav.pose.x, nav.pose.y
        odom.pose.pose.orientation.z = sin(nav.pose.yaw / 2)
        odom.pose.pose.orientation.w = cos(nav.pose.yaw / 2)
        odom.twist.twist = cmd  # Ideal wheel travel reproduces the applied velocity.
        self.odom_pub.publish(odom)

        if len(nav.occupied) != self.last_map_size:
            grid = OccupancyGrid()
            grid.header = odom.header
            grid.info.resolution = 1.0
            grid.info.width, grid.info.height = nav.width, nav.height
            grid.info.origin.orientation.w = 1.0
            grid.data = [100 if c == "#" else 0 for row in nav.grid() for c in row]
            self.map_pub.publish(grid)
            self.last_map_size = len(nav.occupied)

        if len(nav.plans) != self.last_plan_count:
            path = Path()
            path.header = odom.header
            for cell in nav.plans[-1]:
                target = PoseStamped()
                target.header = path.header
                target.pose.position.x, target.pose.position.y = center(cell)
                target.pose.orientation.w = 1.0
                path.poses.append(target)
            self.path_pub.publish(path)
            self.last_plan_count = len(nav.plans)

        if nav.status != self.last_status:
            self.status_pub.publish(String(data=nav.status))
            self.get_logger().info(nav.status)
            self.last_status = nav.status
        if nav.status != "moving":
            self.timer.cancel()


def main():
    rclpy.init()
    node = None
    try:
        node = RoverNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
