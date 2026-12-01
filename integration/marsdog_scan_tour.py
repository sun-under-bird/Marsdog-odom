"""Run a SCAN spatial tour on the Gazebo Marsdog velocity interface."""

import argparse
import json
import math
from pathlib import Path
import time

import cv2
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from robot_local_motion.action import ExecuteLocalMotion
from std_msgs.msg import Bool, String


# Circumscribed radius of the 0.36 m front, 0.21 m half-width Nav2 footprint.
MAP_WALL_CLEARANCE = 0.42
COMMAND_RANGES = json.loads(
    (Path(__file__).resolve().parents[1] / "config/marsdog_house_velocity.json").read_text()
)
MIN_LINEAR_SPEED, MAX_LINEAR_SPEED = COMMAND_RANGES["vx"]
MIN_ANGULAR_SPEED, MAX_ANGULAR_SPEED = COMMAND_RANGES["yaw"]


class ScanTour(Node):
    def __init__(self):
        super().__init__("marsdog_gazebo_scan_tour",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.client = ActionClient(self, ExecuteLocalMotion, "/robot_scan/execute")
        self.lease = self.create_publisher(String, "/robot_scan/lease", 10)
        self.create_subscription(TwistStamped, "/robot_scan/command", self.forward, 1)
        self.map_ready = False
        self.depth_ready = False
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clearance_map = self.create_publisher(OccupancyGrid, "/marsdog/scan_clearance_map", map_qos)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(Bool, "/scan_explore/grid_map/depth_ready", self.on_depth, 1)
        self.velocity = None
        self.goal_handle = None
        self.result = None
        self.forwarding = False
        self.next_lease = 0.0
        self.state = None

    def on_map(self, message):
        if (message.header.frame_id != "map" or not message.data
                or not math.isfinite(message.info.resolution) or message.info.resolution <= 0
                or len(message.data) != message.info.width * message.info.height):
            self.map_ready = False
            return
        cells = np.array(message.data, dtype=np.int8).reshape(message.info.height, message.info.width)
        # SCAN's planner mode checks only the centerline in its global map.
        # Supply occupied-cell clearance while retaining unknown cells as unknown.
        wall_distances = cv2.distanceTransform((cells < 50).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_5)
        cells[(cells >= 0) & (wall_distances * message.info.resolution <= MAP_WALL_CLEARANCE)] = 100
        message.data = cells.ravel().tolist()
        self.clearance_map.publish(message)
        self.map_ready = True

    def on_depth(self, message):
        self.depth_ready = message.data

    def on_feedback(self, message):
        state = message.feedback.state
        if state != self.state:
            self.get_logger().info(f"SCAN state {state}")
            self.state = state

    def forward(self, message):
        if not self.forwarding or self.count_publishers("/cmd_vel") != 1:
            return
        age = (self.get_clock().now() - Time.from_msg(message.header.stamp)).nanoseconds / 1e9
        linear, angular = message.twist.linear.x, message.twist.angular.z
        if (message.header.frame_id != "base_footprint" or not -0.05 <= age <= 0.4
                or not math.isfinite(linear) or not math.isfinite(angular)):
            return
        command = Twist()
        command.linear.x = min(MAX_LINEAR_SPEED, max(MIN_LINEAR_SPEED, linear))
        command.angular.z = min(MAX_ANGULAR_SPEED, max(MIN_ANGULAR_SPEED, angular))
        self.velocity.publish(command)

    def tick(self):
        now = time.monotonic()
        if self.goal_handle is not None and now >= self.next_lease:
            self.lease.publish(String(data=bytes(self.goal_handle.goal_id.uuid).hex()))
            self.next_lease = now + 0.1
        rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, predicate, seconds, description):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(description)
            self.tick()

    def ready(self):
        return (self.map_ready and self.depth_ready and self.client.server_is_ready()
                and self.get_clock().now().nanoseconds >= 4_500_000_000
                and self.clearance_map.get_subscription_count() > 0
                and any(endpoint.node_name == "marsdog_gazebo_bridge"
                        for endpoint in self.get_subscriptions_info_by_topic("/cmd_vel")))

    def run(self, seconds):
        self.wait(self.ready, 35.0, "Missing Gazebo /cmd_vel, RTAB-Map map, or SCAN depth")
        if self.count_publishers("/cmd_vel") != 0:
            raise RuntimeError("Stop other /cmd_vel publishers before starting SCAN touring")
        self.velocity = self.create_publisher(Twist, "/cmd_vel", 1)
        request = ExecuteLocalMotion.Goal(
            mode="explore", target_source="scan", target_id="tour",
            parameters_json=json.dumps({
                "schema_version": 1, "timeout_sec": seconds + 12.0,
                "max_linear_speed": MAX_LINEAR_SPEED, "max_angular_speed": MAX_ANGULAR_SPEED,
            }),
        )
        pending = self.client.send_goal_async(request, feedback_callback=self.on_feedback)
        self.wait(pending.done, 5.0, "SCAN did not answer the touring request")
        handle = pending.result()
        if not handle.accepted:
            raise RuntimeError("SCAN rejected the touring request")
        self.goal_handle = handle
        self.result = handle.get_result_async()
        self.forwarding = True
        self.get_logger().info(f"SCAN tour accepted for {seconds:g} seconds")
        deadline = time.monotonic() + seconds
        while not self.result.done() and time.monotonic() < deadline:
            if self.count_publishers("/cmd_vel") > 1:
                raise RuntimeError("Another /cmd_vel publisher appeared during SCAN touring")
            self.tick()

    def stop(self):
        self.forwarding = False
        if self.velocity is not None and self.count_publishers("/cmd_vel") == 1:
            self.velocity.publish(Twist())
        if self.result is None:
            return
        if not self.result.done():
            self.goal_handle.cancel_goal_async()
            self.wait(self.result.done, 8.0, "SCAN did not report a terminal result after cancellation")
        result = self.result.result().result
        self.get_logger().info(f"SCAN result {result.outcome}, stop_confirmed={result.stop_confirmed}")
        if not result.stop_confirmed:
            raise RuntimeError("SCAN did not confirm a stop")
        if result.outcome not in ("SUCCEEDED", "CANCELED"):
            raise RuntimeError(f"SCAN tour ended with {result.outcome}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=60.0, help="Tour time in wall seconds")
    args = parser.parse_args()
    if not 1.0 <= args.seconds <= 7188.0:
        parser.error("--seconds must be between 1 and 7188")

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = ScanTour()
    try:
        try:
            node.run(args.seconds)
        except KeyboardInterrupt:
            pass
        finally:
            node.stop()
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
