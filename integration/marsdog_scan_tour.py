"""Run a SCAN tour or execute RViz goals in the Gazebo house."""

import argparse
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from robot_local_motion.action import ExecuteLocalMotion
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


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
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(Bool, "/scan_explore/grid_map/depth_ready", self.on_depth, 1)
        self.velocity = None
        self.goal_handle = None
        self.result = None
        self.forwarding = False
        self.next_lease = 0.0
        self.state = None
        self.pending_goal = None

    def on_map(self, message):
        self.map_ready = (
            message.header.frame_id == "map"
            and bool(message.data)
            and math.isfinite(message.info.resolution)
            and message.info.resolution > 0
            and len(message.data) == message.info.width * message.info.height
        )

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
                and any(endpoint.node_name == "marsdog_gazebo_bridge"
                        for endpoint in self.get_subscriptions_info_by_topic("/cmd_vel")))

    def on_goal(self, goal):
        point = goal.pose.position
        if goal.header.frame_id != "map" or not all(math.isfinite(v) for v in (point.x, point.y)):
            self.get_logger().warning("Select a finite SCAN goal in the map frame")
            return
        if self.velocity is not None or self.pending_goal is not None:
            self.get_logger().warning("Wait for the current SCAN goal to finish")
            return
        self.pending_goal = goal

    def listen_for_goals(self, seconds):
        from tf2_geometry_msgs import do_transform_point

        buffer = Buffer(node=self)
        self.tf_listener = TransformListener(buffer, self)
        self.create_subscription(PoseStamped, "/marsdog/scan_goal", self.on_goal, 1)
        self.get_logger().info("Select a SCAN target with RViz 2D Goal Pose")
        while rclpy.ok():
            self.tick()
            if self.pending_goal is None:
                continue
            try:
                self.wait(lambda: buffer.can_transform("odom", "map", Time()), 5.0,
                          "Waiting for RTAB-Map localization timed out (map to odom transform)")
                point = self.pending_goal.pose.position
                selected = PointStamped(header=self.pending_goal.header, point=Point(x=point.x, y=point.y))
                transform = buffer.lookup_transform("odom", "map", Time())
                transformed = do_transform_point(selected, transform)
                goal = PoseStamped(header=transformed.header)
                goal.header.stamp = self.get_clock().now().to_msg()
                goal.pose.position = transformed.point
                goal.pose.orientation.w = 1.0
                self.run(seconds, goal)
            except (TransformException, RuntimeError) as error:
                self.get_logger().error(str(error))
            finally:
                self.pending_goal = None

    def run(self, seconds, goal=None):
        self.wait(self.ready, 35.0, "Missing Gazebo /cmd_vel, RTAB-Map map, or SCAN depth")
        if self.count_publishers("/cmd_vel") != 0:
            raise RuntimeError("Stop other /cmd_vel publishers before starting SCAN motion")
        self.velocity = self.create_publisher(Twist, "/cmd_vel", 1)
        mode = "explore" if goal is None else "follow"
        request = ExecuteLocalMotion.Goal(
            mode=mode, target_source="scan" if goal is None else "rviz",
            target_id="tour" if goal is None else "fixed_point",
            parameters_json=json.dumps({
                "schema_version": 1, "timeout_sec": seconds + 12.0,
                "max_linear_speed": MAX_LINEAR_SPEED, "max_angular_speed": MAX_ANGULAR_SPEED,
            }),
        )
        if goal is not None:
            request.goal = goal
        try:
            pending = self.client.send_goal_async(request, feedback_callback=self.on_feedback)
            self.wait(pending.done, 5.0, "SCAN did not answer the motion request")
            handle = pending.result()
            if not handle.accepted:
                raise RuntimeError("SCAN rejected the motion request")
            self.goal_handle = handle
            self.result = handle.get_result_async()
            self.forwarding = True
            self.get_logger().info(f"SCAN {mode} accepted for {seconds:g} seconds")
            deadline = time.monotonic() + seconds
            while not self.result.done() and time.monotonic() < deadline:
                if self.count_publishers("/cmd_vel") > 1:
                    raise RuntimeError("Another /cmd_vel publisher appeared during SCAN motion")
                self.tick()
            if goal is not None and not self.result.done():
                raise RuntimeError(f"SCAN did not reach the RViz goal within {seconds:g} seconds")
        finally:
            try:
                self.stop()
            finally:
                self.destroy_publisher(self.velocity)
                self.velocity = self.goal_handle = self.result = self.state = None
                self.next_lease = 0.0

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
            raise RuntimeError(f"SCAN motion ended with {result.outcome}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=60.0, help="Wall-second limit per task")
    parser.add_argument("--rviz-goal", action="store_true", help="Wait for 2D Goal Pose instead of touring")
    args = parser.parse_args()
    if not 1.0 <= args.seconds <= 7188.0:
        parser.error("--seconds must be between 1 and 7188")

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = ScanTour()
    try:
        if args.rviz_goal:
            node.listen_for_goals(args.seconds)
        else:
            node.run(args.seconds)
    except KeyboardInterrupt:
        pass
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
