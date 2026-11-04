#!/usr/bin/env python3
"""Simulated pneumatic vacuum gripper server for Gazebo Harmonic.

Exposes the exact ROS 2 service interface of the real cell's phidget_tool_driver:
  - /pneumatic_gripper/activate   (std_srvs/srv/Trigger)
  - /pneumatic_gripper/deactivate (std_srvs/srv/Trigger)

Under the hood, monitors TF (world -> <tf_prefix>white_vacuum_tool0) against live
3D fruit poses from Gazebo's PosePublisher (/model/fruit_*/pose) and drives the
per-fruit gz::sim::systems::DetachableJoint topics (/vacuum_gripper/<fruit>/attach
and /vacuum_gripper/<fruit>/detach).
"""

import math
from typing import Dict, Optional, Tuple

from geometry_msgs.msg import Pose, PoseStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
import tf2_ros


# Half-spine length (meters) along each model's local X axis for elongated fruits
MODEL_SPINE_HALF_LENGTH_X: Dict[str, float] = {
    "fruit_apple": 0.0,
    "fruit_banana": 0.060,
    "fruit_orange": 0.0,
    "fruit_lemon": 0.024,
}


def quat_rotate_x_axis(q) -> Tuple[float, float, float]:
    """Return unit local +X axis rotated by quaternion q (x, y, z, w)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return (
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + z * w),
        2.0 * (x * z - y * w),
    )


def point_to_fruit_distance(
    tcp_xyz: Tuple[float, float, float],
    fruit_name: str,
    fruit_pose: Pose,
) -> float:
    """Compute distance (m) from suction TCP to fruit center or spine segment."""
    cx = fruit_pose.position.x
    cy = fruit_pose.position.y
    cz = fruit_pose.position.z
    half_len = MODEL_SPINE_HALF_LENGTH_X.get(fruit_name, 0.0)
    if half_len <= 1e-6:
        return math.dist(tcp_xyz, (cx, cy, cz))

    ax, ay, az = quat_rotate_x_axis(fruit_pose.orientation)
    dx = tcp_xyz[0] - cx
    dy = tcp_xyz[1] - cy
    dz = tcp_xyz[2] - cz
    proj = max(-half_len, min(half_len, dx * ax + dy * ay + dz * az))
    nearest = (cx + proj * ax, cy + proj * ay, cz + proj * az)
    return math.dist(tcp_xyz, nearest)


class VacuumGripperServer(Node):
    """Bridges /pneumatic_gripper/{activate,deactivate} to Gazebo DetachableJoints."""

    def __init__(self) -> None:
        super().__init__("vacuum_gripper_server")

        self.declare_parameter("world_frame", "world")
        self.declare_parameter("tf_prefix", "")
        self.declare_parameter("tcp_frame", "egu50_tool0")
        self.declare_parameter("suction_distance_threshold", 0.080)
        self.declare_parameter(
            "graspable_models",
            ["fruit_apple", "fruit_banana", "fruit_orange", "fruit_lemon"],
        )

        self.world_frame: str = self.get_parameter("world_frame").value
        tf_prefix: str = self.get_parameter("tf_prefix").value
        tcp_frame_base: str = self.get_parameter("tcp_frame").value
        self.tcp_frame: str = (
            tcp_frame_base
            if tcp_frame_base.startswith(tf_prefix)
            else f"{tf_prefix}{tcp_frame_base}"
        )
        self.suction_threshold: float = float(
            self.get_parameter("suction_distance_threshold").value
        )
        self.models = list(self.get_parameter("graspable_models").value)

        self.vacuum_active: bool = False
        self.grasped_object: str = ""
        self.fruit_poses: Dict[str, Pose] = {}
        self.release_pulses_remaining: Dict[str, int] = {
            m: 12 for m in self.models
        }
        self.seen_models = set()

        # TF listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Per-fruit attach/detach publishers & PosePublisher subscribers
        self.attach_pubs = {}
        self.detach_pubs = {}
        self.pose_subs = {}
        for model_name in self.models:
            self.attach_pubs[model_name] = self.create_publisher(
                Empty, f"/vacuum_gripper/{model_name}/attach", 10
            )
            self.detach_pubs[model_name] = self.create_publisher(
                Empty, f"/vacuum_gripper/{model_name}/detach", 10
            )
            self.pose_subs[model_name] = self.create_subscription(
                PoseStamped,
                f"/model/{model_name}/pose",
                lambda msg, name=model_name: self._on_fruit_pose(name, msg),
                10,
            )

        # Diagnostic state topics
        self.active_pub = self.create_publisher(
            Bool, "/pneumatic_gripper/active", 10
        )
        self.grasped_pub = self.create_publisher(
            String, "/pneumatic_gripper/grasped_object", 10
        )

        # Standard real-cell Trigger services
        self.activate_srv = self.create_service(
            Trigger, "/pneumatic_gripper/activate", self._handle_activate
        )
        self.deactivate_srv = self.create_service(
            Trigger, "/pneumatic_gripper/deactivate", self._handle_deactivate
        )

        # Monitor egu50_joint to automatically latch/detach when GripperActionController is commanded
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)

        # 20 Hz suction contact & startup release loop
        self.timer = self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f"VacuumGripperServer ready: TCP='{self.tcp_frame}' in '{self.world_frame}', "
            f"threshold={self.suction_threshold:.3f} m, models={self.models}"
        )

    def _on_fruit_pose(self, model_name: str, msg: PoseStamped) -> None:
        self.fruit_poses[model_name] = msg.pose
        if model_name not in self.seen_models:
            self.seen_models.add(model_name)
            if not self.vacuum_active:
                # Newly spawned fruit: immediately release Gazebo's initial DetachableJoint
                self.release_pulses_remaining[model_name] = 15
                self.detach_pubs[model_name].publish(Empty())
                self.get_logger().info(
                    f"Detected spawned model '{model_name}'; releasing initial DetachableJoint."
                )

    def _lookup_tcp_xyz(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.world_frame,
                self.tcp_frame,
                Time(),
                timeout=Duration(seconds=0.02),
            )
            t = tf_msg.transform.translation
            return (t.x, t.y, t.z)
        except tf2_ros.TransformException:
            return None

    def _find_closest_fruit(
        self, tcp_xyz: Tuple[float, float, float]
    ) -> Tuple[Optional[str], float]:
        best_model: Optional[str] = None
        best_dist: float = float("inf")
        for model_name, pose in self.fruit_poses.items():
            d = point_to_fruit_distance(tcp_xyz, model_name, pose)
            if d < best_dist:
                best_dist = d
                best_model = model_name
        return best_model, best_dist

    def _attach_model(self, model_name: str, dist: float) -> None:
        self.release_pulses_remaining[model_name] = 0
        self.attach_pubs[model_name].publish(Empty())
        self.grasped_object = model_name
        self.get_logger().info(
            f"Vacuum grasped '{model_name}' at TCP distance {dist:.3f} m."
        )

    def _handle_activate(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.vacuum_active = True
        if self.grasped_object:
            response.success = True
            response.message = (
                f"Vacuum already active; holding '{self.grasped_object}'."
            )
            return response

        tcp_xyz = self._lookup_tcp_xyz()
        if tcp_xyz is not None:
            closest, dist = self._find_closest_fruit(tcp_xyz)
            if closest is not None and dist <= self.suction_threshold:
                self._attach_model(closest, dist)
                response.success = True
                response.message = (
                    f"Vacuum activated; grasped '{closest}' (d={dist:.3f} m)."
                )
                return response

        response.success = True
        response.message = (
            "Vacuum activated (suction armed; will latch on contact within "
            f"{self.suction_threshold:.3f} m)."
        )
        self.get_logger().info(response.message)
        return response

    def _handle_deactivate(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        prev_obj = self.grasped_object
        self.vacuum_active = False
        self.grasped_object = ""

        for model_name, pub in self.detach_pubs.items():
            pub.publish(Empty())
            self.release_pulses_remaining[model_name] = 4

        response.success = True
        if prev_obj:
            response.message = f"Vacuum deactivated; released '{prev_obj}'."
        else:
            response.message = "Vacuum deactivated."
        self.get_logger().info(response.message)
        return response

    def _on_joint_states(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            if "egu50_joint" in name and not name.endswith("mimic"):
                if pos > 0.02 and not self.vacuum_active:
                    self._handle_activate(Trigger.Request(), Trigger.Response())
                elif pos < 0.015 and self.vacuum_active:
                    self._handle_deactivate(Trigger.Request(), Trigger.Response())
                break

    def _on_timer(self) -> None:
        # Handle startup / post-deactivation detach pulses when vacuum is off
        if not self.vacuum_active:
            for model_name, count in list(self.release_pulses_remaining.items()):
                if count > 0:
                    self.detach_pubs[model_name].publish(Empty())
                    self.release_pulses_remaining[model_name] = count - 1
        elif not self.grasped_object:
            # Vacuum pump is armed: latch onto the first fruit contacted by the suction cup
            tcp_xyz = self._lookup_tcp_xyz()
            if tcp_xyz is not None:
                closest, dist = self._find_closest_fruit(tcp_xyz)
                if closest is not None and dist <= self.suction_threshold:
                    self._attach_model(closest, dist)
        else:
            # Keep re-asserting attach briefly in case bridge connected right at grasp instant
            self.attach_pubs[self.grasped_object].publish(Empty())

        # Publish status
        active_msg = Bool()
        active_msg.data = self.vacuum_active
        self.active_pub.publish(active_msg)

        grasped_msg = String()
        grasped_msg.data = self.grasped_object
        self.grasped_pub.publish(grasped_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VacuumGripperServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
