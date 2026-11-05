#!/usr/bin/env python3
"""Simulated Schunk EGU 50 parallel electric gripper server for Gazebo Harmonic.

Exposes the ROS 2 service interface and joint-state monitoring for the cell's
Schunk EGU 50 2-finger parallel gripper equipped with 10.5 cm block fingers:
  - /egu50_gripper/activate   (std_srvs/srv/Trigger) -> Grasp object between jaws
  - /egu50_gripper/deactivate (std_srvs/srv/Trigger) -> Release object
  - /egu50_gripper/grasp      (std_srvs/srv/Trigger alias)
  - /egu50_gripper/release    (std_srvs/srv/Trigger alias)

Under the hood:
1. Monitors TF (world -> <tf_prefix>egu50_tool0) against live 3D fruit poses
   from Gazebo's PosePublisher (/model/fruit_*/pose).
2. Monitors /joint_states for egu50_joint:
   - When closing (joint position > close_joint_threshold) with an object between jaws,
     latches the object via Gazebo's DetachableJoint.
   - When opening (joint position < open_joint_threshold), detaches and releases the object.
3. Drives per-fruit gz::sim::systems::DetachableJoint topics
   (/vacuum_gripper/<fruit>/attach and /vacuum_gripper/<fruit>/detach).
4. Provides legacy /pneumatic_gripper/{activate,deactivate} aliases for backward
   compatibility with older cell scripts.
"""

import math
from typing import Dict, List, Optional, Set, Tuple

from geometry_msgs.msg import Pose, PoseStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64, String
from std_srvs.srv import Trigger
import tf2_ros


# Half-spine length (meters) along each model's local X axis for elongated objects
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
    """Compute distance (m) from gripper TCP to fruit center or spine segment."""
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


class EGU50GripperServer(Node):
    """Bridges Schunk EGU 50 parallel gripper commands to Gazebo DetachableJoints."""

    def __init__(self) -> None:
        super().__init__("egu50_gripper_server")

        # Configuration parameters
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("tf_prefix", "")
        self.declare_parameter("tcp_frame", "egu50_tool0")
        self.declare_parameter("grasp_distance_threshold", 0.075)
        # Backward-compatibility alias for launch files that pass suction_distance_threshold
        self.declare_parameter("suction_distance_threshold", 0.075)
        self.declare_parameter("close_joint_threshold", 0.020)
        self.declare_parameter("open_joint_threshold", 0.015)
        self.declare_parameter("joint_name", "egu50_joint")
        self.declare_parameter(
            "graspable_models",
            ["fruit_apple", "fruit_banana", "fruit_orange", "fruit_lemon"],
        )
        self.declare_parameter("attach_topic_prefix", "/vacuum_gripper")

        self.world_frame: str = self.get_parameter("world_frame").value
        tf_prefix: str = self.get_parameter("tf_prefix").value
        tcp_frame_base: str = self.get_parameter("tcp_frame").value
        self.tcp_frame: str = (
            tcp_frame_base
            if tcp_frame_base.startswith(tf_prefix)
            else f"{tf_prefix}{tcp_frame_base}"
        )

        # Grasp distance threshold: prefer grasp_distance_threshold, fallback to suction_distance_threshold
        grasp_thresh_val = float(self.get_parameter("grasp_distance_threshold").value)
        suction_thresh_val = float(self.get_parameter("suction_distance_threshold").value)
        self.grasp_threshold: float = (
            suction_thresh_val if self.has_parameter("suction_distance_threshold")
            and suction_thresh_val != 0.075 and grasp_thresh_val == 0.075
            else grasp_thresh_val
        )

        self.close_joint_threshold: float = float(self.get_parameter("close_joint_threshold").value)
        self.open_joint_threshold: float = float(self.get_parameter("open_joint_threshold").value)
        self.joint_name: str = self.get_parameter("joint_name").value
        self.models: List[str] = list(self.get_parameter("graspable_models").value)
        self.topic_prefix: str = self.get_parameter("attach_topic_prefix").value.rstrip("/")

        # Internal state
        self.grasp_active: bool = False
        self.gripper_closed: bool = False
        self.joint_physically_closed: bool = False
        self.service_activated: bool = False
        self.grasped_object: str = ""
        self.current_joint_pos: float = 0.0
        self.fruit_poses: Dict[str, Pose] = {}
        self.release_pulses_remaining: Dict[str, int] = {m: 12 for m in self.models}
        self.seen_models: Set[str] = set()

        # TF listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Per-fruit attach/detach publishers & PosePublisher subscribers
        self.attach_pubs: Dict[str, rclpy.publisher.Publisher] = {}
        self.detach_pubs: Dict[str, rclpy.publisher.Publisher] = {}
        self.pose_subs: Dict[str, rclpy.subscription.Subscription] = {}
        for model_name in self.models:
            self.attach_pubs[model_name] = self.create_publisher(
                Empty, f"{self.topic_prefix}/{model_name}/attach", 10
            )
            self.detach_pubs[model_name] = self.create_publisher(
                Empty, f"{self.topic_prefix}/{model_name}/detach", 10
            )
            self.pose_subs[model_name] = self.create_subscription(
                PoseStamped,
                f"/model/{model_name}/pose",
                lambda msg, name=model_name: self._on_fruit_pose(name, msg),
                10,
            )

        # Diagnostic state topics
        self.active_pub = self.create_publisher(Bool, "/egu50_gripper/active", 10)
        self.grasped_pub = self.create_publisher(String, "/egu50_gripper/grasped_object", 10)
        self.joint_pos_pub = self.create_publisher(Float64, "/egu50_gripper/jaw_position", 10)

        # Legacy diagnostic topics for backward compatibility
        self.legacy_active_pub = self.create_publisher(Bool, "/pneumatic_gripper/active", 10)
        self.legacy_grasped_pub = self.create_publisher(String, "/pneumatic_gripper/grasped_object", 10)

        # Standard EGU 50 Trigger services
        self.activate_srv = self.create_service(
            Trigger, "/egu50_gripper/activate", self._handle_activate
        )
        self.deactivate_srv = self.create_service(
            Trigger, "/egu50_gripper/deactivate", self._handle_deactivate
        )
        self.grasp_srv = self.create_service(
            Trigger, "/egu50_gripper/grasp", self._handle_activate
        )
        self.release_srv = self.create_service(
            Trigger, "/egu50_gripper/release", self._handle_deactivate
        )

        # Legacy service aliases for backward compatibility with older scripts
        self.legacy_activate_srv = self.create_service(
            Trigger, "/pneumatic_gripper/activate", self._handle_activate
        )
        self.legacy_deactivate_srv = self.create_service(
            Trigger, "/pneumatic_gripper/deactivate", self._handle_deactivate
        )

        # Monitor egu50_joint to automatically latch/detach when GripperActionController is commanded
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)

        # 20 Hz grasp maintenance & startup release timer loop
        self.timer = self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f"EGU50GripperServer ready: TCP='{self.tcp_frame}' in '{self.world_frame}', "
            f"grasp_threshold={self.grasp_threshold:.3f} m, models={self.models}"
        )

    def _on_fruit_pose(self, model_name: str, msg: PoseStamped) -> None:
        self.fruit_poses[model_name] = msg.pose
        if model_name not in self.seen_models:
            self.seen_models.add(model_name)
            if not self.grasp_active:
                # Newly spawned model: immediately release Gazebo's initial DetachableJoint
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
        self.grasp_active = True
        self.get_logger().info(
            f"EGU 50 jaws grasped '{model_name}' at TCP distance {dist:.3f} m."
        )

    def _detach_all(self) -> Optional[str]:
        prev_obj = self.grasped_object
        self.grasp_active = False
        self.grasped_object = ""
        for model_name, pub in self.detach_pubs.items():
            pub.publish(Empty())
            self.release_pulses_remaining[model_name] = 4
        if prev_obj:
            self.get_logger().info(f"EGU 50 jaws released '{prev_obj}'.")
        else:
            self.get_logger().info("EGU 50 jaws released (empty).")
        return prev_obj

    def _handle_activate(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.service_activated = True
        self.gripper_closed = True
        if self.grasped_object:
            response.success = True
            response.message = (
                f"EGU 50 gripper already grasping '{self.grasped_object}'."
            )
            return response

        tcp_xyz = self._lookup_tcp_xyz()
        if tcp_xyz is not None:
            closest, dist = self._find_closest_fruit(tcp_xyz)
            if closest is not None and dist <= self.grasp_threshold:
                self._attach_model(closest, dist)
                response.success = True
                response.message = (
                    f"EGU 50 gripper closed; grasped '{closest}' (d={dist:.3f} m)."
                )
                return response

        # Gripper closed on empty air or no fruit within grasp threshold
        self.grasp_active = True
        response.success = True
        response.message = (
            f"EGU 50 gripper closed (armed; will latch if object contacts jaws within "
            f"{self.grasp_threshold:.3f} m)."
        )
        self.get_logger().info(response.message)
        return response

    def _handle_deactivate(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.service_activated = False
        self.gripper_closed = False
        self.joint_physically_closed = False
        prev_obj = self._detach_all()
        response.success = True
        if prev_obj:
            response.message = f"EGU 50 gripper released '{prev_obj}'."
        else:
            response.message = "EGU 50 gripper opened."
        return response

    def _on_joint_states(self, msg: JointState) -> None:
        """Monitor egu50_joint position to trigger attach/detach automatically."""
        for name, pos in zip(msg.name, msg.position):
            if self.joint_name in name and not name.endswith("mimic"):
                self.current_joint_pos = float(pos)
                # Gripper physically closing past threshold
                if pos >= self.close_joint_threshold:
                    if not self.joint_physically_closed:
                        self.joint_physically_closed = True
                        self.gripper_closed = True
                        if not self.grasped_object:
                            tcp_xyz = self._lookup_tcp_xyz()
                            if tcp_xyz is not None:
                                closest, dist = self._find_closest_fruit(tcp_xyz)
                                if closest is not None and dist <= self.grasp_threshold:
                                    self._attach_model(closest, dist)
                                else:
                                    self.grasp_active = True
                # Gripper physically opening below threshold
                elif pos <= self.open_joint_threshold:
                    if self.joint_physically_closed:
                        self.joint_physically_closed = False
                        self.gripper_closed = False
                        self.service_activated = False
                        if self.grasp_active or self.grasped_object:
                            self._detach_all()
                break

    def _on_timer(self) -> None:
        # Periodic handling: startup release pulses when gripper is open / not holding
        if not self.grasp_active:
            for model_name, count in list(self.release_pulses_remaining.items()):
                if count > 0:
                    self.detach_pubs[model_name].publish(Empty())
                    self.release_pulses_remaining[model_name] = count - 1
        elif not self.grasped_object:
            # Gripper is closed and armed: check if a fruit entered the grasp envelope
            tcp_xyz = self._lookup_tcp_xyz()
            if tcp_xyz is not None:
                closest, dist = self._find_closest_fruit(tcp_xyz)
                if closest is not None and dist <= self.grasp_threshold:
                    self._attach_model(closest, dist)
        else:
            # Re-assert attach signal to keep Gazebo DetachableJoint solidly latched
            self.attach_pubs[self.grasped_object].publish(Empty())

        # Publish diagnostic topics
        active_msg = Bool()
        active_msg.data = bool(self.grasp_active or self.grasped_object)
        self.active_pub.publish(active_msg)
        self.legacy_active_pub.publish(active_msg)

        grasped_msg = String()
        grasped_msg.data = self.grasped_object
        self.grasped_pub.publish(grasped_msg)
        self.legacy_grasped_pub.publish(grasped_msg)

        joint_pos_msg = Float64()
        joint_pos_msg.data = self.current_joint_pos
        self.joint_pos_pub.publish(joint_pos_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EGU50GripperServer()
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
