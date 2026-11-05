#!/usr/bin/env python3
"""Smoke-test and standalone pick-and-place verification script for simple_ur_cell_gazebo.

Usage:
  # 1. Verify all 3 RealSense cameras, TF tree, vacuum services, and fruit poses:
  ros2 run simple_ur_cell_gazebo test_pick_and_place.py --check-only

  # 2. Execute a full virtual pick-and-place of a plastic fruit into the sorting tray:
  ros2 run simple_ur_cell_gazebo test_pick_and_place.py --execute --fruit fruit_apple
"""

import argparse
import math
import sys
import time
from typing import Dict, List, Optional, Tuple

from builtin_interfaces.msg import Duration as MsgDuration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
import tf2_ros


UR_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

FRUIT_SURFACE_TOP_OFFSET_Z = {
    "fruit_apple": 0.032,
    "fruit_banana": 0.017,
    "fruit_orange": 0.034,
    "fruit_lemon": 0.024,
}


def _rpy_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _tf(xyz, rpy) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = _rpy_mat(*rpy)
    t[:3, 3] = xyz
    return t


def fk_vacuum_tcp(q: np.ndarray) -> np.ndarray:
    """Exact forward kinematics: world -> egu50_tool0 (recessed 10 mm inside 10.5 cm fingers)."""
    t = _tf((0.0, 0.0, 0.84), (0.0, 0.0, 0.0))
    t = t @ _tf((0.0, 0.0, 0.0), (0.0, 0.0, math.pi))  # robot_mount
    t = t @ _tf((0.0, 0.0, 0.0), (0.0, 0.0, math.pi))  # base_link_inertia
    t = t @ _tf((0.0, 0.0, 0.1625), (0.0, 0.0, 0.0)) @ _tf((0, 0, 0), (0, 0, q[0]))
    t = t @ _tf((0.0, 0.0, 0.0), (math.pi / 2, 0.0, 0.0)) @ _tf((0, 0, 0), (0, 0, q[1]))
    t = t @ _tf((-0.425, 0.0, 0.0), (0.0, 0.0, 0.0)) @ _tf((0, 0, 0), (0, 0, q[2]))
    t = t @ _tf((-0.3922, 0.0, 0.1333), (0.0, 0.0, 0.0)) @ _tf((0, 0, 0), (0, 0, q[3]))
    t = t @ _tf((0.0, -0.0997, 0.0), (math.pi / 2, 0.0, 0.0)) @ _tf((0, 0, 0), (0, 0, q[4]))
    t = t @ _tf((0.0, 0.0996, 0.0), (math.pi / 2, math.pi, math.pi)) @ _tf((0, 0, 0), (0, 0, q[5]))
    t = t @ _tf((0.0, 0.0, 0.0), (0.0, -math.pi / 2, -math.pi / 2))  # flange
    t = t @ _tf((0.005, 0.0, 0.0), (0.0, math.pi / 2, 0.0))  # egu50_base_link
    t = t @ _tf((0.0, 0.0, 0.178), (0.0, 0.0, 0.0))  # egu50_tool0
    return t


def solve_topdown_ik(
    target_xyz: Tuple[float, float, float],
    q_seed: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Solve damped least-squares IK for axisymmetric suction TCP pointing straight down."""
    if q_seed is None:
        q0_est = math.atan2(target_xyz[1], target_xyz[0]) + math.pi - 0.27
        q = np.array([q0_est, -1.35, 1.90, -2.12, -math.pi / 2, 0.0], dtype=float)
    else:
        q = np.array(q_seed, dtype=float)

    z_des = np.array([0.0, 0.0, -1.0])
    p_des = np.array(target_xyz, dtype=float)
    eps = 1e-6

    for _ in range(200):
        t_cur = fk_vacuum_tcp(q)
        p_err = p_des - t_cur[:3, 3]
        r_cur = t_cur[:3, :3]
        # Axisymmetric suction cup only requires tool +Z axis to align with world -Z
        r_err = np.cross(r_cur[:, 2], z_des)
        err = np.concatenate([p_err, r_err])
        if np.linalg.norm(p_err) < 2e-4 and np.linalg.norm(r_err) < 1e-3:
            q[5] = 0.0
            return q

        jac = np.zeros((6, 5))
        for j in range(5):
            dq = np.zeros(6)
            dq[j] = eps
            t_plus = fk_vacuum_tcp(q + dq)
            dp = (t_plus[:3, 3] - t_cur[:3, 3]) / eps
            dr_mat = (t_plus[:3, :3] - r_cur) / eps @ r_cur.T
            dw = np.array([dr_mat[2, 1], dr_mat[0, 2], dr_mat[1, 0]])
            jac[:, j] = np.concatenate([dp, dw])

        lam = 0.015
        step5 = jac.T @ np.linalg.solve(jac @ jac.T + (lam * lam) * np.eye(6), err)
        q[:5] += np.clip(step5, -0.25, 0.25)
        q[5] = 0.0

    raise RuntimeError(f"IK did not converge for target {target_xyz}")


class CellSimTester(Node):
    def __init__(self) -> None:
        super().__init__("simple_ur_cell_sim_tester")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.joint_state: Optional[JointState] = None
        self.camera_rgb: Dict[str, Image] = {}
        self.camera_depth: Dict[str, Image] = {}
        self.camera_info: Dict[str, CameraInfo] = {}
        self.fruit_poses: Dict[str, PoseStamped] = {}

        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        for cam in ("camera_1", "camera_2", "camera_3"):
            self.create_subscription(
                Image,
                f"/{cam}/color/image_raw",
                lambda msg, c=cam: self.camera_rgb.__setitem__(c, msg),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                Image,
                f"/{cam}/depth/image_rect_raw",
                lambda msg, c=cam: self.camera_depth.__setitem__(c, msg),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                CameraInfo,
                f"/{cam}/color/camera_info",
                lambda msg, c=cam: self.camera_info.__setitem__(c, msg),
                qos_profile_sensor_data,
            )

        for fruit in ("fruit_apple", "fruit_banana", "fruit_orange", "fruit_lemon"):
            self.create_subscription(
                PoseStamped,
                f"/model/{fruit}/pose",
                lambda msg, f=fruit: self.fruit_poses.__setitem__(f, msg),
                10,
            )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.activate_cli = self.create_client(Trigger, "/egu50_gripper/activate")
        self.deactivate_cli = self.create_client(Trigger, "/egu50_gripper/deactivate")
        self.traj_cli = ActionClient(
            self,
            FollowJointTrajectory,
            "/scaled_joint_trajectory_controller/follow_joint_trajectory",
        )
        self.gripper_cli = ActionClient(
            self,
            GripperCommand,
            "/egu50_gripper_controller/gripper_cmd",
        )

    def _on_js(self, msg: JointState) -> None:
        self.joint_state = msg

    def spin_wait(self, duration_sec: float) -> None:
        end = time.monotonic() + duration_sec
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run_health_checks(self, timeout_sec: float = 12.0) -> bool:
        self.get_logger().info("Checking simulation sensors, TF, services, and fruit poses...")
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (
                self.joint_state is not None
                and len(self.camera_rgb) == 3
                and len(self.camera_depth) == 3
                and len(self.fruit_poses) == 4
            ):
                break

        ok = True
        if self.joint_state is None:
            self.get_logger().error("FAIL: No /joint_states received.")
            ok = False
        else:
            self.get_logger().info("PASS: /joint_states active.")

        for cam in ("camera_1", "camera_2", "camera_3"):
            if cam in self.camera_rgb and cam in self.camera_depth:
                img = self.camera_rgb[cam]
                self.get_logger().info(
                    f"PASS: /{cam} RGB ({img.width}x{img.height}) + Depth active."
                )
            else:
                self.get_logger().error(f"FAIL: Missing RGB-D stream for /{cam}.")
                ok = False

        gripper_frame = "egu50_tool0"
        for frame in (
            gripper_frame,
            "camera_1_color_optical_frame",
            "camera_2_color_optical_frame",
            "camera_3_color_optical_frame",
        ):
            try:
                self.tf_buffer.lookup_transform(
                    "world", frame, Time(), timeout=Duration(seconds=0.5)
                )
                self.get_logger().info(f"PASS: TF world -> {frame} available.")
            except tf2_ros.TransformException:
                # Fallback to white_vacuum_tool0 if egu50 not loaded
                if frame == gripper_frame:
                    try:
                        self.tf_buffer.lookup_transform(
                            "world", "white_vacuum_tool0", Time(), timeout=Duration(seconds=0.5)
                        )
                        self.get_logger().info("PASS: TF world -> white_vacuum_tool0 available.")
                        continue
                    except tf2_ros.TransformException as exc2:
                        self.get_logger().error(f"FAIL: TF world -> {frame}: {exc2}")
                        ok = False
                else:
                    self.get_logger().error(f"FAIL: TF world -> {frame} unavailable.")
                    ok = False

        if not self.activate_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("FAIL: /egu50_gripper/activate service unavailable.")
            ok = False
        else:
            self.get_logger().info("PASS: /egu50_gripper/{activate,deactivate} ready.")

        if not self.traj_cli.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("FAIL: scaled_joint_trajectory_controller action unavailable.")
            ok = False
        else:
            self.get_logger().info("PASS: scaled_joint_trajectory_controller ready.")

        for fruit in ("fruit_apple", "fruit_banana", "fruit_orange", "fruit_lemon"):
            if fruit in self.fruit_poses:
                p = self.fruit_poses[fruit].pose.position
                self.get_logger().info(
                    f"PASS: {fruit} pose = ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})"
                )
            else:
                self.get_logger().error(f"FAIL: Missing pose for {fruit}.")
                ok = False

        return ok

    def call_trigger(self, client) -> Trigger.Response:
        fut = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()

    def command_gripper(self, position: float, max_effort: float = 100.0) -> bool:
        if self.gripper_cli.wait_for_server(timeout_sec=1.5):
            goal = GripperCommand.Goal()
            goal.command.position = float(position)
            goal.command.max_effort = float(max_effort)
            send_fut = self.gripper_cli.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_fut, timeout_sec=3.0)
            handle = send_fut.result()
            if handle is not None and handle.accepted:
                res_fut = handle.get_result_async()
                rclpy.spin_until_future_complete(self, res_fut, timeout_sec=3.0)
                return True
        return False

    def send_waypoints(
        self, waypoints: List[Tuple[np.ndarray, float]]
    ) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(UR_JOINTS)
        for q_vec, t_sec in waypoints:
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q_vec]
            sec = int(t_sec)
            nanosec = int(round((t_sec - sec) * 1e9))
            pt.time_from_start = MsgDuration(sec=sec, nanosec=nanosec)
            goal.trajectory.points.append(pt)

        send_fut = self.traj_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=5.0)
        goal_handle = send_fut.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Trajectory goal rejected.")
            return False

        res_fut = goal_handle.get_result_async()
        total_t = waypoints[-1][1] + 8.0
        rclpy.spin_until_future_complete(self, res_fut, timeout_sec=total_t)
        return res_fut.result() is not None

    def execute_pick_and_place(self, fruit_name: str) -> bool:
        if fruit_name not in self.fruit_poses:
            self.get_logger().error(f"Unknown or unspawned fruit '{fruit_name}'.")
            return False

        fp = self.fruit_poses[fruit_name].pose.position
        # Grip around the fruit center with the 10.5 cm fingers
        grasp_z = fp.z + 0.005
        tray_xy = (0.38, -0.36)

        q_home = np.array([0.0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0])

        q_pre_pick = solve_topdown_ik((fp.x, fp.y, grasp_z + 0.12))
        q_pick = solve_topdown_ik((fp.x, fp.y, grasp_z), q_pre_pick)
        q_lift = solve_topdown_ik((fp.x, fp.y, grasp_z + 0.15), q_pick)
        q_pre_place = solve_topdown_ik((tray_xy[0], tray_xy[1], 1.02))
        q_place = solve_topdown_ik((tray_xy[0], tray_xy[1], 0.93), q_pre_place)

        self.get_logger().info("Opening EGU 50 parallel gripper fingers...")
        self.command_gripper(0.0)  # Open (0.0 stroke)

        self.get_logger().info(f"Moving to pre-pick & pick pose for {fruit_name}...")
        if not self.send_waypoints([(q_pre_pick, 3.5), (q_pick, 5.5)]):
            return False

        self.spin_wait(0.2)
        self.get_logger().info("Closing EGU 50 gripper jaws on fruit...")
        res_act = self.call_trigger(self.activate_cli)
        if res_act:
            self.get_logger().info(f"Grasp status: {res_act.message}")
        self.command_gripper(0.045)  # Close fingers to clamp fruit
        self.spin_wait(0.3)

        self.get_logger().info("Lifting fruit and moving above sorting tray...")
        if not self.send_waypoints([(q_lift, 2.0), (q_pre_place, 4.5), (q_place, 6.0)]):
            return False

        self.spin_wait(0.3)
        self.get_logger().info("Opening EGU 50 gripper to release fruit into tray...")
        self.command_gripper(0.0)  # Release
        res_deact = self.call_trigger(self.deactivate_cli)
        if res_deact:
            self.get_logger().info(f"Release status: {res_deact.message}")
        self.spin_wait(0.6)

        self.get_logger().info("Returning UR5e arm to unoccluded home pose...")
        if not self.send_waypoints([(q_pre_place, 1.8), (q_home, 5.0)]):
            return False

        self.spin_wait(0.5)
        final_p = self.fruit_poses[fruit_name].pose.position
        in_tray = (0.25 <= final_p.x <= 0.51) and (-0.46 <= final_p.y <= -0.26)
        if in_tray:
            self.get_logger().info(
                f"SUCCESS: {fruit_name} placed inside tray at ({final_p.x:.3f}, {final_p.y:.3f}, {final_p.z:.3f})!"
            )
        else:
            self.get_logger().warn(
                f"Finished motion; {fruit_name} final pose = ({final_p.x:.3f}, {final_p.y:.3f}, {final_p.z:.3f})."
            )
        return in_tray


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify or demo Simple UR Cell Gazebo simulation.")
    parser.add_argument("--check-only", action="store_true", help="Only run topic/TF/service checks.")
    parser.add_argument("--execute", action="store_true", help="Execute pick-and-place of --fruit.")
    parser.add_argument(
        "--fruit",
        default="fruit_apple",
        choices=["fruit_apple", "fruit_banana", "fruit_orange", "fruit_lemon"],
        help="Fruit model to pick and place into the sorting tray.",
    )
    args, _ = parser.parse_known_args()

    rclpy.init()
    tester = CellSimTester()
    try:
        healthy = tester.run_health_checks()
        if not healthy:
            return 1
        if args.execute and not args.check_only:
            return 0 if tester.execute_pick_and_place(args.fruit) else 1
        return 0
    finally:
        try:
            tester.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    sys.exit(main())
