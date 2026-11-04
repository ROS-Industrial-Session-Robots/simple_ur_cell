#!/usr/bin/env python3
"""Spawn or reset the plastic fruit proxies on the Simple UR Cell tabletop in Gazebo Harmonic."""

import argparse
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
import yaml


def euler_to_quat(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class RobotReadyWaiter(Node):
    """Waits for /joint_states so the UR5e is already spawned & stationary before fruits enter."""

    def __init__(self) -> None:
        super().__init__("fruit_spawner_waiter")
        self.msg_count = 0
        self.sub = self.create_subscription(
            JointState, "/joint_states", self._on_js, 10
        )

    def _on_js(self, _msg: JointState) -> None:
        self.msg_count += 1


def wait_for_robot_ready(timeout_sec: float = 25.0) -> None:
    rclpy.init()
    node = RobotReadyWaiter()
    start = time.monotonic()
    try:
        node.get_logger().info(
            "Waiting for /joint_states before spawning plastic fruits..."
        )
        while rclpy.ok() and node.msg_count < 10:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - start > timeout_sec:
                node.get_logger().warn(
                    f"Timed out after {timeout_sec:.1f}s waiting for /joint_states; spawning anyway."
                )
                break
        # Let initial joint controller settle for 0.8 s
        time.sleep(0.8)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def release_all_fruits(fruit_names) -> None:
    """Publish detach pulses before resetting fruit poses."""
    rclpy.init()
    node = rclpy.create_node("fruit_reset_detacher")
    pubs = [
        node.create_publisher(Empty, f"/vacuum_gripper/{name}/detach", 10)
        for name in fruit_names
    ]
    time.sleep(0.2)
    for _ in range(3):
        for pub in pubs:
            pub.publish(Empty())
        time.sleep(0.05)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def spawn_model(
    world_name: str,
    models_dir: Path,
    name: str,
    model_folder: str,
    pose,
) -> bool:
    sdf_file = models_dir / model_folder / "model.sdf"
    x, y, z, roll, pitch, yaw = [float(v) for v in pose]
    cmd = [
        "ros2",
        "run",
        "ros_gz_sim",
        "create",
        "-world",
        world_name,
        "-file",
        str(sdf_file),
        "-name",
        name,
        "-x",
        f"{x:.4f}",
        "-y",
        f"{y:.4f}",
        "-z",
        f"{z:.4f}",
        "-R",
        f"{roll:.4f}",
        "-P",
        f"{pitch:.4f}",
        "-Y",
        f"{yaw:.4f}",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        sys.stderr.write(
            f"[spawn_fruits] warn spawning '{name}': {res.stderr.strip()}\n"
        )
        return False
    print(f"[spawn_fruits] Spawned '{name}' at ({x:.3f}, {y:.3f}, {z:.3f}).")
    return True


def reset_model_pose(world_name: str, name: str, pose) -> bool:
    x, y, z, roll, pitch, yaw = [float(v) for v in pose]
    qx, qy, qz, qw = euler_to_quat(roll, pitch, yaw)
    req = (
        f'name: "{name}", '
        f"position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, "
        f"orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}"
    )
    cmd = [
        "gz",
        "service",
        "-s",
        f"/world/{world_name}/set_pose",
        "--reqtype",
        "gz.msgs.Pose",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "2000",
        "--req",
        req,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if res.returncode == 0 and "true" in res.stdout.lower():
        print(f"[spawn_fruits] Reset '{name}' to ({x:.3f}, {y:.3f}, {z:.3f}).")
        return True
    return False


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Spawn or reset plastic fruit proxies in Gazebo Harmonic."
    )
    parser.add_argument(
        "--config",
        type=str,
        default="",
        help="Path to fruits.yaml (defaults to simple_ur_cell_gazebo/config/fruits.yaml).",
    )
    parser.add_argument(
        "--wait-for-robot",
        action="store_true",
        help="Wait until /joint_states is active before spawning.",
    )
    parser.add_argument(
        "--reset",
        action="store_true",
        help="Detach any grasped fruit and teleport existing fruits back to tabletop poses.",
    )
    parser.add_argument(
        "--jitter",
        type=float,
        default=0.0,
        help="Optional XY random jitter in meters (e.g., 0.02) and random yaw.",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Optional RNG seed when --jitter > 0.",
    )
    parsed, _unknown = parser.parse_known_args()

    pkg_share = Path(get_package_share_directory("simple_ur_cell_gazebo"))
    config_path = (
        Path(parsed.config)
        if parsed.config
        else pkg_share / "config" / "fruits.yaml"
    )
    models_dir = pkg_share / "models"

    # Ensure GZ_SIM_RESOURCE_PATH includes our models directory
    cur_gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if str(models_dir) not in cur_gz_path.split(os.pathsep):
        os.environ["GZ_SIM_RESOURCE_PATH"] = (
            f"{models_dir}{os.pathsep}{cur_gz_path}"
            if cur_gz_path
            else str(models_dir)
        )

    cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    world_name = cfg.get("world_name", "empty")
    fruits = cfg.get("fruits", [])

    if parsed.seed is not None:
        random.seed(parsed.seed)

    if parsed.wait_for_robot:
        wait_for_robot_ready()

    if parsed.reset:
        release_all_fruits([f["name"] for f in fruits])

    for entry in fruits:
        name = entry["name"]
        model_folder = entry["model"]
        pose = list(entry["pose"])
        if parsed.jitter > 0.0:
            pose[0] += random.uniform(-parsed.jitter, parsed.jitter)
            pose[1] += random.uniform(-parsed.jitter, parsed.jitter)
            pose[5] += random.uniform(-math.pi, math.pi)

        if parsed.reset:
            if not reset_model_pose(world_name, name, pose):
                spawn_model(world_name, models_dir, name, model_folder, pose)
        else:
            spawn_model(world_name, models_dir, name, model_folder, pose)
        time.sleep(0.1)

    return 0


if __name__ == "__main__":
    sys.exit(main())
