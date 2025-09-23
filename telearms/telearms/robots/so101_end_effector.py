from __future__ import annotations

import logging
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict

import numpy as np

from lerobot.cameras import make_cameras_from_configs
from lerobot.errors import DeviceNotConnectedError
from lerobot.model.kinematics import RobotKinematics
from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus
from lerobot.robots.config import RobotConfig
from lerobot.robots.so101_follower import SO101Follower
from lerobot.robots.so101_follower.config_so101_follower import SO101FollowerConfig

logger = logging.getLogger(__name__)


@RobotConfig.register_subclass("so101_follower_end_effector")
@dataclass
class SO101FollowerEndEffectorConfig(SO101FollowerConfig):
    """Configuration for SO-101 follower operated in end-effector space."""

    urdf_path: Path | str = field(default_factory=str)
    target_frame_name: str = "tool0"
    end_effector_step_sizes: Dict[str, float] = field(
        default_factory=lambda: {"x": 0.15, "y": 0.15, "z": 0.15}
    )
    end_effector_bounds: Dict[str, list[float]] | None = field(
        default_factory=lambda: {
            "min": [-0.30, -0.45, 0.10],
            "max": [0.45, 0.45, 0.65],
        }
    )
    max_gripper_pos: float = 900.0

    def __post_init__(self) -> None:
        self.urdf_path = Path(self.urdf_path).expanduser().resolve()


class SO101FollowerEndEffector(SO101Follower):
    """SO-101 follower that consumes end-effector deltas instead of joint targets."""

    config_class = SO101FollowerEndEffectorConfig
    name = "so101_follower_end_effector"

    def __init__(self, config: SO101FollowerEndEffectorConfig):
        super().__init__(config)
        self.config = config

        self.bus = FeetechMotorsBus(
            port=self.config.port,
            motors={
                "shoulder_pan": Motor(1, "sts3215", MotorNormMode.DEGREES),
                "shoulder_lift": Motor(2, "sts3215", MotorNormMode.DEGREES),
                "elbow_flex": Motor(3, "sts3215", MotorNormMode.DEGREES),
                "wrist_flex": Motor(4, "sts3215", MotorNormMode.DEGREES),
                "wrist_roll": Motor(5, "sts3215", MotorNormMode.DEGREES),
                "gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
            },
            calibration=self.calibration,
        )

        self.cameras = make_cameras_from_configs(config.cameras)

        self.kinematics = RobotKinematics(
            urdf_path=self.config.urdf_path,
            target_frame_name=self.config.target_frame_name,
        )

        self._current_ee_pose: np.ndarray | None = None
        self._current_joint_pos: np.ndarray | None = None

    @property
    def action_features(self) -> dict[str, Any]:
        return {
            "dtype": "float32",
            "shape": (4,),
            "names": {"delta_x": 0, "delta_y": 1, "delta_z": 2, "gripper": 3},
        }

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        delta = np.zeros(4, dtype=np.float32)
        if isinstance(action, dict):
            delta[0] = float(action.get("delta_x", 0.0)) * self.config.end_effector_step_sizes["x"]
            delta[1] = float(action.get("delta_y", 0.0)) * self.config.end_effector_step_sizes["y"]
            delta[2] = float(action.get("delta_z", 0.0)) * self.config.end_effector_step_sizes["z"]
            delta[3] = float(action.get("gripper", 1.0))
        else:
            delta = np.asarray(action, dtype=np.float32)

        if self._current_joint_pos is None:
            present = self.bus.sync_read("Present_Position")
            self._current_joint_pos = np.array([present[name] for name in self.bus.motors.keys()], dtype=np.float32)

        if self._current_ee_pose is None:
            self._current_ee_pose = self.kinematics.forward_kinematics(self._current_joint_pos)

        desired_pose = np.array(self._current_ee_pose, copy=True)
        desired_pose[:3, 3] += delta[:3]

        if self.config.end_effector_bounds is not None:
            desired_pose[:3, 3] = np.clip(
                desired_pose[:3, 3],
                np.asarray(self.config.end_effector_bounds["min"], dtype=np.float32),
                np.asarray(self.config.end_effector_bounds["max"], dtype=np.float32),
            )

        target_joints = self.kinematics.inverse_kinematics(self._current_joint_pos, desired_pose)

        joint_action = {
            f"{motor}.pos": float(target_joints[idx]) for idx, motor in enumerate(self.bus.motors.keys())
        }

        joint_action["gripper.pos"] = float(
            np.clip(
                self._current_joint_pos[-1] + (delta[3] - 1.0) * self.config.max_gripper_pos,
                5.0,
                self.config.max_gripper_pos,
            )
        )

        self._current_joint_pos = target_joints.copy()
        self._current_joint_pos[-1] = joint_action["gripper.pos"]
        self._current_ee_pose = desired_pose

        return super().send_action(joint_action)

    def reset_buffers(self) -> None:
        self._current_joint_pos = None
        self._current_ee_pose = None


@dataclass(slots=True)
class DualSO101FollowerEndEffector:
    left: SO101FollowerEndEffector
    right: SO101FollowerEndEffector

    def connect(self, calibrate: bool = True) -> None:
        self.left.connect(calibrate)
        self.right.connect(calibrate)

    def disconnect(self) -> None:
        self.left.disconnect()
        self.right.disconnect()

    def send_action(
        self,
        left_action: dict[str, Any],
        right_action: dict[str, Any],
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        left_sent = self.left.send_action(left_action)
        right_sent = self.right.send_action(right_action)
        return left_sent, right_sent

    def reset(self) -> None:
        self.left.reset_buffers()
        self.right.reset_buffers()
