from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from .calibration import ControllerCalibration, QuestCalibration, compute_reference, quaternion_to_rotation

try:  # pragma: no cover - optional dependency
    import openvr  # type: ignore
except ImportError:  # pragma: no cover - runtime guard
    openvr = None


@dataclass(slots=True)
class ControllerPose:
    translation: np.ndarray
    quaternion: np.ndarray  # w, x, y, z
    linear_velocity: np.ndarray
    angular_velocity: np.ndarray
    trigger: float
    grip: float
    buttons: Dict[str, bool]


@dataclass(slots=True)
class DualControllerState:
    left: ControllerPose
    right: ControllerPose
    timestamp: float


class QuestTeleoperator:
    """Streams Meta Quest controller poses via OpenVR."""

    def __init__(
        self,
        calibration: Optional[QuestCalibration] = None,
        smoothing: float = 0.1,
    ) -> None:
        if openvr is None:  # pragma: no cover - import guard
            raise RuntimeError(
                "openvr is not installed. Install the pyopenvr wheels before using Quest teleoperation.",
            )

        self._calibration = calibration
        self._smoothing = float(np.clip(smoothing, 0.0, 0.95))
        self._vr_system: Optional[openvr.VRSystem] = None
        self._poses = None
        self._left_index: Optional[int] = None
        self._right_index: Optional[int] = None
        self._last_left: Optional[ControllerPose] = None
        self._last_right: Optional[ControllerPose] = None

    @property
    def calibration(self) -> Optional[QuestCalibration]:
        return self._calibration

    def connect(self) -> None:
        if self._vr_system is not None:
            return
        openvr.init(openvr.VRApplication_Scene)
        self._vr_system = openvr.VRSystem()
        self._identify_controllers()

    def disconnect(self) -> None:
        if self._vr_system is None:
            return
        openvr.shutdown()
        self._vr_system = None
        self._left_index = None
        self._right_index = None

    def recenter(self) -> None:
        if self._vr_system is None:
            raise RuntimeError("QuestTeleoperator must be connected before recentering.")
        state = self.poll()
        left_ref = compute_reference(state.left.translation, state.left.quaternion)
        right_ref = compute_reference(state.right.translation, state.right.quaternion)
        self._calibration = QuestCalibration(left=left_ref, right=right_ref)

    def poll(self) -> DualControllerState:
        if self._vr_system is None:
            raise RuntimeError("QuestTeleoperator.connect() must be called before polling.")

        self._update_poses()
        assert self._poses is not None  # static check

        left_pose = self._build_pose(self._left_index)
        right_pose = self._build_pose(self._right_index)

        timestamp = time.time()

        if self._calibration is not None:
            left_pose = self._apply_calibration(left_pose, self._calibration.left)
            right_pose = self._apply_calibration(right_pose, self._calibration.right)

        left_pose = self._smooth_pose(left_pose, self._last_left)
        right_pose = self._smooth_pose(right_pose, self._last_right)

        self._last_left = left_pose
        self._last_right = right_pose

        return DualControllerState(left=left_pose, right=right_pose, timestamp=timestamp)

    # --- internals -----------------------------------------------------
    def _identify_controllers(self) -> None:
        if self._vr_system is None:
            raise RuntimeError("VR system is not initialised.")
        left = self._vr_system.getTrackedDeviceIndexForControllerRole(
            openvr.TrackedControllerRole_LeftHand,
        )
        right = self._vr_system.getTrackedDeviceIndexForControllerRole(
            openvr.TrackedControllerRole_RightHand,
        )
        if left == openvr.k_unTrackedDeviceIndexInvalid or right == openvr.k_unTrackedDeviceIndexInvalid:
            raise RuntimeError("Quest controllers not detected. Ensure the headset is in Link/Air Link mode.")
        self._left_index = left
        self._right_index = right

    def _update_poses(self) -> None:
        if self._vr_system is None:
            return
        _, poses = openvr.VRCompositor().waitGetPoses()
        self._poses = poses

    def _build_pose(self, device_index: Optional[int]) -> ControllerPose:
        if device_index is None:
            raise RuntimeError("Controller index not resolved. Call connect() first.")
        pose = self._poses[device_index]  # type: ignore[index]
        if not pose.bPoseIsValid:
            raise RuntimeError("Invalid pose sampled from OpenVR. Controller may be out of tracking volume.")

        translation, rotation = matrix34_to_pose(pose.mDeviceToAbsoluteTracking)
        linear_velocity = np.asarray(pose.vVelocity, dtype=np.float64)
        angular_velocity = np.asarray(pose.vAngularVelocity, dtype=np.float64)
        trigger, grip, buttons = self._read_inputs(device_index)
        return ControllerPose(
            translation=translation,
            quaternion=rotation,
            linear_velocity=linear_velocity,
            angular_velocity=angular_velocity,
            trigger=trigger,
            grip=grip,
            buttons=buttons,
        )

    def _apply_calibration(
        self,
        pose: ControllerPose,
        calibration: ControllerCalibration,
    ) -> ControllerPose:
        rel_translation = calibration.rotation_matrix.T @ (pose.translation - calibration.translation)
        rot_matrix = quaternion_to_rotation(pose.quaternion)
        rel_rot_matrix = calibration.rotation_matrix.T @ rot_matrix
        rel_quaternion = rotation_matrix_to_quaternion(rel_rot_matrix)
        return ControllerPose(
            translation=rel_translation,
            quaternion=rel_quaternion,
            linear_velocity=pose.linear_velocity,
            angular_velocity=pose.angular_velocity,
            trigger=pose.trigger,
            grip=pose.grip,
            buttons=pose.buttons,
        )

    def _smooth_pose(
        self,
        pose: ControllerPose,
        previous: Optional[ControllerPose],
    ) -> ControllerPose:
        if previous is None or self._smoothing == 0.0:
            return pose
        alpha = self._smoothing
        translation = (1 - alpha) * pose.translation + alpha * previous.translation
        quaternion = slerp(previous.quaternion, pose.quaternion, 1 - alpha)
        lin_vel = (1 - alpha) * pose.linear_velocity + alpha * previous.linear_velocity
        ang_vel = (1 - alpha) * pose.angular_velocity + alpha * previous.angular_velocity
        trigger = (1 - alpha) * pose.trigger + alpha * previous.trigger
        grip = (1 - alpha) * pose.grip + alpha * previous.grip
        return ControllerPose(
            translation=translation,
            quaternion=quaternion,
            linear_velocity=lin_vel,
            angular_velocity=ang_vel,
            trigger=trigger,
            grip=grip,
            buttons=pose.buttons,
        )

    def _read_inputs(self, device_index: int) -> Tuple[float, float, Dict[str, bool]]:
        assert self._vr_system is not None
        result, state = self._vr_system.getControllerState(device_index)
        if not result:
            return 0.0, 0.0, {}
        trigger = state.rAxis[1].x if len(state.rAxis) > 1 else 0.0
        grip = state.rAxis[2].x if len(state.rAxis) > 2 else 0.0
        buttons = {
            "system": bool(state.ulButtonPressed & openvr.ButtonMask_FromId(openvr.k_EButton_System)),
            "application_menu": bool(state.ulButtonPressed & openvr.ButtonMask_FromId(openvr.k_EButton_ApplicationMenu)),
            "grip": bool(state.ulButtonPressed & openvr.ButtonMask_FromId(openvr.k_EButton_Grip)),
            "touchpad": bool(state.ulButtonPressed & openvr.ButtonMask_FromId(openvr.k_EButton_SteamVR_Touchpad)),
            "trigger": bool(state.ulButtonPressed & openvr.ButtonMask_FromId(openvr.k_EButton_SteamVR_Trigger)),
        }
        return trigger, grip, buttons


def matrix34_to_pose(matrix: Tuple[Tuple[float, ...], ...]) -> Tuple[np.ndarray, np.ndarray]:
    rot = np.array(
        [
            [matrix[0][0], matrix[0][1], matrix[0][2]],
            [matrix[1][0], matrix[1][1], matrix[1][2]],
            [matrix[2][0], matrix[2][1], matrix[2][2]],
        ],
        dtype=np.float64,
    )
    pos = np.array([matrix[0][3], matrix[1][3], matrix[2][3]], dtype=np.float64)
    quat = rotation_matrix_to_quaternion(rot)
    return pos, quat


def rotation_matrix_to_quaternion(rot: np.ndarray) -> np.ndarray:
    trace = np.trace(rot)
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (rot[2, 1] - rot[1, 2]) / s
        y = (rot[0, 2] - rot[2, 0]) / s
        z = (rot[1, 0] - rot[0, 1]) / s
    else:
        if rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
            s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2
            w = (rot[2, 1] - rot[1, 2]) / s
            x = 0.25 * s
            y = (rot[0, 1] + rot[1, 0]) / s
            z = (rot[0, 2] + rot[2, 0]) / s
        elif rot[1, 1] > rot[2, 2]:
            s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2
            w = (rot[0, 2] - rot[2, 0]) / s
            x = (rot[0, 1] + rot[1, 0]) / s
            y = 0.25 * s
            z = (rot[1, 2] + rot[2, 1]) / s
        else:
            s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2
            w = (rot[1, 0] - rot[0, 1]) / s
            x = (rot[0, 2] + rot[2, 0]) / s
            y = (rot[1, 2] + rot[2, 1]) / s
            z = 0.25 * s
    quat = np.array([w, x, y, z], dtype=np.float64)
    return quat / np.linalg.norm(quat)


def slerp(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = np.clip(dot, -1.0, 1.0)
    if dot > 0.9995:
        result = q0 + t * (q1 - q0)
        return result / np.linalg.norm(result)
    theta_0 = math.acos(dot)
    theta = theta_0 * t
    q2 = q1 - q0 * dot
    q2 /= np.linalg.norm(q2)
    return q0 * math.cos(theta) + q2 * math.sin(theta)
