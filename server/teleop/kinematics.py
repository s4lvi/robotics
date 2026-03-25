"""
Forward and inverse kinematics for the SO-101 arm.

Pure numpy/scipy — no robotics library dependencies.

Parses the official SO-101 URDF to extract joint transforms,
then builds FK/IK from the transform chain. All joints in the
real URDF rotate around local Z (the joint frames are pre-rotated
via the origin rpy to achieve the desired physical axis).

Kinematic chain (from URDF):
  base_link
    -> shoulder_pan   (Z, origin xyz="0.0388 0 0.0624" rpy="pi 0 -pi")
    -> shoulder_lift  (Z, origin xyz="-0.0304 -0.0183 -0.0542" rpy="-pi/2 -pi/2 0")
    -> elbow_flex     (Z, origin xyz="-0.1126 -0.028 0" rpy="0 0 pi/2")
    -> wrist_flex     (Z, origin xyz="-0.1349 0.0052 0" rpy="0 0 -pi/2")
    -> wrist_roll     (Z, origin xyz="0 -0.0611 0.0181" rpy="pi/2 0.0487 pi")
    -> [gripper_frame_joint: fixed, to tool tip]
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

URDF_PATH = Path(__file__).parent / "assets" / "so101.urdf"

# Joint names in actuation order (base to tip), excluding gripper for IK
IK_JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]

ALL_JOINT_NAMES = IK_JOINT_NAMES + ["gripper"]
NUM_IK_JOINTS = len(IK_JOINT_NAMES)


def _parse_origin(element) -> np.ndarray:
    """Parse a URDF <origin> element into a 4x4 homogeneous transform."""
    T = np.eye(4)
    if element is None:
        return T

    xyz = element.get("xyz", "0 0 0")
    rpy = element.get("rpy", "0 0 0")

    xyz = np.array([float(v) for v in xyz.split()])
    rpy = np.array([float(v) for v in rpy.split()])

    T[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    T[:3, 3] = xyz
    return T


def _rot_z(theta: float) -> np.ndarray:
    """4x4 rotation around Z by theta radians."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [c, -s, 0, 0],
        [s,  c, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1],
    ])


class SO101Kinematics:
    """FK/IK for the SO-101 arm, parsed from the official URDF."""

    def __init__(self, urdf_path: Path = URDF_PATH):
        self._joint_origins: list[np.ndarray] = []
        self._joint_limits: list[tuple[float, float]] = []
        self._ee_offset = np.eye(4)
        self._parse_urdf(urdf_path)

    def _parse_urdf(self, urdf_path: Path):
        tree = ET.parse(urdf_path)
        root = tree.getroot()

        # Build lookup: joint name -> element
        joints = {j.get("name"): j for j in root.findall("joint")}

        # Extract transforms and limits for IK joints (in order)
        for name in IK_JOINT_NAMES:
            joint_el = joints[name]
            origin_el = joint_el.find("origin")
            T = _parse_origin(origin_el)
            self._joint_origins.append(T)

            limit_el = joint_el.find("limit")
            lo = float(limit_el.get("lower", "-3.14"))
            hi = float(limit_el.get("upper", "3.14"))
            self._joint_limits.append((lo, hi))

        # End-effector offset: from wrist_roll to gripper_frame
        # gripper_frame_joint is fixed, gives the tool tip location
        if "gripper_frame_joint" in joints:
            # Chain: wrist_roll -> gripper_link (no intermediate revolute for EE)
            # We need: gripper_frame_joint origin (from gripper_link to tool tip)
            gf = joints["gripper_frame_joint"]
            self._ee_offset = _parse_origin(gf.find("origin"))

    @property
    def joint_bounds(self) -> list[tuple[float, float]]:
        return self._joint_limits

    def forward_kinematics(self, angles: np.ndarray) -> np.ndarray:
        """
        Compute 4x4 end-effector transform from 5 joint angles.

        Parameters
        ----------
        angles : array of shape (5,)
            Joint angles in radians for [pan, lift, elbow, wrist_flex, wrist_roll].

        Returns
        -------
        T : array of shape (4, 4)
            Homogeneous transform from base to end-effector (gripper frame).
        """
        T = np.eye(4)
        for i in range(NUM_IK_JOINTS):
            # Apply joint origin transform (fixed frame offset)
            T = T @ self._joint_origins[i]
            # Apply joint rotation (all joints rotate around local Z)
            T = T @ _rot_z(angles[i])
        # Apply end-effector offset
        T = T @ self._ee_offset
        return T

    def fk_position(self, angles: np.ndarray) -> np.ndarray:
        """Return just the XYZ position of the end-effector."""
        return self.forward_kinematics(angles)[:3, 3]

    def inverse_kinematics(
        self,
        target_pos: np.ndarray,
        current_angles: np.ndarray | None = None,
        max_iterations: int = 50,
    ) -> np.ndarray | None:
        """
        Numerical IK via L-BFGS-B with joint limits.

        5 DOF arm, 3 position constraints = 2 DOF redundancy,
        resolved by minimizing joint displacement from current pose.

        Returns shape (5,) joint angles or None if unreachable.
        """
        if current_angles is None:
            current_angles = np.zeros(NUM_IK_JOINTS)

        target = np.asarray(target_pos, dtype=np.float64)

        def cost(q):
            pos = self.fk_position(q)
            position_err = np.sum((pos - target) ** 2)
            regularization = 0.001 * np.sum((q - current_angles) ** 2)
            return position_err + regularization

        result = minimize(
            cost,
            x0=current_angles,
            method="L-BFGS-B",
            bounds=self._joint_limits,
            options={"maxiter": max_iterations, "ftol": 1e-10},
        )

        achieved = self.fk_position(result.x)
        error = np.linalg.norm(achieved - target)
        if error > 0.01:  # 1cm tolerance
            return None

        return result.x


# Module-level convenience instance
_kin = None


def _get_kin() -> SO101Kinematics:
    global _kin
    if _kin is None:
        _kin = SO101Kinematics()
    return _kin


def forward_kinematics(angles: np.ndarray) -> np.ndarray:
    return _get_kin().forward_kinematics(angles)


def fk_position(angles: np.ndarray) -> np.ndarray:
    return _get_kin().fk_position(angles)


def inverse_kinematics(
    target_pos: np.ndarray,
    current_angles: np.ndarray | None = None,
    max_iterations: int = 50,
) -> np.ndarray | None:
    return _get_kin().inverse_kinematics(target_pos, current_angles, max_iterations)


def joint_bounds() -> list[tuple[float, float]]:
    return _get_kin().joint_bounds
