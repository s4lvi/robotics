"""
Arm controller: receives pose commands, runs IK, drives SO-101 motors.

Receives commands from the WebRTC data channel and translates them into
joint angle targets via inverse kinematics. Falls back to simulation
mode when no hardware is connected.
"""

import logging
import time
from dataclasses import dataclass, field

import numpy as np

from teleop.kinematics import fk_position, inverse_kinematics

logger = logging.getLogger(__name__)

JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]


@dataclass
class ArmState:
    joints: np.ndarray = field(default_factory=lambda: np.zeros(6))
    target_joints: np.ndarray = field(default_factory=lambda: np.zeros(6))
    grip_engaged: bool = False
    grab_origin: np.ndarray = field(default_factory=lambda: np.zeros(3))
    base_ee_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))
    gripper_value: float = 0.0


class ArmController:
    """Controls dual SO-101 arms with IK. No robotics library dependencies."""

    SCALE_MIN = 0.25
    SCALE_MAX = 3.0
    SCALE_DEFAULT = 1.0

    def __init__(self):
        self.arms: dict[str, ArmState] = {
            "left": ArmState(),
            "right": ArmState(),
        }
        self.scale_factor: float = self.SCALE_DEFAULT
        self._connected = False
        self._hardware = False
        self._hw_arms: dict[str, object] = {}
        self._estop = False
        self._ik_warnings: dict[str, float] = {}  # hand -> last warn time

    async def connect(self):
        """Initialize arm states and optionally connect hardware."""
        # Compute home EE position from zero joint angles
        home_ee = fk_position(np.zeros(5))
        for arm in self.arms.values():
            arm.base_ee_pos = home_ee.copy()
        logger.info("Home EE position: %s", home_ee)

        # Try hardware
        try:
            self._connect_hardware()
            self._hardware = True
        except Exception as e:
            logger.info("No hardware — simulation mode (%s)", e)

        self._connected = True

    def _connect_hardware(self):
        """Attempt to connect to physical SO-101 arms via LeRobot."""
        try:
            from lerobot.common.robots.so101_follower.config_so101_follower import (
                So101FollowerConfig,
            )
            from lerobot.common.robots.so101_follower.so101_follower import (
                So101Follower,
            )
        except ImportError:
            raise RuntimeError("lerobot not installed")

        for side, port in [("left", "/dev/ttyUSB0"), ("right", "/dev/ttyUSB1")]:
            try:
                config = So101FollowerConfig(port=port)
                arm = So101Follower(config)
                arm.connect()
                self._hw_arms[side] = arm
                logger.info("Connected %s arm on %s", side, port)
            except Exception as e:
                logger.warning("Could not connect %s arm: %s", side, e)

        if not self._hw_arms:
            raise RuntimeError("No arms found on any port")

    def disconnect(self):
        for arm in self._hw_arms.values():
            try:
                arm.disconnect()
            except Exception:
                pass
        self._connected = False

    def handle_command(self, data: dict):
        """
        Process a controller pose command.

        Protocol:
            hand: "left" | "right"
            pos: [x, y, z]        controller position (Unity coords)
            rot: [qx, qy, qz, qw]
            trigger: 0.0-1.0      gripper
            grip: bool             engage/disengage arm control
            seq: int
            estop: bool            emergency stop (optional)
            home: bool             return to home position (optional)
            scale_delta: float     scale factor adjustment (optional)
        """
        # Emergency stop — highest priority
        if data.get("estop"):
            self._estop = True
            logger.warning("E-STOP activated")
            return

        if data.get("estop_release"):
            self._estop = False
            logger.info("E-STOP released")
            return

        if self._estop:
            return

        # Home command
        if data.get("home"):
            self._go_home(data.get("hand"))
            return

        # Scale factor adjustment
        scale_delta = data.get("scale_delta", 0.0)
        if scale_delta:
            self.scale_factor = np.clip(
                self.scale_factor + scale_delta,
                self.SCALE_MIN, self.SCALE_MAX
            )

        hand = data.get("hand")
        if hand not in self.arms:
            return

        arm = self.arms[hand]
        grip_pressed = data.get("grip", False)
        pos = np.array(data.get("pos", [0, 0, 0]), dtype=np.float64)

        if grip_pressed and not arm.grip_engaged:
            # Grip just pressed — snapshot grab origin and current EE
            arm.grip_engaged = True
            arm.grab_origin = pos.copy()
            arm.base_ee_pos = fk_position(arm.joints[:5])

        elif grip_pressed and arm.grip_engaged:
            # Grip held — delta from grab origin drives EE target
            delta = (pos - arm.grab_origin) * self.scale_factor
            target_pos = arm.base_ee_pos + _unity_to_robot(delta)
            result = inverse_kinematics(target_pos, arm.joints[:5])
            if result is not None:
                arm.target_joints[:5] = result
                self._send_to_hardware(hand, arm.target_joints)
                if not self._hardware:
                    arm.joints[:5] = result
                self._ik_warnings.pop(hand, None)
            else:
                self._ik_warnings[hand] = time.time()

        elif not grip_pressed and arm.grip_engaged:
            arm.grip_engaged = False
            self._ik_warnings.pop(hand, None)

        # Gripper (always active)
        trigger = float(data.get("trigger", 0.0))
        arm.gripper_value = trigger
        arm.target_joints[5] = trigger * 1.05
        if not self._hardware:
            arm.joints[5] = arm.target_joints[5]

    def handle_head_pose(self, data: dict):
        """Process head orientation for camera gimbal control."""
        # TODO: drive pan-tilt servos from head quaternion
        pass

    def _go_home(self, hand: str | None = None):
        """Move arm(s) to home position (all zeros)."""
        hands = [hand] if hand in self.arms else list(self.arms.keys())
        for h in hands:
            arm = self.arms[h]
            arm.target_joints = np.zeros(6)
            arm.grip_engaged = False
            self._send_to_hardware(h, arm.target_joints)
            if not self._hardware:
                arm.joints = np.zeros(6)
            arm.base_ee_pos = fk_position(np.zeros(5))
        logger.info("Home position commanded for: %s", hands)

    def get_state(self) -> dict:
        """Return current robot state for the client."""
        if self._hardware:
            self._read_hardware()

        now = time.time()
        return {
            "type": "state",
            "left_joints": self.arms["left"].joints.tolist(),
            "right_joints": self.arms["right"].joints.tolist(),
            "left_target": self.arms["left"].target_joints.tolist(),
            "right_target": self.arms["right"].target_joints.tolist(),
            "left_engaged": self.arms["left"].grip_engaged,
            "right_engaged": self.arms["right"].grip_engaged,
            "left_ik_warn": hand_in_warning(self._ik_warnings, "left", now),
            "right_ik_warn": hand_in_warning(self._ik_warnings, "right", now),
            "scale": self.scale_factor,
            "estop": self._estop,
            "timestamp": now,
        }

    # ── Hardware I/O ────────────────────────────────────────────────

    def _send_to_hardware(self, hand: str, joint_angles: np.ndarray):
        hw_arm = self._hw_arms.get(hand)
        if hw_arm:
            try:
                hw_arm.set_position(joint_angles.tolist())
            except Exception as e:
                logger.error("Hardware send failed for %s: %s", hand, e)

    def _read_hardware(self):
        for hand, hw_arm in self._hw_arms.items():
            try:
                positions = hw_arm.get_position()
                self.arms[hand].joints = np.array(positions, dtype=np.float64)
            except Exception as e:
                logger.error("Hardware read failed for %s: %s", hand, e)


def hand_in_warning(warnings: dict, hand: str, now: float) -> bool:
    """Check if a hand has an active IK warning (within last 0.5s)."""
    t = warnings.get(hand)
    return t is not None and (now - t) < 0.5


def _unity_to_robot(unity_delta: np.ndarray) -> np.ndarray:
    """
    Convert Unity coordinate delta to robot base frame.
    Unity: X-right, Y-up, Z-forward (left-handed)
    Robot: X-forward, Y-left, Z-up (right-handed)
    """
    x, y, z = unity_delta
    return np.array([z, -x, y])
