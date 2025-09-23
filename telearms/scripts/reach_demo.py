from __future__ import annotations

import argparse
import time
from pathlib import Path

from lerobot.robots.so101_follower import SO101Follower
from lerobot.robots.so101_follower.config_so101_follower import SO101FollowerConfig


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Simple reach-out / retract demo for a pair of SO-101 follower arms.",
    )
    parser.add_argument("--left-port", required=True, help="Serial port for the left follower arm.")
    parser.add_argument("--right-port", required=True, help="Serial port for the right follower arm.")
    parser.add_argument(
        "--calibration-dir",
        type=Path,
        default=Path("~/.cache/lerobot/calibration").expanduser(),
        help="Directory containing calibration JSON files.",
    )
    parser.add_argument("--left-id", default="so101_left", help="Calibration ID for the left arm.")
    parser.add_argument("--right-id", default="so101_right", help="Calibration ID for the right arm.")
    parser.add_argument(
        "--shoulder-delta",
        type=float,
        default=-10.0,
        help="Relative command applied to the shoulder lift joint (negative reaches forward).",
    )
    parser.add_argument(
        "--elbow-delta",
        type=float,
        default=20.0,
        help="Relative command applied to the elbow flex joint.",
    )
    parser.add_argument(
        "--wrist-delta",
        type=float,
        default=-10.0,
        help="Relative command applied to the wrist flex joint.",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=80,
        help="Number of interpolation steps for the reach and retract motions.",
    )
    parser.add_argument(
        "--step-delay",
        type=float,
        default=0.03,
        help="Delay (seconds) between interpolation steps.",
    )
    parser.add_argument("--hold-time", type=float, default=2.0, help="Hold duration at the reach pose (seconds).")
    return parser.parse_args()


def make_robot(port: str, robot_id: str, calibration_dir: Path) -> SO101Follower:
    cfg = SO101FollowerConfig(
        id=robot_id,
        port=port,
        calibration_dir=calibration_dir,
        cameras={},
    )
    return SO101Follower(cfg)


def interpolate(robot: SO101Follower, start: dict[str, float], target: dict[str, float], steps: int, delay: float) -> None:
    motors = list(start.keys())
    for i in range(1, steps + 1):
        alpha = i / steps
        action = {
            f"{motor}.pos": (1 - alpha) * start[motor] + alpha * target[motor]
            for motor in motors
        }
        robot.send_action(action)
        time.sleep(delay)


def clamp(value: float, lower: float = -100.0, upper: float = 100.0) -> float:
    return max(lower, min(upper, value))


def build_target(rest: dict[str, float], shoulder_delta: float, elbow_delta: float, wrist_delta: float) -> dict[str, float]:
    target = rest.copy()
    target["shoulder_lift"] = clamp(rest["shoulder_lift"] + shoulder_delta)
    target["elbow_flex"] = clamp(rest["elbow_flex"] + elbow_delta)
    target["wrist_flex"] = clamp(rest["wrist_flex"] + wrist_delta)
    return target


def main() -> None:
    args = parse_args()

    left_robot = make_robot(args.left_port, args.left_id, args.calibration_dir)
    right_robot = make_robot(args.right_port, args.right_id, args.calibration_dir)

    left_robot.connect(calibrate=False)
    right_robot.connect(calibrate=False)

    try:
        left_rest = left_robot.bus.sync_read("Present_Position")
        right_rest = right_robot.bus.sync_read("Present_Position")

        left_target = build_target(left_rest, args.shoulder_delta, args.elbow_delta, args.wrist_delta)
        right_target = build_target(right_rest, args.shoulder_delta, args.elbow_delta, args.wrist_delta)

        interpolate(left_robot, left_rest, left_target, args.steps, args.step_delay)
        interpolate(right_robot, right_rest, right_target, args.steps, args.step_delay)

        time.sleep(args.hold_time)

        interpolate(left_robot, left_target, left_rest, args.steps, args.step_delay)
        interpolate(right_robot, right_target, right_rest, args.steps, args.step_delay)
    finally:
        right_robot.disconnect()
        left_robot.disconnect()


if __name__ == "__main__":
    main()
