from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

from lerobot.robots.so101_follower import SO101Follower
from lerobot.robots.so101_follower.config_so101_follower import SO101FollowerConfig


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Replay a previously recorded dual-arm trajectory.")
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
    parser.add_argument("--motion", type=Path, required=True, help="Path to the JSON motion file to replay.")
    parser.add_argument("--loop", action="store_true", help="Replay continuously until interrupted.")
    parser.add_argument(
        "--speed-scale",
        type=float,
        default=1.0,
        help="Scale playback speed (1.0 = realtime, 0.5 = half speed, 2.0 = double speed).",
    )
    return parser.parse_args()


def make_robot(port: str, robot_id: str, calibration_dir: Path) -> SO101Follower:
    cfg = SO101FollowerConfig(
        id=robot_id,
        port=port,
        calibration_dir=calibration_dir,
        cameras={},
    )
    return SO101Follower(cfg)


def send_frame(robot: SO101Follower, data: dict[str, float]) -> None:
    action = {f"{motor}.pos": value for motor, value in data.items()}
    robot.send_action(action)


def replay_once(
    left: SO101Follower,
    right: SO101Follower,
    frames: list[dict[str, dict[str, float] | float]],
    speed_scale: float,
) -> None:
    if not frames:
        return

    speed_scale = max(1e-3, speed_scale)
    start_time = time.perf_counter()
    first_timestamp = frames[0]["t"]

    for frame in frames:
        target_time = (frame["t"] - first_timestamp) / speed_scale
        while time.perf_counter() - start_time < target_time:
            time.sleep(0.001)
        send_frame(left, frame["left"])  # type: ignore[arg-type]
        send_frame(right, frame["right"])  # type: ignore[arg-type]


def main() -> None:
    args = parse_args()
    motion = json.loads(args.motion.read_text())
    frames = motion.get("frames", [])
    if not frames:
        raise SystemExit("Motion file contains no frames.")

    left = make_robot(args.left_port, args.left_id, args.calibration_dir)
    right = make_robot(args.right_port, args.right_id, args.calibration_dir)

    left.connect(calibrate=False)
    right.connect(calibrate=False)

    try:
        print("Starting replay. Press Ctrl+C to stop.")
        while True:
            replay_once(left, right, frames, args.speed_scale)
            if not args.loop:
                break
    finally:
        right.disconnect()
        left.disconnect()


if __name__ == "__main__":
    main()
