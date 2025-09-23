from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from lerobot.robots.so101_follower import SO101Follower
from lerobot.robots.so101_follower.config_so101_follower import SO101FollowerConfig


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record a synchronous dual-arm trajectory by pressing ENTER to start/stop.",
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
        "--output",
        type=Path,
        default=Path("dual_arm_motion.json"),
        help="Output JSON file to store recorded joint positions.",
    )
    parser.add_argument("--fps", type=float, default=50.0, help="Sampling rate while recording.")
    parser.add_argument(
        "--disable-torque",
        action="store_true",
        help="Disable motor torque while recording so joints can be moved by hand.",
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


def busy_wait(delay: float) -> None:
    target = time.perf_counter() + delay
    while time.perf_counter() < target:
        pass


def main() -> None:
    args = parse_args()
    delay = 1.0 / args.fps

    left = make_robot(args.left_port, args.left_id, args.calibration_dir)
    right = make_robot(args.right_port, args.right_id, args.calibration_dir)

    left.connect(calibrate=False)
    right.connect(calibrate=False)

    if args.disable_torque:
        left.bus.disable_torque()
        right.bus.disable_torque()

    samples: list[dict[str, dict[str, float]]] = []

    try:
        print("Ready. Press ENTER to start recording. Press ENTER again to stop.")
        input()
        print("Recording…")
        recording = True
        start_time = time.time()
        while recording:
            timestamp = time.time() - start_time
            left_state = left.bus.sync_read("Present_Position")
            right_state = right.bus.sync_read("Present_Position")
            samples.append({
                "t": timestamp,
                "left": left_state,
                "right": right_state,
            })

            if sys.stdin in select_ready():
                line = sys.stdin.readline()
                if line is not None:
                    recording = False
                    break

            busy_wait(delay)
        print(f"Captured {len(samples)} frames. Saving to {args.output}…")
    finally:
        right.disconnect()
        left.disconnect()

    payload = {
        "metadata": {
            "fps": args.fps,
            "left_id": args.left_id,
            "right_id": args.right_id,
            "left_port": args.left_port,
            "right_port": args.right_port,
        },
        "frames": samples,
    }
    args.output.write_text(json.dumps(payload, indent=2))
    print("Done.")


def select_ready() -> set:
    import select

    readable, _, _ = select.select([sys.stdin], [], [], 0)
    return set(readable)


if __name__ == "__main__":
    main()
