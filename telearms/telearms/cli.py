from __future__ import annotations

import json
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np
import typer

from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig

from .config import ArmSerialConfig, CameraRuntimeConfig, DualSetupConfig, QuestCalibFile
from .monitoring import rate_limiter
from .quest import QuestCalibration, QuestTeleoperator
from .quest.teleop import ControllerPose
from .robots import SO101FollowerEndEffector, SO101FollowerEndEffectorConfig

app = typer.Typer(add_completion=False, help="Meta Quest 2 teleoperation utilities for SO-101 arms.")


@dataclass(slots=True)
class _ArmRuntime:
    cfg: ArmSerialConfig
    robot: SO101FollowerEndEffector


def _run_cli(command: list[str]) -> None:
    typer.echo(f"→ Running: {' '.join(command)}")
    subprocess.run(command, check=True)


@app.command()
def calibrate(
    left_port: str = typer.Option(..., help="Serial port for the left follower arm."),
    right_port: str = typer.Option(..., help="Serial port for the right follower arm."),
    left_id: str = typer.Option("so101_left", help="Calibration ID for the left arm."),
    right_id: str = typer.Option("so101_right", help="Calibration ID for the right arm."),
    calibration_dir: Path = typer.Option(
        Path("~/.cache/lerobot/calibration").expanduser(), help="Directory to store calibration JSON files."
    ),
) -> None:
    """Run the official LeRobot calibration flow for both follower arms."""

    base_cmd = [sys.executable, "-m", "lerobot.calibrate"]
    for port, arm_id in ((left_port, left_id), (right_port, right_id)):
        cmd = base_cmd + [
            f"--robot.type=so101_follower",
            f"--robot.port={port}",
            f"--robot.id={arm_id}",
            f"--robot.calibration_dir={calibration_dir}",
        ]
        _run_cli(cmd)


@app.command()
def teleop(
    left_port: str = typer.Option(..., help="Serial port for the left follower arm."),
    right_port: str = typer.Option(..., help="Serial port for the right follower arm."),
    urdf_path: Path = typer.Option(..., help="Path to the SO-101 URDF used for IK."),
    calibration_file: Path = typer.Option(
        Path("~/.cache/telearms/quest_calibration.json").expanduser(),
        help="File to load/store Quest controller calibration.",
    ),
    calibration_dir: Path = typer.Option(
        Path("~/.cache/lerobot/calibration").expanduser(),
        help="Directory containing motor calibration JSON files.",
    ),
    hz: float = typer.Option(60.0, min=10.0, max=240.0, help="Target controller update frequency."),
    translation_gain: float = typer.Option(1.0, help="Global gain applied to controller translation deltas."),
    max_step_m: float = typer.Option(0.02, help="Maximum EE delta per iteration (meters)."),
    gripper_close: float = typer.Option(0.6, help="Trigger threshold used to close the gripper."),
    gripper_open: float = typer.Option(0.3, help="Trigger threshold used to open the gripper."),
    recenter_on_start: bool = typer.Option(True, help="Recenter controllers at startup."),
    auto_save_calibration: bool = typer.Option(True, help="Persist calibration after (re)centering."),
    camera_index: Optional[int] = typer.Option(None, help="Optional rear camera index exposed via OpenCV."),
    camera_width: int = typer.Option(1280, help="Rear camera width."),
    camera_height: int = typer.Option(720, help="Rear camera height."),
    camera_fps: int = typer.Option(30, help="Rear camera FPS."),
    skip_robot_calibration: bool = typer.Option(
        True, help="Skip the follower calibration routine during teleop startup."
    ),
    left_id: str = typer.Option("so101_left", help="Runtime ID for the left arm."),
    right_id: str = typer.Option("so101_right", help="Runtime ID for the right arm."),
) -> None:
    """Teleoperate both SO-101 follower arms with a Meta Quest 2 headset."""

    setup = DualSetupConfig(
        left=ArmSerialConfig(port=left_port, robot_id=left_id, name="left"),
        right=ArmSerialConfig(port=right_port, robot_id=right_id, name="right"),
        camera=CameraRuntimeConfig(index_or_path=camera_index, width=camera_width, height=camera_height, fps=camera_fps)
        if camera_index is not None
        else None,
        calibration_file=QuestCalibFile(calibration_file),
        urdf_path=urdf_path,
    )
    setup.ensure_dirs()

    calibration = QuestCalibration.load(setup.calibration_file.path) if setup.calibration_file else None
    quest = QuestTeleoperator(calibration=calibration)
    quest.connect()

    if recenter_on_start or calibration is None:
        typer.echo("Re-centering Quest controllers…")
        quest.recenter()
        if auto_save_calibration and setup.calibration_file:
            quest.calibration.save(setup.calibration_file.path)  # type: ignore[union-attr]
            typer.echo(f"Saved calibration to {setup.calibration_file.path}")

    camera_cfg = {}
    if setup.camera is not None:
        camera_cfg = {
            "rear": OpenCVCameraConfig(
                index_or_path=setup.camera.index_or_path,
                fps=setup.camera.fps,
                width=setup.camera.width,
                height=setup.camera.height,
            )
        }

    left_robot = SO101FollowerEndEffector(
        SO101FollowerEndEffectorConfig(
            id=setup.left.robot_id,
            calibration_dir=calibration_dir,
            port=setup.left.port,
            cameras=camera_cfg,
            urdf_path=setup.urdf_path,
        )
    )

    right_robot = SO101FollowerEndEffector(
        SO101FollowerEndEffectorConfig(
            id=setup.right.robot_id,
            calibration_dir=calibration_dir,
            port=setup.right.port,
            cameras={},
            urdf_path=setup.urdf_path,
        )
    )

    left_robot.connect(calibrate=not skip_robot_calibration)
    right_robot.connect(calibrate=not skip_robot_calibration)

    prev_state = quest.poll()
    prev_left = prev_state.left.translation.copy()
    prev_right = prev_state.right.translation.copy()

    typer.echo("Entering teleoperation loop. Press Ctrl+C to stop.")

    try:
        while True:
            with rate_limiter(hz):
                state = quest.poll()

                if state.left.buttons.get("system") or state.right.buttons.get("system"):
                    typer.echo("Re-centering requested…")
                    quest.recenter()
                    left_robot.reset_buffers()
                    right_robot.reset_buffers()
                    prev_state = quest.poll()
                    prev_left = prev_state.left.translation.copy()
                    prev_right = prev_state.right.translation.copy()
                    if auto_save_calibration and setup.calibration_file:
                        quest.calibration.save(setup.calibration_file.path)  # type: ignore[union-attr]
                        typer.echo(f"Saved calibration to {setup.calibration_file.path}")
                    continue

                left_action = _controller_to_action(
                    state.left,
                    prev_left,
                    translation_gain,
                    max_step_m,
                    gripper_close,
                    gripper_open,
                )
                right_action = _controller_to_action(
                    state.right,
                    prev_right,
                    translation_gain,
                    max_step_m,
                    gripper_close,
                    gripper_open,
                )

                prev_left = state.left.translation.copy()
                prev_right = state.right.translation.copy()

                left_robot.send_action(left_action)
                right_robot.send_action(right_action)
    except KeyboardInterrupt:
        typer.echo("Stopping teleoperation.")
    finally:
        right_robot.disconnect()
        left_robot.disconnect()
        quest.disconnect()


def _controller_to_action(
    pose: ControllerPose,
    previous_translation: np.ndarray,
    gain: float,
    max_step: float,
    trigger_close: float,
    trigger_open: float,
) -> dict[str, float]:
    delta = (pose.translation - previous_translation) * gain
    delta = np.clip(delta, -max_step, max_step)

    if pose.trigger >= trigger_close or pose.buttons.get("grip", False):
        gripper_cmd = 0.0  # close
    elif pose.trigger <= trigger_open or pose.buttons.get("application_menu", False):
        gripper_cmd = 2.0  # open
    else:
        gripper_cmd = 1.0  # hold

    return {
        "delta_x": float(delta[0]),
        "delta_y": float(delta[1]),
        "delta_z": float(delta[2]),
        "gripper": gripper_cmd,
    }


if __name__ == "__main__":  # pragma: no cover
    app()
