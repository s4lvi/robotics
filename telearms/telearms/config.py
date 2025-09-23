from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional


@dataclass(slots=True)
class ArmSerialConfig:
    """Serial connection settings for a single SO-101 follower arm."""

    port: str
    robot_id: str
    name: str
    baudrate: int = 1_000_000


@dataclass(slots=True)
class CameraRuntimeConfig:
    """Configuration for the rear camera."""

    index_or_path: str | int = 0
    width: int = 1280
    height: int = 720
    fps: int = 30


@dataclass(slots=True)
class QuestCalibFile:
    """Path to a calibration JSON file shared between sessions."""

    path: Path

    def __post_init__(self) -> None:
        self.path = self.path.expanduser().resolve()


@dataclass(slots=True)
class DualSetupConfig:
    """Complete runtime configuration for the dual-arm Quest teleop stack."""

    left: ArmSerialConfig
    right: ArmSerialConfig
    camera: Optional[CameraRuntimeConfig] = None
    calibration_file: Optional[QuestCalibFile] = None
    urdf_path: Optional[Path] = None

    def ensure_dirs(self) -> None:
        if self.calibration_file:
            self.calibration_file.path.parent.mkdir(parents=True, exist_ok=True)
