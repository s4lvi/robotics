from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np


@dataclass(slots=True)
class ControllerCalibration:
    """Stores reference pose data for a VR controller."""

    translation: np.ndarray
    rotation_matrix: np.ndarray

    def to_payload(self) -> Dict[str, list[float]]:  # pragma: no cover - simple carrier
        return {
            "translation": self.translation.tolist(),
            "rotation_matrix": self.rotation_matrix.reshape(-1).tolist(),
        }

    @classmethod
    def from_payload(cls, data: Dict[str, Any]) -> "ControllerCalibration":
        translation = np.asarray(data["translation"], dtype=np.float64)
        rotation = np.asarray(data["rotation_matrix"], dtype=np.float64).reshape(3, 3)
        return cls(translation=translation, rotation_matrix=rotation)


@dataclass(slots=True)
class QuestCalibration:
    """Calibration bundle shared between both controllers."""

    left: ControllerCalibration
    right: ControllerCalibration

    def save(self, path: Path) -> None:
        payload: Dict[str, Any] = {
            "left": self.left.to_payload(),
            "right": self.right.to_payload(),
        }
        path.write_text(json.dumps(payload, indent=2))

    @classmethod
    def load(cls, path: Path) -> Optional["QuestCalibration"]:
        if not path.exists():
            return None
        data = json.loads(path.read_text())
        return cls(
            left=ControllerCalibration.from_payload(data["left"]),
            right=ControllerCalibration.from_payload(data["right"]),
        )


def compute_reference(translation: np.ndarray, rotation: np.ndarray) -> ControllerCalibration:
    rotation_matrix = quaternion_to_rotation(rotation)
    return ControllerCalibration(translation=translation, rotation_matrix=rotation_matrix)


def quaternion_to_rotation(quaternion: np.ndarray) -> np.ndarray:
    q = quaternion / np.linalg.norm(quaternion)
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y**2 + z**2), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x**2 + z**2), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x**2 + y**2)],
        ],
        dtype=np.float64,
    )
