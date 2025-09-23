# VR Teleop Handoff Notes

This document summarizes the current dual-arm SO-101 + Meta Quest 2 setup so the work can continue on the Windows development machine.

## Repository Layout & Key Additions

- `pyproject.toml`: editable install with `lerobot`, `openvr`, `opencv-python`, `typer`, etc.
- `telearms/cli.py`: Typer CLI exposing `calibrate` and `teleop` commands.
- `telearms/quest/teleop.py`: Meta Quest 2 OpenVR bridge (dual controller polling, recentering, smoothing).
- `telearms/robots/so101_end_effector.py`: SO-101 follower wrapper that applies IK (needs URDF path).
- `telearms/scripts/record_motion.py`: ENTER-to-start/stop joint logging. Use `--disable-torque` to unlock joints.
- `telearms/scripts/replay_motion.py`: Replays saved joint trajectories at controllable speed.
- `telearms/scripts/reach_demo.py`: Simple reach-out / retract motion example.
- Calibration JSONs live under `/Users/jordansalvi/Projects/robotics/telearms/calibration/` on macOS.

## macOS State (9/21/2025)

- Both follower arms calibrated with IDs `so101_left` (`/dev/tty.usbmodem5A460826251`) and `so101_right` (`/dev/tty.usbmodem5A460817541`).
- `telearms` installed editable into the base conda env, along with `lerobot` 0.3.3 and extras (`feetech-servo-sdk`, etc.).
- SteamVR + Quest Link tested; `telearms teleop` connects but not fully exercised (headset needed charging).
- Recording script tested enough to confirm torque unlock option needed. JSON example stored as `reach_take1.json` (not committed).

## Windows Continuation Checklist

1. **Environment setup**
   - Install Python 3.10/3.11, clone repo, `pip install -e .` (will pull `lerobot` + dependencies).
   - Install SteamVR/OpenXR runtime, ensure Quest 2 detected via Link or Air Link.
   - On Windows the `openvr` wheel ships with x64 DLLs compatible out of the box.
   - Install Feetech USB drivers; verify both arms appear as COM ports.

2. **Calibrations**
   - Copy existing calibration JSONs or redo calibration with `python -m lerobot.calibrate` per arm.
   - Update CLI commands with Windows COM port names (e.g., `COM5`, `COM6`).

3. **Teleoperation Validation**
   - Run `telearms teleop --left-port COMx --right-port COMy --urdf-path <path> --calibration-dir <...>`.
   - Confirm recenter (system button) and gripper trigger logic operate correctly.
   - Tune `--translation-gain`, `--max-step-m`, and EE bounds if necessary for Windows latency.

4. **Recording / Replay**
   - Use `record_motion.py --disable-torque` for manual demonstration data.
   - Use `replay_motion.py --motion saved.json` to verify deterministic playback.
   - Consider wrapping these in CLI commands for consistency.

5. **Camera Integration**
   - Optional rear camera: supply `--camera-index` (or update to OpenCV capture path). Confirm drivers on Windows.

6. **Future Tasks**
   - Add dataset recording pipeline hooking Quest teleop into `lerobot.record`.
   - Add unit tests / mocks for Quest teleop (possible stub using prerecorded OpenVR logs).
   - Evaluate trajectories and calibrations on Windows; update documentation with OS-specific steps.

## Known Issues & Notes

- macOS USB permissions: required manual approval; Windows will need driver installation but fewer restrictions.
- `openvr` arm64 DLL missing on macOS; we worked around by not importing when calibrating. Windows version should be fine.
- `numpy`/`pandas` binary mismatch on macOS required reinstall; watch for similar resolver warnings on Windows.
- `telearms/scripts/record_motion.py` currently uses blocking stdin polling; on Windows, `select` only works on sockets. Replace with `msvcrt.kbhit()` when porting.
- Ensure URDF path references Windows filesystem (spaces require quoting).

## Command Reference

Calibration (per arm):
```bash
python -m lerobot.calibrate \
  --robot.type=so101_follower \
  --robot.port=COM5 \
  --robot.id=so101_left \
  --robot.calibration_dir=C:/teleop/calibration
```

Teleoperation:
```bash
telearms teleop \
  --left-port COM5 \
  --right-port COM6 \
  --left-id so101_left \
  --right-id so101_right \
  --urdf-path C:/SO-ARM100/urdf/so101.urdf \
  --calibration-dir C:/teleop/calibration \
  --camera-index 0
```

Recording sample:
```bash
python telearms/scripts/record_motion.py \
  --left-port COM5 --right-port COM6 \
  --calibration-dir C:/teleop/calibration \
  --output reach_take1.json \
  --fps 60 --disable-torque
```

Replay sample:
```bash
python telearms/scripts/replay_motion.py \
  --left-port COM5 --right-port COM6 \
  --calibration-dir C:/teleop/calibration \
  --motion reach_take1.json --speed-scale 1.0
```

## Final Notes

- `.DS_Store` and `reach_take1.json` are untracked; clean or replicate on Windows as needed.
- When porting the record script to Windows, replace the `select` call with platform-appropriate non-blocking input handling.
- The teleop CLI assumes `openvr` is importable; if you run calibration before installing VR dependencies, temporarily comment out the import or use `python -m lerobot.calibrate` directly.

Good luck with the Windows migration—feel free to reach out if the Quest controllers fail to appear or the Feetech COM ports need troubleshooting.
