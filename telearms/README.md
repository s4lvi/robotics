# telearms

Meta Quest 2 driven teleoperation setup for a pair of SO-101 follower arms using [LeRobot](https://huggingface.co/docs/lerobot/index).

The project exposes:

- a `QuestTeleoperator` that streams dual-controller poses via OpenVR/OpenXR,
- processor builders that adapt those poses to SO-101 follower command/observation spaces,
- Typer CLI entry points to calibrate, teleoperate, and record datasets while capturing a rear camera stream.

> **Important:** The code expects LeRobot \>= 0.4.0 to be installed in the active Python environment. Run everything inside the same environment you used when following the official SO-101 setup guide.

## Hardware overview

- Two SO-101 follower arms (Feetech STS3215 motors).
- Meta Quest 2 headset used in Link / SteamVR (OpenVR) mode.
- Optional third-party arm carrying a rear-facing camera (any OpenCV-accessible camera).

## Quick start

1. Create and activate the LeRobot environment (see official docs).
2. Install project dependencies:

   ```bash
   pip install -e .
   ```

3. Calibrate each arm (only once per mounting):

   ```bash
   telearms calibrate --left-port /dev/tty.usbmodemLEFT --right-port /dev/tty.usbmodemRIGHT
   ```

4. Launch teleoperation:

   ```bash
   telearms teleop \
     --left-port /dev/tty.usbmodemLEFT \
     --right-port /dev/tty.usbmodemRIGHT \
     --urdf-path /path/to/SO-ARM100/urdf/so101.urdf \
     --camera-index 0
   ```

5. Record a dataset (uploads to the Hub unless disabled):

   ```bash
   telearms record \
     --left-port /dev/tty.usbmodemLEFT \
     --right-port /dev/tty.usbmodemRIGHT \
     --repo-id your-hf-username/so101_quest_demo \
     --episodes 25
   ```

See `telearms --help` for the full CLI.

## Meta Quest 2 setup

1. Enable developer mode and Oculus Link.
2. Install SteamVR (or another OpenXR runtime) and confirm the Quest controllers are exposed to OpenVR.
3. Optional: run `scripts/openvr_probe.py` to print tracked device IDs and confirm `QuestTeleoperator` will see both controllers.

## Rear camera mounting

Configure the camera index or URL via CLI flags (`--camera.index`, `--camera.width`, etc.). If the camera rides on a third robot, ensure it publishes a standard UVC stream routed to the control workstation.

## Folder structure

```
telearms/
├── pyproject.toml
├── README.md
├── telearms/
│   ├── __init__.py
│   ├── cli.py
│   ├── config.py
│   ├── monitoring.py
│   └── quest/
│       ├── __init__.py
│       ├── calibration.py
│       └── teleop.py
└── scripts/
    └── openvr_probe.py
```

## Development

- Ruff for linting: `ruff check .`
- MyPy for type checks: `mypy telearms`
- Pytest for future unit tests (stubs only for now).

## Limitations

- Requires a desktop GPU capable of running SteamVR.
- OpenVR pose streaming depends on the headset being in Link/Air Link mode.
- The provided Quest teleoperator has not been validated on Windows; Windows users may need to adjust USB port names in CLI examples.

## References

- [SO-101 assembly and calibration](https://huggingface.co/docs/lerobot/so101)
- [Bring your own hardware guide](https://huggingface.co/docs/lerobot/integrate_hardware)
- [Teleoperators and processor pipelines](https://huggingface.co/docs/lerobot/processors_robots_teleop)
