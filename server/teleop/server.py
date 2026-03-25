"""
WebRTC signaling + data server for teleoperation.

Serves the WebXR client, handles WebRTC signaling, relays controller
poses to the arm controller, and streams camera video to the Quest.
"""

import asyncio
import json
import logging
import os
import platform
from pathlib import Path

from aiohttp import web
from aiortc import RTCPeerConnection, RTCSessionDescription
from aiortc.contrib.media import MediaPlayer

from teleop.arm_controller import ArmController

logger = logging.getLogger(__name__)

WEB_DIR = Path(__file__).resolve().parent.parent.parent / "web"
ASSETS_DIR = Path(__file__).resolve().parent / "assets"
pcs: set[RTCPeerConnection] = set()
arm_controller: ArmController | None = None


async def index(request: web.Request) -> web.Response:
    return web.FileResponse(WEB_DIR / "index.html")


async def urdf(request: web.Request) -> web.Response:
    """Serve the SO-101 URDF for the client-side arm renderer."""
    # Rewrite mesh paths from "meshes/foo.stl" to "/meshes/foo.stl"
    # so the browser can fetch them as absolute URLs.
    urdf_text = (ASSETS_DIR / "so101.urdf").read_text()
    urdf_text = urdf_text.replace('filename="meshes/', 'filename="/meshes/')
    return web.Response(text=urdf_text, content_type="application/xml")


async def offer(request: web.Request) -> web.Response:
    """Handle WebRTC offer from the Quest client."""
    params = await request.json()
    offer_sdp = RTCSessionDescription(sdp=params["sdp"], type=params["type"])

    pc = RTCPeerConnection()
    pcs.add(pc)

    @pc.on("connectionstatechange")
    async def on_connectionstatechange():
        logger.info("Connection state: %s", pc.connectionState)
        if pc.connectionState == "failed" or pc.connectionState == "closed":
            await pc.close()
            pcs.discard(pc)

    # Create server-side state channel for broadcasting robot state
    state_channel = pc.createDataChannel("state", protocol="json")
    asyncio.ensure_future(state_broadcast_loop(state_channel))

    @pc.on("datachannel")
    def on_datachannel(channel):
        logger.info("Data channel received: %s", channel.label)

        @channel.on("message")
        def on_message(message):
            data = json.loads(message)
            if data.get("type") == "command" and arm_controller:
                arm_controller.handle_command(data)
            elif data.get("type") == "head_pose" and arm_controller:
                arm_controller.handle_head_pose(data)

    # Add camera video track (platform-aware)
    try:
        cam_device, cam_format = _detect_camera()
        player = MediaPlayer(cam_device, format=cam_format, options={
            "video_size": "1280x720",
            "framerate": "30",
        })
        if player.video:
            pc.addTrack(player.video)
            logger.info("Camera track added (%s via %s)", cam_device, cam_format)
    except Exception as e:
        logger.warning("No camera available: %s. Running without video.", e)

    await pc.setRemoteDescription(offer_sdp)
    answer = await pc.createAnswer()
    await pc.setLocalDescription(answer)

    return web.json_response({
        "sdp": pc.localDescription.sdp,
        "type": pc.localDescription.type,
    })


async def state_broadcast_loop(channel):
    """Send robot joint state to client at 30Hz."""
    # Wait for the channel to open (it won't be open until the handshake completes)
    while channel.readyState == "connecting":
        await asyncio.sleep(0.1)

    if channel.readyState != "open":
        logger.warning("State channel failed to open (state: %s)", channel.readyState)
        return

    logger.info("State broadcast started on channel: %s", channel.label)
    while channel.readyState == "open":
        if arm_controller:
            state = arm_controller.get_state()
            channel.send(json.dumps(state))
        await asyncio.sleep(1 / 30)

    logger.info("State broadcast ended (channel %s)", channel.readyState)


async def on_startup(app: web.Application):
    global arm_controller
    arm_controller = ArmController()
    await arm_controller.connect()
    logger.info("Arm controller connected")


async def on_shutdown(app: web.Application):
    coros = [pc.close() for pc in pcs]
    await asyncio.gather(*coros)
    pcs.clear()
    if arm_controller:
        arm_controller.disconnect()


def _detect_camera() -> tuple[str, str]:
    """Return (device, format) for the camera based on OS.

    Override with env vars: TELEOP_CAM_DEVICE, TELEOP_CAM_FORMAT.
    """
    device = os.environ.get("TELEOP_CAM_DEVICE")
    fmt = os.environ.get("TELEOP_CAM_FORMAT")
    if device and fmt:
        return device, fmt

    system = platform.system()
    if system == "Darwin":
        return device or "0", fmt or "avfoundation"
    elif system == "Linux":
        return device or "/dev/video0", fmt or "v4l2"
    raise RuntimeError(f"Unsupported platform: {system}")


def create_app() -> web.Application:
    app = web.Application()
    app.on_startup.append(on_startup)
    app.on_shutdown.append(on_shutdown)

    app.router.add_get("/", index)
    app.router.add_get("/urdf", urdf)
    app.router.add_post("/offer", offer)
    app.router.add_static("/meshes/", ASSETS_DIR / "meshes", show_index=False)
    app.router.add_static("/static/", WEB_DIR, show_index=False)

    return app


def _print_local_ips():
    """Print local network IPs so the operator knows what to enter on the Quest."""
    import socket
    hostname = socket.gethostname()
    try:
        # Get all IPs
        addrs = socket.getaddrinfo(hostname, None, socket.AF_INET)
        ips = sorted(set(addr[4][0] for addr in addrs if not addr[4][0].startswith("127.")))
    except Exception:
        ips = []

    if not ips:
        # Fallback: connect to external to find local IP
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ips = [s.getsockname()[0]]
            s.close()
        except Exception:
            ips = ["(unknown)"]

    logger.info("=" * 50)
    logger.info("Teleop server starting")
    logger.info("Connect your Quest to one of:")
    for ip in ips:
        logger.info("  http://%s:8080", ip)
    logger.info("=" * 50)


def main():
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
        datefmt="%H:%M:%S",
    )
    _print_local_ips()
    app = create_app()
    web.run_app(app, host="0.0.0.0", port=8080)


if __name__ == "__main__":
    main()
