/**
 * WebXR teleoperation client.
 *
 * Handles: WebRTC connection (video + data), WebXR controller input,
 * Three.js scene with video background + URDF arm overlays.
 */

import * as THREE from "three";
import { VRButton } from "three/addons/webxr/VRButton.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";
import URDFLoader from "urdf-loader";

// ── State ──────────────────────────────────────────────────────────

let renderer, scene, camera;
let dataChannel = null;
let pc = null;
let videoTexture = null;
let videoMesh = null;

// URDF arm models — each has a .joints map with .setJointValue()
let leftArm = null;      // current state (solid)
let rightArm = null;
let leftTarget = null;    // commanded target (ghost)
let rightTarget = null;

// Joint names in URDF order — must match server convention
const JOINT_NAMES = [
  "shoulder_pan",
  "shoulder_lift",
  "elbow_flex",
  "wrist_flex",
  "wrist_roll",
  "gripper",
];

// Proximity grab radius — controller must be within this distance
// of an arm's end-effector to engage (in meters, scene units)
const GRAB_RADIUS = 0.15;

// Controller state
const controllers = { left: null, right: null };
const controllerState = {
  left:  { squeeze: 0, trigger: 0, engaged: false, pos: [0, 0, 0], rot: [0, 0, 0, 1], seq: 0 },
  right: { squeeze: 0, trigger: 0, engaged: false, pos: [0, 0, 0], rot: [0, 0, 0, 1], seq: 0 },
};

// Track which arm each hand is controlling (null if not engaged)
const handArmBinding = { left: null, right: null };

const statusEl = document.getElementById("status");
const latencyEl = document.getElementById("latency");
const scaleEl = document.getElementById("scale");
const engageEl = document.getElementById("engage");
const warningsEl = document.getElementById("warnings");
const startBtn = document.getElementById("start-btn");

// ── URDF Loading ──────────────────────────────────────────────────

async function loadArmModel(color, opacity = 1.0) {
  const loader = new URDFLoader();
  const stlLoader = new STLLoader();

  // Tell urdf-loader how to load STL meshes
  loader.loadMeshCb = (path, manager, done) => {
    stlLoader.load(path, (geometry) => {
      const material = new THREE.MeshStandardMaterial({
        color,
        transparent: opacity < 1,
        opacity,
        depthWrite: opacity >= 1,
      });
      const mesh = new THREE.Mesh(geometry, material);
      done(mesh);
    }, undefined, (err) => {
      console.error("Failed to load mesh:", path, err);
      done(null);
    });
  };

  return new Promise((resolve, reject) => {
    loader.load("/urdf", (robot) => {
      resolve(robot);
    }, undefined, reject);
  });
}

function cloneRobot(source, color, opacity) {
  const clone = source.clone();
  // Re-link the .joints map to the cloned joint objects
  clone.joints = {};
  clone.traverse((child) => {
    if (child.isURDFJoint) {
      clone.joints[child.name] = child;
    }
    if (child.isMesh) {
      child.material = new THREE.MeshStandardMaterial({
        color,
        transparent: opacity < 1,
        opacity,
        depthWrite: opacity >= 1,
      });
    }
  });
  return clone;
}

function setArmJoints(robot, jointAngles) {
  if (!robot || !jointAngles) return;
  for (let i = 0; i < JOINT_NAMES.length && i < jointAngles.length; i++) {
    const joint = robot.joints[JOINT_NAMES[i]];
    if (joint) {
      joint.setJointValue(jointAngles[i]);
    }
  }
}

// ── WebRTC ─────────────────────────────────────────────────────────

async function connectWebRTC() {
  pc = new RTCPeerConnection({
    iceServers: [{ urls: "stun:stun.l.google.com:19302" }],
  });

  // Data channel for controller commands (unreliable = lowest latency)
  dataChannel = pc.createDataChannel("control", {
    ordered: false,
    maxRetransmits: 0,
  });

  dataChannel.onopen = () => {
    statusEl.textContent = "Connected";
    console.log("Data channel open");
  };

  dataChannel.onclose = () => {
    statusEl.textContent = "Disconnected";
  };

  // Receive robot state on the server-created channel
  pc.ondatachannel = (event) => {
    const ch = event.channel;
    ch.onmessage = (e) => handleRobotState(JSON.parse(e.data));
  };

  // Receive video track
  pc.ontrack = (event) => {
    console.log("Received video track");
    const video = document.createElement("video");
    video.srcObject = event.streams[0];
    video.autoplay = true;
    video.playsInline = true;
    video.muted = true;
    video.play();

    videoTexture = new THREE.VideoTexture(video);
    videoTexture.colorSpace = THREE.SRGBColorSpace;
    if (videoMesh) {
      videoMesh.material.map = videoTexture;
      videoMesh.material.needsUpdate = true;
      videoMesh.material.color.set(0xffffff);
    }
  };

  // Create offer
  const offer = await pc.createOffer();
  await pc.setLocalDescription(offer);

  // Wait for ICE gathering
  await new Promise((resolve) => {
    if (pc.iceGatheringState === "complete") return resolve();
    pc.onicegatheringstatechange = () => {
      if (pc.iceGatheringState === "complete") resolve();
    };
  });

  // Send offer to server
  const resp = await fetch("/offer", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      sdp: pc.localDescription.sdp,
      type: pc.localDescription.type,
    }),
  });

  const answer = await resp.json();
  await pc.setRemoteDescription(new RTCSessionDescription(answer));
}

// ── Robot State Handling ───────────────────────────────────────────

function handleRobotState(state) {
  if (state.type !== "state") return;

  // Pose the "current" arms from reported joint angles
  setArmJoints(leftArm, state.left_joints);
  setArmJoints(rightArm, state.right_joints);

  // Pose the "target" ghost arms from commanded angles
  setArmJoints(leftTarget, state.left_target);
  setArmJoints(rightTarget, state.right_target);

  // HUD updates
  const now = Date.now() / 1000;
  const rtt = now - state.timestamp;
  latencyEl.textContent = `RTT: ${(rtt * 1000).toFixed(0)}ms`;

  if (state.scale !== undefined)
    scaleEl.textContent = `Scale: ${state.scale.toFixed(2)}x`;

  // Engagement indicators
  const leftE = state.left_engaged ? "L:ENGAGED" : "L:--";
  const rightE = state.right_engaged ? "R:ENGAGED" : "R:--";
  engageEl.textContent = `${leftE}  ${rightE}`;

  // Warnings
  const warns = [];
  if (state.estop) warns.push("E-STOP ACTIVE");
  if (state.left_ik_warn) warns.push("L: out of reach");
  if (state.right_ik_warn) warns.push("R: out of reach");
  warningsEl.textContent = warns.join(" | ");
  warningsEl.style.color = warns.length > 0 ? "#ff4444" : "";
}

// ── Three.js Scene ─────────────────────────────────────────────────

async function initScene() {
  renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.xr.enabled = true;
  document.body.appendChild(renderer.domElement);

  scene = new THREE.Scene();
  camera = new THREE.PerspectiveCamera(
    70, window.innerWidth / window.innerHeight, 0.01, 100
  );
  camera.position.set(0, 1.5, 0.5);

  // Video background — large screen in front of user
  const videoGeo = new THREE.PlaneGeometry(3.2, 1.8);
  const videoMat = new THREE.MeshBasicMaterial({
    color: 0x222222,
    side: THREE.DoubleSide,
  });
  videoMesh = new THREE.Mesh(videoGeo, videoMat);
  videoMesh.position.set(0, 1.5, -2);
  scene.add(videoMesh);

  // Lighting
  scene.add(new THREE.AmbientLight(0xffffff, 0.6));
  const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
  dirLight.position.set(1, 2, 1);
  scene.add(dirLight);

  // Ground reference grid
  const grid = new THREE.GridHelper(4, 20, 0x444444, 0x222222);
  scene.add(grid);

  // Load URDF arm models — load once, clone for each instance
  try {
    const baseModel = await loadArmModel(0x00cc66);

    // Current state arms (solid green)
    leftArm = baseModel;
    leftArm.position.set(-0.3, 0.8, -1.0);
    scene.add(leftArm);

    rightArm = cloneRobot(baseModel, 0x00cc66, 1.0);
    rightArm.position.set(0.3, 0.8, -1.0);
    rightArm.scale.set(-1, 1, 1); // Mirror for right arm
    scene.add(rightArm);

    // Target ghost arms (transparent orange)
    leftTarget = cloneRobot(baseModel, 0xff8800, 0.3);
    leftTarget.position.copy(leftArm.position);
    scene.add(leftTarget);

    rightTarget = cloneRobot(baseModel, 0xff8800, 0.3);
    rightTarget.position.copy(rightArm.position);
    rightTarget.scale.set(-1, 1, 1);
    scene.add(rightTarget);

    console.log("URDF arms loaded successfully");
    console.log("Joints:", Object.keys(leftArm.joints));
  } catch (e) {
    console.error("Failed to load URDF:", e);
    statusEl.textContent = "URDF load failed — check server";
  }

  // XR controllers
  for (let i = 0; i < 2; i++) {
    const controller = renderer.xr.getController(i);
    scene.add(controller);

    // Controller visual — small sphere, color changes based on state
    const geo = new THREE.SphereGeometry(0.02, 16, 16);
    const mat = new THREE.MeshStandardMaterial({ color: 0x888888 });
    const indicator = new THREE.Mesh(geo, mat);
    indicator.name = "indicator";
    controller.add(indicator);

    const hand = i === 0 ? "left" : "right";
    controllers[hand] = controller;
  }

  // VR button
  const vrButton = VRButton.createButton(renderer);
  startBtn.replaceWith(vrButton);

  window.addEventListener("resize", () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });
}

// ── Controller Input ───────────────────────────────────────────────

/**
 * Get the world-space end-effector position for an arm model.
 * Returns the position of the last joint (wrist_roll) as a rough EE.
 */
function getArmEEPosition(armModel) {
  if (!armModel) return null;
  const joint = armModel.joints["wrist_roll"];
  if (!joint) return null;
  const wp = new THREE.Vector3();
  joint.getWorldPosition(wp);
  return wp;
}

/**
 * Find which arm (if any) is close enough to grab.
 * Returns "left" or "right" or null.
 */
function findNearestArm(controllerPos) {
  let best = null;
  let bestDist = GRAB_RADIUS;

  for (const [side, arm] of [["left", leftArm], ["right", rightArm]]) {
    const ee = getArmEEPosition(arm);
    if (!ee) continue;
    const dist = controllerPos.distanceTo(ee);
    if (dist < bestDist) {
      bestDist = dist;
      best = side;
    }
  }
  return best;
}

function updateControllerVisual(hand) {
  const controller = controllers[hand];
  if (!controller) return;
  const indicator = controller.getObjectByName("indicator");
  if (!indicator) return;

  const state = controllerState[hand];

  if (state.engaged) {
    // Engaged — bright green
    indicator.material.color.set(0x00ff44);
    indicator.scale.setScalar(1.5);
  } else if (state.squeeze > 0.3) {
    // Squeezing but not near an arm — yellow warning
    const nearArm = findNearestArm(controller.position);
    indicator.material.color.set(nearArm ? 0x00ff44 : 0xffaa00);
    indicator.scale.setScalar(1.2);
  } else {
    // Idle — gray
    indicator.material.color.set(0x888888);
    indicator.scale.setScalar(1.0);
  }
}

function sendControllerState() {
  if (!dataChannel || dataChannel.readyState !== "open") return;
  if (!renderer.xr.isPresenting) return;

  for (const hand of ["left", "right"]) {
    const controller = controllers[hand];
    if (!controller) continue;

    const pos = controller.position;
    const rot = controller.quaternion;
    const state = controllerState[hand];

    state.pos = [pos.x, pos.y, pos.z];
    state.rot = [rot.x, rot.y, rot.z, rot.w];
    state.seq++;

    const squeezing = state.squeeze > 0.5;

    // Engagement logic: squeeze near an arm to grab, release to let go
    if (squeezing && !state.engaged) {
      const nearArm = findNearestArm(controller.position);
      if (nearArm) {
        state.engaged = true;
        handArmBinding[hand] = nearArm;
      }
    } else if (!squeezing && state.engaged) {
      state.engaged = false;
      handArmBinding[hand] = null;
    }

    updateControllerVisual(hand);

    const msg = {
      type: "command",
      hand: handArmBinding[hand] || hand,  // send to the bound arm
      pos: state.pos,
      rot: state.rot,
      trigger: state.trigger,             // index trigger -> gripper
      grip: state.engaged,                // squeeze -> arm engage
      seq: state.seq,
    };

    // Scale adjustment from thumbstick Y axis
    if (state.thumbstickY && Math.abs(state.thumbstickY) > 0.3) {
      msg.scale_delta = state.thumbstickY * 0.02;
    }

    // E-stop: A/X button
    if (state.primaryButton) {
      msg.estop = true;
    }

    // Home: B/Y button
    if (state.secondaryButton) {
      msg.home = true;
    }

    // Only send if engaged or if there's a special command
    if (state.engaged || msg.estop || msg.home || msg.scale_delta) {
      dataChannel.send(JSON.stringify(msg));
    }
  }
}

// ── Render Loop ────────────────────────────────────────────────────

function animate() {
  renderer.setAnimationLoop((time, frame) => {
    // Read gamepad values from XR input sources
    // Quest Touch layout:
    //   button[0] = index trigger (forefinger, analog)  -> gripper
    //   button[1] = hand squeeze  (middle finger, analog) -> grab arm
    //   button[3] = thumbstick press
    //   button[4] = A (right) / X (left)  -> e-stop
    //   button[5] = B (right) / Y (left)  -> home
    //   axes[2] = thumbstick X, axes[3] = thumbstick Y -> scale
    if (frame) {
      const session = renderer.xr.getSession();
      if (session) {
        for (const source of session.inputSources) {
          const hand = source.handedness === "left" ? "left" : "right";
          if (source.gamepad) {
            const gp = source.gamepad;
            controllerState[hand].trigger = gp.buttons[0]?.value ?? 0;
            controllerState[hand].squeeze = gp.buttons[1]?.value ?? 0;
            controllerState[hand].primaryButton = gp.buttons[4]?.pressed ?? false;
            controllerState[hand].secondaryButton = gp.buttons[5]?.pressed ?? false;
            controllerState[hand].thumbstickY = gp.axes[3] ?? 0;
          }
        }
      }
    }

    sendControllerState();
    renderer.render(scene, camera);
  });
}

// ── Init ───────────────────────────────────────────────────────────

async function init() {
  await initScene();

  try {
    await connectWebRTC();
    statusEl.textContent = "WebRTC connected, waiting for data channel...";
  } catch (e) {
    statusEl.textContent = `Connection failed: ${e.message}`;
    console.error("WebRTC connection failed:", e);
  }

  animate();
}

init();
