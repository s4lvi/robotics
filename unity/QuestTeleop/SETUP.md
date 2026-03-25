# Quest Teleop App — Unity Setup

## Prerequisites

- Unity 6 (6000.0.x) — install via Unity Hub
- Meta Quest 2 or 3 with developer mode enabled
- USB-C cable for sideloading (or Wi-Fi ADB)

## Opening the Project

1. Open Unity Hub → Add → select `unity/QuestTeleop/`
2. Unity will download packages from `manifest.json` (first open takes a few minutes)
3. If prompted about render pipeline, select Universal Render Pipeline (URP)

## Project Configuration

### Build Settings
- File → Build Settings → switch platform to **Android**
- Texture Compression: **ASTC**
- Minimum API Level: **32**

### XR Plugin Management
- Edit → Project Settings → XR Plug-in Management
- Android tab: enable **OpenXR**
- Under OpenXR → Features: enable **Meta Quest Support**
- Under OpenXR → Interaction Profiles: add **Meta Quest Touch Pro Controller Profile**

### Player Settings (Android)
- Other Settings → Color Space: **Linear**
- Other Settings → Graphics APIs: remove Vulkan, keep **OpenGLES3** (or keep both)
- Other Settings → Scripting Backend: **IL2CPP**
- Other Settings → Target Architectures: **ARM64** only

## Scene Setup

Create a new scene (or modify SampleScene):

### 1. Core GameObjects
- Create empty `[TeleopManager]` — add `TeleopManager`, `WebRTCClient`, `ControllerInput`, `UnityMainThreadDispatcher`
- Create empty `[ConnectionUI]` — add `ConnectionUI` + a World Space Canvas with:
  - TMP_InputField for server URL
  - Button for "Connect"
  - TextMeshPro label for status

### 2. XR Origin
- Add XR Origin (XR → XR Origin (VR))
- This gives you camera + left/right controller transforms
- Assign the controller transforms to ControllerInput's `leftController` and `rightController`

### 3. Input Actions
- Use the default XR Interaction Toolkit input actions (XRI Default Input Actions)
- Assign grip and trigger actions to ControllerInput's input action references:
  - Left Grip: `XRI Left/Grip`
  - Right Grip: `XRI Right/Grip`
  - Left Trigger: `XRI Left/Activate`
  - Right Trigger: `XRI Right/Activate`

### 4. Video Screen
- Create a large Quad (3.2m × 1.8m), position at (0, 1.5, -2)
- Assign to TeleopManager's `videoScreen`
- Create a material with URP/Unlit shader, assign to the quad

### 5. SO-101 Arm Models
- Import the STL meshes from `Assets/Models/SO101/`
- Build the joint hierarchy matching the URDF parent-child structure:
  ```
  LeftArm (root, at -0.3, 0.8, -1.0)
    └── shoulder_pan
        └── shoulder_lift
            └── elbow_flex
                └── wrist_flex
                    └── wrist_roll
                        └── gripper
  ```
- Position each joint transform using the URDF origin values
- Add `ArmVisualizer` component to each arm root, click context menu → Auto Assign Joints
- Duplicate for right arm (mirror X scale = -1)
- Duplicate both for ghost overlays (check `isGhostOverlay` on ArmVisualizer)
- Assign all four to TeleopManager

### 6. Wire References
- TeleopManager: assign WebRTCClient, all four ArmVisualizers, video screen, UI texts
- ControllerInput: assign WebRTCClient, controller transforms, input actions
- ConnectionUI: assign WebRTCClient, input field, status label, UI panel

## Building and Deploying

1. Connect Quest via USB, approve connection on headset
2. File → Build and Run
3. The app appears in Quest under "Unknown Sources"

## Testing Without Quest

- Enter Play mode in the Unity Editor
- The app will connect to the server and receive video/state
- Use XR Device Simulator (included in XR Interaction Toolkit) to simulate controllers
