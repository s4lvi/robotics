using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.XR.Interaction.Toolkit;

/// <summary>
/// Reads Quest controller poses and buttons, sends commands to the server
/// via the WebRTC client at the XR frame rate.
///
/// Grip button = engage arm control (delta tracking from grab origin).
/// Trigger = proportional gripper control.
/// </summary>
public class ControllerInput : MonoBehaviour
{
    [Header("References")]
    [SerializeField] private WebRTCClient webrtcClient;
    [SerializeField] private Transform leftController;
    [SerializeField] private Transform rightController;

    [Header("Input Actions")]
    [SerializeField] private InputActionReference leftGrip;
    [SerializeField] private InputActionReference rightGrip;
    [SerializeField] private InputActionReference leftTrigger;
    [SerializeField] private InputActionReference rightTrigger;

    private uint leftSeq;
    private uint rightSeq;

    private void OnEnable()
    {
        leftGrip?.action?.Enable();
        rightGrip?.action?.Enable();
        leftTrigger?.action?.Enable();
        rightTrigger?.action?.Enable();
    }

    private void OnDisable()
    {
        leftGrip?.action?.Disable();
        rightGrip?.action?.Disable();
        leftTrigger?.action?.Disable();
        rightTrigger?.action?.Disable();
    }

    private void Update()
    {
        if (webrtcClient == null || !webrtcClient.IsConnected) return;

        SendHand("left", leftController, leftGrip, leftTrigger, ref leftSeq);
        SendHand("right", rightController, rightGrip, rightTrigger, ref rightSeq);
    }

    private void SendHand(
        string hand,
        Transform controller,
        InputActionReference grip,
        InputActionReference trigger,
        ref uint seq)
    {
        if (controller == null) return;

        var pos = controller.position;
        var rot = controller.rotation;
        float gripVal = grip?.action?.ReadValue<float>() ?? 0f;
        float triggerVal = trigger?.action?.ReadValue<float>() ?? 0f;

        seq++;

        var cmd = new ControlCommand
        {
            type = "command",
            hand = hand,
            pos = new float[] { pos.x, pos.y, pos.z },
            rot = new float[] { rot.x, rot.y, rot.z, rot.w },
            trigger = triggerVal,
            grip = gripVal > 0.5f,
            seq = seq
        };

        webrtcClient.SendCommand(JsonUtility.ToJson(cmd));
    }

    [System.Serializable]
    private struct ControlCommand
    {
        public string type;
        public string hand;
        public float[] pos;
        public float[] rot;
        public float trigger;
        public bool grip;
        public uint seq;
    }
}
