using UnityEngine;
using TMPro;

/// <summary>
/// Top-level manager for the teleoperation scene.
/// Connects WebRTC, routes robot state to arm visualizers,
/// and manages the video feed display.
/// </summary>
public class TeleopManager : MonoBehaviour
{
    [Header("Networking")]
    [SerializeField] private WebRTCClient webrtcClient;

    [Header("Arm Visualizers")]
    [SerializeField] private ArmVisualizer leftArmCurrent;
    [SerializeField] private ArmVisualizer rightArmCurrent;
    [SerializeField] private ArmVisualizer leftArmTarget;
    [SerializeField] private ArmVisualizer rightArmTarget;

    [Header("Video Display")]
    [SerializeField] private Renderer videoScreen;

    [Header("UI")]
    [SerializeField] private TextMeshProUGUI statusText;
    [SerializeField] private TextMeshProUGUI latencyText;

    private void Start()
    {
        if (webrtcClient == null)
        {
            Debug.LogError("WebRTCClient not assigned!");
            return;
        }

        webrtcClient.OnVideoTrackReceived += OnVideoReceived;
        webrtcClient.OnRobotStateReceived += OnRobotState;
        webrtcClient.OnConnectionStateChanged += OnConnectionChanged;

        // Connection is initiated by ConnectionUI, not here.
    }

    private void OnDestroy()
    {
        if (webrtcClient != null)
        {
            webrtcClient.OnVideoTrackReceived -= OnVideoReceived;
            webrtcClient.OnRobotStateReceived -= OnRobotState;
            webrtcClient.OnConnectionStateChanged -= OnConnectionChanged;
        }
    }

    private void OnVideoReceived(Texture texture)
    {
        if (videoScreen != null)
        {
            videoScreen.material.mainTexture = texture;
        }
    }

    private void OnRobotState(string json)
    {
        // Parse on the main thread
        UnityMainThreadDispatcher.Enqueue(() =>
        {
            var state = JsonUtility.FromJson<RobotState>(json);
            if (state.type != "state") return;

            leftArmCurrent?.SetJointAngles(state.left_joints);
            rightArmCurrent?.SetJointAngles(state.right_joints);
            leftArmTarget?.SetJointAngles(state.left_target);
            rightArmTarget?.SetJointAngles(state.right_target);

            // Latency display
            if (latencyText != null)
            {
                double now = System.DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() / 1000.0;
                double rtt = (now - state.timestamp) * 1000.0;
                latencyText.text = $"RTT: {rtt:F0}ms";
            }
        });
    }

    private void OnConnectionChanged(string state)
    {
        if (statusText != null)
            statusText.text = state;
    }

    /// <summary>
    /// Called from a UI button to reconnect.
    /// </summary>
    public void Reconnect()
    {
        webrtcClient.Disconnect();
        webrtcClient.Connect();
    }

    [System.Serializable]
    private struct RobotState
    {
        public string type;
        public float[] left_joints;
        public float[] right_joints;
        public float[] left_target;
        public float[] right_target;
        public double timestamp;
    }
}
