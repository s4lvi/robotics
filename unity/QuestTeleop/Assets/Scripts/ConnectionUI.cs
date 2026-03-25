using UnityEngine;
using TMPro;

/// <summary>
/// In-VR UI panel for entering the server address and connecting.
/// Shows on launch, hides after successful connection.
/// </summary>
public class ConnectionUI : MonoBehaviour
{
    [SerializeField] private WebRTCClient webrtcClient;
    [SerializeField] private TMP_InputField serverUrlInput;
    [SerializeField] private TextMeshProUGUI statusLabel;
    [SerializeField] private GameObject uiPanel;

    private void Start()
    {
        // Load last-used server URL
        string saved = PlayerPrefs.GetString("ServerUrl", "http://192.168.1.100:8080");
        if (serverUrlInput != null)
            serverUrlInput.text = saved;

        if (webrtcClient != null)
            webrtcClient.OnConnectionStateChanged += OnStateChanged;

        Show();
    }

    private void OnDestroy()
    {
        if (webrtcClient != null)
            webrtcClient.OnConnectionStateChanged -= OnStateChanged;
    }

    /// <summary>Called from the Connect button.</summary>
    public void OnConnectPressed()
    {
        if (webrtcClient == null || serverUrlInput == null) return;

        string url = serverUrlInput.text.Trim();
        if (string.IsNullOrEmpty(url)) return;

        // Save for next launch
        PlayerPrefs.SetString("ServerUrl", url);
        PlayerPrefs.Save();

        // Update the client's server URL via reflection or a public setter
        // For now, the WebRTCClient reads serverUrl from its serialized field.
        // We'll set it via a public method.
        webrtcClient.SendMessage("SetServerUrl", url);
        webrtcClient.Connect();

        if (statusLabel != null)
            statusLabel.text = "Connecting...";
    }

    public void Show()
    {
        if (uiPanel != null)
            uiPanel.SetActive(true);
    }

    public void Hide()
    {
        if (uiPanel != null)
            uiPanel.SetActive(false);
    }

    private void OnStateChanged(string state)
    {
        UnityMainThreadDispatcher.Enqueue(() =>
        {
            if (statusLabel != null)
                statusLabel.text = state;

            // Auto-hide panel on successful connection
            if (state == "Connected")
                Hide();
        });
    }
}
