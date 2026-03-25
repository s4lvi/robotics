using System;
using System.Collections;
using System.Text;
using UnityEngine;
using UnityEngine.Networking;
using Unity.WebRTC;

/// <summary>
/// WebRTC client that connects to the Python teleop server.
/// Handles signaling, video track reception, and bidirectional data channels.
/// </summary>
public class WebRTCClient : MonoBehaviour
{
    [Header("Server")]
    [SerializeField] private string serverUrl = "http://192.168.1.100:8080";

    [Header("Events")]
    public Action<Texture> OnVideoTrackReceived;
    public Action<string> OnRobotStateReceived;
    public Action<string> OnConnectionStateChanged;

    private RTCPeerConnection pc;
    private RTCDataChannel controlChannel;
    private RTCDataChannel stateChannel;
    private MediaStream videoStream;
    private bool connected;

    public bool IsConnected => connected;

    public void SetServerUrl(string url)
    {
        serverUrl = url;
    }

    private void Start()
    {
        WebRTC.Initialize();
    }

    private void OnDestroy()
    {
        Disconnect();
        WebRTC.Dispose();
    }

    public void Connect()
    {
        StartCoroutine(ConnectCoroutine());
    }

    public void Disconnect()
    {
        controlChannel?.Close();
        stateChannel?.Close();
        pc?.Close();
        pc?.Dispose();
        pc = null;
        connected = false;
        OnConnectionStateChanged?.Invoke("Disconnected");
    }

    /// <summary>
    /// Send a controller command to the server over the unreliable data channel.
    /// </summary>
    public void SendCommand(string json)
    {
        if (controlChannel?.ReadyState == RTCDataChannelState.Open)
        {
            controlChannel.Send(json);
        }
    }

    private IEnumerator ConnectCoroutine()
    {
        OnConnectionStateChanged?.Invoke("Connecting...");

        // Create peer connection
        var config = new RTCConfiguration
        {
            iceServers = new[]
            {
                new RTCIceServer { urls = new[] { "stun:stun.l.google.com:19302" } }
            }
        };
        pc = new RTCPeerConnection(ref config);

        pc.OnConnectionStateChange = state =>
        {
            Debug.Log($"WebRTC state: {state}");
            connected = state == RTCPeerConnectionState.Connected;
            // Unity main thread dispatch
            UnityMainThreadDispatcher.Enqueue(() =>
                OnConnectionStateChanged?.Invoke(state.ToString()));
        };

        // Create control channel (unreliable for lowest latency)
        var dcInit = new RTCDataChannelInit
        {
            ordered = false,
            maxRetransmits = 0
        };
        controlChannel = pc.CreateDataChannel("control", dcInit);
        controlChannel.OnOpen = () => Debug.Log("Control channel open");
        controlChannel.OnClose = () => Debug.Log("Control channel closed");

        // Listen for server-created state channel
        pc.OnDataChannel = channel =>
        {
            Debug.Log($"Received data channel: {channel.Label}");
            stateChannel = channel;
            stateChannel.OnMessage = bytes =>
            {
                string msg = Encoding.UTF8.GetString(bytes);
                OnRobotStateReceived?.Invoke(msg);
            };
        };

        // Listen for video track
        pc.OnTrack = e =>
        {
            Debug.Log($"Received track: {e.Track.Kind}");
            if (e.Track is VideoStreamTrack videoTrack)
            {
                videoTrack.OnVideoReceived += tex =>
                {
                    OnVideoTrackReceived?.Invoke(tex);
                };
            }
        };

        // Create offer
        var offerOp = pc.CreateOffer();
        yield return offerOp;

        if (offerOp.IsError)
        {
            Debug.LogError($"CreateOffer failed: {offerOp.Error.message}");
            OnConnectionStateChanged?.Invoke("Offer failed");
            yield break;
        }

        var offer = offerOp.Desc;
        var setLocalOp = pc.SetLocalDescription(ref offer);
        yield return setLocalOp;

        if (setLocalOp.IsError)
        {
            Debug.LogError($"SetLocalDescription failed: {setLocalOp.Error.message}");
            yield break;
        }

        // Wait for ICE gathering
        yield return new WaitUntil(() => pc.GatheringState == RTCIceGatheringState.Complete);

        // Send offer to server
        string offerJson = JsonUtility.ToJson(new SignalingMessage
        {
            sdp = pc.LocalDescription.sdp,
            type = pc.LocalDescription.type.ToString().ToLower()
        });

        var req = new UnityWebRequest($"{serverUrl}/offer", "POST");
        req.uploadHandler = new UploadHandlerRaw(Encoding.UTF8.GetBytes(offerJson));
        req.downloadHandler = new DownloadHandlerBuffer();
        req.SetRequestHeader("Content-Type", "application/json");

        yield return req.SendWebRequest();

        if (req.result != UnityWebRequest.Result.Success)
        {
            Debug.LogError($"Signaling failed: {req.error}");
            OnConnectionStateChanged?.Invoke($"Failed: {req.error}");
            req.Dispose();
            yield break;
        }

        // Apply answer
        var answer = JsonUtility.FromJson<SignalingMessage>(req.downloadHandler.text);
        req.Dispose();
        var answerDesc = new RTCSessionDescription
        {
            sdp = answer.sdp,
            type = answer.type == "answer" ? RTCSdpType.Answer : RTCSdpType.Offer
        };

        var setRemoteOp = pc.SetRemoteDescription(ref answerDesc);
        yield return setRemoteOp;

        if (setRemoteOp.IsError)
        {
            Debug.LogError($"SetRemoteDescription failed: {setRemoteOp.Error.message}");
        }
    }

    [Serializable]
    private struct SignalingMessage
    {
        public string sdp;
        public string type;
    }
}
