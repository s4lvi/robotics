using System;
using System.Collections.Concurrent;
using UnityEngine;

/// <summary>
/// Dispatches actions to the Unity main thread from WebRTC callbacks.
/// Attach to a GameObject in the scene.
/// </summary>
public class UnityMainThreadDispatcher : MonoBehaviour
{
    private static readonly ConcurrentQueue<Action> Queue = new();
    private static UnityMainThreadDispatcher instance;

    private void Awake()
    {
        if (instance != null && instance != this)
        {
            Destroy(gameObject);
            return;
        }
        instance = this;
        DontDestroyOnLoad(gameObject);
    }

    private void Update()
    {
        while (Queue.TryDequeue(out var action))
        {
            action?.Invoke();
        }
    }

    public static void Enqueue(Action action)
    {
        Queue.Enqueue(action);
    }
}
