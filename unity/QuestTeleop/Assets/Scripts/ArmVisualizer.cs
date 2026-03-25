using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Manages the 3D visualization of an SO-101 arm from joint angles.
///
/// Joint hierarchy matches the URDF: each joint rotates around its local Z axis.
/// The joint GameObjects must be assigned in order and have their initial transforms
/// set to match the URDF joint origins (done automatically if imported via URDF importer,
/// or manually from the URDF origin values).
/// </summary>
public class ArmVisualizer : MonoBehaviour
{
    [Header("Joint Transforms (base to tip)")]
    [Tooltip("Assign in order: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper")]
    [SerializeField] private Transform[] joints = new Transform[6];

    [Header("Appearance")]
    [SerializeField] private Color currentColor = new Color(0f, 0.8f, 0.4f, 1f);
    [SerializeField] private Color targetColor = new Color(1f, 0.53f, 0f, 0.3f);
    [SerializeField] private bool isGhostOverlay = false;

    /// <summary>Joint names matching the URDF and server protocol.</summary>
    public static readonly string[] JointNames =
    {
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper"
    };

    // Store initial local rotations so we can apply deltas correctly
    private Quaternion[] initialLocalRotations;

    private void Awake()
    {
        initialLocalRotations = new Quaternion[joints.Length];
        for (int i = 0; i < joints.Length; i++)
        {
            if (joints[i] != null)
                initialLocalRotations[i] = joints[i].localRotation;
        }

        ApplyMaterials();
    }

    /// <summary>
    /// Set joint angles from a float array (radians).
    /// All joints in the SO-101 URDF rotate around local Z.
    /// </summary>
    public void SetJointAngles(float[] angles)
    {
        if (angles == null) return;

        int count = Mathf.Min(angles.Length, joints.Length);
        for (int i = 0; i < count; i++)
        {
            if (joints[i] == null) continue;

            // URDF convention: all SO-101 joints rotate around local Z
            float angleDeg = angles[i] * Mathf.Rad2Deg;
            joints[i].localRotation = initialLocalRotations[i] * Quaternion.AngleAxis(angleDeg, Vector3.forward);
        }
    }

    /// <summary>
    /// Auto-discover joint transforms by name in the hierarchy.
    /// Call this after importing the URDF model.
    /// </summary>
    public void AutoAssignJoints()
    {
        var lookup = new Dictionary<string, Transform>();
        foreach (var t in GetComponentsInChildren<Transform>())
        {
            lookup[t.name] = t;
        }

        for (int i = 0; i < JointNames.Length; i++)
        {
            if (lookup.TryGetValue(JointNames[i], out var found))
            {
                joints[i] = found;
                Debug.Log($"Auto-assigned joint {JointNames[i]} -> {found.name}");
            }
            else
            {
                Debug.LogWarning($"Joint not found in hierarchy: {JointNames[i]}");
            }
        }

        // Re-capture initial rotations
        initialLocalRotations = new Quaternion[joints.Length];
        for (int i = 0; i < joints.Length; i++)
        {
            if (joints[i] != null)
                initialLocalRotations[i] = joints[i].localRotation;
        }
    }

    private void ApplyMaterials()
    {
        Color color = isGhostOverlay ? targetColor : currentColor;
        var renderers = GetComponentsInChildren<MeshRenderer>();
        foreach (var r in renderers)
        {
            var mat = new Material(Shader.Find("Universal Render Pipeline/Lit"));
            mat.color = color;

            if (isGhostOverlay)
            {
                // Transparent ghost
                mat.SetFloat("_Surface", 1); // Transparent
                mat.SetFloat("_Blend", 0);   // Alpha
                mat.SetFloat("_AlphaClip", 0);
                mat.SetOverrideTag("RenderType", "Transparent");
                mat.renderQueue = 3000;
                mat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
                mat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
                mat.SetInt("_ZWrite", 0);
                mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            }

            r.material = mat;
        }
    }
}
