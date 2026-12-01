using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEngine;
using Unity.Robotics.UrdfImporter;
using Unity.Robotics.UrdfImporter.Control;

/// <summary>
/// Builds a copy of the imported rover prefab with the physical differential
/// loop removed and replaced by a joint-space coupling between the two rear
/// rockers.
///
/// The source prefab is never modified. Run it from
/// Tools > Rover > Build Coupled Differential Prefab.
/// </summary>
public static class BuildCoupledRoverPrefab
{
    const string SourcePath = "Assets/PreFabs/urdf_full_withdifferential.prefab";
    const string TargetPath = "Assets/PreFabs/urdf_full_withdifferential_coupled.prefab";

    // Differential chain: demoted to pure visuals.
    static readonly string[] Demote =
    {
        "Differential", "Ldiff", "Rdiff", "Ldiffcon", "Rdiffcon", "Ldiffcon2", "Rdiffcon2"
    };

    // Rigidbody proxies that closed the two ball joints. Deleted outright.
    static readonly string[] DeleteObjects = { "leftball_anchor", "rightball_anchor" };

    static readonly string[] Wheels  = { "FLD", "FRD", "BLD", "BRD" };
    static readonly string[] Rockers = { "FLS", "FRS", "BLS", "BRS" };

    [MenuItem("Tools/Rover/Build Coupled Differential Prefab")]
    public static void Build()
    {
        if (AssetDatabase.LoadAssetAtPath<GameObject>(SourcePath) == null)
        {
            Debug.LogError($"[CoupledRover] Source prefab not found at {SourcePath}");
            return;
        }

        AssetDatabase.DeleteAsset(TargetPath);
        if (!AssetDatabase.CopyAsset(SourcePath, TargetPath))
        {
            Debug.LogError($"[CoupledRover] Could not copy {SourcePath} to {TargetPath}");
            return;
        }
        AssetDatabase.ImportAsset(TargetPath);

        GameObject root = PrefabUtility.LoadPrefabContents(TargetPath);
        try
        {
            Surgery(root);
            PrefabUtility.SaveAsPrefabAsset(root, TargetPath);
            Debug.Log($"[CoupledRover] Built {TargetPath}. The source prefab is untouched.");
        }
        finally
        {
            PrefabUtility.UnloadPrefabContents(root);
        }

        AssetDatabase.Refresh();
        Selection.activeObject = AssetDatabase.LoadAssetAtPath<GameObject>(TargetPath);
    }

    static void Surgery(GameObject root)
    {
        // 1. The URDF Importer's Controller zeroes every drive's forceLimit at
        //    Start, overwrites jointFriction and angularDamping with 10, and
        //    attaches a JointControl that rewrites xDrive every FixedUpdate.
        //    Nothing drive-based can work while it is present.
        foreach (var c in root.GetComponentsInChildren<Controller>(true))
        {
            Debug.Log($"[CoupledRover] Removing Controller from {Path(c.transform)}");
            Object.DestroyImmediate(c, true);
        }

        // 2. Delete the two ball-joint proxy bodies. This is what removes the
        //    closed loops: two Rigidbodies and four joints go with them.
        foreach (string name in DeleteObjects)
        {
            Transform t = Find(root, name);
            if (t == null) { Debug.LogWarning($"[CoupledRover] '{name}' not found"); continue; }
            Debug.Log($"[CoupledRover] Deleting {Path(t)}");
            Object.DestroyImmediate(t.gameObject, true);
        }

        // 3. Demote the differential chain to visuals. Deepest first, so no
        //    ArticulationBody is removed while a descendant still has one.
        var demote = Demote.Select(n => Find(root, n)).Where(t => t != null)
                           .OrderByDescending(Depth).ToList();

        foreach (Transform t in demote)
        {
            // Colliders must go too. Without a body of their own they would fold
            // into the parent's compound shape and be rebuilt every frame as the
            // visual script moves them.
            foreach (var col in t.GetComponentsInChildren<Collider>(true))
                Object.DestroyImmediate(col, true);

            // UrdfJoint and UrdfInertial both RequireComponent(ArticulationBody),
            // so they have to be destroyed before it.
            foreach (var j in t.GetComponents<UrdfJoint>())     Object.DestroyImmediate(j, true);
            foreach (var i in t.GetComponents<UrdfInertial>())  Object.DestroyImmediate(i, true);
            foreach (var a in t.GetComponents<ArticulationBody>()) Object.DestroyImmediate(a, true);

            Debug.Log($"[CoupledRover] Demoted {Path(t)} to a visual");
        }

        // 4. Rdiffcon's URDF origin is 0 0 0 where the left side gets 0 -0.15 0,
        //    so its frame sat at the top of the pushrod instead of the bottom.
        //    Move the frame and push the children back by the same amount, so the
        //    frame becomes correct without anything moving on screen.
        Transform rdiffcon = Find(root, "Rdiffcon");
        if (rdiffcon != null && rdiffcon.localPosition.sqrMagnitude < 1e-8f)
        {
            Vector3 delta = new Vector3(0.15f, 0f, 0f);
            rdiffcon.localPosition += delta;
            foreach (Transform child in rdiffcon)
                child.localPosition -= delta;
            Debug.Log("[CoupledRover] Corrected Rdiffcon frame to (0.15, 0, 0)");
        }

        // 5. The connector four-bar is the only closed loop left. Its proxies were
        //    1 kg with an inertia of 1.0 sitting beside LCON's 9.5e-5, a 10000:1
        //    jump inside the loop. Bring them into line with the links they join.
        foreach (var rb in root.GetComponentsInChildren<Rigidbody>(true))
        {
            rb.mass = 0.4f;
            // Assigning inertiaTensor is what clears the implicit-tensor flag.
            rb.inertiaTensor = new Vector3(5e-4f, 5e-4f, 5e-4f);
            Debug.Log($"[CoupledRover] Retuned proxy {Path(rb.transform)}");
        }

        // 6. Leftover damping band-aids. The Controller used to silently overwrite
        //    these with 10 at Start; with it gone they would take effect and brake
        //    the wheels hard.
        foreach (string n in Wheels)  SetAngularDamping(root, n, 0.05f);
        foreach (string n in Rockers) SetAngularDamping(root, n, 0.5f);

        // 7. Wire up the replacement.
        ArticulationBody baseLink = Find(root, "base_link")?.GetComponent<ArticulationBody>();
        ArticulationBody bls = Find(root, "BLS")?.GetComponent<ArticulationBody>();
        ArticulationBody brs = Find(root, "BRS")?.GetComponent<ArticulationBody>();

        var coupler = Get<RockerDifferentialCoupler>(root);
        coupler.leftRocker = bls;
        coupler.rightRocker = brs;

        var visual = Get<DifferentialLinkageVisual>(root);
        visual.bar         = Find(root, "Differential");
        visual.leftRod     = Find(root, "Ldiff");
        visual.rightRod    = Find(root, "Rdiff");
        visual.leftTarget  = Find(root, "Ldiffcon2");
        visual.rightTarget = Find(root, "Rdiffcon2");
        visual.leftRocker  = bls;

        var solver = Get<RoverSolverSettings>(root);
        solver.root = baseLink;

        // Manual driving. It finds the eight steer and drive joints by name and
        // calibrates its own axes and signs at Start, so there is nothing to wire.
        var drive = Get<RoverDriveController>(root);
        drive.chassis = baseLink;

        if (bls == null || brs == null)
            Debug.LogError("[CoupledRover] BLS or BRS ArticulationBody missing, coupler is unwired");
    }

    static void SetAngularDamping(GameObject root, string name, float value)
    {
        var ab = Find(root, name)?.GetComponent<ArticulationBody>();
        if (ab == null) { Debug.LogWarning($"[CoupledRover] '{name}' has no ArticulationBody"); return; }
        ab.angularDamping = value;
    }

    static T Get<T>(GameObject go) where T : Component
    {
        return go.GetComponent<T>() ?? go.AddComponent<T>();
    }

    static int Depth(Transform t)
    {
        int d = 0;
        while (t.parent != null) { t = t.parent; d++; }
        return d;
    }

    static string Path(Transform t)
    {
        var parts = new List<string>();
        while (t != null) { parts.Add(t.name); t = t.parent; }
        parts.Reverse();
        return string.Join("/", parts);
    }

    static Transform Find(GameObject root, string name)
    {
        return root.GetComponentsInChildren<Transform>(true).FirstOrDefault(t => t.name == name);
    }
}
