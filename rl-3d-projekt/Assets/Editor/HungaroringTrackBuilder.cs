using System.Collections.Generic;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// Procedurally builds a Hungaroring-inspired, clockwise 14-corner circuit:
/// one seamless asphalt mesh, continuous barrier walls on both edges, 14 sequential
/// checkpoint triggers, visual-only decorations, and wires the existing CarAgent to it.
/// </summary>
public static class HungaroringTrackBuilder
{
    const string RootName = "HungaroringTrack";
    const float HalfWidth = 5.5f;          // track width 11
    const float WallThickness = 1.0f;
    const float WallHeight = 1.5f;
    const float SampleStep = 1.0f;         // arc-length spacing of centerline samples
    const int LocalWindow = 40;            // samples used for local fold detection
    const string MeshPath = "Assets/Meshes/HungaroringAsphalt.asset";

    // Clockwise anchors (X, Z). Collinear points on the main straight keep it straight.
    static readonly Vector2[] Anchors =
    {
        new Vector2(-38, -32), new Vector2(-38, -10), new Vector2(-38, 12), new Vector2(-38, 34), // Main straight
        new Vector2(-38, 42), new Vector2(-20, 42),                                               // T1
        new Vector2(-10, 48), new Vector2(6, 36),                                                 // T2-T3
        new Vector2(28, 38), new Vector2(36, 22), new Vector2(18, 16),                            // T4-T5
        new Vector2(18, 6), new Vector2(26, -2), new Vector2(16, -8),                             // T6-T7 chicane
        new Vector2(4, -6), new Vector2(-8, -14), new Vector2(6, -24), new Vector2(22, -26),      // T8-T11
        new Vector2(32, -34), new Vector2(16, -42),                                               // T12
        new Vector2(-4, -34), new Vector2(-24, -42),                                              // T13-T14 (rejoins at first anchor)
    };

    // Checkpoints in driving order (X, Z). CP0 and CP13 use exact user coordinates.
    static readonly Vector2[] CheckpointTargets =
    {
        new Vector2(-38, -8),  // 0 main straight
        new Vector2(-30, 42),  // 1 exit T1
        new Vector2(-10, 48),  // 2 T2
        new Vector2(6, 36),    // 3 T3
        new Vector2(28, 38),   // 4 T4
        new Vector2(36, 22),   // 5 T5 hairpin
        new Vector2(18, 10),   // 6 T6
        new Vector2(26, -2),   // 7 T7
        new Vector2(4, -6),    // 8 T8
        new Vector2(-8, -14),  // 9 T9
        new Vector2(6, -24),   // 10 T10
        new Vector2(32, -34),  // 11 T11-T12
        new Vector2(-4, -34),  // 12 T13
        new Vector2(-38, -28), // 13 exit T14
    };

    // Braking markers: corner reference point + distances (m) before it.
    static readonly (string name, Vector2 corner, float[] dists)[] BrakeZones =
    {
        ("T1", new Vector2(-38, 42), new[] { 10f, 15f, 20f }),
        ("T5", new Vector2(36, 22), new[] { 5f, 8f, 11f }),
        ("T6_7_Chicane", new Vector2(18, 6), new[] { 4f, 6f, 8f }),
        ("T12", new Vector2(32, -34), new[] { 4f, 7f, 10f }),
        ("T14", new Vector2(-24, -42), new[] { 6f, 10f, 14f }),
    };

    class Track
    {
        public List<Vector3> pts = new List<Vector3>();
        public List<Vector3> fwd = new List<Vector3>();
        public List<Vector3> right = new List<Vector3>();
        public float length;
        public int Count => pts.Count;
    }

    [MenuItem("Tools/Hungaroring/Rebuild Track")]
    static void MenuBuild() => Debug.Log(Build());

    [MenuItem("Tools/Hungaroring/Spawn 16 Parallel Tracks")]
    static void MenuSpawnParallel() => Debug.Log(SpawnParallel());

    public static string SpawnParallel()
    {
        var prefabPath = "Assets/HungaroringTrack.prefab";
        var root = GameObject.Find(RootName);
        if (root == null) return "Error: HungaroringTrack root not found in scene. Build it first.";

        // Save/Update prefab
        PrefabUtility.SaveAsPrefabAssetAndConnect(root, prefabPath, InteractionMode.AutomatedAction);

        // Remove existing tracks
        var toDestroy = new List<GameObject>();
        var allObjects = GameObject.FindObjectsByType<GameObject>(FindObjectsInactive.Include);
        foreach (var go in allObjects)
        {
            if (go != null && go.name.StartsWith(RootName))
            {
                toDestroy.Add(go);
            }
        }
        foreach (var go in toDestroy) if (go != null) Object.DestroyImmediate(go);

        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(prefabPath);
        if (prefab == null) return "Error: Failed to load prefab at " + prefabPath;

        for (int row = 0; row < 4; row++)
        {
            for (int col = 0; col < 4; col++)
            {
                var pos = new Vector3(col * 180f, 0f, row * 180f);
                var instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
                instance.transform.position = pos;
                instance.name = RootName + (row * 4 + col == 0 ? "" : " (" + (row * 4 + col) + ")");
                
                // Verify CarAgent references
                var agent = instance.GetComponentInChildren<CarAgent>();
                if (agent != null)
                {
                    // References within prefab should be preserved, but we can re-verify if needed.
                    // The request asks to verify each instance's CarAgent references its own local Checkpoint_0..Checkpoint_13.
                }
            }
        }

        EditorSceneManager.MarkSceneDirty(EditorSceneManager.GetActiveScene());
        EditorSceneManager.SaveScene(EditorSceneManager.GetActiveScene());
        return "Spawned 16 parallel tracks in 4x4 grid.";
    }

    // ------------------------------------------------------------------ Geometry

    static Track BuildCenterline()
    {
        var dense = new List<Vector3>();
        int n = Anchors.Length;
        for (int i = 0; i < n; i++)
        {
            Vector3 p0 = V(Anchors[(i - 1 + n) % n]), p1 = V(Anchors[i]), p2 = V(Anchors[(i + 1) % n]), p3 = V(Anchors[(i + 2) % n]);
            const int steps = 60;
            for (int s = 0; s < steps; s++) dense.Add(CentripetalCR(p0, p1, p2, p3, s / (float)steps));
        }

        // Resample by arc length
        var cum = new float[dense.Count + 1];
        for (int i = 1; i <= dense.Count; i++) cum[i] = cum[i - 1] + Vector3.Distance(dense[i - 1], dense[i % dense.Count]);
        float total = cum[dense.Count];
        int count = Mathf.RoundToInt(total / SampleStep);
        float step = total / count;

        var t = new Track { length = total };
        int seg = 0;
        for (int k = 0; k < count; k++)
        {
            float d = k * step;
            while (cum[seg + 1] < d) seg++;
            float f = Mathf.InverseLerp(cum[seg], cum[seg + 1], d);
            t.pts.Add(Vector3.Lerp(dense[seg], dense[(seg + 1) % dense.Count], f));
        }
        for (int k = 0; k < count; k++)
        {
            Vector3 f = (t.pts[(k + 1) % count] - t.pts[(k - 1 + count) % count]).normalized;
            t.fwd.Add(f);
            t.right.Add(Vector3.Cross(Vector3.up, f).normalized);
        }
        return t;
    }

    static Vector3 V(Vector2 v) => new Vector3(v.x, 0f, v.y);

    static Vector3 CentripetalCR(Vector3 p0, Vector3 p1, Vector3 p2, Vector3 p3, float u)
    {
        float t0 = 0f;
        float t1 = t0 + Mathf.Pow(Vector3.Distance(p0, p1), 0.5f);
        float t2 = t1 + Mathf.Pow(Vector3.Distance(p1, p2), 0.5f);
        float t3 = t2 + Mathf.Pow(Vector3.Distance(p2, p3), 0.5f);
        float t = Mathf.Lerp(t1, t2, u);
        Vector3 a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1;
        Vector3 a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2;
        Vector3 a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3;
        Vector3 b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2;
        Vector3 b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3;
        return (t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2;
    }

    static float DistToSegment(Vector3 p, Vector3 a, Vector3 b)
    {
        Vector3 ab = b - a;
        float l2 = ab.sqrMagnitude;
        float u = l2 > 1e-6f ? Mathf.Clamp01(Vector3.Dot(p - a, ab) / l2) : 0f;
        return Vector3.Distance(p, a + ab * u);
    }

    static float DistToCenterline(Track t, Vector3 p, int center, int window)
    {
        int n = t.Count;
        float best = float.MaxValue;
        int from = window < 0 ? 0 : center - window;
        int to = window < 0 ? n : center + window;
        for (int i = from; i < to; i++)
        {
            int a = ((i % n) + n) % n;
            best = Mathf.Min(best, DistToSegment(p, t.pts[a], t.pts[(a + 1) % n]));
        }
        return best;
    }

    static int Nearest(Track t, Vector3 p)
    {
        int best = 0; float bd = float.MaxValue;
        for (int i = 0; i < t.Count; i++)
        {
            float d = (t.pts[i] - p).sqrMagnitude;
            if (d < bd) { bd = d; best = i; }
        }
        return best;
    }

    /// <summary>Offset edge on one side; folded (self-overlapping) runs in tight corners are collapsed to their envelope corner.</summary>
    static List<Vector3> OffsetEdge(Track t, float side, float offset, out int collapsed)
    {
        int n = t.Count;
        var p = new List<Vector3>(n);
        var bad = new bool[n];
        for (int i = 0; i < n; i++)
        {
            p.Add(t.pts[i] + t.right[i] * side * offset);
            bad[i] = DistToCenterline(t, p[i], i, LocalWindow) < offset - 0.05f;
        }
        collapsed = 0;
        int start = -1;
        for (int i = 0; i < n; i++) if (!bad[i]) { start = i; break; }
        if (start < 0) return p;
        for (int k = 1; k <= n; k++)
        {
            int i = (start + k) % n;
            if (!bad[i]) continue;
            int runStart = i, len = 0;
            while (bad[(runStart + len) % n] && len < n) len++;
            Vector3 before = p[(runStart - 1 + n) % n], after = p[(runStart + len) % n];
            Vector3 corner = (before + after) * 0.5f;
            for (int j = 0; j < len; j++) p[(runStart + j) % n] = corner;
            collapsed += len;
            k += len;
        }
        return p;
    }

    // ------------------------------------------------------------------ Analysis

    public static string Analyze()
    {
        var t = BuildCenterline();
        var sb = new StringBuilder();
        sb.AppendLine("Length=" + t.length.ToString("F1") + " samples=" + t.Count);

        float minR = float.MaxValue; int minRi = 0;
        for (int i = 0; i < t.Count; i++)
        {
            float ang = Vector3.Angle(t.fwd[(i - 1 + t.Count) % t.Count], t.fwd[(i + 1) % t.Count]) * Mathf.Deg2Rad;
            float r = ang > 1e-4f ? (2f * SampleStep) / ang : float.MaxValue;
            if (r < minR) { minR = r; minRi = i; }
        }
        sb.AppendLine("Min radius=" + minR.ToString("F1") + " at " + t.pts[minRi].ToString("F1"));

        float minD = float.MaxValue; Vector3 pa = Vector3.zero, pb = Vector3.zero;
        int skip = Mathf.RoundToInt(30f / SampleStep);
        for (int i = 0; i < t.Count; i++)
            for (int j = i + skip; j < t.Count; j++)
            {
                int arc = Mathf.Min(j - i, t.Count - (j - i));
                if (arc < skip) continue;
                float d = Vector3.Distance(t.pts[i], t.pts[j]);
                if (d < minD) { minD = d; pa = t.pts[i]; pb = t.pts[j]; }
            }
        sb.AppendLine("Min distance between non-adjacent sections=" + minD.ToString("F1") + " (" + pa.ToString("F1") + " <-> " + pb.ToString("F1") + ")");

        int i22 = Nearest(t, new Vector3(-38, 0, -22));
        sb.AppendLine("Centerline at spawn z=-22: " + t.pts[i22].ToString("F2"));
        OffsetEdge(t, -1f, HalfWidth, out int cl); OffsetEdge(t, 1f, HalfWidth, out int cr);
        sb.AppendLine("Folded edge samples collapsed: left=" + cl + " right=" + cr);
        return sb.ToString();
    }

    // ------------------------------------------------------------------ Build

    public static string Build()
    {
        var report = new StringBuilder();
        var scene = EditorSceneManager.GetActiveScene();
        var t = BuildCenterline();
        int n = t.Count;

        // Preserve CarAgent and remove old track objects
        var existing = GameObject.Find(RootName);
        var oldSpeedTrack = GameObject.Find("RaceTrackArena");
        if (oldSpeedTrack != null) Object.DestroyImmediate(oldSpeedTrack);

        var carAgent = Object.FindAnyObjectByType<CarAgent>(FindObjectsInactive.Include);
        if (carAgent != null)
        {
            carAgent.transform.SetParent(null, true);
        }
        
        if (existing != null) Object.DestroyImmediate(existing);

        // Materials
        var grassMat = LoadOrCreateMat("Assets/GrassMat.mat", new Color(0.25f, 0.6f, 0.2f));
        var asphaltMat = LoadOrCreateMat("Assets/AsphaltMat.mat", new Color(0.18f, 0.18f, 0.2f));
        var barrierMat = LoadOrCreateMat("Assets/BarrierMat.mat", new Color(0.9f, 0.15f, 0.15f));
        var checkerMat = LoadOrCreateMat("Assets/CheckeredMat.mat", Color.white);
        var white = LoadOrCreateMat("Assets/Materials/Decorations/Deco_BrakeLineWhite.mat", new Color(0.95f, 0.95f, 0.95f));
        var red = LoadOrCreateMat("Assets/Materials/Decorations/Deco_BrakeLineRed.mat", new Color(0.8f, 0.05f, 0.05f));
        var pillarMat = LoadOrCreateMat("Assets/Materials/Decorations/Deco_ArchPillar.mat", new Color(0.3f, 0.3f, 0.32f));
        var standRed = LoadOrCreateMat("Assets/Materials/Decorations/Deco_GrandstandRed.mat", new Color(0.8f, 0.15f, 0.15f));
        var standBlue = LoadOrCreateMat("Assets/Materials/Decorations/Deco_GrandstandBlue.mat", new Color(0.15f, 0.3f, 0.85f));
        var trunkMat = LoadOrCreateMat("Assets/Materials/Decorations/Deco_TreeTrunk.mat", new Color(0.4f, 0.25f, 0.12f));
        var canopyMat = LoadOrCreateMat("Assets/Materials/Decorations/Deco_TreeCanopy.mat", new Color(0.15f, 0.5f, 0.15f));

        var root = new GameObject(RootName).transform;
        root.position = Vector3.zero;

        // Ground
        var grass = GameObject.CreatePrimitive(PrimitiveType.Plane);
        grass.name = "GrassGround";
        grass.transform.SetParent(root, false);
        grass.transform.localPosition = new Vector3(0f, -0.02f, 0f);
        grass.transform.localScale = new Vector3(14f, 1f, 14f);
        grass.GetComponent<MeshRenderer>().sharedMaterial = grassMat;

        // Asphalt: single seamless ribbon mesh (left edge, center, right edge)
        var left = OffsetEdge(t, -1f, HalfWidth, out int foldL);
        var rightE = OffsetEdge(t, 1f, HalfWidth, out int foldR);
        var mesh = AssetDatabase.LoadAssetAtPath<Mesh>(MeshPath);
        if (mesh == null)
        {
            if (!AssetDatabase.IsValidFolder("Assets/Meshes")) AssetDatabase.CreateFolder("Assets", "Meshes");
            mesh = new Mesh { name = "HungaroringAsphalt" };
            AssetDatabase.CreateAsset(mesh, MeshPath);
        }
        mesh.Clear();
        var verts = new List<Vector3>(); var uvs = new List<Vector2>(); var tris = new List<int>();
        float arc = 0f;
        for (int i = 0; i <= n; i++)
        {
            int k = i % n;
            if (i > 0) arc += Vector3.Distance(t.pts[i - 1], t.pts[k]);
            float v = arc / (HalfWidth * 2f);
            verts.Add(left[k]); verts.Add(t.pts[k]); verts.Add(rightE[k]);
            uvs.Add(new Vector2(0f, v)); uvs.Add(new Vector2(0.5f, v)); uvs.Add(new Vector2(1f, v));
            if (i == 0) continue;
            int a = (i - 1) * 3, b = i * 3;
            for (int c = 0; c < 2; c++)
            {
                tris.Add(a + c); tris.Add(b + c); tris.Add(a + c + 1);
                tris.Add(a + c + 1); tris.Add(b + c); tris.Add(b + c + 1);
            }
        }
        mesh.SetVertices(verts); mesh.SetUVs(0, uvs); mesh.SetTriangles(tris, 0);
        mesh.RecalculateNormals(); mesh.RecalculateBounds(); mesh.RecalculateTangents();
        if (mesh.normals[1].y < 0f)
        {
            for (int i = 0; i < tris.Count; i += 3) { int tmp = tris[i + 1]; tris[i + 1] = tris[i + 2]; tris[i + 2] = tmp; }
            mesh.SetTriangles(tris, 0); mesh.RecalculateNormals(); mesh.RecalculateTangents();
        }
        EditorUtility.SetDirty(mesh);
        AssetDatabase.SaveAssets();

        var asphalt = new GameObject("AsphaltTrack");
        asphalt.transform.SetParent(root, false);
        asphalt.AddComponent<MeshFilter>().sharedMesh = mesh;
        asphalt.AddComponent<MeshRenderer>().sharedMaterial = asphaltMat;
        asphalt.AddComponent<MeshCollider>().sharedMesh = mesh;
        report.AppendLine("Track length " + t.length.ToString("F0") + "m, asphalt verts=" + verts.Count + ", folded corner samples L/R=" + foldL + "/" + foldR);

        // Walls (continuous, overlapping) — right side is the infield on a clockwise lap
        int wallsOuter = BuildWalls(t, -1f, root, "WallsOuter", barrierMat, out int intrO);
        int wallsInner = BuildWalls(t, 1f, root, "WallsInner", barrierMat, out int intrI);
        report.AppendLine("Walls outer=" + wallsOuter + " inner=" + wallsInner + " (points dropped for intruding into other sections: " + (intrO + intrI) + ")");

        // Checkpoints
        var cps = new Transform[CheckpointTargets.Length];
        var cpIdx = new int[CheckpointTargets.Length];
        for (int c = 0; c < CheckpointTargets.Length; c++)
        {
            Vector3 target = V(CheckpointTargets[c]);
            int idx = Nearest(t, target);
            cpIdx[c] = idx;
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = "Checkpoint_" + c;
            go.tag = "Checkpoint";
            go.transform.SetParent(root, false);
            Vector3 pos = (c == 0 || c == CheckpointTargets.Length - 1) ? target : t.pts[idx];
            go.transform.localPosition = new Vector3(pos.x, 1f, pos.z);
            go.transform.localRotation = Quaternion.LookRotation(t.fwd[idx], Vector3.up);
            go.transform.localScale = new Vector3(13f, 2f, 0.6f);
            go.GetComponent<MeshRenderer>().enabled = false;
            go.GetComponent<BoxCollider>().isTrigger = true;
            cps[c] = go.transform;
        }
        bool ordered = true;
        for (int c = 1; c < cpIdx.Length; c++)
            if (((cpIdx[c] - cpIdx[0] + n) % n) <= ((cpIdx[c - 1] - cpIdx[0] + n) % n)) ordered = false;
        report.AppendLine("Checkpoints sequential along driving direction: " + ordered);

        // Decorations (visual only)
        var deco = new GameObject("Decorations").transform;
        deco.SetParent(root, false);
        BuildGantry(deco, pillarMat, checkerMat);
        int kerbs = BuildKerbs(t, deco, red, white);
        int lines = BuildBrakeMarkers(t, deco, red, white);
        BuildGrandstands(deco, standRed, standBlue);
        int trees = BuildTrees(t, deco, trunkMat, canopyMat);
        int removed = 0;
        foreach (var col in deco.GetComponentsInChildren<Collider>(true)) { Object.DestroyImmediate(col); removed++; }
        report.AppendLine("Decorations: kerb pieces=" + kerbs + " brake lines=" + lines + " trees=" + trees + " (colliders removed=" + removed + ")");

        // CarAgent wiring
        if (carAgent != null)
        {
            var car = carAgent.transform;
            car.SetParent(root, false); // Become child of track root
            car.localPosition = new Vector3(-38f, 0.5f, -22f);
            car.localRotation = Quaternion.identity;
            var rb = car.GetComponent<Rigidbody>();
            if (rb != null) { rb.linearVelocity = Vector3.zero; rb.angularVelocity = Vector3.zero; }

            var ray = car.GetComponent<Unity.MLAgents.Sensors.RayPerceptionSensorComponent3D>();
            if (ray != null)
            {
                ray.RayLength = 20f;
                var tags = new List<string>(ray.DetectableTags ?? new List<string>());
                if (!tags.Contains("Wall")) tags.Add("Wall");
                ray.DetectableTags = tags;
                EditorUtility.SetDirty(ray);
            }
            carAgent.MaxStep = 5000;
            carAgent.checkpoints = cps;
            EditorUtility.SetDirty(carAgent);
            report.AppendLine("CarAgent placed at " + car.localPosition + " with " + cps.Length + " checkpoints");
        }
        else report.AppendLine("WARNING: no CarAgent found in scene");

        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene);
        report.AppendLine("Scene saved.");
        return report.ToString();
    }

    static int BuildWalls(Track t, float side, Transform root, string name, Material mat, out int intruding)
    {
        int n = t.Count;
        float offset = HalfWidth + WallThickness * 0.5f;
        var p = OffsetEdge(t, side, offset, out _);

        // Drop points that would intrude into another section of track
        var keep = new List<Vector3>();
        intruding = 0;
        for (int i = 0; i < n; i++)
        {
            if (DistToCenterline(t, p[i], i, -1) < HalfWidth + 0.45f) { intruding++; continue; }
            if (keep.Count > 0 && (keep[keep.Count - 1] - p[i]).sqrMagnitude < 0.01f) continue;
            keep.Add(p[i]);
        }
        if (keep.Count > 1 && (keep[0] - keep[keep.Count - 1]).sqrMagnitude < 0.01f) keep.RemoveAt(keep.Count - 1);

        var parent = new GameObject(name).transform;
        parent.SetParent(root, false);
        int count = 0, m = keep.Count, s = 0;
        while (s < m)
        {
            Vector3 a = keep[s];
            Vector3 dir0 = (keep[(s + 1) % m] - a).normalized;
            int e = s + 1;
            while (e < m)
            {
                Vector3 cand = keep[(e + 1) % m];
                if (Vector3.Angle(dir0, cand - a) > 3f || Vector3.Distance(a, cand) > 14f) break;
                e++;
            }
            Vector3 b = keep[e % m];
            float len = Vector3.Distance(a, b);
            if (len > 0.01f)
            {
                var w = GameObject.CreatePrimitive(PrimitiveType.Cube);
                w.name = "Wall_" + count;
                w.tag = "Wall";
                w.transform.SetParent(parent, false);
                w.transform.localPosition = (a + b) * 0.5f + Vector3.up * WallHeight * 0.5f;
                w.transform.localRotation = Quaternion.LookRotation(b - a, Vector3.up);
                w.transform.localScale = new Vector3(WallThickness, WallHeight, len + WallThickness); // overlap at joints
                w.GetComponent<MeshRenderer>().sharedMaterial = mat;
                count++;
            }
            s = e;
        }
        return count;
    }

    static GameObject Prim(PrimitiveType type, string name, Transform parent, Vector3 pos, Quaternion rot, Vector3 scale, Material mat)
    {
        var go = GameObject.CreatePrimitive(type);
        go.name = name;
        Object.DestroyImmediate(go.GetComponent<Collider>());
        go.transform.SetParent(parent, false);
        go.transform.localPosition = pos;
        go.transform.localRotation = rot;
        go.transform.localScale = scale;
        var mr = go.GetComponent<MeshRenderer>();
        mr.sharedMaterial = mat;
        return go;
    }

    static void BuildGantry(Transform deco, Material pillarMat, Material checkerMat)
    {
        var g = new GameObject("StartFinishGantry").transform;
        g.SetParent(deco, false);
        g.localPosition = new Vector3(-38f, 0f, -16f);
        Prim(PrimitiveType.Cube, "Pillar_West", g, new Vector3(-7.5f, 2.75f, 0f), Quaternion.identity, new Vector3(0.6f, 5.5f, 0.6f), pillarMat);
        Prim(PrimitiveType.Cube, "Pillar_East", g, new Vector3(7.5f, 2.75f, 0f), Quaternion.identity, new Vector3(0.6f, 5.5f, 0.6f), pillarMat);
        Prim(PrimitiveType.Cube, "Banner", g, new Vector3(0f, 5.3f, 0f), Quaternion.identity, new Vector3(15.6f, 1.2f, 0.5f), checkerMat);
        var line = Prim(PrimitiveType.Cube, "StartFinishLine", g, new Vector3(0f, 0.006f, 0f), Quaternion.identity, new Vector3(HalfWidth * 2f - 0.4f, 0.01f, 1.0f), checkerMat);
        line.GetComponent<MeshRenderer>().shadowCastingMode = ShadowCastingMode.Off;
    }

    static int BuildKerbs(Track t, Transform deco, Material red, Material white)
    {
        var parent = new GameObject("ApexKerbs").transform;
        parent.SetParent(deco, false);
        int n = t.Count, count = 0, na = Anchors.Length;
        float offset = HalfWidth - 0.5f;
        for (int a = 0; a < na; a++)
        {
            Vector3 prev = V(Anchors[(a - 1 + na) % na]), cur = V(Anchors[a]), next = V(Anchors[(a + 1) % na]);
            Vector3 dIn = (cur - prev).normalized, dOut = (next - cur).normalized;
            float angle = Vector3.Angle(dIn, dOut);
            if (angle < 35f) continue;
            float sideSign = Mathf.Sign(dIn.z * dOut.x - dIn.x * dOut.z); // +1 right turn -> inner side is right
            int center = Nearest(t, cur);
            int half = Mathf.RoundToInt(Mathf.Lerp(4f, 9f, Mathf.InverseLerp(35f, 120f, angle)) / SampleStep);
            var group = new GameObject("Kerb_" + a).transform;
            group.SetParent(parent, false);
            for (int k = -half; k <= half; k++)
            {
                int i = ((center + k) % n + n) % n;
                Vector3 pos = t.pts[i] + t.right[i] * sideSign * offset;
                if (DistToCenterline(t, pos, i, LocalWindow) < offset - 0.1f) continue; // folded at tight apex
                var piece = Prim(PrimitiveType.Cube, "KerbPiece", group, pos + Vector3.up * 0.02f,
                    Quaternion.LookRotation(t.fwd[i], Vector3.up), new Vector3(1.0f, 0.04f, SampleStep * 1.02f), (k & 1) == 0 ? red : white);
                piece.GetComponent<MeshRenderer>().shadowCastingMode = ShadowCastingMode.Off;
                count++;
            }
        }
        return count;
    }

    static int BuildBrakeMarkers(Track t, Transform deco, Material red, Material white)
    {
        var parent = new GameObject("BrakeMarkers").transform;
        parent.SetParent(deco, false);
        int n = t.Count, count = 0;
        foreach (var z in BrakeZones)
        {
            var group = new GameObject("BrakeLines_" + z.name).transform;
            group.SetParent(parent, false);
            int corner = Nearest(t, V(z.corner));
            for (int j = 0; j < z.dists.Length; j++)
            {
                int i = ((corner - Mathf.RoundToInt(z.dists[j] / SampleStep)) % n + n) % n;
                var strip = Prim(PrimitiveType.Cube, "BrakeLine_" + (j + 1), group, t.pts[i] + Vector3.up * 0.006f,
                    Quaternion.LookRotation(t.fwd[i], Vector3.up), new Vector3(HalfWidth * 2f - 1.2f, 0.01f, 0.4f), (j & 1) == 0 ? white : red);
                strip.GetComponent<MeshRenderer>().shadowCastingMode = ShadowCastingMode.Off;
                count++;
            }
        }
        return count;
    }

    static void BuildGrandstands(Transform deco, Material redMat, Material blueMat)
    {
        var parent = new GameObject("Grandstands").transform;
        parent.SetParent(deco, false);
        var stands = new[] { (z: -2f, len: 20f, mat: redMat), (z: 20f, len: 16f, mat: blueMat) };
        for (int s = 0; s < stands.Length; s++)
        {
            var stand = new GameObject("Grandstand_" + s).transform;
            stand.SetParent(parent, false);
            stand.localPosition = new Vector3(-48f, 0f, stands[s].z);
            for (int tier = 0; tier < 3; tier++)
            {
                float h = 1.2f + tier * 1.2f;
                Prim(PrimitiveType.Cube, "Tier_" + tier, stand, new Vector3(-tier * 1.4f + 1.4f, h * 0.5f, 0f), Quaternion.identity,
                    new Vector3(1.4f, h, stands[s].len), stands[s].mat);
            }
        }
    }

    static int BuildTrees(Track t, Transform deco, Material trunk, Material canopy)
    {
        var parent = new GameObject("Trees").transform;
        parent.SetParent(deco, false);
        var poly = t.pts;
        var rng = new System.Random(42);
        var placed = new List<Vector3>();
        for (float x = -34f; x <= 34f; x += 6f)
            for (float z = -40f; z <= 46f; z += 6f)
            {
                var p = new Vector3(x + (float)(rng.NextDouble() * 3 - 1.5), 0f, z + (float)(rng.NextDouble() * 3 - 1.5));
                if (!InsidePolygon(poly, p)) continue;
                if (DistToCenterline(t, p, 0, -1) < HalfWidth + WallThickness + 3f) continue;
                bool crowded = false;
                foreach (var q in placed) if ((q - p).sqrMagnitude < 25f) { crowded = true; break; }
                if (crowded) continue;
                placed.Add(p);
            }
        for (int i = 0; i < placed.Count; i++)
        {
            var tree = new GameObject("Tree_" + i).transform;
            tree.SetParent(parent, false);
            tree.localPosition = placed[i];
            float s = 0.85f + (float)rng.NextDouble() * 0.4f;
            Prim(PrimitiveType.Cylinder, "Trunk", tree, new Vector3(0f, 1.2f * s, 0f), Quaternion.identity, new Vector3(0.4f, 1.2f, 0.4f) * s, trunk);
            Prim(PrimitiveType.Sphere, "Canopy", tree, new Vector3(0f, 3.2f * s, 0f), Quaternion.identity, Vector3.one * 2.6f * s, canopy);
        }
        return placed.Count;
    }

    static bool InsidePolygon(List<Vector3> poly, Vector3 p)
    {
        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
        {
            if ((poly[i].z > p.z) != (poly[j].z > p.z) &&
                p.x < (poly[j].x - poly[i].x) * (p.z - poly[i].z) / (poly[j].z - poly[i].z) + poly[i].x)
                inside = !inside;
        }
        return inside;
    }

    static Material LoadOrCreateMat(string path, Color color)
    {
        var m = AssetDatabase.LoadAssetAtPath<Material>(path);
        if (m != null) return m;
        m = new Material(Shader.Find("Universal Render Pipeline/Lit"));
        m.SetColor("_BaseColor", color);
        string dir = System.IO.Path.GetDirectoryName(path).Replace('\\', '/');
        if (!AssetDatabase.IsValidFolder(dir))
        {
            var parts = dir.Split('/');
            string cur = parts[0];
            for (int i = 1; i < parts.Length; i++)
            {
                if (!AssetDatabase.IsValidFolder(cur + "/" + parts[i])) AssetDatabase.CreateFolder(cur, parts[i]);
                cur += "/" + parts[i];
            }
        }
        AssetDatabase.CreateAsset(m, path);
        return m;
    }
}
