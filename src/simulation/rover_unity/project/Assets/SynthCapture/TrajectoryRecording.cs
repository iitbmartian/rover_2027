using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;

namespace SynthCapture
{
    /// <summary>Settings for one recorded trajectory. Written by the editor tool, read at Play.</summary>
    [System.Serializable]
    public class RecordingConfig
    {
        public string trajId = "";
        public int seed = 1;
        public float durationSec = 60f;
        public float fps = 24f;
        public int width = 1280;
        public int height = 720;
        public int jpegQuality = 90;
        [Tooltip("Folder that holds one sub-folder per trajectory. Empty = <project>/Datasets/sequences")]
        public string outputRoot = "";
        public float minFreeDiskGB = 1.5f;
        public float speed = 0.4f;
        public float maxYawRate = 0.35f;
        public float routeRadius = 12f;
        public float settleSec = 2.5f;
        public string cameraName = "left_cam";
        public bool scatterObjects = true;
        [Tooltip("Copies of each labelled object to scatter (1 = only the scene's own). A 60 s route " +
                 "is ~30 m long, so the scene's 16 objects alone leave most frames nearly empty.")]
        public int objectCopies = 3;
        [Tooltip("Steepest ground a route may cross, degrees. Steeper legs are re-planned.")]
        public float maxSlopeDeg = 10f;
        [Tooltip("Furthest a route may climb or descend from the start height, metres.")]
        public float maxRise = 1f;
        public bool quitWhenDone = true;

        public string ResolvedRoot() => string.IsNullOrWhiteSpace(outputRoot)
            ? Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Datasets", "sequences"))
            : outputRoot;

        public string ResolvedId() => string.IsNullOrWhiteSpace(trajId) ? $"traj_s{seed:D4}" : trajId;

        /// <summary>The one-shot hand-off file from the editor tool to Play mode.</summary>
        public static string PendingPath =>
            Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Temp", "dataset_recording.json"));
    }

    /// <summary>
    /// Records one trajectory end to end: settle, plan a seeded route, scatter the
    /// labelled objects beside it, then drive it while SequenceRecorder captures
    /// every frame on a game clock locked to 1/fps. Writes meta.json last, with the
    /// outcome, so a folder without a complete meta.json is an interrupted run.
    ///
    /// Started from Tools > Dataset > Record Trajectory (or the batch entry point),
    /// which writes Temp/dataset_recording.json and enters Play. Nothing is added to
    /// the scene file, so pressing Play normally never records anything.
    /// </summary>
    public class TrajectoryRecording : MonoBehaviour
    {
        public RecordingConfig config = new RecordingConfig();

#if UNITY_EDITOR
        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        static void Bootstrap()
        {
            string path = RecordingConfig.PendingPath;
            if (!File.Exists(path)) return;
            RecordingConfig cfg;
            try { cfg = JsonUtility.FromJson<RecordingConfig>(File.ReadAllText(path)); }
            finally { File.Delete(path); }      // one shot: the next ordinary Play records nothing

            var go = new GameObject("TrajectoryRecording");
            go.AddComponent<TrajectoryRecording>().config = cfg;
        }
#endif

        IEnumerator Start()
        {
            var cfg = config;
            string dir = Path.Combine(cfg.ResolvedRoot(), cfg.ResolvedId());
            if (Directory.Exists(Path.Combine(dir, "unity")))
            {
                Finish(null, $"refusing to overwrite existing trajectory {dir}");
                yield break;
            }

            var rc = FindFirstObjectByType<RoverDriveController>();
            var cam = FindObjectsByType<Camera>(FindObjectsInactive.Exclude, FindObjectsSortMode.None)
                      .FirstOrDefault(c => c.name == cfg.cameraName);
            var shader = InstanceLabeler.FindMaskShader(null);
            if (rc == null || cam == null || shader == null)
            {
                Finish(null, $"missing: {(rc == null ? "RoverDriveController " : "")}" +
                             $"{(cam == null ? "camera '" + cfg.cameraName + "' " : "")}{(shader == null ? "IdMask shader" : "")}");
                yield break;
            }

            // A fixed game step per rendered frame: frame i is at exactly i/fps, however
            // long the capture takes in real time. Physics still steps at its own rate.
            Time.captureDeltaTime = 1f / cfg.fps;
            rc.useKeyboard = false;
            while (!rc.IsReady) yield return null;
            rc.mode = RoverDriveController.SteerMode.Ackermann;

            // Settle: let the rover drop onto its suspension before anything is measured.
            for (float t = 0; t < cfg.settleSec; t += Time.deltaTime) { rc.SetCommand(0, 0, 0); yield return null; }

            var rng = new System.Random(cfg.seed);

            // Extra copies of every labelled object, so a long route has objects in view.
            // Clones are runtime-only; nothing is saved to the scene.
            if (cfg.scatterObjects && cfg.objectCopies > 1)
            {
                var originals = FindObjectsByType<DatasetLabel>(FindObjectsInactive.Exclude, FindObjectsSortMode.InstanceID);
                foreach (var l in originals)
                    for (int c = 1; c < cfg.objectCopies; c++)
                    {
                        var copy = Instantiate(l.gameObject, l.transform.parent);
                        copy.name = $"{l.name}_c{c}";
                    }
                Physics.SyncTransforms();
            }

            var ignore = new List<Transform> { rc.transform };
            ignore.AddRange(FindObjectsByType<DatasetLabel>(FindObjectsInactive.Exclude, FindObjectsSortMode.None)
                            .Select(l => l.transform));

            var driver = new TrajectoryDriver(rc, cfg.speed, cfg.maxYawRate);
            driver.PlanRoute(rng, cfg.speed * cfg.durationSec * 1.3f, cfg.routeRadius, ignore,
                             maxSlopeDeg: cfg.maxSlopeDeg, maxRise: cfg.maxRise);
            Debug.Log($"[TrajectoryRecording] route: {driver.Route.Count} waypoints, {driver.RejectedLegs} legs rejected for slope/height");
            var scatter = new ObjectScatter();
            // Scatter along start -> waypoints, so even a one-waypoint route (a short
            // test drive) has a segment to place objects beside.
            var scatterPath = new List<Vector3> { (rc.chassis != null ? rc.chassis.transform : rc.transform).position };
            scatterPath.AddRange(driver.Route);
            if (cfg.scatterObjects) scatter.Scatter(rng, scatterPath, ignore);

            Directory.CreateDirectory(dir);
            var labeler = new InstanceLabeler(shader, null);
            var rec = new SequenceRecorder(Path.Combine(dir, "unity"), cam,
                rc.chassis != null ? rc.chassis.transform : rc.transform,
                cfg.width, cfg.height, cfg.fps, cfg.jpegQuality, cfg.minFreeDiskGB, labeler);

            int total = Mathf.RoundToInt(cfg.durationSec * cfg.fps);
            string outcome = "complete";
            Debug.Log($"[TrajectoryRecording] {cfg.ResolvedId()}: {total} frames to {dir}");

            for (int i = 0; i < total; i++)
            {
                driver.Step();
                // Not WaitForEndOfFrame: in batch mode nothing renders to a screen, so
                // that never resumes. The recorder renders the camera itself through a
                // render request, so the next frame's update is just as good.
                yield return null;
                if (!rec.CaptureFrame()) { outcome = "stopped: " + rec.StopReason; break; }

                Transform ch = rc.chassis != null ? rc.chassis.transform : rc.transform;
                if (Vector3.Dot(ch.TransformDirection(rc.roverUp), Vector3.up) < 0.5f)
                { outcome = "stopped: rover tipped over"; break; }
                if (i % (int)cfg.fps == 0)
                    Debug.Log($"[TrajectoryRecording] frame {i}/{total}, boxes so far {rec.BoxCount}, waypoint {driver.WaypointIndex}/{driver.Route.Count}");
            }

            driver.Stop();
            rec.Intrinsics(out double fx, out double fy, out double cx, out double cy);
            rec.Close();
            WriteMeta(dir, cfg, rec, scatter, driver, labeler, fx, fy, cx, cy, outcome);
            labeler.Dispose();
            Finish(dir, outcome);
        }

        static void WriteMeta(string dir, RecordingConfig cfg, SequenceRecorder rec, ObjectScatter scatter,
                              TrajectoryDriver driver, InstanceLabeler labeler,
                              double fx, double fy, double cx, double cy, string outcome)
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder("{\n");
            void Kv(string k, string v, bool last = false) => sb.Append($"  \"{k}\": {v}{(last ? "" : ",")}\n");
            string S(string s) => "\"" + Json.Escape(s) + "\"";

            Kv("traj_id", S(cfg.ResolvedId()));
            Kv("outcome", S(outcome));
            Kv("created", S(System.DateTime.Now.ToString("s", ci)));
            Kv("scene", S(UnityEngine.SceneManagement.SceneManager.GetActiveScene().name));
            Kv("unity_version", S(Application.unityVersion));
            Kv("seed", cfg.seed.ToString(ci));
            Kv("fps", cfg.fps.ToString(ci));
            Kv("frames", rec.FrameCount.ToString(ci));
            Kv("boxes", rec.BoxCount.ToString(ci));
            Kv("width", cfg.width.ToString(ci));
            Kv("height", cfg.height.ToString(ci));
            Kv("jpeg_quality", cfg.jpegQuality.ToString(ci));
            Kv("camera", S(cfg.cameraName));
            // Braces added outside the format string: in "{3:F1}}}" .NET reads the
            // "}}" as part of the number format and prints the literal text "F1".
            Kv("intrinsics", "{" + string.Format(ci, "\"fx\":{0:F3},\"fy\":{1:F3},\"cx\":{2:F1},\"cy\":{3:F1}", fx, fy, cx, cy) + "}");
            Kv("classes", "[" + string.Join(",", labeler.ClassNames.Select(S)) + "]");
            Kv("speed_mps", cfg.speed.ToString(ci));
            Kv("route", "[" + string.Join(",", driver.Route.Select(p =>
                string.Format(ci, "[{0:F2},{1:F2},{2:F2}]", p.x, p.y, p.z))) + "]");
            Kv("objects", scatter.ToJson());
            Kv("objects_skipped", scatter.skipped.ToString(ci));
            Kv("object_copies", cfg.objectCopies.ToString(ci));
            Kv("route_max_slope_deg", cfg.maxSlopeDeg.ToString(ci));
            Kv("route_max_rise_m", cfg.maxRise.ToString(ci));
            Kv("route_legs_rejected", driver.RejectedLegs.ToString(ci));
            Kv("frames_note", S("Unity world frame: left-handed, y up, metres. Boxes in pixels, origin top-left, " +
                                "x_max/y_max exclusive; YOLO txt is class cx cy w h normalised."), last: true);
            sb.Append("}\n");
            File.WriteAllText(Path.Combine(dir, "meta.json"), sb.ToString());
        }

        void Finish(string dir, string outcome)
        {
            Time.captureDeltaTime = 0f;
            Debug.Log($"[TrajectoryRecording] {outcome}{(dir != null ? " -> " + dir : "")}");
#if UNITY_EDITOR
            if (config.quitWhenDone)
            {
                if (Application.isBatchMode) UnityEditor.EditorApplication.Exit(outcome == "complete" ? 0 : 3);
                else UnityEditor.EditorApplication.isPlaying = false;
            }
#endif
        }
    }
}
