using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace SynthCapture.EditorTools
{
    /// <summary>
    /// Tools > Dataset > Record Trajectory. Writes the recording settings to
    /// Temp/dataset_recording.json and enters Play; TrajectoryRecording picks the
    /// file up (once) and records. Nothing is added to the scene, so an ordinary
    /// Play afterwards records nothing.
    /// </summary>
    public class RecordTrajectoryWindow : EditorWindow
    {
        const string PrefsKey = "SynthCapture.RecordingConfig";
        RecordingConfig cfg;

        [MenuItem("Tools/Dataset/Record Trajectory")]
        static void Open() => GetWindow<RecordTrajectoryWindow>("Record Trajectory");

        void OnEnable()
        {
            cfg = JsonUtility.FromJson<RecordingConfig>(EditorPrefs.GetString(PrefsKey, "{}")) ?? new RecordingConfig();
        }

        void OnGUI()
        {
            EditorGUILayout.HelpBox(
                "Records one trajectory in the open scene: scatters the labelled objects beside a seeded " +
                "route, drives it, and saves every frame with boxes (YOLO txt + boxes.csv) and poses. " +
                "Play stops by itself when done.", MessageType.Info);

            cfg.seed = EditorGUILayout.IntField("Seed", cfg.seed);
            cfg.trajId = EditorGUILayout.TextField(new GUIContent("Trajectory id", "Empty = traj_s<seed>"), cfg.trajId);
            cfg.durationSec = EditorGUILayout.FloatField("Duration (s)", cfg.durationSec);
            cfg.speed = EditorGUILayout.FloatField("Speed (m/s)", cfg.speed);
            cfg.routeRadius = EditorGUILayout.FloatField("Route radius (m)", cfg.routeRadius);
            cfg.scatterObjects = EditorGUILayout.Toggle("Scatter objects", cfg.scatterObjects);
            cfg.objectCopies = EditorGUILayout.IntSlider("Copies per object", cfg.objectCopies, 1, 6);
            cfg.maxSlopeDeg = EditorGUILayout.Slider("Route max slope (deg)", cfg.maxSlopeDeg, 3f, 25f);
            cfg.maxRise = EditorGUILayout.Slider("Route max rise (m)", cfg.maxRise, 0.2f, 5f);
            cfg.cameraName = EditorGUILayout.TextField("Camera", cfg.cameraName);
            cfg.width = EditorGUILayout.IntField("Width", cfg.width);
            cfg.height = EditorGUILayout.IntField("Height", cfg.height);
            cfg.jpegQuality = EditorGUILayout.IntSlider("JPEG quality", cfg.jpegQuality, 50, 100);

            using (new EditorGUILayout.HorizontalScope())
            {
                cfg.outputRoot = EditorGUILayout.TextField(new GUIContent("Output root",
                    "Empty = <project>/Datasets/sequences. Point this at the pen drive once it is writable."), cfg.outputRoot);
                if (GUILayout.Button("…", GUILayout.Width(24)))
                {
                    string picked = EditorUtility.OpenFolderPanel("Output root", cfg.ResolvedRoot(), "");
                    if (!string.IsNullOrEmpty(picked)) cfg.outputRoot = picked;
                }
            }
            cfg.minFreeDiskGB = EditorGUILayout.FloatField("Stop below free GB", cfg.minFreeDiskGB);

            int frames = Mathf.RoundToInt(cfg.durationSec * cfg.fps);
            EditorGUILayout.LabelField("Frames", $"{frames}  (~{frames * 0.12f:F0} MB at 1280×720 JPEG)");

            EditorGUILayout.Space();
            using (new EditorGUI.DisabledScope(EditorApplication.isPlayingOrWillChangePlaymode))
            {
                if (GUILayout.Button("Record (enters Play)", GUILayout.Height(28)))
                {
                    EditorPrefs.SetString(PrefsKey, JsonUtility.ToJson(cfg));
                    Launch(cfg);
                }
            }
        }

        public static void Launch(RecordingConfig c)
        {
            string target = Path.Combine(c.ResolvedRoot(), c.ResolvedId(), "unity");
            if (Directory.Exists(target) && !Application.isBatchMode)
            {
                EditorUtility.DisplayDialog("Trajectory exists",
                    $"{target} already exists. Pick another seed or id.", "OK");
                return;
            }

            Directory.CreateDirectory(Path.GetDirectoryName(RecordingConfig.PendingPath));
            File.WriteAllText(RecordingConfig.PendingPath, JsonUtility.ToJson(c));
            EditorApplication.EnterPlaymode();
        }
    }

    /// <summary>
    /// Batch entry point, for recording without the editor UI:
    ///   Unity -batchmode -projectPath P -executeMethod SynthCapture.EditorTools.RecordTrajectoryCli.Record
    ///         -scene Assets/Scenes/mars_1.unity -seed 7 -duration 10 [-out DIR] [-id NAME]
    /// Do not pass -quit; the recording exits the editor when it finishes.
    /// </summary>
    public static class RecordTrajectoryCli
    {
        public static void Record()
        {
            string Arg(string name, string def)
            {
                var a = System.Environment.GetCommandLineArgs();
                for (int i = 0; i < a.Length - 1; i++) if (a[i] == name) return a[i + 1];
                return def;
            }
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            EditorSceneManager.OpenScene(Arg("-scene", "Assets/Scenes/mars_1.unity"));
            var c = new RecordingConfig
            {
                seed = int.Parse(Arg("-seed", "1"), ci),
                durationSec = float.Parse(Arg("-duration", "60"), ci),
                outputRoot = Arg("-out", ""),
                trajId = Arg("-id", ""),
                speed = float.Parse(Arg("-speed", "0.4"), ci),
                objectCopies = int.Parse(Arg("-copies", "3"), ci),
                maxSlopeDeg = float.Parse(Arg("-maxslope", "10"), ci),
                maxRise = float.Parse(Arg("-maxrise", "1"), ci),
            };
            RecordTrajectoryWindow.Launch(c);
        }
    }
}
