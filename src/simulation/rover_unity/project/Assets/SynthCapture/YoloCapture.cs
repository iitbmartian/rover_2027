using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;

namespace SynthCapture
{
    /// <summary>
    /// Captures an Ultralytics-YOLO style dataset (images + one .txt per image)
    /// from one or more cameras, using an occlusion-correct instance mask so the
    /// boxes match what the camera can actually see. The labelling itself lives in
    /// InstanceLabeler, shared with SequenceRecorder.
    ///
    /// Objects can be labelled two ways, and you can mix them:
    ///   1. A DatasetLabel component on the object root.
    ///   2. Name Rules below, e.g. "KEILEOHO" -> hammer. No components needed,
    ///      which is handy when your objects are prefab instances.
    /// </summary>
    public class YoloCapture : MonoBehaviour
    {
        [System.Serializable]
        public class NameRule
        {
            [Tooltip("Any GameObject whose name contains this text becomes one labelled instance.")]
            public string nameContains = "";
            [Tooltip("YOLO class name to give it.")]
            public string className = "";
        }

        [Header("Safety")]
        [Tooltip("Master switch. Off by default so pressing Play to drive writes nothing to disk. " +
                 "Tick it only for a capture run.")]
        public bool captureEnabled = false;
        [Tooltip("Stop capturing once the output drive has less free space than this, in GB.")]
        public float minFreeDiskGB = 3f;

        [Header("Cameras")]
        [Tooltip("Cameras to capture from. Each produces its own images and labels.")]
        public Camera[] cameras;

        [Header("Labelling")]
        [Tooltip("Name-based rules, applied to objects that have no DatasetLabel of their own. " +
                 "The outermost match wins, so children of a matched object are part of it.")]
        public NameRule[] nameRules = new NameRule[0];

        [Header("Output")]
        [Tooltip("Absolute path, or leave empty to use <project folder>/Datasets/yolo")]
        public string outputRoot = "";
        [Tooltip("Subset folder name: train, val, test ...")]
        public string split = "train";
        public int imageWidth = 1280;
        public int imageHeight = 720;
        [Tooltip("Also write the raw instance mask next to the image (for debugging).")]
        public bool saveDebugMask = false;

        [Header("Schedule")]
        [Tooltip("Frame at which the first capture happens.")]
        public int startFrame = 50;
        [Tooltip("Capture every N rendered frames. 1 = every frame.")]
        public int frameInterval = 10;
        [Tooltip("Stop after this many captures per camera. 0 = never stop.")]
        public int maxCaptures = 0;
        [Tooltip("Lock the game to a fixed timestep so runs are reproducible.")]
        public bool useFixedDeltaTime = true;
        public float captureDeltaTime = 0.0166f;

        [Header("Filtering")]
        [Tooltip("Discard an object whose visible pixel count is below this.")]
        public int minVisiblePixels = 25;
        [Tooltip("Discard boxes narrower or shorter than this many pixels.")]
        public int minBoxSizePixels = 6;

        [Header("Advanced")]
        [Tooltip("Swap terrain materials to black during the mask pass so terrain occludes correctly.")]
        public bool includeTerrainAsOccluder = true;
        [Tooltip("Leave empty to look up Hidden/SynthCapture/IdMask automatically. Assign it for builds.")]
        public Shader maskShader;

        InstanceLabeler _labeler;
        RenderTexture _rgbRT;
        Texture2D _rgbTex;
        string _imagesDir, _labelsDir;
        int _captureCount;
        bool _running;

        void Start()
        {
            if (!captureEnabled)
            {
                Debug.Log("[YoloCapture] Capture is off (captureEnabled is unticked). Nothing will be written.");
                enabled = false;
                return;
            }

            if (cameras == null || cameras.Length == 0)
            {
                Debug.LogError("[YoloCapture] No cameras assigned.");
                enabled = false;
                return;
            }

            var shader = InstanceLabeler.FindMaskShader(maskShader);
            if (shader == null)
            {
                Debug.LogError("[YoloCapture] Could not find Hidden/SynthCapture/IdMask. " +
                               "Assign the shader in the inspector.");
                enabled = false;
                return;
            }

            var rules = (nameRules ?? new NameRule[0]).Where(r => r != null)
                .Select(r => new InstanceLabeler.NameRule { nameContains = r.nameContains, className = r.className })
                .ToArray();
            _labeler = new InstanceLabeler(shader, rules)
            {
                minVisiblePixels = minVisiblePixels,
                minBoxSizePixels = minBoxSizePixels,
                includeTerrainAsOccluder = includeTerrainAsOccluder,
            };

            _rgbRT = new RenderTexture(imageWidth, imageHeight, 24, RenderTextureFormat.ARGB32,
                                       RenderTextureReadWrite.sRGB) { antiAliasing = 1 };
            _rgbRT.Create();
            _rgbTex = new Texture2D(imageWidth, imageHeight, TextureFormat.RGBA32, false, false);

            PrepareOutputFolders();

            Debug.Log($"[YoloCapture] {_labeler.CountInstances()} labelled instance(s) found at start, " +
                      $"{_labeler.ClassNames.Count} class(es): {string.Join(", ", _labeler.ClassNames)}");

            if (useFixedDeltaTime) Time.captureDeltaTime = captureDeltaTime;

            _running = true;
            StartCoroutine(CaptureLoop());
            Debug.Log($"[YoloCapture] Writing dataset to {_imagesDir}");
        }

        void PrepareOutputFolders()
        {
            var root = string.IsNullOrWhiteSpace(outputRoot)
                ? Path.GetFullPath(Path.Combine(Application.dataPath, "..", "Datasets", "yolo"))
                : outputRoot;

            _imagesDir = Path.Combine(root, "images", split);
            _labelsDir = Path.Combine(root, "labels", split);
            Directory.CreateDirectory(_imagesDir);
            Directory.CreateDirectory(_labelsDir);

            File.WriteAllLines(Path.Combine(root, "classes.txt"), _labeler.ClassNames);

            var yaml = new StringBuilder();
            yaml.AppendLine($"path: {root.Replace('\\', '/')}");
            yaml.AppendLine($"train: images/{split}");
            yaml.AppendLine($"val: images/{split}");
            yaml.AppendLine("names:");
            for (int i = 0; i < _labeler.ClassNames.Count; i++) yaml.AppendLine($"  {i}: {_labeler.ClassNames[i]}");
            File.WriteAllText(Path.Combine(root, "data.yaml"), yaml.ToString());
        }

        IEnumerator CaptureLoop()
        {
            while (_running)
            {
                if (Time.frameCount >= startFrame &&
                    (Time.frameCount - startFrame) % Mathf.Max(1, frameInterval) == 0)
                {
                    double freeGB = DiskGuard.FreeGB(_imagesDir, "YoloCapture");
                    if (freeGB < minFreeDiskGB)
                    {
                        _running = false;
                        Debug.LogWarning($"[YoloCapture] Stopped: only {freeGB:F1} GB free on the output drive, " +
                                         $"below minFreeDiskGB = {minFreeDiskGB}. {_captureCount} captures per camera were written.");
                        yield break;
                    }

                    yield return new WaitForEndOfFrame();
                    CaptureOnce();

                    if (maxCaptures > 0 && _captureCount >= maxCaptures)
                    {
                        _running = false;
                        Debug.Log($"[YoloCapture] Done: {_captureCount} captures per camera.");
#if UNITY_EDITOR
                        UnityEditor.EditorApplication.isPlaying = false;
#else
                        Application.Quit();
#endif
                        yield break;
                    }
                }
                yield return null;
            }
        }

        void CaptureOnce()
        {
            foreach (var cam in cameras)
            {
                if (cam == null || !cam.isActiveAndEnabled) continue;

                InstanceLabeler.RenderColour(cam, _rgbRT, _rgbTex);
                List<LabelBox> boxes = _labeler.Label(cam, imageWidth, imageHeight);

                var name = $"{SanitizeName(cam.name)}_{_captureCount:D6}";
                File.WriteAllBytes(Path.Combine(_imagesDir, name + ".png"), _rgbTex.EncodeToPNG());
                if (saveDebugMask)
                    File.WriteAllBytes(Path.Combine(_imagesDir, name + "_mask.png"), _labeler.LastMask.EncodeToPNG());

                File.WriteAllLines(Path.Combine(_labelsDir, name + ".txt"),
                    boxes.Select(b => InstanceLabeler.ToYolo(b, imageWidth, imageHeight)));
            }
            _captureCount++;
        }

        static string SanitizeName(string s)
        {
            foreach (var c in Path.GetInvalidFileNameChars()) s = s.Replace(c, '_');
            return s.Replace(' ', '_');
        }

        void OnDestroy()
        {
            Time.captureDeltaTime = 0f;
            _labeler?.Dispose();
            if (_rgbRT != null) _rgbRT.Release();
        }
    }
}
