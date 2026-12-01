using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace SynthCapture
{
    /// <summary>One visible labelled object in one image, in pixel coordinates.</summary>
    public struct LabelBox
    {
        public int classId;
        public string className;
        public string instance;     // GameObject name of the labelled root
        public int xMin, yMin;      // top-left pixel, inclusive, origin top-left
        public int xMax, yMax;      // bottom-right, exclusive
        public int visiblePixels;

        public int Width => xMax - xMin;
        public int Height => yMax - yMin;
    }

    /// <summary>
    /// The labelling core shared by YoloCapture and SequenceRecorder.
    ///
    /// For each camera image it renders the scene a second time with every
    /// labelled instance in a flat unique colour and everything else (terrain
    /// included) black, then reads boxes from the pixels that are actually
    /// visible. Objects behind terrain or other parts are dropped or tightened
    /// correctly, which projecting bounds corners would not do.
    ///
    /// Labels come from DatasetLabel components, or from name rules for
    /// objects without one. Class ids are the sorted class names, so they are
    /// stable between runs and between the two capture tools.
    /// </summary>
    public class InstanceLabeler
    {
        public struct NameRule { public string nameContains, className; }

        struct Instance { public Transform root; public string className; }

        const int kLevels = 15;   // per-channel levels, values 17..255 step 17
        const int kStep = 17;

        public int minVisiblePixels = 25;
        public int minBoxSizePixels = 6;
        public bool includeTerrainAsOccluder = true;

        public IReadOnlyList<string> ClassNames => _classNames;
        public Texture2D LastMask => _maskTex;

        readonly NameRule[] _rules;
        readonly Material _blackMat;
        readonly List<Material> _idMats = new List<Material>();
        readonly Dictionary<Camera, Camera> _maskCams = new Dictionary<Camera, Camera>();
        readonly List<Renderer> _swappedRenderers = new List<Renderer>();
        readonly List<Material[]> _originalMaterials = new List<Material[]>();
        readonly List<Terrain> _swappedTerrains = new List<Terrain>();
        readonly List<Material> _originalTerrainMaterials = new List<Material>();

        List<string> _classNames;
        Dictionary<string, int> _classIds;
        RenderTexture _maskRT;
        Texture2D _maskTex;

        public InstanceLabeler(Shader maskShader, NameRule[] rules)
        {
            _rules = rules ?? new NameRule[0];
            _blackMat = new Material(maskShader) { hideFlags = HideFlags.HideAndDontSave };
            _blackMat.SetVector("_IdColor", new Vector4(0f, 0f, 0f, 1f));
            BuildClassList();
        }

        /// <summary>Finds the mask shader, or null when it is missing.</summary>
        public static Shader FindMaskShader(Shader assigned) =>
            assigned != null ? assigned : Shader.Find("Hidden/SynthCapture/IdMask");

        public int ClassId(string className) =>
            _classIds.TryGetValue(className, out int id) ? id : -1;

        /// <summary>Number of labelled instances currently active in the scene.</summary>
        public int CountInstances() => CollectInstances().Count;

        /// <summary>
        /// Renders the instance mask for <paramref name="cam"/> at the given size
        /// and returns the visible boxes. The camera's aspect is restored.
        /// </summary>
        public List<LabelBox> Label(Camera cam, int width, int height)
        {
            EnsureTargets(width, height);
            var instances = CollectInstances();
            var colorToInstance = AssignIdColors(instances);

            var maskCam = GetOrCreateMaskCamera(cam);
            maskCam.CopyFrom(cam);
            ConfigureMaskCamera(maskCam);
            maskCam.aspect = (float)width / height;

            ApplyMaskMaterials(instances);
            try
            {
                RenderToTexture(maskCam, _maskRT);
            }
            finally
            {
                RestoreMaterials();
            }
            ReadBack(_maskRT, _maskTex);

            return ExtractBoxes(instances, colorToInstance, width, height);
        }

        /// <summary>Renders the normal camera image into <paramref name="tex"/>.</summary>
        public static void RenderColour(Camera cam, RenderTexture rt, Texture2D tex)
        {
            float originalAspect = cam.aspect;
            cam.aspect = (float)rt.width / rt.height;
            RenderToTexture(cam, rt);
            cam.aspect = originalAspect;
            ReadBack(rt, tex);
        }

        public void Dispose()
        {
            RestoreMaterials();
            if (_maskRT != null) _maskRT.Release();
            foreach (var m in _idMats) if (m != null) Object.Destroy(m);
            if (_blackMat != null) Object.Destroy(_blackMat);
            foreach (var c in _maskCams.Values) if (c != null) Object.Destroy(c.gameObject);
        }

        // ---------------- classes and instances ----------------

        void BuildClassList()
        {
            var set = new SortedSet<string>();
            foreach (var l in Object.FindObjectsByType<DatasetLabel>(FindObjectsInactive.Include, FindObjectsSortMode.None))
                if (!string.IsNullOrWhiteSpace(l.className)) set.Add(l.className.Trim());
            foreach (var r in _rules)
                if (!string.IsNullOrWhiteSpace(r.className) && !string.IsNullOrWhiteSpace(r.nameContains))
                    set.Add(r.className.Trim());

            _classNames = new List<string>(set);
            _classIds = new Dictionary<string, int>();
            for (int i = 0; i < _classNames.Count; i++) _classIds[_classNames[i]] = i;

            if (_classNames.Count == 0)
                Debug.LogWarning("[InstanceLabeler] No DatasetLabel components and no name rules. " +
                                 "Nothing will be labelled.");
        }

        List<Instance> CollectInstances()
        {
            var list = new List<Instance>();
            var roots = new HashSet<Transform>();

            // 1. explicit components win
            foreach (var l in Object.FindObjectsByType<DatasetLabel>(FindObjectsInactive.Exclude, FindObjectsSortMode.InstanceID))
            {
                if (!l.isActiveAndEnabled || string.IsNullOrWhiteSpace(l.className)) continue;
                if (!_classIds.ContainsKey(l.className.Trim())) continue;
                if (roots.Add(l.transform))
                    list.Add(new Instance { root = l.transform, className = l.className.Trim() });
            }

            // 2. name rules for everything else; the outermost match wins
            if (_rules.Length > 0)
            {
                foreach (var t in Object.FindObjectsByType<Transform>(FindObjectsInactive.Exclude, FindObjectsSortMode.InstanceID))
                {
                    if (roots.Contains(t) || HasAncestorIn(t, roots)) continue;
                    string cls = MatchRule(t.name);
                    if (cls == null || !_classIds.ContainsKey(cls)) continue;
                    roots.Add(t);
                    list.Add(new Instance { root = t, className = cls });
                }
            }
            return list;
        }

        string MatchRule(string objectName)
        {
            foreach (var r in _rules)
            {
                if (string.IsNullOrWhiteSpace(r.nameContains)) continue;
                if (objectName.IndexOf(r.nameContains, System.StringComparison.OrdinalIgnoreCase) >= 0)
                    return r.className.Trim();
            }
            return null;
        }

        static bool HasAncestorIn(Transform t, HashSet<Transform> set)
        {
            for (var p = t.parent; p != null; p = p.parent)
                if (set.Contains(p)) return true;
            return false;
        }

        Dictionary<int, int> AssignIdColors(List<Instance> instances)
        {
            var map = new Dictionary<int, int>(instances.Count);
            while (_idMats.Count < instances.Count)
                _idMats.Add(new Material(_blackMat) { hideFlags = HideFlags.HideAndDontSave });

            for (int i = 0; i < instances.Count; i++)
            {
                IdToRgb(i, out int r, out int g, out int b);
                _idMats[i].SetVector("_IdColor", new Vector4(r / 255f, g / 255f, b / 255f, 1f));
                map[(r << 16) | (g << 8) | b] = i;
            }
            return map;
        }

        static void IdToRgb(int index, out int r, out int g, out int b)
        {
            int i = index % (kLevels * kLevels * kLevels);
            r = ((i % kLevels) + 1) * kStep;
            g = (((i / kLevels) % kLevels) + 1) * kStep;
            b = (((i / (kLevels * kLevels)) % kLevels) + 1) * kStep;
        }

        // ---------------- material swapping ----------------

        void ApplyMaskMaterials(List<Instance> instances)
        {
            var rootToIndex = new Dictionary<Transform, int>(instances.Count);
            for (int i = 0; i < instances.Count; i++) rootToIndex[instances[i].root] = i;

            foreach (var r in Object.FindObjectsByType<Renderer>(FindObjectsInactive.Exclude, FindObjectsSortMode.None))
            {
                if (r == null || !r.enabled || r is ParticleSystemRenderer) continue;

                Material chosen = _blackMat;
                for (var t = r.transform; t != null; t = t.parent)
                    if (rootToIndex.TryGetValue(t, out int idx)) { chosen = _idMats[idx]; break; }

                var original = r.sharedMaterials;
                _swappedRenderers.Add(r);
                _originalMaterials.Add(original);

                var replacement = new Material[Mathf.Max(1, original.Length)];
                for (int i = 0; i < replacement.Length; i++) replacement[i] = chosen;
                r.sharedMaterials = replacement;
            }

            if (includeTerrainAsOccluder)
            {
                foreach (var t in Terrain.activeTerrains)
                {
                    if (t == null) continue;
                    _swappedTerrains.Add(t);
                    _originalTerrainMaterials.Add(t.materialTemplate);
                    t.materialTemplate = _blackMat;
                }
            }
        }

        void RestoreMaterials()
        {
            for (int i = 0; i < _swappedRenderers.Count; i++)
                if (_swappedRenderers[i] != null) _swappedRenderers[i].sharedMaterials = _originalMaterials[i];
            _swappedRenderers.Clear();
            _originalMaterials.Clear();

            for (int i = 0; i < _swappedTerrains.Count; i++)
                if (_swappedTerrains[i] != null) _swappedTerrains[i].materialTemplate = _originalTerrainMaterials[i];
            _swappedTerrains.Clear();
            _originalTerrainMaterials.Clear();
        }

        // ---------------- rendering ----------------

        void EnsureTargets(int width, int height)
        {
            if (_maskRT != null && _maskRT.width == width && _maskRT.height == height) return;
            if (_maskRT != null) _maskRT.Release();
            _maskRT = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.Linear)
                { antiAliasing = 1 };
            _maskRT.Create();
            _maskTex = new Texture2D(width, height, TextureFormat.RGBA32, false, true);
        }

        Camera GetOrCreateMaskCamera(Camera src)
        {
            if (_maskCams.TryGetValue(src, out var existing) && existing != null) return existing;

            var go = new GameObject(src.name + "__maskcam") { hideFlags = HideFlags.HideAndDontSave };
            go.transform.SetParent(src.transform, false);
            var cam = go.AddComponent<Camera>();
            cam.CopyFrom(src);
            ConfigureMaskCamera(cam);
            _maskCams[src] = cam;
            return cam;
        }

        static void ConfigureMaskCamera(Camera cam)
        {
            cam.enabled = false;
            cam.targetTexture = null;
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = Color.black;
            cam.allowMSAA = false;
            cam.allowHDR = false;
            cam.allowDynamicResolution = false;

            var data = cam.GetUniversalAdditionalCameraData();
            data.renderType = CameraRenderType.Base;
            data.renderPostProcessing = false;
            data.antialiasing = AntialiasingMode.None;
            data.renderShadows = false;
            data.volumeLayerMask = 0;
            data.requiresColorOption = CameraOverrideOption.Off;
            data.requiresDepthOption = CameraOverrideOption.Off;
        }

        public static void RenderToTexture(Camera cam, RenderTexture rt)
        {
            var request = new UniversalRenderPipeline.SingleCameraRequest();
            if (RenderPipeline.SupportsRenderRequest(cam, request))
            {
                request.destination = rt;
                RenderPipeline.SubmitRenderRequest(cam, request);
                return;
            }
            var previous = cam.targetTexture;
            cam.targetTexture = rt;
            cam.Render();
            cam.targetTexture = previous;
        }

        public static void ReadBack(RenderTexture rt, Texture2D tex)
        {
            var previous = RenderTexture.active;
            RenderTexture.active = rt;
            tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0, false);
            tex.Apply(false);
            RenderTexture.active = previous;
        }

        // ---------------- box extraction ----------------

        List<LabelBox> ExtractBoxes(List<Instance> instances, Dictionary<int, int> colorToInstance, int w, int h)
        {
            int n = instances.Count;
            var minX = new int[n]; var maxX = new int[n];
            var minY = new int[n]; var maxY = new int[n];
            var pixels = new int[n];
            for (int i = 0; i < n; i++) { minX[i] = int.MaxValue; minY[i] = int.MaxValue; maxX[i] = -1; maxY[i] = -1; }

            var data = _maskTex.GetPixels32();
            for (int y = 0; y < h; y++)
            {
                int row = y * w;
                for (int x = 0; x < w; x++)
                {
                    var p = data[row + x];
                    if (p.r == 0 && p.g == 0 && p.b == 0) continue;
                    if (!colorToInstance.TryGetValue((p.r << 16) | (p.g << 8) | p.b, out int i)) continue;   // antialiased edge
                    pixels[i]++;
                    if (x < minX[i]) minX[i] = x;
                    if (x > maxX[i]) maxX[i] = x;
                    if (y < minY[i]) minY[i] = y;
                    if (y > maxY[i]) maxY[i] = y;
                }
            }

            var boxes = new List<LabelBox>();
            for (int i = 0; i < n; i++)
            {
                if (pixels[i] < minVisiblePixels || maxX[i] < 0) continue;
                int boxW = maxX[i] - minX[i] + 1, boxH = maxY[i] - minY[i] + 1;
                if (boxW < minBoxSizePixels || boxH < minBoxSizePixels) continue;

                int top = h - 1 - maxY[i];          // texture y is bottom-up, images are top-down
                boxes.Add(new LabelBox
                {
                    classId = _classIds[instances[i].className],
                    className = instances[i].className,
                    instance = instances[i].root.name,
                    xMin = minX[i], xMax = maxX[i] + 1,
                    yMin = top, yMax = top + boxH,
                    visiblePixels = pixels[i],
                });
            }
            return boxes;
        }

        /// <summary>One YOLO label line: class cx cy w h, normalised, origin top-left.</summary>
        public static string ToYolo(LabelBox b, int w, int h) =>
            string.Format(System.Globalization.CultureInfo.InvariantCulture,
                "{0} {1:F6} {2:F6} {3:F6} {4:F6}",
                b.classId, (b.xMin + b.xMax) * 0.5f / w, (b.yMin + b.yMax) * 0.5f / h,
                b.Width / (float)w, b.Height / (float)h);
    }
}
