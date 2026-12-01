using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace SynthCapture.EditorTools
{
    /// <summary>
    /// Tools > Synthetic Capture > Label Tools
    ///
    /// Assigns DatasetLabel components, including on prefab instances (which need
    /// PrefabUtility.RecordPrefabInstancePropertyModifications, or Unity throws the
    /// override away the next time it re-merges the prefab).
    /// </summary>
    public class DatasetLabelTools : EditorWindow
    {
        string _className = "hammer";
        bool _useAllLabels;
        bool _verbose = true;
        Vector2 _scroll;

        [MenuItem("Tools/Synthetic Capture/Label Tools")]
        static void Open()
        {
            GetWindow<DatasetLabelTools>("Label Tools").minSize = new Vector2(400, 360);
        }

        void OnGUI()
        {
            _scroll = EditorGUILayout.BeginScrollView(_scroll);

            EditorGUILayout.LabelField("Assign labels", EditorStyles.boldLabel);
            _className = EditorGUILayout.TextField("Class name", _className);
            _verbose = EditorGUILayout.ToggleLeft("Log every object individually", _verbose);

            using (new EditorGUI.DisabledScope(Selection.gameObjects.Length == 0))
            {
                if (GUILayout.Button($"Add DatasetLabel to {Selection.gameObjects.Length} selected object(s)"))
                    ApplyToSelection();
            }

            using (new EditorGUI.DisabledScope(Selection.gameObjects.Length == 0))
            {
                if (GUILayout.Button("Remove DatasetLabel from selected object(s)"))
                    RemoveFromSelection();
            }

            EditorGUILayout.Space(12);
            EditorGUILayout.LabelField("Migrate from Perception", EditorStyles.boldLabel);
            _useAllLabels = EditorGUILayout.ToggleLeft(
                "Join all labels with '_' instead of taking the first", _useAllLabels);

            if (GUILayout.Button("Convert Perception Labeling components in scene"))
                ConvertPerceptionLabels();

            if (GUILayout.Button("Diagnose: what label-ish components exist?"))
                Diagnose();

            EditorGUILayout.Space(12);
            EditorGUILayout.LabelField("Inspect", EditorStyles.boldLabel);
            if (GUILayout.Button("Log class counts in scene"))
                LogClassCounts();
            if (GUILayout.Button("Log every DatasetLabel with its hierarchy path"))
                LogAllLabels();

            EditorGUILayout.EndScrollView();
        }

        // ---------------- assignment ----------------

        void ApplyToSelection()
        {
            if (string.IsNullOrWhiteSpace(_className))
            {
                Debug.LogWarning("[LabelTools] Class name is empty.");
                return;
            }

            int added = 0, updated = 0, skipped = 0;
            var report = new System.Text.StringBuilder();

            foreach (var go in Selection.gameObjects)
            {
                if (go == null) continue;

                // A Project-window selection is an asset, not a scene object.
                if (!go.scene.IsValid())
                {
                    skipped++;
                    report.AppendLine($"  SKIPPED (asset, not in a scene): {go.name}");
                    continue;
                }

                var label = go.GetComponent<DatasetLabel>();
                bool isNew = label == null;
                if (isNew)
                {
                    label = Undo.AddComponent<DatasetLabel>(go);
                    if (label == null)
                    {
                        skipped++;
                        report.AppendLine($"  FAILED to add component: {go.name}");
                        continue;
                    }
                    added++;
                }
                else updated++;

                Undo.RecordObject(label, "Set dataset class");
                label.className = _className.Trim();

                // Without this, an override on a prefab instance is silently lost.
                if (PrefabUtility.IsPartOfPrefabInstance(label))
                    PrefabUtility.RecordPrefabInstancePropertyModifications(label);

                EditorUtility.SetDirty(label);
                EditorUtility.SetDirty(go);

                if (_verbose)
                {
                    string kind = PrefabUtility.IsPartOfPrefabInstance(go) ? "prefab instance" : "plain object";
                    report.AppendLine($"  {(isNew ? "added  " : "updated")} {Path(go.transform)}  [{kind}]");
                }
            }

            MarkScenesDirty();

            var head = $"[LabelTools] '{_className}': {added} added, {updated} updated, {skipped} skipped.";
            Debug.Log(report.Length > 0 ? head + "\n" + report : head);
        }

        void RemoveFromSelection()
        {
            int removed = 0;
            foreach (var go in Selection.gameObjects)
            {
                var label = go != null ? go.GetComponent<DatasetLabel>() : null;
                if (label == null) continue;
                Undo.DestroyObjectImmediate(label);
                removed++;
            }
            MarkScenesDirty();
            Debug.Log($"[LabelTools] Removed {removed} DatasetLabel component(s).");
        }

        // ---------------- migration ----------------

        void ConvertPerceptionLabels()
        {
            int converted = 0, empty = 0, found = 0;
            var typesSeen = new SortedSet<string>();

            foreach (var component in AllSceneComponents())
            {
                var type = component.GetType();
                if (!TryGetLabelsField(type, out var field)) continue;

                found++;
                typesSeen.Add(type.FullName);

                string className = ReadLabel(field.GetValue(component));
                if (string.IsNullOrWhiteSpace(className)) { empty++; continue; }

                var go = component.gameObject;
                var label = go.GetComponent<DatasetLabel>();
                if (label == null) label = Undo.AddComponent<DatasetLabel>(go);
                if (label == null) continue;

                Undo.RecordObject(label, "Convert Perception label");
                label.className = className.Trim();

                if (PrefabUtility.IsPartOfPrefabInstance(label))
                    PrefabUtility.RecordPrefabInstancePropertyModifications(label);

                EditorUtility.SetDirty(label);
                converted++;
            }

            if (found == 0)
            {
                Debug.LogWarning("[LabelTools] Found no component with a 'labels' collection in the open " +
                                 "scene(s). Use Diagnose, or just multi-select and use Add DatasetLabel.");
                return;
            }

            MarkScenesDirty();
            Debug.Log($"[LabelTools] Converted {converted} label(s) from [{string.Join(", ", typesSeen)}], " +
                      $"skipped {empty} with no label text.");
        }

        void Diagnose()
        {
            var hits = new SortedDictionary<string, int>();
            foreach (var component in AllSceneComponents())
            {
                var type = component.GetType();
                bool interesting =
                    type.Name.IndexOf("label", System.StringComparison.OrdinalIgnoreCase) >= 0 ||
                    (type.Namespace != null &&
                     type.Namespace.IndexOf("perception", System.StringComparison.OrdinalIgnoreCase) >= 0) ||
                    TryGetLabelsField(type, out _);

                if (!interesting) continue;

                hits.TryGetValue(type.FullName, out int c);
                hits[type.FullName] = c + 1;
            }

            if (hits.Count == 0)
            {
                Debug.Log("[LabelTools] No label-related components found in the open scene(s).");
                return;
            }

            var sb = new System.Text.StringBuilder("[LabelTools] Label-related components found:\n");
            foreach (var kv in hits) sb.AppendLine($"  {kv.Key}  x{kv.Value}");
            Debug.Log(sb.ToString());
        }

        static bool TryGetLabelsField(System.Type type, out FieldInfo field)
        {
            field = null;
            if (type == null) return false;

            const BindingFlags flags = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance;
            var f = type.GetField("labels", flags) ?? type.GetField("m_Labels", flags);
            if (f == null) return false;

            if (f.FieldType == typeof(string)) { field = f; return true; }
            if (!typeof(IEnumerable).IsAssignableFrom(f.FieldType)) return false;

            field = f;
            return true;
        }

        string ReadLabel(object value)
        {
            if (value == null) return null;
            if (value is string direct) return direct;

            var parts = new List<string>();
            foreach (var item in (IEnumerable)value)
            {
                var s = item as string;
                if (!string.IsNullOrWhiteSpace(s)) parts.Add(s.Trim());
                if (!_useAllLabels && parts.Count > 0) break;
            }

            if (parts.Count == 0) return null;
            return _useAllLabels ? string.Join("_", parts) : parts[0];
        }

        // ---------------- inspection ----------------

        static void LogClassCounts()
        {
            var labels = Object.FindObjectsByType<DatasetLabel>(
                FindObjectsInactive.Include, FindObjectsSortMode.None);

            var counts = new SortedDictionary<string, int>();
            foreach (var l in labels)
            {
                var key = string.IsNullOrWhiteSpace(l.className) ? "<empty>" : l.className.Trim();
                counts.TryGetValue(key, out int c);
                counts[key] = c + 1;
            }

            if (counts.Count == 0)
            {
                Debug.LogWarning("[LabelTools] No DatasetLabel components in scene.");
                return;
            }

            var sb = new System.Text.StringBuilder("[LabelTools] Scene classes (id: name x count):\n");
            int id = 0;
            foreach (var kv in counts) sb.AppendLine($"  {id++}: {kv.Key}  x{kv.Value}");
            Debug.Log(sb.ToString());
        }

        static void LogAllLabels()
        {
            var labels = Object.FindObjectsByType<DatasetLabel>(
                FindObjectsInactive.Include, FindObjectsSortMode.None);

            if (labels.Length == 0)
            {
                Debug.LogWarning("[LabelTools] No DatasetLabel components in any loaded scene.");
                return;
            }

            var sb = new System.Text.StringBuilder($"[LabelTools] {labels.Length} DatasetLabel(s):\n");
            foreach (var l in labels)
            {
                int renderers = l.GetComponentsInChildren<Renderer>(true).Length;
                sb.AppendLine($"  '{l.className}'  {Path(l.transform)}  ({renderers} renderer(s), " +
                              $"active={l.gameObject.activeInHierarchy})");
            }
            Debug.Log(sb.ToString());
        }

        // ---------------- helpers ----------------

        static string Path(Transform t)
        {
            var parts = new List<string>();
            while (t != null) { parts.Add(t.name); t = t.parent; }
            parts.Reverse();
            return string.Join("/", parts);
        }

        static IEnumerable<Component> AllSceneComponents()
        {
            for (int i = 0; i < SceneManager.sceneCount; i++)
            {
                var scene = SceneManager.GetSceneAt(i);
                if (!scene.isLoaded) continue;

                foreach (var root in scene.GetRootGameObjects())
                    foreach (var c in root.GetComponentsInChildren<Component>(true))
                        if (c != null) yield return c;
            }
        }

        static void MarkScenesDirty()
        {
            for (int i = 0; i < SceneManager.sceneCount; i++)
            {
                var scene = SceneManager.GetSceneAt(i);
                if (scene.isLoaded)
                    UnityEditor.SceneManagement.EditorSceneManager.MarkSceneDirty(scene);
            }
        }
    }
}
