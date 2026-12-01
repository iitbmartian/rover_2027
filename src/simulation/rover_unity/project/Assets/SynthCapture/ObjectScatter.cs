using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

namespace SynthCapture
{
    /// <summary>
    /// Places every labelled object (DatasetLabel) at a seeded random spot beside
    /// the planned route, with a random yaw, resting on the ground.
    ///
    /// Objects stay off the route centreline (minClearance), so the rover drives
    /// past them rather than over them, and apart from each other (minSpacing).
    /// The same seed always gives the same layout, which goes into meta.json.
    /// Only the runtime copy of the scene moves; nothing is saved to the scene file.
    /// </summary>
    public class ObjectScatter
    {
        public struct Placement { public string instance, className; public Vector3 position; public float yawDeg; }

        public readonly List<Placement> placements = new List<Placement>();
        public int skipped;

        public void Scatter(System.Random rng, IReadOnlyList<Vector3> route, ICollection<Transform> ignore,
                            float minClearance = 1.4f, float maxOffset = 4.5f, float minSpacing = 1.2f)
        {
            placements.Clear();
            skipped = 0;
            if (route == null || route.Count < 2) { Debug.LogWarning("[ObjectScatter] Route too short"); return; }

            var labels = Object.FindObjectsByType<DatasetLabel>(FindObjectsInactive.Exclude, FindObjectsSortMode.InstanceID);
            var placed = new List<Vector3>();

            foreach (var label in labels)
            {
                bool ok = false;
                for (int attempt = 0; attempt < 40 && !ok; attempt++)
                {
                    // A random point along the route, pushed sideways off it.
                    int seg = rng.Next(route.Count - 1);
                    Vector3 a = route[seg], b = route[seg + 1];
                    Vector3 along = b - a; along.y = 0f;
                    if (along.sqrMagnitude < 1e-4f) continue;
                    Vector3 side = Vector3.Cross(Vector3.up, along.normalized);
                    float u = (float)rng.NextDouble();
                    float off = Mathf.Lerp(minClearance, maxOffset, (float)rng.NextDouble()) * (rng.Next(2) == 0 ? -1f : 1f);
                    Vector3 xz = Vector3.Lerp(a, b, u) + side * off;

                    if (TooClose(xz, placed, minSpacing) || TooCloseToRoute(xz, route, minClearance)) continue;
                    if (!Ground.Find(xz, ignore, out RaycastHit hit)) continue;

                    float yaw = (float)rng.NextDouble() * 360f;
                    PlaceOnGround(label.transform, hit.point, yaw);
                    placed.Add(hit.point);
                    placements.Add(new Placement
                    {
                        instance = label.name, className = label.className,
                        position = label.transform.position, yawDeg = yaw,
                    });
                    ok = true;
                }
                if (!ok) skipped++;
            }
            Debug.Log($"[ObjectScatter] placed {placements.Count} object(s), skipped {skipped}");
        }

        /// <summary>Yaws the object about world up and sets its lowest point on the ground.</summary>
        static void PlaceOnGround(Transform t, Vector3 ground, float yawDeg)
        {
            t.rotation = Quaternion.AngleAxis(yawDeg, Vector3.up) * t.rotation;
            t.position = new Vector3(ground.x, t.position.y, ground.z);
            Physics.SyncTransforms();

            if (TryBounds(t, out Bounds bounds))
                t.position += Vector3.up * (ground.y - bounds.min.y + 0.002f);
            else
                t.position = ground;
            Physics.SyncTransforms();
        }

        static bool TryBounds(Transform t, out Bounds bounds)
        {
            bounds = default;
            bool any = false;
            foreach (var r in t.GetComponentsInChildren<Renderer>())
            {
                if (!r.enabled) continue;
                if (!any) { bounds = r.bounds; any = true; }
                else bounds.Encapsulate(r.bounds);
            }
            return any;
        }

        static bool TooClose(Vector3 p, List<Vector3> others, float min)
        {
            foreach (var o in others)
            {
                Vector3 d = p - o; d.y = 0f;
                if (d.magnitude < min) return true;
            }
            return false;
        }

        static bool TooCloseToRoute(Vector3 p, IReadOnlyList<Vector3> route, float min)
        {
            for (int i = 0; i + 1 < route.Count; i++)
            {
                Vector3 a = route[i], b = route[i + 1];
                a.y = b.y = p.y = 0f;
                Vector3 ab = b - a;
                float t = Mathf.Clamp01(Vector3.Dot(p - a, ab) / Mathf.Max(1e-6f, ab.sqrMagnitude));
                if ((a + t * ab - p).magnitude < min) return true;
            }
            return false;
        }

        public string ToJson()
        {
            var ci = CultureInfo.InvariantCulture;
            var sb = new StringBuilder("[");
            for (int i = 0; i < placements.Count; i++)
            {
                var p = placements[i];
                if (i > 0) sb.Append(',');
                // Braces outside the format: "{5:F1}}}" would print the literal "F1".
                sb.Append('{').AppendFormat(ci, "\"instance\":\"{0}\",\"class\":\"{1}\",\"x\":{2:F3},\"y\":{3:F3},\"z\":{4:F3},\"yaw_deg\":{5:F1}",
                    Json.Escape(p.instance), Json.Escape(p.className), p.position.x, p.position.y, p.position.z, p.yawDeg).Append('}');
            }
            return sb.Append(']').ToString();
        }
    }

    public static class Json
    {
        public static string Escape(string s) => (s ?? "").Replace("\\", "\\\\").Replace("\"", "\\\"");
    }
}
