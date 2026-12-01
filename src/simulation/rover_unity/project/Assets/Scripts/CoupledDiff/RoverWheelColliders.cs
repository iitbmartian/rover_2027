using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Lets the rover roll on either its imported wheel colliders or a smooth
/// stand-in, switchable at any time, without editing the prefab.
///
/// The imported wheels are 32-sided convex hulls. Rolling a polygon bumps the
/// chassis at 32 times the wheel rate (about 17 Hz at 0.5 m/s), and the flat
/// facets give front and rear wheels slightly different effective radii, which
/// shows up as yaw drift whenever the wheels are turned across the body.
///
///   Mesh      the imported hulls, untouched (the default).
///   Cylinder  a 64-sided convex cylinder on each hull's own axle and width,
///             measured at Start, with the mean radius of the four. Same footprint as the real tyre, a
///             quarter of the facet height. 64 sides is the most a convex
///             MeshCollider allows (255 triangles).
///   Sphere    a sphere of the wheel radius. Perfectly round, but 0.30 m wide
///             against a 0.14 m tyre, so on rough ground it touches earlier
///             at the sides than the real wheel would.
///
/// Owned by RoverDriveController, which calls Apply whenever its
/// wheelCollision field changes.
/// </summary>
public class RoverWheelColliders
{
    public enum Shape { Mesh, Cylinder, Sphere }

    const int Sides = 64;

    class Wheel
    {
        public ArticulationBody body;
        public List<Collider> original = new List<Collider>();
        public GameObject smooth;           // created on first use
        public MeshCollider cylinder;
        public SphereCollider sphere;
        public Vector3 centre, axle;        // in the wheel body's local frame
        public float radius, width;
        public bool measuredFromBox;
    }

    readonly List<Wheel> wheels = new List<Wheel>();
    Shape current = Shape.Mesh;
    static Mesh cylinderMesh;               // unit cylinder along X, shared by all wheels

    /// <summary>Measures the four wheels. Call once, before Apply.</summary>
    public void Init(ArticulationBody[] driveJoints, float fallbackRadius)
    {
        wheels.Clear();
        foreach (var body in driveJoints)
        {
            var w = new Wheel { body = body };
            foreach (var c in body.GetComponentsInChildren<Collider>(true))
                if (c.GetComponentInParent<ArticulationBody>() == body) w.original.Add(c);

            // Axle in the wheel body's frame: a revolute joint turns about its anchor X.
            w.axle = (body.anchorRotation * Vector3.right).normalized;
            Measure(w, fallbackRadius);
            wheels.Add(w);

            Debug.Log($"[RoverWheels] {body.name}: {w.original.Count} collider(s), hull " +
                      $"radius {w.radius:F4} m, width {w.width:F4} m" +
                      (w.measuredFromBox ? " (mesh not readable, radius from wheelRadius)" : ""));
        }
        meanRadius = 0f;
        foreach (var w in wheels) meanRadius += w.radius / wheels.Count;
        current = Shape.Mesh;
    }

    float meanRadius;

    /// <summary>
    /// Rolling radius of wheel i relative to the four-wheel mean, for the shape in
    /// use. The imported hulls differ by about 1% front to rear (tessellation in the
    /// CAD export), and at equal wheel speeds that difference makes the front and
    /// rear push against each other. The smooth shapes all use the mean radius, as
    /// the real wheels are identical, so this is exactly 1 for them.
    /// </summary>
    public float RelativeRadius(int i)
    {
        if (i < 0 || i >= wheels.Count || meanRadius <= 0f || current != Shape.Mesh) return 1f;
        return wheels[i].radius / meanRadius;
    }

    /// <summary>Switches every wheel to the given shape.</summary>
    public void Apply(Shape shape)
    {
        foreach (var w in wheels)
        {
            if (shape != Shape.Mesh && w.smooth == null) Build(w, meanRadius);

            foreach (var c in w.original) if (c != null) c.enabled = shape == Shape.Mesh;
            if (w.cylinder != null) w.cylinder.enabled = shape == Shape.Cylinder;
            if (w.sphere != null) w.sphere.enabled = shape == Shape.Sphere;
        }
        if (shape != current) Debug.Log($"[RoverWheels] wheel colliders -> {shape}");
        current = shape;
    }

    /// <summary>
    /// Radius, width and centre from the hull's own vertices, in the wheel body's
    /// frame, so the stand-in sits exactly where the imported wheel is.
    /// </summary>
    static void Measure(Wheel w, float fallbackRadius)
    {
        var pts = new List<Vector3>();
        Transform bt = w.body.transform;
        foreach (var c in w.original)
        {
            if (c is MeshCollider mc && mc.sharedMesh != null && mc.sharedMesh.isReadable)
            {
                foreach (var v in mc.sharedMesh.vertices)
                    pts.Add(bt.InverseTransformPoint(mc.transform.TransformPoint(v)));
            }
            else
            {
                // Unreadable mesh or a primitive. Its local box gives the width and
                // centre; the radius comes from the fallback, since box corners
                // would overstate it by sqrt 2.
                w.measuredFromBox = true;
                Bounds b = c is MeshCollider m && m.sharedMesh != null ? m.sharedMesh.bounds
                         : new Bounds(c.transform.InverseTransformPoint(c.bounds.center), Vector3.zero);
                for (int i = 0; i < 8; i++)
                    pts.Add(bt.InverseTransformPoint(c.transform.TransformPoint(new Vector3(
                        (i & 1) == 0 ? b.min.x : b.max.x,
                        (i & 2) == 0 ? b.min.y : b.max.y,
                        (i & 4) == 0 ? b.min.z : b.max.z))));
            }
        }

        if (pts.Count == 0)
        {
            w.centre = Vector3.zero; w.radius = fallbackRadius; w.width = 0.14f;
            return;
        }

        // Along the axle: the extent is the width, the midpoint is the centre.
        float lo = float.PositiveInfinity, hi = float.NegativeInfinity;
        Vector3 sum = Vector3.zero;
        foreach (var p in pts)
        {
            float a = Vector3.Dot(p, w.axle);
            lo = Mathf.Min(lo, a); hi = Mathf.Max(hi, a);
            sum += p;
        }
        Vector3 mean = sum / pts.Count;
        Vector3 radial = mean - Vector3.Dot(mean, w.axle) * w.axle;   // axle line offset
        w.centre = radial + 0.5f * (lo + hi) * w.axle;
        w.width = hi - lo;

        // Radius: the farthest vertex from the axle line. A polygon's corners lie
        // on the circle, so this is the true tyre radius.
        float r = 0f;
        foreach (var p in pts)
        {
            Vector3 d = p - w.centre;
            r = Mathf.Max(r, (d - Vector3.Dot(d, w.axle) * w.axle).magnitude);
        }
        w.radius = !w.measuredFromBox && r > 0.01f ? r : fallbackRadius;
    }

    static void Build(Wheel w, float radius)
    {
        var go = new GameObject("SmoothWheelCollider");
        go.layer = w.body.gameObject.layer;
        go.transform.SetParent(w.body.transform, false);
        go.transform.localPosition = w.centre;
        go.transform.localRotation = Quaternion.FromToRotation(Vector3.right, w.axle);
        go.transform.localScale = new Vector3(w.width, radius, radius);

        PhysicsMaterial mat = null;
        foreach (var c in w.original) if (c != null && c.sharedMaterial != null) { mat = c.sharedMaterial; break; }

        w.cylinder = go.AddComponent<MeshCollider>();
        w.cylinder.sharedMesh = CylinderMesh();
        w.cylinder.convex = true;
        w.cylinder.sharedMaterial = mat;
        w.cylinder.enabled = false;

        // A sphere under non-uniform scale takes the largest axis, so divide by it.
        w.sphere = go.AddComponent<SphereCollider>();
        w.sphere.radius = radius / Mathf.Max(w.width, radius);
        w.sphere.sharedMaterial = mat;
        w.sphere.enabled = false;

        w.smooth = go;
    }

    /// <summary>A cylinder of radius 1 and length 1 along X, centred on the origin.</summary>
    static Mesh CylinderMesh()
    {
        if (cylinderMesh != null) return cylinderMesh;

        var v = new Vector3[2 * Sides];
        for (int i = 0; i < Sides; i++)
        {
            float a = 2f * Mathf.PI * i / Sides;
            float y = Mathf.Cos(a), z = Mathf.Sin(a);
            v[i] = new Vector3(-0.5f, y, z);
            v[i + Sides] = new Vector3(0.5f, y, z);
        }

        // Sides plus two fans: 4 * Sides - 4 = 252 triangles, inside the 255 limit.
        var t = new List<int>();
        for (int i = 0; i < Sides; i++)
        {
            int j = (i + 1) % Sides;
            t.AddRange(new[] { i, j, i + Sides, j, j + Sides, i + Sides });
        }
        for (int i = 1; i < Sides - 1; i++)
        {
            t.AddRange(new[] { 0, i + 1, i });
            t.AddRange(new[] { Sides, Sides + i, Sides + i + 1 });
        }

        cylinderMesh = new Mesh { name = "RoverWheelCylinder", vertices = v, triangles = t.ToArray() };
        cylinderMesh.RecalculateBounds();
        cylinderMesh.RecalculateNormals();
        return cylinderMesh;
    }
}
