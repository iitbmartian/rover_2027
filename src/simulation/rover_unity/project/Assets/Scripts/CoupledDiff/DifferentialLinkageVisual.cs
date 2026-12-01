using UnityEngine;

/// <summary>
/// Drives the differential bar and its two pushrods for appearance only. On the
/// coupled prefab these GameObjects have no ArticulationBody and no collider, so
/// nothing here touches the simulation.
///
/// The bar rolls in proportion to the left rocker's travel, then each rod is
/// aimed at the anchor point on its own rocker so the linkage reads correctly
/// however the suspension moves.
/// </summary>
[DisallowMultipleComponent]
[DefaultExecutionOrder(100)]
public class DifferentialLinkageVisual : MonoBehaviour
{
    [Header("Visual transforms")]
    public Transform bar;          // Differential
    public Transform leftRod;      // Ldiff
    public Transform rightRod;     // Rdiff
    public Transform leftTarget;   // Ldiffcon2, on BLS
    public Transform rightTarget;  // Rdiffcon2, on BRS

    [Header("Source")]
    public ArticulationBody leftRocker;  // BLS

    [Header("Geometry")]
    [Tooltip("Bar roll in degrees per degree of left rocker travel. Default 0.346 " +
             "comes from the rocker anchor radius 0.0679 m over the bar arm 0.196 m.")]
    public float barRatio = 0.346f;

    [Tooltip("Roll axis of the bar, in the bar's own local space.")]
    public Vector3 barAxis = Vector3.forward;

    [Tooltip("Long axis of a pushrod, in the rod's own local space. The rod pivots " +
             "at its transform origin and extends along this direction.")]
    public Vector3 rodAxis = Vector3.right;

    Quaternion barRest;
    float rockerRest;
    bool captured;

    void Start()
    {
        if (bar != null) barRest = bar.localRotation;
        Capture();
    }

    void Capture()
    {
        if (leftRocker == null || leftRocker.jointPosition.dofCount < 1) return;
        rockerRest = leftRocker.jointPosition[0];
        captured = true;
    }

    void LateUpdate()
    {
        if (!captured) { Capture(); return; }

        if (bar != null && leftRocker != null && leftRocker.jointPosition.dofCount > 0)
        {
            float travelDeg = (leftRocker.jointPosition[0] - rockerRest) * Mathf.Rad2Deg;
            bar.localRotation = barRest * Quaternion.AngleAxis(travelDeg * barRatio, barAxis);
        }

        Aim(leftRod, leftTarget);
        Aim(rightRod, rightTarget);
    }

    void Aim(Transform rod, Transform target)
    {
        if (rod == null || target == null) return;

        Vector3 dir = target.position - rod.position;
        if (dir.sqrMagnitude < 1e-10f) return;

        Vector3 current = rod.rotation * rodAxis;
        rod.rotation = Quaternion.FromToRotation(current, dir) * rod.rotation;
    }
}
