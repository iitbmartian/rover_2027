using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Joint-space version of the URDF "mimic" tag, for the closed suspension linkage of the v8.2 rover.
///
/// The URDF has one free suspension coordinate (FLS) and every other rocker follows it:
///     theta_i = ratio_i * theta_master
/// A physical follower i is held by a spring-damper on its error  e_i = theta_i - ratio_i * theta_master,
/// and the master receives the equal and opposite reaction, so the constraint behaves like a real
/// linkage: load on any wheel is felt by the others and the pair of rocker torques sums to zero.
///
///     follower:  target_i = ratio_i * theta_master          targetVelocity_i = ratio_i * omega_master
///     master:    target_0 = theta_0 + sum(ratio_i * e_i)    targetVelocity_0 = omega_0 + sum(ratio_i * de_i)
///
/// (Same trick as RockerDifferentialCoupler: the drive formula  K (target - theta) + D (tv - omega)
/// is then exactly  +K sum(ratio_i e_i) + D sum(ratio_i de_i)  on the master.)
///
/// The small bell-cranks and the differential bar have no physics of their own; they are visual
/// followers, set from the master angle every frame. The URDF importer maps every revolute joint
/// the same way (Unity angle == URDF angle, positive about the importer's anchor X) and prismatic
/// joints positive along their axis, so the URDF mimic ratios carry over unchanged.
/// </summary>
[DisallowMultipleComponent]
[DefaultExecutionOrder(100)]
public class MimicJointCoupler : MonoBehaviour
{
    [Serializable]
    public class Follower
    {
        public ArticulationBody body;
        [Tooltip("theta_follower = ratio * theta_master (URDF mimic multiplier).")]
        public float ratio = 1f;
    }

    [Serializable]
    public class VisualFollower
    {
        public Transform transform;
        public float ratio;
        [Tooltip("Revolute: rotation axis in the parent's frame (Unity), already the sense that matches " +
                 "a positive joint angle. Prismatic: translation axis in the parent's frame.")]
        public Vector3 axis;
        public bool prismatic;
        [HideInInspector] public Quaternion restRot;
        [HideInInspector] public Vector3 restPos;
    }

    [Header("Joints")]
    public ArticulationBody master;                 // FLS
    public List<Follower> followers = new List<Follower>();
    public List<VisualFollower> visualFollowers = new List<VisualFollower>();

    [Header("Coupling")]
    [Tooltip("Spring, Nm per degree of coupling error.")]
    public float stiffness = 300f;
    [Tooltip("Damper, Nm per deg/s of coupling error rate.")]
    public float damping = 3f;
    [Tooltip("Maximum coupling torque, Nm. Must be non-zero or the drive does nothing.")]
    public float forceLimit = 5000f;

    [Tooltip("Apply the reaction on the master as a joint torque instead of through its (implicit) drive. " +
             "An implicit drive whose target is the current pose anchors the joint to where it was one step ago, " +
             "which makes the master behave as if it were many times heavier and the suspension nearly rigid.")]
    public bool torqueReaction = true;

    [Header("Readout")]
    [Tooltip("Largest coupling error over all followers, degrees. Should sit near zero.")]
    public float maxErrorDeg;

    bool restCaptured;

    void Start()
    {
        foreach (var v in visualFollowers)
            if (v.transform != null) { v.restRot = v.transform.localRotation; v.restPos = v.transform.localPosition; }
        restCaptured = true;
    }

    void FixedUpdate()
    {
        if (master == null || master.jointPosition.dofCount < 1) return;

        float t0 = master.jointPosition[0];          // rad (or m)
        float w0 = master.jointVelocity[0];
        float sumE = 0f, sumDe = 0f, worst = 0f;

        foreach (var f in followers)
        {
            var b = f.body;
            if (b == null || b.jointPosition.dofCount < 1) continue;
            float e  = b.jointPosition[0] - f.ratio * t0;
            float de = b.jointVelocity[0] - f.ratio * w0;
            sumE  += f.ratio * e;
            sumDe += f.ratio * de;
            worst = Mathf.Max(worst, Mathf.Abs(e));
            Apply(b, f.ratio * t0 * Mathf.Rad2Deg, f.ratio * w0 * Mathf.Rad2Deg);
        }
        maxErrorDeg = worst * Mathf.Rad2Deg;

        // Reaction on the master.
        if (torqueReaction)
        {
            var d = master.xDrive; d.stiffness = 0f; d.damping = 0f; master.xDrive = d;
            // stiffness is Nm per degree -> Nm per radian
            master.jointForce = new ArticulationReducedSpace(stiffness * Mathf.Rad2Deg * sumE);
        }
        else Apply(master, (t0 + sumE) * Mathf.Rad2Deg, (w0 + sumDe) * Mathf.Rad2Deg);
    }

    void LateUpdate()
    {
        if (!restCaptured || master == null || master.jointPosition.dofCount < 1) return;
        float t0 = master.jointPosition[0];
        foreach (var v in visualFollowers)
        {
            if (v.transform == null) continue;
            if (v.prismatic) v.transform.localPosition = v.restPos + v.axis.normalized * (v.ratio * t0);
            else v.transform.localRotation = Quaternion.AngleAxis(v.ratio * t0 * Mathf.Rad2Deg, v.axis.normalized) * v.restRot;
        }
    }

    void Apply(ArticulationBody ab, float targetDeg, float targetVelDeg)
    {
        ArticulationDrive d = ab.xDrive;
        d.stiffness      = stiffness;
        d.damping        = damping;
        d.forceLimit     = forceLimit;
        d.target         = targetDeg;
        d.targetVelocity = targetVelDeg;
        ab.xDrive = d;
    }
}
