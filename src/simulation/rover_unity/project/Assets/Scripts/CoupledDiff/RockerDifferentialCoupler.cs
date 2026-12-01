using UnityEngine;

/// <summary>
/// Replaces the physical differential bar with a coupling in joint space.
///
/// A rocker differential constrains the two rear rocker angles, measured
/// against the chassis, to satisfy
///
///     theta_L + theta_R = constant
///
/// Common mode (both rockers turning the same way relative to the chassis) is
/// forbidden and shows up as chassis pitch instead. Differential mode (one up,
/// one down) is free.
///
/// Giving each rocker's drive a target derived from the *other* rocker produces
/// exactly the constraint force: both joints then receive the identical torque
/// -K * e, and that torque vanishes whenever e is zero.
///
///     target_L = rest - theta_R      targetVelocity_L = -omega_R
///     target_R = rest - theta_L      targetVelocity_R = -omega_L
///
/// Feeding targetVelocity this way keeps the damping term acting only on the
/// coupling error. Leaving it at zero would damp the free suspension mode too
/// and make the rover feel dead.
/// </summary>
[DisallowMultipleComponent]
public class RockerDifferentialCoupler : MonoBehaviour
{
    [Header("Rear rocker joints")]
    public ArticulationBody leftRocker;   // BLS
    public ArticulationBody rightRocker;  // BRS

    [Header("Coupling")]
    [Tooltip("Error is theta_L + theta_R when true, theta_L - theta_R when false. " +
             "Uncheck if lifting one rear wheel drives the other the wrong way.")]
    public bool sameSign = true;

    [Tooltip("Drive stiffness, in Nm per degree of coupling error.")]
    public float stiffness = 2000f;

    [Tooltip("Drive damping, in Nm per deg/s of coupling error rate.")]
    public float damping = 200f;

    [Tooltip("Maximum coupling torque, Nm. Must be non-zero or the drive does nothing.")]
    public float forceLimit = 1000f;

    [Header("Readout")]
    [Tooltip("Live coupling error in degrees. Should sit near zero.")]
    public float couplingErrorDeg;

    float rest;
    bool captured;

    /// <summary>Re-captures the rest offset from the current pose.</summary>
    public void Recapture() { captured = false; }

    void FixedUpdate()
    {
        if (leftRocker == null || rightRocker == null) return;
        if (leftRocker.jointPosition.dofCount < 1 || rightRocker.jointPosition.dofCount < 1) return;

        float s = sameSign ? 1f : -1f;

        // ArticulationBody reports joint state in radians and rad/s.
        float tL = leftRocker.jointPosition[0];
        float tR = rightRocker.jointPosition[0];
        float wL = leftRocker.jointVelocity[0];
        float wR = rightRocker.jointVelocity[0];

        if (!captured)
        {
            rest = tL + s * tR;
            captured = true;
        }

        couplingErrorDeg = (tL + s * tR - rest) * Mathf.Rad2Deg;

        // Drive targets are in degrees and deg/s.
        Apply(leftRocker,      (rest - s * tR) * Mathf.Rad2Deg, -s * wR * Mathf.Rad2Deg);
        Apply(rightRocker, s * (rest -     tL) * Mathf.Rad2Deg, -s * wL * Mathf.Rad2Deg);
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
