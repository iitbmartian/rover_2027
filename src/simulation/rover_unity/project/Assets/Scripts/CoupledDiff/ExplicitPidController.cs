using UnityEngine;

/// <summary>
/// Mode 5 (explicit_pid) of the rover: one independent torque loop per joint, a
/// position loop on each steering joint and a velocity loop on each wheel, as if
/// every motor were its own servo. ROVER_CONTROLS.md section 7 is the reference.
///
/// Owned and stepped by RoverDriveController inside its FixedUpdate, so there is
/// exactly one place that writes these joints and no execution-order race.
///
/// Everything here is in joint space: radians, rad/s and N m. The caller has
/// already multiplied targets by each joint's steer or drive sign.
///
///   error = target - measured
///   steer:  d = -kd * measured_velocity          (no kick when the aim moves)
///   wheel:  d =  kd * (error - prev_error) / dt  (kd is 0, kept for parity)
///   wheel with a zero target: integral = 0       (a stopped wheel holds on P)
///   integrate only if the output is unsaturated or the error would unwind it
///   out = clamp(kp*e + ki*I + d + sync + yaw, +-limit), then slew limited
/// </summary>
[System.Serializable]
public class ExplicitPidController
{
    [Header("Steering (position loop, N m per rad)")]
    [Tooltip("Must beat the 0.5 N m joint friction plus tyre scrub at well under 1 deg of error. " +
             "Gazebo used 60, but Unity's flat-faced wheel hulls scrub ~20 N m at standstill, so " +
             "60 stuck 4-12 deg off target. 800 holds within ~0.5-0.9 deg.")]
    public float steerKp = 800f;
    [Tooltip("Removes the last fraction of a degree that friction leaves.")]
    public float steerKi = 150f;
    [Tooltip("Damping on the measured joint velocity.")]
    public float steerKd = 6f;
    public float steerMaxEffort = 60f;
    [Tooltip("N m/s. Very high means off: a slew limit inside a loop is pure phase lag.")]
    public float steerMaxEffortRate = 1e5f;
    [Tooltip("Pull toward the other steering joints' mean. Off; it measured no benefit.")]
    public float steerSyncKp = 0f;
    [Tooltip("Same torque on all four knuckles opposing chassis yaw rate. Off; sign unverified.")]
    public float chassisYawKd = 0f;

    [Header("Wheels (velocity loop, N m per rad/s)")]
    [Tooltip("Gazebo used 5. On Unity's faceted wheel hulls a soft loop lets the wheels slip " +
             "unevenly and yaws the rover at angled aims (19 deg in 5 s at 45 deg); 1000 brings " +
             "it under 3 deg. Only stable this stiff because the P term runs on the drive " +
             "(wheelImplicitP).")]
    public float wheelKp = 1000f;
    public float wheelKi = 100f;
    [Tooltip("Leave at 0: differentiating a noisy velocity only amplifies noise.")]
    public float wheelKd = 0f;
    [Tooltip("Each facet bump briefly needs more than 60 N m; a saturating wheel loses its " +
             "share of traction and the rover yaws. 300 matches the ideal drive's forceLimit.")]
    public float wheelMaxEffort = 300f;
    public float wheelMaxEffortRate = 1000f;
    public float wheelSyncKp = 0f;
    [Tooltip("Run the wheel P term through the joint's own drive damping, which PhysX solves " +
             "implicitly, and apply only the I, D and sync terms as torque. Same control law, " +
             "but stable at the high gains the faceted wheels need. Off: everything is torque.")]
    public bool wheelImplicitP = true;

    [Header("Steering joint friction (modelled in this mode only)")]
    [Tooltip("Coulomb friction on each steering joint, N m. The URDF value is 0.5. " +
             "Unity's jointFriction is a coefficient, not a torque, so it is applied here.")]
    public float steerCoulombFriction = 0.5f;
    [Tooltip("Joint speed, rad/s, over which the Coulomb term ramps to full. Smaller is closer " +
             "to true stiction but goes unstable below about 0.05 at 200 Hz.")]
    public float steerFrictionSmoothing = 0.1f;
    [Tooltip("Viscous damping on each steering joint, N m s/rad. The URDF value is 1.0.")]
    public float steerViscousFriction = 1f;

    [Header("Readout (N m, joint space, FL FR BL BR)")]
    public float[] steerEffort = new float[4];
    public float[] wheelEffort = new float[4];
    [Tooltip("The part of wheelEffort applied as joint torque; the rest is the drive's P term.")]
    public float[] wheelTorqueApplied = new float[4];

    readonly Loop[] steer = { new Loop(), new Loop(), new Loop(), new Loop() };
    readonly Loop[] wheel = { new Loop(), new Loop(), new Loop(), new Loop() };

    class Loop
    {
        public float integral, prevError, prevOut;
        public void Reset() { integral = prevError = prevOut = 0f; }
    }

    /// <summary>Clears every integrator and every remembered error and output.</summary>
    public void Reset()
    {
        for (int i = 0; i < 4; i++)
        {
            steer[i].Reset();
            wheel[i].Reset();
            steerEffort[i] = wheelEffort[i] = wheelTorqueApplied[i] = 0f;
        }
    }

    /// <summary>
    /// One control step. All arrays are FL, FR, BL, BR in joint space.
    /// steerSign and driveSign are only used by the sync term, to compare joints
    /// in a common frame (BR's drive is mounted mirrored).
    /// </summary>
    public void Step(float dt,
                     float[] steerTarget, float[] steerPos, float[] steerVel, float[] steerSign,
                     float[] wheelTarget, float[] wheelVel, float[] driveSign,
                     float chassisYawRate)
    {
        float steerMean = 0f, wheelMean = 0f;
        for (int i = 0; i < 4; i++)
        {
            steerMean += steerSign[i] * steerPos[i] * 0.25f;
            wheelMean += driveSign[i] * wheelVel[i] * 0.25f;
        }

        for (int i = 0; i < 4; i++)
        {
            // Steering: position loop, derivative on measurement.
            float e = steerTarget[i] - steerPos[i];
            float d = -steerKd * steerVel[i];
            float sync = steerSyncKp * steerSign[i] * (steerMean - steerSign[i] * steerPos[i]);
            float yaw = -chassisYawKd * chassisYawRate * steerSign[i];
            float pid = Integrate(steer[i], e, d, steerKp, steerKi, steerMaxEffort, dt, false, 0f);
            float tau = Finish(steer[i], pid + sync + yaw, steerMaxEffort, steerMaxEffortRate, dt);
            steerEffort[i] = tau;

            // Wheel: velocity loop.
            float we = wheelTarget[i] - wheelVel[i];
            float wd = wheelKd * (we - wheel[i].prevError) / dt;
            float wsync = wheelSyncKp * driveSign[i] * (wheelMean - driveSign[i] * wheelVel[i]);
            float wpid = Integrate(wheel[i], we, wd, wheelKp, wheelKi, wheelMaxEffort, dt, true, wheelTarget[i]);
            wheelEffort[i] = Finish(wheel[i], wpid + wsync, wheelMaxEffort, wheelMaxEffortRate, dt);

            // With the implicit P term the drive supplies kp*e itself, capped at
            // wheelMaxEffort by its forceLimit; script torque carries only the
            // difference, so drive + torque equals wheelEffort. Subtracting the
            // uncapped kp*e instead would cancel the drive on large errors.
            float driveP = Mathf.Clamp(wheelKp * we, -wheelMaxEffort, wheelMaxEffort);
            wheelTorqueApplied[i] = wheelImplicitP ? wheelEffort[i] - driveP : wheelEffort[i];
        }
    }

    /// <summary>
    /// The steering joint's own friction, which the real motor has to overcome.
    /// Added on top of the controller output, outside the controller's limits.
    /// </summary>
    public float SteerFriction(float jointVel)
    {
        float s = Mathf.Max(1e-4f, steerFrictionSmoothing);
        return -steerCoulombFriction * Mathf.Clamp(jointVel / s, -1f, 1f)
               - steerViscousFriction * jointVel;
    }

    static float Integrate(Loop l, float e, float d, float kp, float ki, float limit,
                           float dt, bool isWheel, float target)
    {
        if (isWheel && target == 0f) l.integral = 0f;

        // Conditional integration: only wind up while the output can still act,
        // or when this error would bring the integrator back.
        float candidate = kp * e + ki * l.integral + d;
        if (Mathf.Abs(candidate) < limit || candidate * e < 0f) l.integral += e * dt;

        l.prevError = e;
        return Mathf.Clamp(kp * e + ki * l.integral + d, -limit, limit);
    }

    static float Finish(Loop l, float raw, float limit, float rate, float dt)
    {
        float o = Mathf.Clamp(raw, -limit, limit);
        o = Mathf.MoveTowards(l.prevOut, o, rate * dt);
        l.prevOut = o;
        return o;
    }
}
