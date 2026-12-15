using System.Linq;
using UnityEngine;

/// <summary>
/// Driving for the four-wheel-steer, four-wheel-drive rover, kept in step with the
/// Gazebo reference described in docs/controls/ROVER_CONTROLS.md.
///
/// Put this on the rover prefab root. It finds the eight joints by name, works out
/// the rover's own axes and every joint's sign from the transforms at Start, and
/// needs nothing dragged into the inspector.
///
/// Conventions follow the spec: body x forward, y left, positive yaw counter-clockwise
/// seen from above, and a wheel angle of 0 rolling straight ahead with positive
/// pointing left. Arrays are always FL, FR, BL, BR.
///
/// Five modes (keys 1-5):
///
///   1 Ackermann    W/S speed, A/D yaw rate. Every wheel takes the ground velocity
///                  its station has under the body motion, so front and rear
///                  counter-steer. The yaw rate is capped to |speed| / minTurnRadius,
///                  so A/D does nothing while standing still.
///   2 Crab         W/S forward, A/D sideways. Wheels parallel, the body never yaws.
///   3 Spot         A/D spin rate. Pure rotation in place.
///   4 Explicit     A/D is a steering *rate* that moves one shared aim; W/S rolls
///                  all four wheels at one speed. You aim the wheels, the body goes
///                  where they take it. C sweeps the aim back to 0.
///   5 ExplicitPid  Same movement as 4, but every joint is driven by its own
///                  torque loop (ExplicitPidController) instead of an ideal drive.
///
/// Shift multiplies the drive speed by boostFactor. Space stops and cancels a
/// recentre.
/// </summary>
[DisallowMultipleComponent]
public class RoverDriveController : MonoBehaviour
{
    public enum SteerMode { Ackermann, Crab, Spot, Explicit, ExplicitPid }

    [Header("Chassis (left empty, found automatically)")]
    [Tooltip("The articulation root, normally base_link. This is the body that " +
             "actually moves; the prefab's outer GameObject does not.")]
    public ArticulationBody chassis;

    [Header("Joints (left empty, found by name)")]
    public ArticulationBody frontLeftSteer, frontRightSteer, backLeftSteer, backRightSteer;
    public ArticulationBody frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;

    [Header("Wheel")]
    [Tooltip("Rolling radius in metres. 0.15 for this rover.")]
    public float wheelRadius = 0.15f;
    [Tooltip("Scale each wheel's speed by its own collider radius relative to the mean. " +
             "The imported hulls differ ~1% front to rear, which otherwise makes the front " +
             "and rear wheels push against each other and yaws the rover at angled aims.")]
    public bool compensateWheelRadii = true;

    [Header("Kinematics (spec section 4)")]
    public float maxSpeed = 1.0f;             // m/s
    [Tooltip("Tightest Ackermann arc, measured from the rover centre. Smaller is sharper.")]
    public float minTurnRadius = 0.8f;        // m
    [Tooltip("Steering clamp in modes 1-3. Leave at 90 so Spot can reach its angles.")]
    public float maxSteerAngle = 90f;         // deg
    public float maxYawRate = 1.0f;           // rad/s, Ackermann
    [Tooltip("Spot mode spin rate, rad/s (0.7854 = 45 deg/s). Renamed from maxSpinRate, which was deg/s.")]
    public float spinRate = 0.7854f;
    [Tooltip("How fast a wheel may swing in modes 1-3. Stops crab from rest kicking the chassis.")]
    public float maxWheelTurnRate = 2.0f;     // rad/s
    [Tooltip("Seconds to go from a standstill to maxSpeed.")]
    public float speedRampTime = 1.2f;
    [Tooltip("Seconds for the yaw-rate command to go lock to lock.")]
    public float steerRampTime = 0.8f;
    [Tooltip("External commands lapse to zero after this long without a SetCommand call.")]
    public float commandTimeout = 0.5f;

    [Header("Explicit modes (spec section 6)")]
    [Tooltip("Aim clamp. The joints stop hard at 100 deg, so this leaves margin.")]
    public float explicitMaxSteerAngle = 90f; // deg
    [Tooltip("Fastest the aim may move, and the speed of the entry sweep.")]
    public float explicitMaxSteerRate = 1.0f; // rad/s
    [Tooltip("Hard stop applied to the steering joints at Start, in degrees either way.")]
    public float steerJointLimit = 100f;

    [Header("Ideal drives (modes 1-4)")]
    public float steerStiffness = 50000f;
    public float steerDamping = 5000f;
    public float steerForceLimit = 5000f;
    [Tooltip("N m per rad/s of wheel speed error. Stiff, so all four wheels hold the commanded " +
             "speed: at 30 the faceted wheels slipped unevenly and yawed the rover at angled aims.")]
    public float wheelDriveDamping = 1000f;
    public float driveForceLimit = 300f;

    [Header("Wheel colliders (independent of the drive mode)")]
    [Tooltip("Mesh: the imported 32-sided hulls (default). Cylinder: a smooth 64-sided " +
             "cylinder of the same size. Sphere: perfectly round but wider than the tyre. " +
             "Can be changed during Play.")]
    public RoverWheelColliders.Shape wheelCollision = RoverWheelColliders.Shape.Mesh;

    [Header("Per-joint PID (mode 5)")]
    [Tooltip("Gains of the mode 5 torque loops. If these differ from the tuned values " +
             "(steer 800/150/6, wheel 1000/100, cap 300), use the component menu " +
             "'Reset PID gains to tuned defaults'.")]
    public ExplicitPidController explicitPid = new ExplicitPidController();

    /// <summary>
    /// Unity bakes a new nested field's defaults into its prefab import cache, so a
    /// later change to the code defaults does not reach an existing prefab until it
    /// is reimported. This puts the current tuned values back.
    /// </summary>
    [ContextMenu("Reset PID gains to tuned defaults")]
    void ResetPidGains()
    {
#if UNITY_EDITOR
        UnityEditor.Undo.RecordObject(this, "Reset PID gains");
#endif
        explicitPid = new ExplicitPidController();
        if (pidActive) explicitPid.Reset();
    }

    [Header("Input")]
    [Tooltip("Turn off to drive the rover from your own code through SetCommand.")]
    public bool useKeyboard = true;
    public KeyCode forwardKey = KeyCode.W;
    public KeyCode reverseKey = KeyCode.S;
    public KeyCode leftKey = KeyCode.A;
    public KeyCode rightKey = KeyCode.D;
    public KeyCode stopKey = KeyCode.Space;
    public KeyCode boostKey = KeyCode.LeftShift;
    public KeyCode recentreKey = KeyCode.C;
    public float boostFactor = 2.5f;
    [Tooltip("Keyboard steering rate in the explicit modes, rad/s. Deliberately slow (15 deg/s).")]
    public float teleopSteerRate = 0.2618f;

    [Header("State (read-only)")]
    public SteerMode mode = SteerMode.Ackermann;
    [Tooltip("Ramped body command: forward m/s, left m/s, yaw rate rad/s (or steering rate in 4/5).")]
    public Vector3 command;
    [Tooltip("The shared aim of the explicit modes, degrees, positive left.")]
    public float steerAimDeg;
    public bool recentring;
    [Tooltip("Kinematic steering angle per wheel, degrees, positive left.")]
    public float[] wheelAngleDeg = new float[4];
    [Tooltip("Ground speed per wheel, m/s, positive forward along the wheel.")]
    public float[] wheelSpeed = new float[4];

    [HideInInspector] public Vector3 roverForward, roverRight, roverUp;

    ArticulationBody[] steers, drives;
    Vector2[] station;          // spec frame: x forward, y left, metres from the rover centre
    float[] steerSign, driveSign;
    float[] wheelAngle = new float[4];   // rad, the per-wheel state of modes 1-3
    float aim;                            // rad, the shared explicit aim
    Vector3 want;                         // vx, vy, wz as last commanded
    float lastCommandTime = -999f;
    SteerMode activeMode;
    bool pidActive, recentreRequested, ready;
    readonly RoverWheelColliders wheelColliders = new RoverWheelColliders();
    RoverWheelColliders.Shape appliedWheelCollision;

    /// <summary>
    /// Drive damping that gives 1 N m per rad/s of velocity error on a revolute
    /// joint. Measured in Unity 6000.1: driveForce / velocity error = damping exactly.
    /// </summary>
    public const float DriveDampingPerNmPerRadS = 1f;

    // Scratch arrays for the PID, joint space.
    readonly float[] sTarget = new float[4], sPos = new float[4], sVel = new float[4];
    readonly float[] wTarget = new float[4], wVel = new float[4];

    // ---------------------------------------------------------------- public API

    /// <summary>
    /// Drive the rover from code (ROS bridge, tests, a gamepad). Same meaning as a
    /// Twist: forward m/s, left m/s, yaw rate rad/s CCW. In the explicit modes
    /// angularZ is a steering rate, rad/s. Lapses after commandTimeout.
    /// </summary>
    public void SetCommand(float linearX, float linearY, float angularZ)
    {
        want = new Vector3(linearX, linearY, angularZ);
        lastCommandTime = Time.time;
    }

    /// <summary>Sweep the explicit aim back to 0, as the C key does.</summary>
    public void Recentre() { recentreRequested = true; }

    /// <summary>The explicit aim in radians, positive left.</summary>
    public float SteerAim => aim;

    public bool IsReady => ready;

    /// <summary>Wheel i's collider radius relative to the mean (1 if compensation is off).</summary>
    public float WheelRadiusScale(int i) => compensateWheelRadii ? wheelColliders.RelativeRadius(i) : 1f;

    /// <summary>
    /// Re-seed from where the joints are now and clear every ramped command. Call it
    /// just before re-enabling this component after something else (MobilityBridge)
    /// drove the joints, so nothing snaps back to the angles from before the hand-over.
    /// </summary>
    public void ResyncFromMeasured()
    {
        if (!ready) return;
        for (int i = 0; i < 4; i++) wheelAngle[i] = MeasuredSteerAngle(i);
        float lim = explicitMaxSteerAngle * Mathf.Deg2Rad;
        aim = Mathf.Clamp(wheelAngle[0], -lim, lim);
        command = Vector3.zero;
        want = Vector3.zero;
        recentring = recentreRequested = false;
        activeMode = mode;
        if (mode == SteerMode.ExplicitPid && !pidActive) EnterTorqueMode();
    }

    /// <summary>Kinematic steering angle of wheel i as measured, radians, positive left.</summary>
    public float MeasuredSteerAngle(int i) => steerSign[i] * steers[i].jointPosition[0];

    /// <summary>Station of wheel i, x forward and y left, metres from the rover centre.</summary>
    public Vector2 Station(int i) => station[i];
    public float SteerSign(int i) => steerSign[i];
    public float DriveSign(int i) => driveSign[i];
    public ArticulationBody SteerJoint(int i) => steers[i];
    public ArticulationBody DriveJoint(int i) => drives[i];

    // ---------------------------------------------------------------- setup

    void Start()
    {
        Resolve();
        Calibrate();
        if (!ready) return;

        LimitSteering();
        IgnoreParentContact();
        wheelColliders.Init(drives, wheelRadius);
        appliedWheelCollision = RoverWheelColliders.Shape.Mesh;
        ApplyWheelCollision();
        for (int i = 0; i < 4; i++) wheelAngle[i] = MeasuredSteerAngle(i);
        aim = wheelAngle[0];
        activeMode = mode;
        if (mode == SteerMode.ExplicitPid) EnterTorqueMode();
    }

    void Resolve()
    {
        var all = GetComponentsInChildren<ArticulationBody>();
        ArticulationBody Pick(ArticulationBody set, string n) =>
            set != null ? set : all.FirstOrDefault(b => b.name == n);

        if (chassis == null)
            chassis = all.FirstOrDefault(b => b.isRoot) ?? all.FirstOrDefault();

        frontLeftSteer  = Pick(frontLeftSteer,  "FLE");
        frontRightSteer = Pick(frontRightSteer, "FRE");
        backLeftSteer   = Pick(backLeftSteer,   "BLE");
        backRightSteer  = Pick(backRightSteer,  "BRE");
        frontLeftDrive  = Pick(frontLeftDrive,  "FLD");
        frontRightDrive = Pick(frontRightDrive, "FRD");
        backLeftDrive   = Pick(backLeftDrive,   "BLD");
        backRightDrive  = Pick(backRightDrive,  "BRD");

        steers = new[] { frontLeftSteer, frontRightSteer, backLeftSteer, backRightSteer };
        drives = new[] { frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive };
    }

    /// <summary>
    /// Works out the rover's own axes and each joint's sign from the rest pose,
    /// so nothing here depends on how the prefab happens to be oriented.
    /// </summary>
    void Calibrate()
    {
        if (steers.Any(s => s == null) || drives.Any(d => d == null))
        {
            Debug.LogError("[RoverDrive] Could not find all eight joints. Expected " +
                           "FLE FRE BLE BRE FLD FRD BLD BRD under this object.");
            return;
        }

        Transform body = chassis != null ? chassis.transform : transform;
        Vector3 P(ArticulationBody b) => body.InverseTransformPoint(b.transform.position);

        Vector3 fl = P(frontLeftSteer), fr = P(frontRightSteer);
        Vector3 bl = P(backLeftSteer),  br = P(backRightSteer);

        Vector3 forward = ((fl + fr) - (bl + br)).normalized;
        Vector3 right   = ((fr + br) - (fl + bl)).normalized;
        Vector3 up      = Vector3.Cross(forward, right);
        Vector3 centre  = (fl + fr + bl + br) * 0.25f;
        roverForward = forward; roverRight = right; roverUp = up;

        station = new Vector2[4];
        var pts = new[] { fl, fr, bl, br };
        for (int i = 0; i < 4; i++)
        {
            Vector3 d = pts[i] - centre;
            station[i] = new Vector2(Vector3.Dot(d, forward), -Vector3.Dot(d, right));
        }

        // A revolute ArticulationBody always twists about its anchor frame's X.
        Vector3 Axis(ArticulationBody b) =>
            body.InverseTransformDirection(b.transform.rotation * b.anchorRotation * Vector3.right);

        steerSign = new float[4];
        driveSign = new float[4];
        for (int i = 0; i < 4; i++)
        {
            // Unity is left-handed: positive rotation about up turns a wheel to the
            // right. The spec's angles are positive left, hence the minus.
            steerSign[i] = -Mathf.Sign(Vector3.Dot(Axis(steers[i]), up));
            // Positive rotation about the rover's right axis rolls a wheel forward.
            driveSign[i] = Mathf.Sign(Vector3.Dot(Axis(drives[i]), right));
        }

        ready = true;
        Debug.Log($"[RoverDrive] track {Mathf.Abs(station[0].y - station[1].y):F3} m, " +
                  $"wheelbase {Mathf.Abs(station[0].x - station[2].x):F3} m, " +
                  $"steer signs [{string.Join(",", steerSign.Select(s => s > 0 ? "+" : "-"))}], " +
                  $"drive signs [{string.Join(",", driveSign.Select(s => s > 0 ? "+" : "-"))}]");
    }

    /// <summary>
    /// The imported steering joints spin freely. Give them the real hard stop so
    /// neither mode can wind a wheel round past its cabling.
    /// </summary>
    void IgnoreParentContact()
    {
        // The convex hull of an imported chassis or suspension link fills the cut-out where the real
        // steering bracket swings, and jams the joint on one side. A steering assembly (the link and
        // everything below it) therefore ignores every link above it, as the real parts clear each other.
        foreach (var s in steers)
        {
            var below = s.GetComponentsInChildren<Collider>();
            for (var up = s.transform.parent; up != null; up = up.parent)
            {
                var body = up.GetComponent<ArticulationBody>();
                if (body == null) continue;
                foreach (var b in up.GetComponents<Collider>().Concat(up.GetComponentsInChildren<Collider>()
                             .Where(c => c.GetComponentInParent<ArticulationBody>() == body)).Distinct())
                    foreach (var a in below) Physics.IgnoreCollision(a, b, true);
            }
        }
    }

    void LimitSteering()
    {
        foreach (var s in steers)
        {
            s.twistLock = ArticulationDofLock.LimitedMotion;
            ArticulationDrive d = s.xDrive;
            d.lowerLimit = -steerJointLimit;
            d.upperLimit =  steerJointLimit;
            s.xDrive = d;
        }
    }

    // ---------------------------------------------------------------- input

    void ApplyWheelCollision()
    {
        wheelColliders.Apply(wheelCollision);
        appliedWheelCollision = wheelCollision;
    }

    void Update()
    {
        if (ready && wheelCollision != appliedWheelCollision) ApplyWheelCollision();
        if (!useKeyboard) return;
        if (Input.GetKeyDown(KeyCode.Alpha1)) mode = SteerMode.Ackermann;
        if (Input.GetKeyDown(KeyCode.Alpha2)) mode = SteerMode.Crab;
        if (Input.GetKeyDown(KeyCode.Alpha3)) mode = SteerMode.Spot;
        if (Input.GetKeyDown(KeyCode.Alpha4)) mode = SteerMode.Explicit;
        if (Input.GetKeyDown(KeyCode.Alpha5)) mode = SteerMode.ExplicitPid;
        if (Input.GetKeyDown(recentreKey)) recentreRequested = true;
    }

    /// <summary>Teleop table of spec section 3: keys to a Twist.</summary>
    Vector3 ReadKeyboard()
    {
        float fwd  = (Input.GetKey(forwardKey) ? 1f : 0f) - (Input.GetKey(reverseKey) ? 1f : 0f);
        float turn = (Input.GetKey(leftKey)    ? 1f : 0f) - (Input.GetKey(rightKey)   ? 1f : 0f);
        float boost = Input.GetKey(boostKey) ? boostFactor : 1f;

        if (Input.GetKey(stopKey))
        {
            recentring = recentreRequested = false;
            return Vector3.zero;
        }

        switch (mode)
        {
            case SteerMode.Crab: return new Vector3(fwd * maxSpeed * boost, turn * maxSpeed * boost, 0f);
            case SteerMode.Spot: return new Vector3(0f, 0f, turn * spinRate * boost);
            case SteerMode.Explicit:
            case SteerMode.ExplicitPid: return new Vector3(fwd * maxSpeed * boost, 0f, turn * teleopSteerRate);
            default: return new Vector3(fwd * maxSpeed * boost, 0f, turn * maxYawRate);
        }
    }

    // ---------------------------------------------------------------- main loop

    void FixedUpdate()
    {
        if (!ready) return;
        float dt = Time.fixedDeltaTime;

        if (mode != activeMode) SwitchMode(activeMode, mode);

        // 1. Command, with the timeout for anything not typed live.
        Vector3 w = useKeyboard ? ReadKeyboard()
                  : (commandTimeout > 0f && Time.time - lastCommandTime > commandTimeout ? Vector3.zero : want);

        // 2. Speed ramp: 0 to maxSpeed in speedRampTime.
        float top = maxSpeed * Mathf.Max(1f, boostFactor);
        float linStep = maxSpeed / Mathf.Max(0.01f, speedRampTime) * dt;
        command.x = Mathf.MoveTowards(command.x, Mathf.Clamp(w.x, -top, top), linStep);
        command.y = Mathf.MoveTowards(command.y, Mathf.Clamp(w.y, -top, top), linStep);

        if (mode == SteerMode.Explicit || mode == SteerMode.ExplicitPid)
        {
            command.z = Mathf.Clamp(w.z, -explicitMaxSteerRate, explicitMaxSteerRate);
            ExplicitStep(dt);
        }
        else
        {
            // 3. Yaw-rate ramp, lock to lock in steerRampTime.
            float range = mode == SteerMode.Spot ? spinRate : maxYawRate;
            command.z = Mathf.MoveTowards(command.z, w.z, 2f * range / Mathf.Max(0.01f, steerRampTime) * dt);
            VelocityFieldStep(dt);
        }
    }

    /// <summary>Modes 1-3, spec section 5.</summary>
    void VelocityFieldStep(float dt)
    {
        float vx = command.x, vy = command.y, wz = command.z;
        if (mode == SteerMode.Crab) wz = 0f;
        else if (mode == SteerMode.Spot) { vx = vy = 0f; wz = Mathf.Clamp(wz, -spinRate, spinRate); }
        else
        {
            vy = 0f;
            // Curvature cap: never ask for a tighter arc than the steering reaches.
            float cap = Mathf.Abs(vx) / Mathf.Max(1e-6f, minTurnRadius);
            wz = Mathf.Clamp(wz, -cap, cap);
        }

        float lim = maxSteerAngle * Mathf.Deg2Rad;
        for (int i = 0; i < 4; i++)
        {
            float x = station[i].x, y = station[i].y;
            float wx = vx - wz * y, wy = vy + wz * x;
            float cur = wheelAngle[i];

            // Fold before rate limiting: of the two equivalent directions (raw, and
            // raw + 180 rolling backwards), take the nearer one the steering can
            // actually reach. The spec's plain "within 90 deg of current" picks an
            // unreachable -135 for a wheel at -90 asked for +45, which the clamp
            // then pins at -90 for good, scrubbing sideways.
            float target = cur;
            if (wx * wx + wy * wy > 1e-12f)
                target = Fold(Mathf.Atan2(wy, wx), cur, lim);

            float angle = AngleRamp(cur, target, maxWheelTurnRate * dt);
            angle = Mathf.Clamp(angle, -lim, lim);
            wheelAngle[i] = angle;

            // A wheel still mid-turn rolls only at the part of the speed it points along.
            float speed = wx * Mathf.Cos(angle) + wy * Mathf.Sin(angle);
            ApplyIdeal(i, angle, speed);
        }
    }

    /// <summary>Modes 4 and 5, spec section 6.</summary>
    void ExplicitStep(float dt)
    {
        float lim = explicitMaxSteerAngle * Mathf.Deg2Rad;

        if (recentreRequested) { recentring = true; recentreRequested = false; }
        if (Mathf.Abs(command.z) > 1e-6f) recentring = false;   // A/D takes over

        if (recentring)
        {
            aim = Mathf.MoveTowards(aim, 0f, explicitMaxSteerRate * dt);
            if (aim == 0f) recentring = false;
        }
        else
        {
            aim = Mathf.Clamp(aim + command.z * dt, -lim, lim);
        }
        steerAimDeg = aim * Mathf.Rad2Deg;

        float speed = command.x;
        if (mode == SteerMode.Explicit)
        {
            for (int i = 0; i < 4; i++) ApplyIdeal(i, aim, speed);
            return;
        }

        // Mode 5: same targets, per-joint torque loops.
        for (int i = 0; i < 4; i++)
        {
            wheelAngleDeg[i] = aim * Mathf.Rad2Deg;
            wheelSpeed[i] = speed;
            sTarget[i] = steerSign[i] * aim;
            sPos[i] = steers[i].jointPosition[0];
            sVel[i] = steers[i].jointVelocity[0];
            wTarget[i] = WheelRate(i, speed);
            wVel[i] = drives[i].jointVelocity[0];
        }

        Vector3 upWorld = chassis.transform.TransformDirection(roverUp);
        // Unity is left-handed, so CCW seen from above is negative about up.
        float yawRate = -Vector3.Dot(chassis.angularVelocity, upWorld);

        explicitPid.Step(dt, sTarget, sPos, sVel, steerSign, wTarget, wVel, driveSign, yawRate);

        for (int i = 0; i < 4; i++)
        {
            float tau = explicitPid.steerEffort[i] + explicitPid.SteerFriction(sVel[i]);
            steers[i].jointForce = new ArticulationReducedSpace(tau);

            // Wheel P term on the drive (implicit, see ExplicitPidController), or none.
            ArticulationDrive d = drives[i].xDrive;
            d.stiffness = 0f;
            d.damping = explicitPid.wheelImplicitP ? explicitPid.wheelKp * DriveDampingPerNmPerRadS : 0f;
            d.forceLimit = explicitPid.wheelMaxEffort;
            d.targetVelocity = wTarget[i] * Mathf.Rad2Deg;
            drives[i].xDrive = d;
            drives[i].jointForce = new ArticulationReducedSpace(explicitPid.wheelTorqueApplied[i]);
        }
    }

    // ---------------------------------------------------------------- hand-off

    /// <summary>
    /// Spec section 9. One control law per joint at any time, and the old law's
    /// commands are cleared explicitly, never assumed forgotten.
    /// </summary>
    void SwitchMode(SteerMode from, SteerMode to)
    {
        bool fromExplicit = from == SteerMode.Explicit || from == SteerMode.ExplicitPid;
        bool toExplicit   = to == SteerMode.Explicit || to == SteerMode.ExplicitPid;

        if (from == SteerMode.ExplicitPid && to != SteerMode.ExplicitPid) ExitTorqueMode();

        if (toExplicit && !fromExplicit)
        {
            // Seed from where the front-left wheel really is, then sweep to 0.
            aim = Mathf.Clamp(MeasuredSteerAngle(0),
                              -explicitMaxSteerAngle * Mathf.Deg2Rad, explicitMaxSteerAngle * Mathf.Deg2Rad);
            recentring = true;
        }
        else if (fromExplicit && !toExplicit)
        {
            // Modes 1-3 sweep on from where the wheels were left.
            for (int i = 0; i < 4; i++) wheelAngle[i] = aim;
        }

        if (to == SteerMode.ExplicitPid && from != SteerMode.ExplicitPid) EnterTorqueMode();

        // Yaw rate and steering rate mean different things; never carry one into the other.
        if (fromExplicit != toExplicit) command.z = 0f;

        Debug.Log($"[RoverDrive] mode {from} -> {to}");
        activeMode = to;
    }

    void EnterTorqueMode()
    {
        explicitPid.Reset();
        foreach (var j in steers.Concat(drives))
        {
            ArticulationDrive d = j.xDrive;
            d.stiffness = 0f;
            d.damping = 0f;
            d.targetVelocity = 0f;
            j.xDrive = d;
            j.jointForce = new ArticulationReducedSpace(0f);
        }
        pidActive = true;
    }

    void ExitTorqueMode()
    {
        // Zero the applied torques, restore the drives, and hold the current state
        // so nothing snaps when the ideal law takes over.
        for (int i = 0; i < 4; i++)
        {
            steers[i].jointForce = new ArticulationReducedSpace(0f);
            drives[i].jointForce = new ArticulationReducedSpace(0f);

            ArticulationDrive s = steers[i].xDrive;
            s.stiffness = steerStiffness;
            s.damping = steerDamping;
            s.forceLimit = steerForceLimit;
            s.target = steers[i].jointPosition[0] * Mathf.Rad2Deg;
            s.targetVelocity = 0f;
            steers[i].xDrive = s;

            ArticulationDrive d = drives[i].xDrive;
            d.stiffness = 0f;
            d.damping = wheelDriveDamping;
            d.forceLimit = driveForceLimit;
            d.targetVelocity = drives[i].jointVelocity[0] * Mathf.Rad2Deg;
            drives[i].xDrive = d;
        }
        explicitPid.Reset();
        pidActive = false;
    }

    void OnDisable()
    {
        if (ready && pidActive) ExitTorqueMode();
    }

    // ---------------------------------------------------------------- output

    /// <summary>Ideal servos: angle in rad (positive left), ground speed in m/s.</summary>
    void ApplyIdeal(int i, float angle, float groundSpeed)
    {
        wheelAngleDeg[i] = angle * Mathf.Rad2Deg;
        wheelSpeed[i] = groundSpeed;

        ArticulationDrive s = steers[i].xDrive;
        s.stiffness  = steerStiffness;
        s.damping    = steerDamping;
        s.forceLimit = steerForceLimit;
        s.target     = steerSign[i] * angle * Mathf.Rad2Deg;
        steers[i].xDrive = s;

        ArticulationDrive d = drives[i].xDrive;
        d.stiffness      = 0f;                 // velocity control, no position term
        d.damping        = wheelDriveDamping;
        d.forceLimit     = driveForceLimit;
        d.targetVelocity = WheelRate(i, groundSpeed) * Mathf.Rad2Deg;
        drives[i].xDrive = d;
    }

    /// <summary>
    /// The angle equivalent to raw (raw itself, or raw +- 180 driven backwards)
    /// that lies within +-lim and is nearest cur. Falls back to the nearest one
    /// overall when lim is under 90 deg and neither fits.
    /// </summary>
    static float Fold(float raw, float cur, float lim)
    {
        float a = Wrap(raw);
        float b = Wrap(raw + Mathf.PI);
        bool aOk = Mathf.Abs(a) <= lim + 1e-4f, bOk = Mathf.Abs(b) <= lim + 1e-4f;
        float da = Mathf.Abs(Wrap(a - cur)), db = Mathf.Abs(Wrap(b - cur));
        if (aOk && bOk) return da <= db ? a : b;
        if (aOk) return a;
        if (bOk) return b;
        return da <= db ? a : b;
    }

    /// <summary>Joint rate, rad/s, that rolls wheel i at groundSpeed m/s.</summary>
    float WheelRate(int i, float groundSpeed)
    {
        float r = wheelRadius * (compensateWheelRadii ? wheelColliders.RelativeRadius(i) : 1f);
        return driveSign[i] * groundSpeed / r;
    }

    static float Wrap(float a)
    {
        a = Mathf.Repeat(a + Mathf.PI, 2f * Mathf.PI) - Mathf.PI;
        return a;
    }

    /// <summary>Step toward target by at most maxDelta (both already unwrapped near cur).</summary>
    static float AngleRamp(float cur, float target, float maxDelta) =>
        Mathf.MoveTowards(cur, target, maxDelta);
}
