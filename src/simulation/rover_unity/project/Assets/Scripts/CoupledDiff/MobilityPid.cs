using System;

/// <summary>
/// C# port of rover_drive_control's pid.py and controller.py (the 8 wheel loops), line for line,
/// so Unity can run the *same* controller inside its physics step.
///
/// Why it exists: over ROS-TCP, messages reach Unity once per rendered frame. In the
/// editor (mars_1, ~10 fps) that puts ~100 ms of delay inside the loop and the steering
/// oscillates. Run here at the physics rate (200 Hz), the loop has no transport delay,
/// like RoverDriveController's mode 5. ROS still owns kinematics, gains and the
/// brake; only the loop arithmetic runs here.
///
/// Keep it identical to the Python: Tools/Parity runs both on the same inputs, including
/// inputs that are not finite, and fails on any difference (run it after changing either
/// side). An input that is not finite, or so large that the loop overflows, never leaves an effort or
/// a state standing: zero and a reset, like pid.py.
/// No UnityEngine dependency on purpose, so that test can run it outside Unity.
/// </summary>
namespace Mobility
{
    [Serializable]
    public class PidGains
    {
        public string name = "";          // joint, e.g. "fl_steer" (for the config message)
        public double kp, ki, kd;
        public double kv;                 // feedforward per unit setpoint
        public double ks;                 // static-friction feedforward * sign(setpoint)
        public double kr;                 // feedforward per unit setpoint rate
        public double out_limit = 1.0;
        public double i_limit = 1.0;
        public double hold_i_limit = -1.0; // < 0 means "not set" (Python None)
        public double d_filter_tau = 0.02;
        public double slew_rate;
        public double deadzone;
        public double zero_setpoint_eps = 1e-3;
        public double ref_delay;           // s, 2-DOF reference delay (with ref_tau 0: off)
        public double ref_tau;             // s, 2-DOF reference lag
        public double kf;                  // friction push * sign(error), 0 is off
        public double kf_band = 0.005;     // no friction push while |error| <= this
        public double sp_k;                // Smith predictor model gain, 0 is off
        public double sp_tau;              // s, its lag
        public double sp_delay;            // s, the delay it covers
        public bool angular;

        public PidGains Clone() => (PidGains)MemberwiseClone();
    }

    /// <summary>The resolved controller config ROS sends on /mobility/controller_config.</summary>
    [Serializable]
    public class ControllerConfig
    {
        public bool cos_scaling = true;
        public double steer_release;
        public PidGains[] joints = new PidGains[0];   // all 8, fully resolved
    }

    public static class MathUtil
    {
        /// <summary>Wrap to [-pi, pi), with Python's floor modulo.</summary>
        public static double WrapAngle(double a)
        {
            double twoPi = 2.0 * Math.PI;
            double m = (a + Math.PI) % twoPi;
            if (m < 0.0) m += twoPi;
            return m - Math.PI;
        }

        public static double Clamp(double x, double lo, double hi) => x < lo ? lo : x > hi ? hi : x;
    }

    /// <summary>pid/reference_filter.py: the setpoint delayed by ref_delay, then lagged by ref_tau.</summary>
    public class ReferenceFilter
    {
        System.Collections.Generic.Queue<double> delayed;
        public double value;

        public void Reset() { delayed = null; value = 0.0; }

        public static bool Active(PidGains g) => g.ref_delay > 0.0 || g.ref_tau > 0.0;

        public double Step(double setpoint, double dt, PidGains g)
        {
            int steps = (int)Math.Round(g.ref_delay / dt);
            if (delayed == null)
            {
                delayed = new System.Collections.Generic.Queue<double>();
                for (int i = 0; i < steps + 1; i++) delayed.Enqueue(setpoint);
                value = setpoint;
            }
            delayed.Enqueue(setpoint);
            while (delayed.Count > steps + 1) delayed.Dequeue();
            double d = delayed.Peek();
            if (g.ref_tau > 0.0)
            {
                double change = d - value;
                if (g.angular) change = MathUtil.WrapAngle(change);
                value += dt / (g.ref_tau + dt) * change;
            }
            else value = d;
            return value;
        }
    }

    /// <summary>pid/smith_predictor.py: a delay free first order model of a speed loop.</summary>
    public class SmithPredictor
    {
        double model;
        bool started;
        System.Collections.Generic.Queue<double> history;
        public double correction;

        public void Reset() { started = false; model = 0.0; history = null; correction = 0.0; }

        static int Steps(double dt, PidGains g) => (int)Math.Round(g.sp_delay / dt);

        public double Corrected(double measurement, double dt, PidGains g)
        {
            if (!started)
            {
                started = true; model = measurement;
                history = new System.Collections.Generic.Queue<double>();
                for (int i = 0; i < Steps(dt, g) + 1; i++) history.Enqueue(measurement);
            }
            correction = model - history.Peek();
            return measurement + correction;
        }

        public void Advance(double u, double dt, PidGains g)
        {
            if (!started) return;
            double a = g.sp_tau > 0.0 ? Math.Exp(-dt / g.sp_tau) : 0.0;
            model = a * model + (1.0 - a) * g.sp_k * u;
            history.Enqueue(model);
            while (history.Count > Steps(dt, g) + 1) history.Dequeue();
        }
    }

    public class Pid
    {
        public readonly PidGains g;
        public double integral, dState, output, error;
        public bool saturated;
        double prevMeas;
        bool havePrev;
        readonly ReferenceFilter reference = new ReferenceFilter();
        readonly SmithPredictor predictor = new SmithPredictor();

        public Pid(PidGains gains) { g = gains; Reset(); }

        public void Reset()
        {
            integral = 0.0; havePrev = false; prevMeas = 0.0;
            dState = 0.0; output = 0.0; saturated = false; error = 0.0;
            reference.Reset(); predictor.Reset();
        }

        static double Friction(PidGains g, double e) =>
            g.kf <= 0.0 || Math.Abs(e) <= g.kf_band ? 0.0 : Math.Abs(g.kf) * Math.Sign(e);

        /// <param name="measuredRate">Not finite = not available: finite-difference the measurement.</param>
        public double Update(double setpoint, double measurement, double dt,
                             double measuredRate = double.NaN, double setpointRate = 0.0)
        {
            if (!double.IsFinite(setpoint) || !double.IsFinite(measurement))
            {
                Reset();                      // an input that is not finite never leaves an effort standing
                return 0.0;
            }
            if (!(dt > 0.0)) return output;   // also a dt that is NaN
            double r = setpoint;
            if (ReferenceFilter.Active(g)) r = reference.Step(setpoint, dt, g);
            if (g.sp_k > 0.0) measurement = predictor.Corrected(measurement, dt, g);
            double e = r - measurement;
            if (g.angular) e = MathUtil.WrapAngle(e);
            if (Math.Abs(e) < g.deadzone) e = 0.0;
            error = e;

            // Derivative on measurement (no kick on setpoint steps), filtered.
            if (!double.IsFinite(measuredRate))
                measuredRate = !havePrev ? 0.0 :
                    (g.angular ? MathUtil.WrapAngle(measurement - prevMeas) : measurement - prevMeas) / dt;
            prevMeas = measurement; havePrev = true;
            double dRaw = -g.kd * measuredRate;
            if (g.d_filter_tau > 0.0)
            {
                double a = dt / (g.d_filter_tau + dt);
                dState += a * (dRaw - dState);
            }
            else dState = dRaw;

            if (!double.IsFinite(setpointRate)) setpointRate = 0.0;
            // sign as Python's copysign: the sign bit decides, so -0.0 is negative
            bool negative = BitConverter.DoubleToInt64Bits(setpoint) < 0;
            double sign = Math.Abs(setpoint) < g.zero_setpoint_eps ? 0.0 : (negative ? -1.0 : 1.0);
            double ff = g.kv * setpoint + g.ks * sign + g.kr * setpointRate;
            if (g.kf > 0.0) ff += Friction(g, e);
            double p = g.kp * e;

            // Conditional integration: skip if it would push a saturated output further.
            double iLim = g.i_limit;
            if (sign == 0.0 && g.hold_i_limit >= 0.0) iLim = g.hold_i_limit;
            double candidate = MathUtil.Clamp(integral + g.ki * e * dt, -g.i_limit, g.i_limit);
            double uTry = ff + p + candidate + dState;
            if (Math.Abs(uTry) < g.out_limit || uTry * e < 0.0) integral = candidate;
            integral = MathUtil.Clamp(integral, -iLim, iLim);

            double uRaw = ff + p + integral + dState;
            double u = MathUtil.Clamp(uRaw, -g.out_limit, g.out_limit);
            saturated = Math.Abs(uRaw) >= g.out_limit;
            if (g.slew_rate > 0.0)
            {
                double step = g.slew_rate * dt;
                u = MathUtil.Clamp(u, output - step, output + step);
            }
            if (!double.IsFinite(e) || !double.IsFinite(dState) || !double.IsFinite(integral) || !double.IsFinite(u))
            {
                Reset();                      // finite but absurd inputs overflow: no effort, and no state kept
                return 0.0;
            }
            output = u;
            if (g.sp_k > 0.0) predictor.Advance(u, dt, g);
            return u;
        }
    }

    /// <summary>4 steer position loops + 4 drive velocity loops, wheels FL FR BL BR.</summary>
    public class WheelController
    {
        public static readonly string[] Wheels = { "fl", "fr", "bl", "br" };
        public readonly Pid[] steer = new Pid[4], drive = new Pid[4];
        public bool cosScaling = true;
        public double steerRelease;
        public readonly double[] driveTarget = new double[4];

        public WheelController(ControllerConfig cfg)
        {
            cosScaling = cfg.cos_scaling;
            steerRelease = cfg.steer_release;
            for (int i = 0; i < 4; i++)
            {
                var sg = Find(cfg, Wheels[i] + "_steer") ?? new PidGains();
                sg.angular = true;
                steer[i] = new Pid(sg);
                drive[i] = new Pid(Find(cfg, Wheels[i] + "_drive") ?? new PidGains());
            }
        }

        static PidGains Find(ControllerConfig cfg, string name)
        {
            foreach (var j in cfg.joints) if (j != null && j.name == name) return j.Clone();
            return null;
        }

        public void Reset()
        {
            for (int i = 0; i < 4; i++) { steer[i].Reset(); drive[i].Reset(); }
        }

        /// <summary>
        /// All arrays FL FR BL BR, canonical units (rad, rad/s). uSteer/uDrive are filled.
        /// steerRate: measured steering rate (not finite = finite-difference).
        /// </summary>
        public void Update(double[] spSteer, double[] spSteerRate, double[] spDrive,
                           double[] posSteer, double[] steerRate, double[] velDrive, double dt,
                           double[] uSteer, double[] uDrive)
        {
            for (int i = 0; i < 4; i++)
            {
                uSteer[i] = steer[i].Update(spSteer[i], posSteer[i], dt, steerRate[i], spSteerRate[i]);
                double target = spDrive[i];
                // as controller.py: without a steering measurement no drive state is kept either
                if (!double.IsFinite(posSteer[i])) drive[i].Reset();
                double err = MathUtil.WrapAngle(spSteer[i] - posSteer[i]);
                if (!double.IsFinite(err)) { uDrive[i] = 0.0; continue; }   // no new target
                if (cosScaling) target *= Math.Max(0.0, Math.Cos(err));   // don't push while turning
                driveTarget[i] = target;
                if (steerRelease > 0.0 && Math.Abs(target) < 1e-6 && Math.Abs(err) > steerRelease)
                {
                    drive[i].Reset();
                    uDrive[i] = 0.0;
                }
                else uDrive[i] = drive[i].Update(target, velDrive[i], dt);
            }
        }
    }

    /// <summary>
    /// Port of rover_actuators motor.shape_duty and ages.fresh: how every target turns the effort
    /// (-1 to 1) into its actuator's duty and when a command is too old. Tools/Parity checks them.
    /// </summary>
    public static class DutyShape
    {
        /// <summary>A non zero effort is scaled into [deadband, maxDuty], sign and zero kept.</summary>
        public static double Shape(double u, double deadband, double maxDuty, double zeroEps = 1e-3)
        {
            if (double.IsNaN(u) || double.IsInfinity(u)) return 0.0;
            if (deadband == 0.0 && maxDuty >= 1.0) return MathUtil.Clamp(u, -1.0, 1.0);
            if (Math.Abs(u) < zeroEps) return 0.0;
            double sign = u > 0 ? 1.0 : -1.0;
            return sign * (deadband + (maxDuty - deadband) * Math.Min(1.0, Math.Abs(u)));
        }

        /// <summary>
        /// Hysteresis of motor.effort_gate: on from |u| >= start, off below stop, else as before.
        /// Zero and non finite are off. The caller keeps <paramref name="on"/> per joint.
        /// </summary>
        public static bool Gate(double u, bool on, double start = 1e-3, double stop = 1e-3)
        {
            if (double.IsNaN(u) || double.IsInfinity(u) || u == 0.0) return false;
            if (Math.Abs(u) >= start) return true;
            return on && Math.Abs(u) >= stop;
        }

        /// <summary>motor.shape_duty_held: Shape with the hysteresis, the new state in on.</summary>
        public static double Hold(double u, ref bool on, double deadband, double maxDuty,
                                  double start = 1e-3, double stop = 1e-3)
        {
            if (deadband == 0.0 && maxDuty >= 1.0) { on = false; return Shape(u, deadband, maxDuty); }
            on = Gate(u, on, start, stop);
            return on ? Shape(u, deadband, maxDuty, 0.0) : 0.0;
        }

        /// <summary>True within timeout; an age below zero (the clock jumped back) is not fresh.</summary>
        public static bool Fresh(double age, double timeout) => age >= 0.0 && age <= timeout;
    }
}
