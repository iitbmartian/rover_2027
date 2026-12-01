using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using UnityEngine;
using M = UnityEngine.Mathf;
using SM = RoverDriveController.SteerMode;

/// Acceptance suite of ROVER_CONTROLS.md section 12, run in batchmode play mode.
/// Args: -testOut <file.json>  -suite <comma list or "all">  -set "a=1;pid.steerKp=60;coupler.damping=200"
public class RoverAcceptance : MonoBehaviour
{
    enum Kind { Settle, Straight, Crab, Arc, Spot, Explicit, Hold }

    class Scn
    {
        public string name; public SM mode; public Kind kind;
        public Vector3 cmd; public float aimDeg; public float drive;
        public Scn(string n, SM m, Kind k, Vector3 c, float aim, float d) { name = n; mode = m; kind = k; cmd = c; aimDeg = aim; drive = d; }
    }

    static readonly Scn[] All =
    {
        new Scn("settle",          SM.Ackermann,   Kind.Settle,   Vector3.zero, 0, 6),
        new Scn("ack_fwd",         SM.Ackermann,   Kind.Straight, new Vector3(0.5f,0,0), 0, 7),
        new Scn("ack_rev",         SM.Ackermann,   Kind.Straight, new Vector3(-0.5f,0,0), 0, 7),
        new Scn("ack_arc_left",    SM.Ackermann,   Kind.Arc,      new Vector3(0.5f,0,0.5f), 0, 8),
        new Scn("ack_arc_right",   SM.Ackermann,   Kind.Arc,      new Vector3(0.5f,0,-0.5f), 0, 8),
        new Scn("ack_fwd_full",    SM.Ackermann,   Kind.Straight, new Vector3(1.0f,0,0), 0, 7),
        new Scn("ack_arc_full",    SM.Ackermann,   Kind.Arc,      new Vector3(1.0f,0,1.0f), 0, 8),
        new Scn("crab_right",      SM.Crab,        Kind.Crab,     new Vector3(0,-0.5f,0), 0, 7),
        new Scn("crab_diag",       SM.Crab,        Kind.Crab,     new Vector3(0.35f,0.35f,0), 0, 7),
        new Scn("spot_cw",         SM.Spot,        Kind.Spot,     new Vector3(0,0,-0.5f), 0, 7),
        new Scn("spot_ccw",        SM.Spot,        Kind.Spot,     new Vector3(0,0,0.5f), 0, 7),
        new Scn("explicit_0",      SM.Explicit,    Kind.Explicit, new Vector3(0.5f,0,0), 0, 7),
        new Scn("explicit_45",     SM.Explicit,    Kind.Explicit, new Vector3(0.5f,0,0), 45, 7),
        new Scn("pid_0",           SM.ExplicitPid, Kind.Explicit, new Vector3(0.5f,0,0), 0, 7),
        new Scn("pid_45",          SM.ExplicitPid, Kind.Explicit, new Vector3(0.5f,0,0), 45, 7),
        new Scn("pid_90",          SM.ExplicitPid, Kind.Explicit, new Vector3(0.5f,0,0), 90, 7),
        new Scn("pid_m30_rev",     SM.ExplicitPid, Kind.Explicit, new Vector3(-0.5f,0,0), -30, 7),
        new Scn("pid_hold_30",     SM.ExplicitPid, Kind.Hold,     Vector3.zero, 30, 15),
        new Scn("after_explicit_20", SM.Explicit,  Kind.Explicit, new Vector3(0.5f,0,0), 20, 7),
        new Scn("after_pid_0",     SM.ExplicitPid, Kind.Explicit, new Vector3(0.5f,0,0), 0, 7),
        new Scn("after_ack_fwd",   SM.Ackermann,   Kind.Straight, new Vector3(0.5f,0,0), 0, 7),
        new Scn("after_spot_cw",   SM.Spot,        Kind.Spot,     new Vector3(0,0,-0.5f), 0, 7),
    };

    RoverDriveController rc;
    ArticulationBody chassis;
    RockerDifferentialCoupler coupler;
    ArticulationBody[] rockers = new ArticulationBody[4];
    string outPath = "acceptance.json";
    string suite = "all";
    string sets = "";
    int csvEvery = 5;
    readonly StringBuilder json = new StringBuilder();
    readonly StringBuilder csv = new StringBuilder();
    float lastVy; bool haveVy;

    class Sample
    {
        public float t, yaw, az, rollRate, pitchRate, coupling, roll, pitch, height;
        public float[] rocker = new float[4];
        public float df0, dw0;
        public Vector3 pos;
        public float[] steerErr = new float[4], geomErr = new float[4], wTgt = new float[4], wMeas = new float[4];
        public float[] steerEff = new float[4], wheelEff = new float[4];
    }

    static string Arg(string name, string def)
    {
        var a = Environment.GetCommandLineArgs();
        for (int i = 0; i < a.Length - 1; i++) if (a[i] == name) return a[i + 1];
        return def;
    }

    IEnumerator Start()
    {
        outPath = Arg("-testOut", outPath);
        suite = Arg("-suite", suite);
        sets = Arg("-set", sets);
        csvEvery = int.Parse(Arg("-csvEvery", "5"));
        Time.captureDeltaTime = 0.02f;   // run as fast as the CPU allows, deterministic

        rc = FindFirstObjectByType<RoverDriveController>();
        coupler = FindFirstObjectByType<RockerDifferentialCoupler>();
        rc.useKeyboard = false;
        ApplySets();

        if (Arg("-smoothWheels", "0") == "1")
        {
            foreach (var mc in rc.GetComponentsInChildren<MeshCollider>())
            {
                var owner = mc.GetComponentInParent<ArticulationBody>();
                if (owner == null || !new[] { "FLD", "FRD", "BLD", "BRD" }.Contains(owner.name)) continue;
                var bnd = mc.sharedMesh.bounds;
                var sc = mc.gameObject.AddComponent<SphereCollider>();
                sc.center = bnd.center;
                sc.radius = M.Max(bnd.extents.x, M.Max(bnd.extents.y, bnd.extents.z));
                mc.enabled = false;
                Debug.Log($"[Acceptance] smooth wheel on {owner.name} scale={mc.transform.lossyScale}: sphere r={sc.radius:F4}");
            }
        }
        while (!rc.IsReady) yield return null;
        chassis = rc.chassis;
        var bodies = rc.GetComponentsInChildren<ArticulationBody>();
        string[] rn = { "FLS", "FRS", "BLS", "BRS" };
        for (int i = 0; i < 4; i++) rockers[i] = bodies.FirstOrDefault(b => b.name == rn[i]);
        for (int i = 0; i < 4; i++)
            foreach (var col in rc.DriveJoint(i).GetComponentsInChildren<Collider>())
            {
                string extra = col is MeshCollider mc ? $" convex={mc.convex} verts={(mc.sharedMesh ? mc.sharedMesh.vertexCount : 0)}" : "";
                Debug.Log($"[Acceptance] wheel {i} collider {col.GetType().Name} on {col.name}{extra} mat={(col.sharedMaterial ? col.sharedMaterial.name : "default")}");
            }
        Debug.Log($"[Acceptance] fixedDeltaTime {Time.fixedDeltaTime} pid steer {rc.explicitPid.steerKp}/{rc.explicitPid.steerKi}/{rc.explicitPid.steerKd} wheel {rc.explicitPid.wheelKp}/{rc.explicitPid.wheelKi} max {rc.explicitPid.wheelMaxEffort} implicit {rc.explicitPid.wheelImplicitP} driveDamping {rc.wheelDriveDamping} wheels {rc.wheelCollision}");

        var list = suite == "all" ? All.ToList()
                 : suite.Split(',').Select(s => All.First(x => x.name == s.Trim())).ToList();
        if (list[0].name != "settle") list.Insert(0, All[0]);

        json.Append("{\"sets\":\"").Append(sets).Append("\",\"scenarios\":[");
        csv.AppendLine("scn,t,x,z,yaw,az,rollr,pitchr,coup,rollA,pitchA,h,r0,r1,r2,r3,se0,se1,se2,se3,ge0,ge1,ge2,ge3,wt0,wm0,wm1,wm2,wm3,st0,st1,st2,st3,we0,we1,we2,we3,df0,dw0");
        bool first = true;
        foreach (var s in list)
        {
            var samples = new List<Sample>();
            yield return Run(s, samples);
            if (!first) json.Append(",");
            first = false;
            json.Append(Judge(s, samples));
        }
        json.Append("]}");
        File.WriteAllText(outPath, json.ToString());
        File.WriteAllText(Path.ChangeExtension(outPath, ".csv"), csv.ToString());
        Debug.Log("[Acceptance] wrote " + outPath);
#if UNITY_EDITOR
        UnityEditor.EditorApplication.Exit(0);
#endif
    }

    void ApplySets()
    {
        foreach (var kv in sets.Split(new[] { ';' }, StringSplitOptions.RemoveEmptyEntries))
        {
            var p = kv.Split('=');
            string key = p[0].Trim(); float v = float.Parse(p[1], CultureInfo.InvariantCulture);
            object target = rc;
            if (key.StartsWith("pid.")) { target = rc.explicitPid; key = key.Substring(4); }
            else if (key.StartsWith("coupler.")) { target = coupler; key = key.Substring(8); }
            var f = target.GetType().GetField(key, BindingFlags.Public | BindingFlags.Instance);
            if (f == null) { Debug.LogError("[Acceptance] no field " + kv); continue; }
            if (f.FieldType.IsEnum) f.SetValue(target, Enum.ToObject(f.FieldType, (int)v));
            else if (f.FieldType == typeof(bool)) f.SetValue(target, v != 0f);
            else if (f.FieldType == typeof(int)) f.SetValue(target, (int)v);
            else f.SetValue(target, v);
            Debug.Log($"[Acceptance] set {kv}");
        }
    }

    IEnumerator Steps(Vector3 cmd, float seconds, Scn s, List<Sample> rec, float t0)
    {
        int n = M.RoundToInt(seconds / Time.fixedDeltaTime);
        for (int k = 0; k < n; k++)
        {
            rc.SetCommand(cmd.x, cmd.y, cmd.z);
            yield return new WaitForFixedUpdate();
            var smp = Sample_(Time.fixedTime - t0);
            if (rec != null)
            {
                rec.Add(smp);
                if (k % csvEvery == 0) Csv(s.name, smp);
            }
        }
    }

    IEnumerator Run(Scn s, List<Sample> rec)
    {
        // Stop, switch mode, settle.
        yield return Steps(Vector3.zero, 1.5f, s, null, 0);
        rc.mode = s.mode;
        yield return Steps(Vector3.zero, 0.5f, s, null, 0);

        if (s.mode == SM.Explicit || s.mode == SM.ExplicitPid)
        {
            float target = s.aimDeg * M.Deg2Rad;
            for (int k = 0; k < 2000 && M.Abs(rc.SteerAim - target) > 1e-4f; k++)
            {
                float rate = M.Clamp((target - rc.SteerAim) / Time.fixedDeltaTime, -0.8f, 0.8f);
                rc.SetCommand(0, 0, rate);
                yield return new WaitForFixedUpdate();
            }
            yield return Steps(Vector3.zero, 1.5f, s, null, 0);
        }

        float t0 = Time.fixedTime;
        haveVy = false;
        yield return Steps(s.cmd, s.drive, s, rec, t0);
    }

    Sample Sample_(float t)
    {
        var s = new Sample { t = t };
        Transform ct = chassis.transform;
        Vector3 up = ct.TransformDirection(rc.roverUp);
        Vector3 fw = ct.TransformDirection(rc.roverForward);
        Vector3 rt = ct.TransformDirection(rc.roverRight);
        s.pos = chassis.worldCenterOfMass;
        s.yaw = M.Atan2(fw.z, fw.x);  // CCW from above
        float vy = chassis.linearVelocity.y;
        s.az = haveVy ? (vy - lastVy) / Time.fixedDeltaTime : 0f;
        lastVy = vy; haveVy = true;
        Vector3 w = chassis.angularVelocity;
        s.rollRate = Vector3.Dot(w, fw);
        s.pitchRate = Vector3.Dot(w, rt);
        s.coupling = coupler != null ? coupler.couplingErrorDeg : 0f;
        s.roll = M.Asin(M.Clamp(Vector3.Dot(rt, Vector3.up), -1, 1)) * M.Rad2Deg;
        s.pitch = M.Asin(M.Clamp(Vector3.Dot(fw, Vector3.up), -1, 1)) * M.Rad2Deg;
        s.height = chassis.worldCenterOfMass.y;
        for (int i = 0; i < 4; i++) s.rocker[i] = rockers[i] != null ? rockers[i].jointPosition[0] * M.Rad2Deg : 0f;

        for (int i = 0; i < 4; i++)
        {
            float meas = rc.MeasuredSteerAngle(i) * M.Rad2Deg;
            s.steerErr[i] = rc.wheelAngleDeg[i] - meas;

            // Independent of every sign: the axle's direction relative to the chassis.
            var d = rc.DriveJoint(i);
            Vector3 axle = d.transform.rotation * d.anchorRotation * Vector3.right;
            axle = Vector3.ProjectOnPlane(axle, up).normalized;
            if (Vector3.Dot(axle, rt) < 0) axle = -axle;
            float geom = -Vector3.SignedAngle(rt, axle, up);   // positive = wheel points left
            float ge = M.DeltaAngle(geom, rc.wheelAngleDeg[i]);
            if (ge > 90f) ge -= 180f; else if (ge < -90f) ge += 180f;   // an axle has no direction
            s.geomErr[i] = ge;

            s.wTgt[i] = rc.wheelSpeed[i] / rc.wheelRadius;
            s.wMeas[i] = rc.DriveSign(i) * d.jointVelocity[0];
            s.steerEff[i] = rc.explicitPid.steerEffort[i];
            s.wheelEff[i] = rc.explicitPid.wheelEffort[i];
            if (i == 0) { s.df0 = d.driveForce.dofCount > 0 ? d.driveForce[0] : 0f; s.dw0 = rc.DriveSign(0) * rc.wheelSpeed[0] / rc.wheelRadius - d.jointVelocity[0]; }
        }
        return s;
    }

    void Csv(string n, Sample s)
    {
        var c = CultureInfo.InvariantCulture;
        string F(float v) => v.ToString("0.####", c);
        csv.Append(n).Append(',').Append(F(s.t)).Append(',').Append(F(s.pos.x)).Append(',').Append(F(s.pos.z)).Append(',')
           .Append(F(s.yaw * M.Rad2Deg)).Append(',').Append(F(s.az)).Append(',').Append(F(s.rollRate)).Append(',')
           .Append(F(s.pitchRate)).Append(',').Append(F(s.coupling)).Append(',').Append(F(s.roll)).Append(',')
           .Append(F(s.pitch)).Append(',').Append(F(s.height));
        foreach (var v in s.rocker) csv.Append(',').Append(F(v));
        foreach (var v in s.steerErr) csv.Append(',').Append(F(v));
        foreach (var v in s.geomErr) csv.Append(',').Append(F(v));
        csv.Append(',').Append(F(s.wTgt[0]));
        foreach (var v in s.wMeas) csv.Append(',').Append(F(v));
        foreach (var v in s.steerEff) csv.Append(',').Append(F(v));
        foreach (var v in s.wheelEff) csv.Append(',').Append(F(v));
        csv.Append(',').Append(F(s.df0)).Append(',').Append(F(s.dw0));
        csv.AppendLine();
    }

    static float Std(IEnumerable<float> xs) { var a = xs.ToArray(); if (a.Length < 2) return 0; float m = a.Average(); return M.Sqrt(a.Sum(x => (x - m) * (x - m)) / a.Length); }
    static float Rms(IEnumerable<float> xs) { var a = xs.ToArray(); return a.Length == 0 ? 0 : M.Sqrt(a.Sum(x => x * x) / a.Length); }
    static float P95(IEnumerable<float> xs) { var a = xs.Select(M.Abs).OrderBy(x => x).ToArray(); return a.Length == 0 ? 0 : a[M.Min(a.Length - 1, (int)(0.95f * a.Length))]; }

    string Judge(Scn s, List<Sample> all)
    {
        float skip = s.kind == Kind.Settle ? 3f : 2f;
        var w = all.Where(x => x.t >= skip).ToList();
        var c = CultureInfo.InvariantCulture;
        var res = new List<string>();
        bool pass = true;
        void Check(string name, float v, float lim, bool ok)
        {
            pass &= ok;
            res.Add($"\"{name}\":{{\"v\":{v.ToString("0.####", c)},\"lim\":{lim.ToString("0.###", c)},\"ok\":{(ok ? "true" : "false")}}}");
        }
        void Info(string name, float v) => res.Add($"\"{name}\":{v.ToString("0.####", c)}");

        // Shake.
        float azStd = Std(w.Skip(1).Select(x => x.az));
        float rp = M.Max(Rms(w.Select(x => x.rollRate)), Rms(w.Select(x => x.pitchRate)));
        Check("shake_az_std", azStd, 1.0f, azStd < 1.0f);
        Check("shake_rp_rms", rp, 0.05f, rp < 0.05f);

        // Steering tracking, commanded vs joint, and commanded vs geometry.
        float steerP95 = 0, geomP95 = 0;
        for (int i = 0; i < 4; i++)
        {
            steerP95 = M.Max(steerP95, P95(w.Select(x => x.steerErr[i])));
            geomP95 = M.Max(geomP95, P95(w.Select(x => x.geomErr[i])));
        }
        Check("steer_p95_deg", steerP95, 3f, steerP95 < 3f);
        Check("geom_steer_p95_deg", geomP95, 3f, geomP95 < 3f);

        // Wheel tracking.
        float worstMean = 0, worstRipple = 0; bool wheelOk = true;
        for (int i = 0; i < 4; i++)
        {
            float tgt = w.Average(x => x.wTgt[i]);
            float meanErr = w.Average(x => x.wMeas[i] - x.wTgt[i]);
            float ripple = Std(w.Select(x => x.wMeas[i] - x.wTgt[i]));
            bool ok = M.Abs(meanErr) < 0.1f * M.Abs(tgt) + 0.1f && ripple < 0.3f;
            wheelOk &= ok;
            worstMean = M.Max(worstMean, M.Abs(meanErr)); worstRipple = M.Max(worstRipple, ripple);
        }
        Check("wheel_mean_err", worstMean, -1, wheelOk);
        Info("wheel_ripple", worstRipple);
        Info("wheel_target_rad_s", w.Count > 0 ? w.Average(x => x.wTgt[0]) : 0);

        // Motion, in the frame the window starts in.
        var a = w.First(); var b = w.Last();
        float T = b.t - a.t;
        Vector3 d = b.pos - a.pos; d.y = 0;
        float dyaw = 0; for (int k = 1; k < w.Count; k++) dyaw += M.DeltaAngle(w[k - 1].yaw * M.Rad2Deg, w[k].yaw * M.Rad2Deg);
        float travelWorld = M.Atan2(d.z, d.x) * M.Rad2Deg;
        float travelRel = M.DeltaAngle(a.yaw * M.Rad2Deg, travelWorld);   // CCW, relative to heading at window start
        float speed = d.magnitude / T;
        Info("yaw_change_deg", dyaw); Info("travel_rel_deg", travelRel); Info("speed", speed);

        switch (s.kind)
        {
            case Kind.Straight:
            case Kind.Crab:
            case Kind.Explicit:
            {
                float want = s.kind == Kind.Explicit ? s.aimDeg : M.Atan2(s.cmd.y, s.cmd.x) * M.Rad2Deg;
                float v = s.kind == Kind.Explicit ? M.Abs(s.cmd.x) : new Vector2(s.cmd.x, s.cmd.y).magnitude;
                if (s.cmd.x < 0 && s.kind == Kind.Explicit) want += 180f;
                if (s.cmd.x < 0 && s.kind == Kind.Straight) want = 180f;
                float herr = M.Abs(M.DeltaAngle(travelRel, want));
                Check("speed_err_frac", M.Abs(speed - v) / v, 0.15f, M.Abs(speed - v) / v < 0.15f);
                Check("heading_err_deg", herr, 6f, herr < 6f);
                Check("yaw_change_abs_deg", M.Abs(dyaw), 3f, M.Abs(dyaw) < 3f);
                break;
            }
            case Kind.Arc:
            case Kind.Spot:
            {
                float wz = s.cmd.z;
                if (s.kind == Kind.Arc) wz = M.Clamp(wz, -M.Abs(s.cmd.x) / rc.minTurnRadius, M.Abs(s.cmd.x) / rc.minTurnRadius);
                float rate = dyaw * M.Deg2Rad / T;
                Check("yaw_rate_err_frac", M.Abs(rate - wz) / M.Abs(wz), 0.2f, M.Abs(rate - wz) / M.Abs(wz) < 0.2f);
                if (s.kind == Kind.Spot) Check("spot_translation_m", d.magnitude, 0.15f, d.magnitude < 0.15f);
                break;
            }
            case Kind.Hold:
            case Kind.Settle:
            {
                Check("moved_m", d.magnitude, 0.03f, d.magnitude < 0.03f);
                Check("yaw_abs_deg", M.Abs(dyaw), 1f, M.Abs(dyaw) < 1f);
                if (s.mode == SM.ExplicitPid)
                {
                    float we = w.Average(x => x.wheelEff.Average(M.Abs));
                    Check("standstill_wheel_torque", we, 1f, we < 1f);
                }
                break;
            }
        }

        float coup = w.Average(x => M.Abs(x.coupling));
        float coupLim = (s.kind == Kind.Crab || s.kind == Kind.Spot) ? 20f : 3f;
        Check("diff_residual_deg", coup, coupLim, coup < coupLim);
        if (s.mode == SM.ExplicitPid)
        {
            Info("steer_effort_rms", M.Sqrt(w.Average(x => x.steerEff.Average(e => e * e))));
            Info("wheel_effort_rms", M.Sqrt(w.Average(x => x.wheelEff.Average(e => e * e))));
        }

        Debug.Log($"[Acceptance] {s.name}: {(pass ? "PASS" : "FAIL")}");
        return $"{{\"name\":\"{s.name}\",\"pass\":{(pass ? "true" : "false")}," + string.Join(",", res) + "}";
    }
}
