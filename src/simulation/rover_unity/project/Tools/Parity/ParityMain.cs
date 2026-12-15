// Runs Mobility.WheelController (the C# port in MobilityPid.cs) on the cases parity.py wrote and
// prints its outputs as JSON. Built and run by parity.py with the Roslyn compiler and .NET runtime
// that ship with the Unity editor. Numbers that are not finite arrive as the strings
// "nan", "inf" and "-inf".
using System;
using System.IO;
using System.Text.Json;
using Mobility;

static class ParityMain
{
    static double Num(JsonElement v)
    {
        if (v.ValueKind == JsonValueKind.Number) return v.GetDouble();
        switch (v.GetString())
        {
            case "nan": return double.NaN;
            case "inf": return double.PositiveInfinity;
            case "-inf": return double.NegativeInfinity;
        }
        throw new FormatException("bad number " + v);
    }

    static double[] D(JsonElement e, string k)
    {
        var a = e.GetProperty(k); var r = new double[a.GetArrayLength()];
        int i = 0; foreach (var v in a.EnumerateArray()) r[i++] = Num(v);
        return r;
    }

    static WheelController Build(JsonElement cfgEl)
    {
        var cfg = new ControllerConfig
        {
            cos_scaling = cfgEl.GetProperty("cos_scaling").GetBoolean(),
            steer_release = cfgEl.GetProperty("steer_release").GetDouble(),
            steer_limit = Num(cfgEl.GetProperty("steer_limit")),
            steer_overrun = Num(cfgEl.GetProperty("steer_overrun")),
        };
        var list = new System.Collections.Generic.List<PidGains>();
        foreach (var j in cfgEl.GetProperty("joints").EnumerateArray())
        {
            var g = new PidGains();
            foreach (var f in typeof(PidGains).GetFields())
            {
                if (!j.TryGetProperty(f.Name, out var v)) continue;
                if (f.FieldType == typeof(double)) f.SetValue(g, Num(v));
                else if (f.FieldType == typeof(bool)) f.SetValue(g, v.GetBoolean());
                else if (f.FieldType == typeof(string)) f.SetValue(g, v.GetString());
            }
            list.Add(g);
        }
        cfg.joints = list.ToArray();
        return new WheelController(cfg);
    }

    static int Main(string[] args)
    {
        var doc = JsonDocument.Parse(File.ReadAllText(args[0])).RootElement;
        var us = new double[4]; var ud = new double[4];
        using var w = new StreamWriter(Console.OpenStandardOutput());
        w.Write("[");
        bool firstCase = true;
        foreach (var c in doc.GetProperty("cases").EnumerateArray())
        {
            var ctl = Build(c.GetProperty("config"));
            double dt0 = c.GetProperty("dt").GetDouble();
            w.Write(firstCase ? "[" : ",["); firstCase = false;
            bool first = true;
            foreach (var s in c.GetProperty("steps").EnumerateArray())
            {
                if (s.TryGetProperty("reset", out var rs) && rs.GetBoolean()) ctl.Reset();
                double dt = s.TryGetProperty("dt", out var dv) ? Num(dv) : dt0;
                ctl.Update(D(s, "sp_s"), D(s, "sp_rate"), D(s, "sp_d"), D(s, "pos"), D(s, "srate"), D(s, "vel"), dt, us, ud);
                if (!first) w.Write(",");
                first = false;
                w.Write("[" + string.Join(",", Array.ConvertAll(us, x => x.ToString("R"))) + "," +
                        string.Join(",", Array.ConvertAll(ud, x => x.ToString("R"))) + "]");
            }
            w.Write("]");
        }
        w.Write("]");
        // duty shaping and freshness: the same inputs as the Python (rover_actuators)
        w.Write("\n");
        var shaped = new System.Collections.Generic.List<string>();
        foreach (var r in doc.GetProperty("shape").EnumerateArray())
            shaped.Add(DutyShape.Shape(Num(r[0]), Num(r[1]), Num(r[2])).ToString("R"));
        w.Write("[" + string.Join(",", shaped) + "]\n");
        var ages = new System.Collections.Generic.List<string>();
        foreach (var r in doc.GetProperty("fresh").EnumerateArray())
            ages.Add(DutyShape.Fresh(Num(r[0]), Num(r[1])) ? "true" : "false");
        w.Write("[" + string.Join(",", ages) + "]\n");
        // the hysteresis: each sequence of efforts keeps its own state, like one joint of the bridge
        var held = new System.Collections.Generic.List<string>();
        foreach (var seq in doc.GetProperty("hold").EnumerateArray())
        {
            var c = seq.GetProperty("cfg");
            bool on = false;
            foreach (var e in seq.GetProperty("us").EnumerateArray())
                held.Add(DutyShape.Hold(Num(e), ref on, Num(c[0]), Num(c[1]), Num(c[2]), Num(c[3])).ToString("R"));
        }
        w.Write("[" + string.Join(",", held) + "]\n");
        return 0;
    }
}
