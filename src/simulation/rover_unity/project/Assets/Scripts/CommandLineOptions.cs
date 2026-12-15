using System;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// Options on Unity's command line for a run started by a script (see PlayFromCommandLine):
///
///   -rover old|v82     the rover RoverSelector shows
///   -flatGround        RoverSelector puts that rover on a flat deck, for drive measurements
///   -rosIp, -rosPort   replace the endpoint address of ROS Settings for this run
///   -noCameras         turn every camera and what reads it off, for -nographics, where a camera
///                      cannot render and logs an error with a stack trace every frame
///
/// Without them nothing changes.
/// </summary>
public static class CommandLineOptions
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void SetRosAddress()
    {
        string ip = Arg("-rosIp"), port = Arg("-rosPort");
        if (ip == null && port == null) return;
        // created before any Start, so its connect on start uses the address set here
        var ros = ROSConnection.GetOrCreateInstance();
        if (ip != null) ros.RosIPAddress = ip;
        if (port != null) ros.RosPort = int.Parse(port);
        Debug.Log($"[CommandLineOptions] endpoint {ros.RosIPAddress}:{ros.RosPort}");
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    public static void TurnOffCameras()
    {
        if (!Has("-noCameras")) return;
        var cameras = UnityEngine.Object.FindObjectsByType<Camera>(FindObjectsSortMode.None);
        foreach (var cam in cameras)
        {
            // the publishers and capture scripts sit on their camera's object
            foreach (var script in cam.GetComponents<MonoBehaviour>()) script.enabled = false;
            cam.enabled = false;
        }
        Debug.Log($"[CommandLineOptions] {cameras.Length} cameras off");
    }

    /// <summary>The word after this option on the command line, or null.</summary>
    public static string Value(string name) => Arg(name);

    public static bool Has(string name) => Array.IndexOf(Environment.GetCommandLineArgs(), name) >= 0;

    static string Arg(string name)
    {
        var args = Environment.GetCommandLineArgs();
        for (int i = 0; i < args.Length - 1; i++)
            if (args[i] == name) return args[i + 1];
        return null;
    }
}
