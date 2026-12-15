using System;
using UnityEditor;
using UnityEditor.SceneManagement;

/// <summary>
/// Opens a scene and enters Play, for a run started from the command line (the localisation tests
/// of localisation_testing start Unity so, headless or with its window):
///
///   Unity -projectPath P [-batchmode -nographics] -executeMethod PlayFromCommandLine.Run
///         -scene Assets/Scenes/mars_1.unity [-rosIp 127.0.0.1]
///
/// -rosIp and -noCameras are read by CommandLineOptions at Play. Unity runs until it is stopped.
/// </summary>
public static class PlayFromCommandLine
{
    public static void Run()
    {
        string scene = Arg("-scene", "Assets/Scenes/mars_1.unity");
        EditorSceneManager.OpenScene(scene, OpenSceneMode.Single);
        UnityEngine.Debug.Log($"[PlayFromCommandLine] playing {scene}");
        EditorApplication.EnterPlaymode();
    }

    static string Arg(string name, string fallback)
    {
        var args = Environment.GetCommandLineArgs();
        for (int i = 0; i < args.Length - 1; i++)
            if (args[i] == name) return args[i + 1];
        return fallback;
    }
}
