// // using System.Collections;
// // using System.Collections.Generic;
// // using UnityEngine;
// // using System.IO;

// // public class GroundTruthLogger : MonoBehaviour
// // {
// //     public string fileName = "vo_groundtruth.csv";
// //     private StreamWriter writer;

// //     // Variables to store where the rover started
// //     private Vector3 startPosition;
// //     private Quaternion startRotation;

// //     void Start()
// //     {
// //         string filePath = Path.Combine(Application.dataPath, fileName);
// //         writer = new StreamWriter(filePath, false);
// //         writer.WriteLine("timestamp,x,y,z,qx,qy,qz,qw");

// //         // Record the exact position and rotation at the moment you hit Play
// //         startPosition = transform.position;
// //         startRotation = transform.rotation;
// //     }

// //     void LateUpdate()
// //     {
// //         float timestamp = Time.time;

// //         // Subtract the starting position from the current position.
// //         // Now, Frame 1 will ALWAYS output 0,0,0 for X,Y,Z!
// //         Vector3 relativePos = transform.position - startPosition;

// //         // (Note: Calculating relative rotation is complex quaternion math,
// //         // so we usually just output the raw world rotation for the algorithm to handle)
// //         Quaternion currentRot = transform.rotation;

// //         string line = $"{timestamp:F4},{relativePos.x:F4},{relativePos.y:F4},{relativePos.z:F4},{currentRot.x:F4},{currentRot.y:F4},{currentRot.z:F4},{currentRot.w:F4}";
// //         writer.WriteLine(line);
// //     }

// //     void OnApplicationQuit()
// //     {
// //         if (writer != null) { writer.Close(); }
// //     }
// // }

// using System.Collections;
// using System.Collections.Generic;
// using UnityEngine;
// using System.IO;

// public class GroundTruthLogger : MonoBehaviour
// {
//     [Header("Dataset Settings")]
//     public string fileName = "vo_groundtruth.csv";

//     // This MUST match the "Start" frame in your Unity Recorder!
//     public int startFrame = 60;

//     private StreamWriter writer;
//     private Vector3 startPosition;
//     private int savedImageCount = 0;
//     private bool isLogging = false;

//     void LateUpdate()
//     {
//         // 1. Wait for the engine to warm up. Do absolutely nothing until Frame 10.
//         if (Time.frameCount < startFrame) return;

//         // 2. On exactly Frame 10, initialize the file and save the starting position.
//         if (!isLogging)
//         {
//             string filePath = Path.Combine(Application.dataPath, fileName);
//             writer = new StreamWriter(filePath, false);

//             // Added the "image_name" column to the header!
//             writer.WriteLine("image_name,timestamp,x,y,z,qx,qy,qz,qw");

//             startPosition = transform.position;
//             isLogging = true;
//             Debug.Log("Warm-up complete. Started perfectly synced logging!");
//         }

//         // 3. Log the data for this frame
//         float timestamp = Time.time;
//         Vector3 relativePos = transform.position - startPosition;
//         Quaternion currentRot = transform.rotation;

//         // This formats a number into a 4-digit string (e.g., 0 turns into "0000.png")
//         // This will perfectly match what the Unity Recorder outputs.
//         string expectedImageName = $"{savedImageCount:D4}.png";

//         string line = $"{expectedImageName},{timestamp:F4},{relativePos.x:F4},{relativePos.y:F4},{relativePos.z:F4},{currentRot.x:F4},{currentRot.y:F4},{currentRot.z:F4},{currentRot.w:F4}";

//         writer.WriteLine(line);
//         savedImageCount++;
//     }

//     void OnApplicationQuit()
//     {
//         if (writer != null)
//         {
//             writer.Flush();
//             writer.Close();
//             Debug.Log($"Dataset recorded! Saved exactly {savedImageCount} rows.");
//         }
//     }
// }



using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using System.IO;

public class GroundTruthLogger : MonoBehaviour
{
    [Header("Dataset Settings")]
    public string fileName = "vo_groundtruth.csv";

    // MUST match the "Start" frame in your Unity Recorder!
    public int startFrame = 60;

    // NEW: MUST match the "End" frame in your Unity Recorder!
    public int endFrame = 700;

    private StreamWriter writer;
    private Vector3 startPosition;
    private int savedImageCount = 0;
    private bool isLogging = false;

    void LateUpdate()
    {
        // 1. Warm-up check: Skip everything before frame 60
        if (Time.frameCount < startFrame) return;

        // 2. NEW: Cool-down check: Cut off everything after frame 400 instantly!
        if (Time.frameCount > endFrame) return;

        // 3. Initialize file on the exact start frame
        if (!isLogging)
        {
            string filePath = Path.Combine(Application.dataPath, fileName);
            writer = new StreamWriter(filePath, false);
            writer.WriteLine("image_name,timestamp,x,y,z,qx,qy,qz,qw");

            startPosition = transform.position;
            isLogging = true;
            Debug.Log("Sync Started!");
        }

        // 4. Log the data
        float timestamp = Time.time;
        Vector3 relativePos = transform.position - startPosition;
        Quaternion currentRot = transform.rotation;

        string expectedImageName = $"{savedImageCount:D4}.png";
        string line = $"{expectedImageName},{timestamp:F4},{relativePos.x:F4},{relativePos.y:F4},{relativePos.z:F4},{currentRot.x:F4},{currentRot.y:F4},{currentRot.z:F4},{currentRot.w:F4}";

        writer.WriteLine(line);
        savedImageCount++;
    }

    void OnApplicationQuit()
    {
        if (writer != null)
        {
            writer.Flush();
            writer.Close();
            Debug.Log($"Dataset recorded! Saved EXACTLY {savedImageCount} rows.");
        }
    }
}
