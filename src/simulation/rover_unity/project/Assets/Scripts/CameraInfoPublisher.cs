using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class CameraInfoPublisher : MonoBehaviour
{
    public Camera cam;
    public string topic = "/camera/camera_info";
    [Tooltip("Optical frame, as rover_description defines it.")]
    public string frameId = "camera_optical_frame";

    [Tooltip("Publish rate cap. Intrinsics do not change, so this only needs " +
             "to be often enough for a late subscriber to pick it up.")]
    public float publishRateHz = 15f;

    private float nextPublish;
    private ROSConnection ros;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<CameraInfoMsg>(topic);
    }

    void Update()
    {
        if (Time.time < nextPublish) return;
        nextPublish = Time.time + 1f / Mathf.Max(1f, publishRateHz);

        double simTime = Time.timeAsDouble;
        var currentStamp = new RosMessageTypes.BuiltinInterfaces.TimeMsg
        {
            sec = (int)simTime,
            nanosec = (uint)((simTime - System.Math.Floor(simTime)) * 1e9)
        };
                // Only run if a target texture is assigned
        if (cam.targetTexture == null) return;

        uint width = (uint)cam.targetTexture.width;
        uint height = (uint)cam.targetTexture.height;

        // Convert Unity Vertical FOV to Radians and calculate focal length
        float fovRad = cam.fieldOfView * Mathf.Deg2Rad;
        double f = (height / 2.0) / Mathf.Tan(fovRad / 2.0f);

        double cx = width / 2.0;
        double cy = height / 2.0;

        CameraInfoMsg msg = new CameraInfoMsg
        {
            // Frame ID must match the image publishers
            header = new RosMessageTypes.Std.HeaderMsg
                    {
                        frame_id = frameId,
                        stamp = currentStamp
                    },
            height = height,
            width = width,
            distortion_model = "plumb_bob",
            D = new double[] { 0, 0, 0, 0, 0 }, // Zero distortion in a perfect virtual lens

            // K is the Intrinsic Camera Matrix: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
            K = new double[] { f, 0, cx, 0, f, cy, 0, 0, 1 },

            // R is the Rectification Matrix (Identity for monocular depth)
            R = new double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1 },

            // P is the Projection Matrix
            P = new double[] { f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0 }
        };

        ros.Publish(topic, msg);
    }
}
