using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class DepthPublisher : MonoBehaviour
{
    public Camera cam;
    public string topic = "/camera/depth_image";
    [Tooltip("Optical frame, as rover_description defines it.")]
    public string frameId = "camera_optical_frame";

    [Tooltip("Publish rate cap. A 32FC1 frame at 1280x720 is 3.7 MB, so " +
             "uncapped this alone can swamp the TCP link and starve the RGB " +
             "topic the repaint loop feeds off.")]
    public float publishRateHz = 15f;

    private float nextPublish;
    private ROSConnection ros;
    private Texture2D tex;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ImageMsg>(topic);

        // Match the RFloat format of the Render Texture
        tex = new Texture2D(cam.targetTexture.width, cam.targetTexture.height, TextureFormat.RFloat, false);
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
        RenderTexture.active = cam.targetTexture;
        tex.ReadPixels(new Rect(0, 0, tex.width, tex.height), 0, 0);
        tex.Apply();

        byte[] rawData = tex.GetRawTextureData();
        byte[] flippedData = new byte[rawData.Length];

        // 4 bytes per pixel for a 32-bit float
        int stride = tex.width * 4;

        // Flip the image upside down for ROS/OpenCV coordination
        for (int y = 0; y < tex.height; y++)
        {
            System.Buffer.BlockCopy(rawData, y * stride, flippedData, (tex.height - 1 - y) * stride, stride);
        }

        ImageMsg msg = new ImageMsg
        {
            header = new RosMessageTypes.Std.HeaderMsg
                    {
                        frame_id = frameId,
                        stamp = currentStamp
                    },
            height = (uint)tex.height,
            width = (uint)tex.width,
            encoding = "32FC1", // Standard ROS format for depth maps
            step = (uint)stride,
            data = flippedData
        };

        ros.Publish(topic, msg);
    }
}
