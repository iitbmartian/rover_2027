using UnityEngine;
using Unity.Collections;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

// Publishes the camera's render texture as sensor_msgs/Image (rgb8).
//
// This is the source leg of the repaint loop: web_video_server turns
// this topic into MJPEG, the browser app pulls that into a canvas, and the
// canvas becomes X2's `source` track.
//
// No Camera.Render() call anywhere on purpose. Assigning a targetTexture lets
// URP render the camera in its own loop; calling Render() manually is not
// supported under a scriptable pipeline.
public class CameraPublisher : MonoBehaviour
{
    public Camera cam;
    public string topic = "/camera/image_raw";
    [Tooltip("Optical frame (z forward, x right, y down), as rover_description defines it.")]
    public string frameId = "camera_optical_frame";

    [Tooltip("Publish rate cap. The Gazebo camera runs at 15. Uncapped, this " +
             "publishes at whatever the editor renders at, and raw rgb8 is " +
             "~16 MiB/s at 640x360 even at 24 - enough to choke the TCP link.")]
    public float publishRateHz = 15f;

    private ROSConnection ros;
    private Texture2D tex;
    private int stride;
    private float nextPublish;

    void Start()
    {
        if (cam == null) cam = GetComponent<Camera>();
        if (cam == null || cam.targetTexture == null)
        {
            Debug.LogError("[CameraPublisher] needs a Camera with a targetTexture assigned; disabling.");
            enabled = false;
            return;
        }

        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ImageMsg>(topic);

        var rt = cam.targetTexture;
        tex = new Texture2D(rt.width, rt.height, TextureFormat.RGB24, false);
        stride = rt.width * 3;
    }

    void Update()
    {
        // Rate cap. The readback and the row flip are the expensive part, so
        // gate before doing either, not just before the publish.
        if (Time.time < nextPublish) return;
        nextPublish = Time.time + 1f / Mathf.Max(1f, publishRateHz);

        var previous = RenderTexture.active;
        RenderTexture.active = cam.targetTexture;
        tex.ReadPixels(new Rect(0, 0, tex.width, tex.height), 0, 0);
        tex.Apply(false);
        RenderTexture.active = previous;

        // Unity's origin is bottom-left and ROS images are top-left, so copy
        // the rows back to front.
        //
        // A fresh array every frame, deliberately. ROSConnection.Publish only
        // QUEUES the message; a sender thread serialises it later, holding
        // this array by reference. Reusing one buffer would let the next
        // frame's flip overwrite a frame still waiting to go out, and the tear
        // would show up as corrupted MJPEG with nothing logged anywhere.
        //
        // GetRawTextureData<byte>() is a view rather than a copy, so this is
        // one allocation per published frame instead of two.
        NativeArray<byte> raw = tex.GetRawTextureData<byte>();
        byte[] flipped = new byte[stride * tex.height];
        for (int y = 0; y < tex.height; y++)
        {
            NativeArray<byte>.Copy(raw, y * stride, flipped, (tex.height - 1 - y) * stride, stride);
        }

        double t = Time.timeAsDouble;
        var msg = new ImageMsg
        {
            header = new RosMessageTypes.Std.HeaderMsg
            {
                frame_id = frameId,
                stamp = new RosMessageTypes.BuiltinInterfaces.TimeMsg
                {
                    sec = (int)t,
                    nanosec = (uint)((t - System.Math.Floor(t)) * 1e9)
                }
            },
            height = (uint)tex.height,
            width = (uint)tex.width,
            encoding = "rgb8",
            step = (uint)stride,
            data = flipped
        };

        ros.Publish(topic, msg);
    }
}
