using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

namespace SynthCapture
{
    /// <summary>
    /// Records one camera as a frame sequence for the X2 replay pipeline: every
    /// frame's colour image (JPEG), its YOLO label file, one boxes.csv row per
    /// visible object and one frames.csv row with the rover and camera pose.
    ///
    /// It does nothing on its own. TrajectoryRecording creates it, calls Begin,
    /// then CaptureFrame once per rendered frame (after the frame is complete)
    /// while the game clock is locked to 1/fps, so frame i is always at t = i/fps.
    ///
    /// Layout under the trajectory folder:
    ///   unity/rgb/000000.jpg  unity/labels/000000.txt  unity/boxes.csv  unity/frames.csv
    /// </summary>
    public class SequenceRecorder
    {
        public int FrameCount { get; private set; }
        public int BoxCount { get; private set; }
        public string StopReason { get; private set; }
        public IReadOnlyList<string> ClassNames => _labeler.ClassNames;

        readonly Camera _cam;
        readonly Transform _rover;
        readonly int _w, _h, _quality;
        readonly float _fps, _minFreeGB;
        readonly InstanceLabeler _labeler;
        readonly RenderTexture _rgbRT;
        readonly Texture2D _rgbTex;
        readonly string _rgbDir, _labelDir;
        readonly StreamWriter _boxes, _frames;
        readonly CultureInfo _ci = CultureInfo.InvariantCulture;

        public SequenceRecorder(string unityDir, Camera cam, Transform rover, int width, int height,
                                float fps, int jpegQuality, float minFreeGB, InstanceLabeler labeler)
        {
            _cam = cam; _rover = rover; _w = width; _h = height; _fps = fps;
            _quality = Mathf.Clamp(jpegQuality, 50, 100); _minFreeGB = minFreeGB; _labeler = labeler;

            _rgbDir = Path.Combine(unityDir, "rgb");
            _labelDir = Path.Combine(unityDir, "labels");
            Directory.CreateDirectory(_rgbDir);
            Directory.CreateDirectory(_labelDir);

            _rgbRT = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB)
                { antiAliasing = 1 };
            _rgbRT.Create();
            _rgbTex = new Texture2D(width, height, TextureFormat.RGB24, false, false);

            _boxes = new StreamWriter(Path.Combine(unityDir, "boxes.csv"), false, new UTF8Encoding(false));
            _boxes.WriteLine("frame,image,class_id,class,instance,x_min,y_min,x_max,y_max,cx,cy,w,h,visible_px");
            _frames = new StreamWriter(Path.Combine(unityDir, "frames.csv"), false, new UTF8Encoding(false));
            _frames.WriteLine("frame,t,image,n_boxes," +
                              "rover_x,rover_y,rover_z,rover_qx,rover_qy,rover_qz,rover_qw," +
                              "cam_x,cam_y,cam_z,cam_qx,cam_qy,cam_qz,cam_qw");
            _boxes.Flush();
            _frames.Flush();
        }

        /// <summary>
        /// Captures the current frame. Returns false, with StopReason set, when the
        /// disk floor is reached; nothing more is written after that.
        /// </summary>
        public bool CaptureFrame()
        {
            if (StopReason != null) return false;

            // The free-space check is cheap but not free; once a second is plenty.
            if (FrameCount % Mathf.Max(1, Mathf.RoundToInt(_fps)) == 0)
            {
                double free = DiskGuard.FreeGB(_rgbDir, "SequenceRecorder");
                if (free < _minFreeGB)
                {
                    StopReason = $"disk floor: {free:F2} GB free, below {_minFreeGB} GB";
                    return false;
                }
            }

            int i = FrameCount;
            string image = $"{i:D6}.jpg";

            InstanceLabeler.RenderColour(_cam, _rgbRT, _rgbTex);
            List<LabelBox> boxes = _labeler.Label(_cam, _w, _h);

            File.WriteAllBytes(Path.Combine(_rgbDir, image), _rgbTex.EncodeToJPG(_quality));

            var yolo = new StringBuilder();
            foreach (var b in boxes)
            {
                yolo.AppendLine(InstanceLabeler.ToYolo(b, _w, _h));
                _boxes.WriteLine(string.Format(_ci,
                    "{0},{1},{2},{3},{4},{5},{6},{7},{8},{9:F6},{10:F6},{11:F6},{12:F6},{13}",
                    i, image, b.classId, b.className, Csv(b.instance), b.xMin, b.yMin, b.xMax, b.yMax,
                    (b.xMin + b.xMax) * 0.5f / _w, (b.yMin + b.yMax) * 0.5f / _h,
                    b.Width / (float)_w, b.Height / (float)_h, b.visiblePixels));
            }
            File.WriteAllText(Path.Combine(_labelDir, $"{i:D6}.txt"), yolo.ToString());

            Vector3 rp = _rover.position; Quaternion rq = _rover.rotation;
            Vector3 cp = _cam.transform.position; Quaternion cq = _cam.transform.rotation;
            _frames.WriteLine(string.Format(_ci,
                "{0},{1:F4},{2},{3},{4:F4},{5:F4},{6:F4},{7:F5},{8:F5},{9:F5},{10:F5}," +
                "{11:F4},{12:F4},{13:F4},{14:F5},{15:F5},{16:F5},{17:F5}",
                i, i / _fps, image, boxes.Count,
                rp.x, rp.y, rp.z, rq.x, rq.y, rq.z, rq.w,
                cp.x, cp.y, cp.z, cq.x, cq.y, cq.z, cq.w));

            FrameCount++;
            BoxCount += boxes.Count;
            if (FrameCount % 48 == 0) { _boxes.Flush(); _frames.Flush(); }
            return true;
        }

        /// <summary>Pinhole intrinsics of the recorded images (Unity's FOV is vertical).</summary>
        public void Intrinsics(out double fx, out double fy, out double cx, out double cy)
        {
            fy = (_h / 2.0) / System.Math.Tan(_cam.fieldOfView * Mathf.Deg2Rad / 2.0);
            fx = fy;
            cx = _w / 2.0;
            cy = _h / 2.0;
        }

        public void Close()
        {
            _boxes?.Dispose();
            _frames?.Dispose();
            if (_rgbRT != null) _rgbRT.Release();
        }

        static string Csv(string s) => s.Contains(",") || s.Contains("\"") ? "\"" + s.Replace("\"", "\"\"") + "\"" : s;
    }
}
