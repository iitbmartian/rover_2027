    using UnityEngine;
    using Unity.Robotics.ROSTCPConnector;
    using RosMessageTypes.Sensor;
    using RosMessageTypes.Geometry;
    using RosMessageTypes.Std;
    using RosMessageTypes.Nav;
    using RosMessageTypes.Tf2;
    using System;
    // using Random=System.Random;
    using RosMessageTypes.BuiltinInterfaces;

    // using System.Numerics;

    /// <summary>
    ///
    /// </summary>
    public class WheelEncoder : MonoBehaviour
    {
        ROSConnection ros;
        public string topicName = "/odom";


        public ArticulationBody BaseLink;
        [Header("wheel joints")]
        public ArticulationBody wheelfr;
        public ArticulationBody wheelfl;
        public ArticulationBody wheelbr;
        public ArticulationBody wheelbl;
        public float wheel_radius;
        public float track_width;

        public float publishMessageFrequency = 0.05f;
        private static System.Random rand = new System.Random();



        // Used to determine how much time has elapsed since the last message was published
        private float timeElapsed;
        private Vector3 prev_lin_velo=new Vector3(0.0f,0.0f,0.0f);
        private Vector3 position=new Vector3(0.0f,0.0f,0.0f);
        private float theta;

        void Start()
        {
            // start the ROS connection
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<OdometryMsg>(topicName);
            // prev_lin_velo = BaseLink.linearVelocity;
            position.x=BaseLink.transform.position.z;
            position.y=-BaseLink.transform.position.x;
            // theta=BaseLink.transform.eulerAngles.y*Mathf.Deg2Rad;
            // theta=0.0f;
            float unityYawDeg = BaseLink.transform.eulerAngles.y;
            theta = -unityYawDeg * Mathf.Deg2Rad;
            ros.RegisterPublisher<TFMessageMsg>("/tf");


        }
        public static double GenerateGaussianNoise(double mean, double stdDev)
        {
            // Random rand = new Random();
            // Two uniform random variables between 0 and 1
            double u1 = 1.0 - rand.NextDouble();
            double u2 = 1.0 - rand.NextDouble();

            // Box-Muller transform
            double randStdNormal = Math.Sqrt(-2.0 * Math.Log(u1)) *
                                Math.Sin(2.0 * Math.PI * u2);

            // Scale and shift to desired mean and standard deviation
            return mean + stdDev * randStdNormal;
        }
        void PublishTF(Vector3 position, QuaternionMsg orientation, TimeMsg stamp)
        {
            HeaderMsg tfHeader = new HeaderMsg();
            tfHeader.stamp = stamp;
            tfHeader.frame_id = "odom";

            TransformStampedMsg tfStamped = new TransformStampedMsg();
            tfStamped.header = tfHeader;
            tfStamped.child_frame_id = "base_link";

            tfStamped.transform = new TransformMsg();
            tfStamped.transform.translation = new Vector3Msg(position.x, position.y, position.z);
            tfStamped.transform.rotation = orientation;

            TFMessageMsg tfMsg = new TFMessageMsg();
            tfMsg.transforms = new TransformStampedMsg[] { tfStamped };

            ros.Publish("/tf", tfMsg);
        }

        private void FixedUpdate()
        {
            timeElapsed += Time.deltaTime;

            if (timeElapsed > publishMessageFrequency)
            {
                float dt=timeElapsed;

                OdometryMsg msg=new OdometryMsg();
                msg.header = new HeaderMsg();
                msg.pose = new PoseWithCovarianceMsg();
                msg.twist = new TwistWithCovarianceMsg();
                msg.pose.pose = new PoseMsg();
                msg.twist.twist = new TwistMsg();
                msg.pose.pose.position = new PointMsg();
                msg.pose.pose.orientation = new QuaternionMsg();
                msg.twist.twist.linear = new Vector3Msg();
                msg.twist.twist.angular = new Vector3Msg();



                float wfr=wheelfr.jointVelocity[0];   //its in rad/sec
                float lfr=wheel_radius*wfr;
                float wbl=wheelbl.jointVelocity[0];   //its in rad/sec
                float lbl=wheel_radius*wbl;
                float wbr=wheelbr.jointVelocity[0];   //its in rad/sec
                float lbr=wheel_radius*wbr;
                float wfl=wheelfl.jointVelocity[0];   //its in rad/sec
                float lfl=wheel_radius*wfl;

                float w_l_avg=(wfl+wbl)/2;
                float w_r_avg=(wfr+wbr)/2;
                float velo_lft=w_l_avg*wheel_radius;
                float velo_right=w_r_avg*wheel_radius;
                float fwd_velo=(velo_right+velo_lft)/2;
                // float fwd_velo=0.0f;
                float yaw=(-velo_right+velo_lft)/track_width;
                // float yaw=0.0f;
                if (Mathf.Abs(fwd_velo) < 0.01f) fwd_velo = 0f;
                if (Mathf.Abs(yaw) < 0.05f) yaw = 0f;
                position.x += fwd_velo * Mathf.Cos(theta) * dt;
                position.y += fwd_velo * Mathf.Sin(theta) * dt;
                theta += yaw *dt;
                double noisevx=GenerateGaussianNoise(0.0f,0.01f);
                double noiseyawr=GenerateGaussianNoise(0.0f,0.01f);


                // Debug.Log((wfl,wbl,wfr,wbr));
                // Debug.Log($"FL:{wheelfl.jointVelocity[0]:F3} FR:{wheelfr.jointVelocity[0]:F3} BL:{wheelbl.jointVelocity[0]:F3} BR:{wheelbr.jointVelocity[0]:F3}");


                msg.child_frame_id="base_link";

                msg.header.frame_id="odom";
                // float currentTime = Time.time;
                // int sec = (int)currentTime;
                // uint nanosec = (uint)((currentTime - sec) * 1e9);
                TimeSpan unixTime = DateTime.UtcNow - new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);
                int sec = (int)unixTime.TotalSeconds;
                uint nanosec = (uint)((unixTime.TotalSeconds - sec) * 1e9);
                msg.header.stamp=new TimeMsg(sec,nanosec);
                msg.twist.twist.linear=new Vector3Msg(-fwd_velo+noisevx,0,0);
                msg.twist.twist.angular=new Vector3Msg(0,0,yaw+noiseyawr);
                msg.pose.pose.position=new PointMsg(position.x,position.y,position.z);
                msg.twist.covariance=new double[36]
                {
                    0.001,0.0,0.0,0.0,0.0,0.0,
                0.0,0.001,0.0,0.0,0.0,0.0,
                0.0,0.0,0.001,0.0,0.0,0.0,
                0.0,0.0,0.0,0.001,0.0,0.0,
                0.0,0.0,0.0,0.0,0.001,0.0,
                0.0,0.0,0.0,0.0,0.0,0.001
                };
                msg.pose.covariance=new double[36]
                {
                    0.0025,0.0,0.0,0.0,0.0,0.0,
                0.0,0.0025,0.0,0.0,0.0,0.0,
                0.0,0.0,0.0025,0.0,0.0,0.0,
                0.0,0.0,0.0,0.0025,0.0,0.0,
                0.0,0.0,0.0,0.0,0.0025,0.0,
                0.0,0.0,0.0,0.0,0.0,0.0025
                };
                QuaternionMsg quat = new QuaternionMsg(
                    0,
                    0,
                    Mathf.Sin(theta / 2f),
                    Mathf.Cos(theta / 2f)
                );
                msg.pose.pose.orientation=quat;
                ros.Publish(topicName, msg);
                timeElapsed = 0f;
                // Quaternion odomQuat = Quaternion.Euler(0, 0, theta * Mathf.Rad2Deg);
                // PublishTF(position, quat, new TimeMsg(sec, nanosec));
                // Debug.Log($"v={fwd_velo}, yaw={yaw}");



            }
        }
    }
