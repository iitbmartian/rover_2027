using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;
using System;
// using Random=System.Random;
using RosMessageTypes.BuiltinInterfaces;

// using System.Numerics;

/// <summary>
///
/// </summary>
public class IMU : MonoBehaviour
{
    ROSConnection ros;
    public string topicName = "/imu/data";


    public ArticulationBody BaseLink;

    public float publishMessageFrequency = 0.01f;
    private static System.Random rand = new System.Random();

    private double[] orientation_covariance; //  Row major about x, y, z
    private double[] angular_velocity_covariance; //  Row major about x, y, z axes


    private double[] linear_acceleration_covariance;
    // Used to determine how much time has elapsed since the last message was published
    private float timeElapsed;
    private Vector3 prev_lin_velo=new Vector3(0.0f,0.0f,0.0f);

    void Start()
    {
        // start the ROS connection
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ImuMsg>(topicName);
        ros.RegisterPublisher<TFMessageMsg>("/tf");
        Time.fixedDeltaTime=0.01f;
        prev_lin_velo = BaseLink.linearVelocity;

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
    void PublishTF(Vector3 position, Quaternion orientation, TimeMsg stamp)
    {
        HeaderMsg tfHeader = new HeaderMsg();
        tfHeader.stamp = stamp;
        tfHeader.frame_id = "odom";

        TransformStampedMsg tfStamped = new TransformStampedMsg();
        tfStamped.header = tfHeader;
        tfStamped.child_frame_id = "base_link";

        tfStamped.transform = new TransformMsg();
        tfStamped.transform.translation = new Vector3Msg(position.x, position.y, position.z);
        tfStamped.transform.rotation = new QuaternionMsg(
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w
        );

        TFMessageMsg tfMsg = new TFMessageMsg();
        tfMsg.transforms = new TransformStampedMsg[] { tfStamped };

        ros.Publish("/tf", tfMsg);
    }


    private void FixedUpdate()
    {
        timeElapsed += Time.deltaTime;

        if (timeElapsed > publishMessageFrequency)
        {


            Vector3 ang_velo=BaseLink.angularVelocity;
            Vector3 lin_velo=BaseLink.linearVelocity;
            float accnx,accny,accnz;
            accnx=(lin_velo.x-prev_lin_velo.x)/timeElapsed;
            accny=(lin_velo.y-prev_lin_velo.y)/timeElapsed;
            accnz=(lin_velo.z-prev_lin_velo.z)/timeElapsed;
            prev_lin_velo=lin_velo;
            // so all these are in the world frame so i want to convert it in the baseLInk  frame (not imu as its almost near, so will do approximation)
            Vector3 ang_velo_base_link=BaseLink.transform.InverseTransformDirection(ang_velo);
            Vector3 accn_base_link=BaseLink.transform.InverseTransformDirection(new Vector3(accnx,accny,accnz));
            Quaternion quat=BaseLink.transform.rotation;

            Vector3 gravity=BaseLink.transform.InverseTransformDirection(Physics.gravity);
            Vector3 accn_base_final=accn_base_link-gravity;

            // float currentTime = Time.time;
            // int sec = (int)currentTime;
            // uint nanosec = (uint)((currentTime - sec) * 1e9);
            TimeSpan unixTime = DateTime.UtcNow - new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc);
            int sec = (int)unixTime.TotalSeconds;
            uint nanosec = (uint)((unixTime.TotalSeconds - sec) * 1e9);

            ImuMsg ImuData=new ImuMsg();
            ImuData.header = new HeaderMsg();
            ImuData.orientation = new QuaternionMsg();
            ImuData.angular_velocity = new Vector3Msg();
            ImuData.linear_acceleration = new Vector3Msg();
            // float noise=

            ImuData.header.frame_id="base_link";
            ImuData.header.stamp=new TimeMsg(sec,nanosec);
            // ImuData.header.stamp = new RosMessageTypes.BuiltinInterfaces.TimeMsg(sec, nanosec);
            double noiseax=GenerateGaussianNoise(0.0f,0.05f);
            double noiseay=GenerateGaussianNoise(0.0f,0.05f);
            double noiseyaw=GenerateGaussianNoise(0.0f,0.01f);

            ImuData.orientation=new QuaternionMsg(quat.x,quat.y,quat.z,quat.w);
            // ImuData.angular_velocity.x=ang_velo.x;
            // ImuData.angular_velocity.y=ang_velo.y;
            // ImuData.angular_velocity.z=ang_velo.z;
            // ImuData.linear_acceleration=new Vector3Msg(accn_base_final.x,accn_base_final.y,accn_base_final.z);
            ImuData.linear_acceleration = new Vector3Msg(
                                accn_base_final.z+noiseax,
                                -accn_base_final.x+noiseay,
                                accn_base_final.y
                            );
            Debug.Log((accn_base_final.z,-accn_base_final.x,accn_base_final.y));
            // ImuData.angular_velocity=new Vector3Msg(ang_velo_base_link.x,ang_velo_base_link.y,ang_velo_base_link.z);
            ImuData.angular_velocity = new Vector3Msg(
                                ang_velo_base_link.z,
                                -ang_velo_base_link.x,
                                ang_velo_base_link.y+noiseyaw
                            );

            orientation_covariance = new double[9] { -1, 0, 0,
                                                    0, -1, 0,
                                                     0, 0, -1 };
            angular_velocity_covariance = new double[9] { 0.0001, 0, 0,
                                                         0, 0.0001, 0,
                                                          0, 0, 0.0001 };
            linear_acceleration_covariance = new double[9] { 0.0025, 0, 0,
                                                             0, 0.01, 0,
                                                             0, 0, 0.0025 };

            ImuData.orientation_covariance = orientation_covariance;
            ImuData.angular_velocity_covariance = angular_velocity_covariance;
            ImuData.linear_acceleration_covariance = linear_acceleration_covariance;


            // Finally send the message to server_endpoint.py running in ROS
            // ros.Publish(topicName, cubePos);
            ros.Publish(topicName,ImuData);

            timeElapsed = 0;
        }
    }
}
