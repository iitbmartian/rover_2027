// using UnityEngine;
// using Unity.Robotics.ROSTCPConnector;

// using System;
// // using Random=System.Random;
// using RosMessageTypes.BuiltinInterfaces;
// using RosMessageTypes.Rosgraph;

// public class Clock : MonoBehaviour
// {
//     ROSConnection ros;
//     public string topicName = "/clock";




//     public float publishMessageFrequency=0.005f;

//     private float timeElapsed;

//     void Start()
//     {
//         // start the ROS connection
//         ros = ROSConnection.GetOrCreateInstance();
//         ros.RegisterPublisher<ClockMsg>(topicName);
//         Time.fixedDeltaTime=0.01f;


//     }




//     private void FixedUpdate()
//     {
//         timeElapsed += Time.deltaTime;

//         if (timeElapsed >= publishMessageFrequency)
//         {

//             float publishTime=Time.time;
//             int sec=(int)publishTime;
//             uint nanosec=(uint)((publishTime-sec)*1e9);
//             ClockMsg clock=new ClockMsg();
//             clock.clock=new TimeMsg();
//             clock.clock.sec=sec;
//             clock.clock.nanosec=nanosec;



//             // Finally send the message to server_endpoint.py running in ROS
//             // ros.Publish(topicName, cubePos);
//             ros.Publish(topicName,clock);

//             timeElapsed = 0;
//         }
//     }
// }

using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Rosgraph;

public class ClockPublisher : MonoBehaviour
{
    [Header("Clock Configuration")]
    public float publishFrequency = 100f;

    private ROSConnection ros;
    private double lastPublishTime = 0;
    private float publishInterval;
    private string clockTopic = "/clock";

    public static TimeMsg LatestSimTime { get; private set; }

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ClockMsg>(clockTopic);

        publishInterval = 1.0f / publishFrequency;
    }

    void Update()
    {
        double currentTime = Time.timeAsDouble;
        if (currentTime - lastPublishTime >= publishInterval)
        {
            PublishClock();
            lastPublishTime = currentTime;
        }
    }

    void PublishClock()
    {
        var simTime = new TimeMsg
        {
            sec = (int)Time.time,
            nanosec = (uint)((Time.time - Mathf.Floor(Time.time)) * 1e9f)
        };

        var clockMsg = new ClockMsg
        {
            clock = simTime
        };

        LatestSimTime = simTime; // This makes it globally accessible
        ros.Publish(clockTopic, clockMsg);
    }
}
