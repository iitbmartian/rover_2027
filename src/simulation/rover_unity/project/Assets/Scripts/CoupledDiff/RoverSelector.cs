using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// Shows one of the two rovers of the scene at Play and keeps the other off. The choice, in order:
///
///   -rover old|v82            on Unity's command line
///   unity/rover_model         from ROS (rover_bringup mobility.launch.py rover_model:=old|v82)
///   defaultModel              when no ROS answers within waitWithoutRos seconds
///
/// -flatGround on the command line lifts the shown rover onto a flat deck far above the terrain,
/// for drive measurements that rocks and props do not disturb.
///
/// The choice holds for the whole Play. A ROS side that asks for the other rover later switches the
/// shown one off, so nothing drives with the wrong geometry: press Play again.
/// </summary>
[DefaultExecutionOrder(-1000)]
public class RoverSelector : MonoBehaviour
{
    public const string OldModel = "old", NewModel = "v82";

    public GameObject oldRover;
    public GameObject newRover;
    public string defaultModel = OldModel;
    public string topic = "/unity/rover_model";
    [Tooltip("s of wall time without a ROS connection before the default is shown.")]
    public float waitWithoutRos = 3f;

    public string model { get; private set; }

    ROSConnection ros;
    float started;
    bool hinted;

    void Awake()
    {
        oldRover.SetActive(false);
        newRover.SetActive(false);
        ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<StringMsg>(topic, OnModel);
        started = Time.realtimeSinceStartup;
        string asked = CommandLineOptions.Value("-rover");
        if (asked != null) Choose(asked, "the command line");
    }

    void Update()
    {
        if (model != null) return;
        float waited = Time.realtimeSinceStartup - started;
        if (waited > waitWithoutRos && (!ros.HasConnectionThread || ros.HasConnectionError))
            Choose(defaultModel, "the default, no ROS connection");
        else if (waited > 3f * waitWithoutRos && !hinted)
        {
            hinted = true;
            Debug.LogWarning($"[RoverSelector] ROS is connected but sent nothing on {topic}: " +
                             "is unity_adapter running?");
        }
    }

    void OnModel(StringMsg message)
    {
        if (model == null) Choose(message.data, topic);
        else if (message.data != model)
        {
            GameObject shown = Rover(model);
            if (!shown.activeSelf) return;
            Debug.LogError($"[RoverSelector] ROS asks for '{message.data}' but '{model}' is running: " +
                           "switched it off. Stop Play and press Play again.");
            shown.SetActive(false);
        }
    }

    /// <summary>Both rovers are still off here, so the ray meets the terrain only.</summary>
    static void LiftOntoDeck(GameObject rover)
    {
        const float deckTop = 300f;
        Vector3 at = rover.GetComponentInChildren<ArticulationBody>(true).transform.position;
        if (!Physics.Raycast(at + Vector3.up * 20f, Vector3.down, out RaycastHit ground, 200f)) return;
        GameObject deck = GameObject.CreatePrimitive(PrimitiveType.Cube);
        deck.name = "FlatGround";
        deck.transform.position = new Vector3(at.x, deckTop - 0.5f, at.z);
        deck.transform.localScale = new Vector3(80f, 1f, 80f);
        rover.transform.position += Vector3.up * (deckTop - ground.point.y + 0.02f);
        Debug.Log("[RoverSelector] flat ground");
    }

    GameObject Rover(string name) => name == NewModel ? newRover : oldRover;

    void Choose(string name, string source)
    {
        if (name != OldModel && name != NewModel)
        {
            Debug.LogError($"[RoverSelector] no rover '{name}' ({source}): use {OldModel} or {NewModel}");
            return;
        }
        model = name;
        if (CommandLineOptions.Has("-flatGround")) LiftOntoDeck(Rover(name));
        Rover(name).SetActive(true);
        // the bridge, the IMU and -noCameras look at the active objects only
        MobilityBridge.AttachToRovers();
        RoverImu.AttachToRovers();
        CommandLineOptions.TurnOffCameras();
        Debug.Log($"[RoverSelector] rover '{name}', from {source}");
    }
}
