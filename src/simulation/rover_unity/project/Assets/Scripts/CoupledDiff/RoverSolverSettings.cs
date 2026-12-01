using UnityEngine;

/// <summary>
/// Applies the physics tuning this rover needs, at runtime only.
///
/// Every assignment here resets on domain reload, so ProjectSettings/ is never
/// written and the rest of the project keeps its own configuration.
///
/// Switching the project to the Temporal Gauss-Seidel solver would help more
/// than any of this, but that is a global Project Settings change, so it is left
/// as a deliberate manual step under Project Settings > Physics > Solver Type.
/// </summary>
[DisallowMultipleComponent]
public class RoverSolverSettings : MonoBehaviour
{
    [Header("Global (runtime only, resets on domain reload)")]
    [Tooltip("Physics step in seconds. 0.005 is 200 Hz; the project default of 0.02 is " +
             "far too coarse for a closed-loop suspension.")]
    public float fixedTimestep = 0.005f;

    public int solverIterations = 30;
    public int solverVelocityIterations = 10;

    [Header("This articulation")]
    [Tooltip("The root ArticulationBody, normally base_link. Iteration counts set on the " +
             "root apply to the whole articulation.")]
    public ArticulationBody root;

    public int articulationIterations = 60;
    public int articulationVelocityIterations = 20;

    void Awake()
    {
        if (fixedTimestep > 0f) Time.fixedDeltaTime = fixedTimestep;

        Physics.defaultSolverIterations = solverIterations;
        Physics.defaultSolverVelocityIterations = solverVelocityIterations;

        if (root == null) root = GetComponentInChildren<ArticulationBody>();
        if (root != null)
        {
            root.solverIterations = articulationIterations;
            root.solverVelocityIterations = articulationVelocityIterations;
        }
    }
}
