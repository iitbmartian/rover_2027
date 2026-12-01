using UnityEngine;

namespace SynthCapture
{
    /// <summary>
    /// Marks a GameObject as a labelled instance for dataset capture.
    /// Every Renderer under this object (that does not have its own DatasetLabel)
    /// is treated as part of this instance, so put it on the root of the thing you
    /// want one bounding box for (e.g. the root of a hammer assembly, or the rover).
    /// </summary>
    [DisallowMultipleComponent]
    [AddComponentMenu("Synthetic Capture/Dataset Label")]
    public class DatasetLabel : MonoBehaviour
    {
        [Tooltip("YOLO class name for this object, e.g. hammer, rover, rock.")]
        public string className = "object";
    }
}
