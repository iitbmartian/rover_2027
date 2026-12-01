using System.Collections.Generic;
using UnityEngine;

namespace SynthCapture
{
    /// <summary>Ray-casts onto the ground while ignoring the rover and labelled objects.</summary>
    public static class Ground
    {
        public static bool Find(Vector3 xz, ICollection<Transform> ignoreRoots, out RaycastHit ground)
        {
            var origin = new Vector3(xz.x, xz.y + 200f, xz.z);
            var hits = Physics.RaycastAll(origin, Vector3.down, 400f, ~0, QueryTriggerInteraction.Ignore);
            System.Array.Sort(hits, (a, b) => a.distance.CompareTo(b.distance));
            foreach (var h in hits)
            {
                bool ignored = false;
                foreach (var root in ignoreRoots)
                    if (root != null && h.collider.transform.IsChildOf(root)) { ignored = true; break; }
                if (!ignored) { ground = h; return true; }
            }
            ground = default;
            return false;
        }
    }

    /// <summary>
    /// Drives the rover through seeded waypoints in Ackermann mode, slowly and with
    /// gentle turns, so the camera sees the scattered objects from many angles.
    ///
    /// The route is planned first (PlanRoute) so ObjectScatter can place objects
    /// beside it. Driving goes through RoverDriveController.SetCommand, the same
    /// command interface a ROS bridge would use.
    /// </summary>
    public class TrajectoryDriver
    {
        public IReadOnlyList<Vector3> Route => _route;
        public int WaypointIndex { get; private set; }

        readonly RoverDriveController _rc;
        readonly Transform _chassis;
        readonly List<Vector3> _route = new List<Vector3>();
        readonly float _speed, _maxYaw;

        public TrajectoryDriver(RoverDriveController rc, float speed, float maxYawRate)
        {
            _rc = rc;
            _chassis = rc.chassis != null ? rc.chassis.transform : rc.transform;
            _speed = speed;
            _maxYaw = maxYawRate;
        }

        Vector3 Forward()
        {
            Vector3 f = _chassis.TransformDirection(_rc.roverForward);
            f.y = 0f;
            return f.sqrMagnitude > 1e-6f ? f.normalized : Vector3.forward;
        }

        /// <summary>
        /// A random walk from the rover's position: legs of minLeg..maxLeg metres,
        /// each turning at most maxTurn degrees, steered back towards the start
        /// when it strays beyond radius.
        ///
        /// Terrain-aware: every leg is sampled every 0.5 m and rejected if the ground
        /// there is steeper than maxSlopeDeg, or more than maxRise above or below the
        /// start. The valley walls in mars_1 tipped the rover over on every 60 s route
        /// before this check existed. A rejected leg is retried with a new random turn
        /// (still from the seeded generator, so routes stay reproducible); if no leg
        /// works the walk turns round, and after repeated failures the route simply
        /// ends shorter.
        /// </summary>
        public void PlanRoute(System.Random rng, float lengthMetres, float radius,
                              ICollection<Transform> ignore, float minLeg = 4f, float maxLeg = 7f,
                              float maxTurn = 55f, float maxSlopeDeg = 10f, float maxRise = 1f)
        {
            _route.Clear();
            RejectedLegs = 0;
            Vector3 start = _chassis.position;
            float startY = Ground.Find(start, ignore, out RaycastHit h0) ? h0.point.y : start.y;
            Vector3 p = start;
            Vector3 dir = Forward();
            float travelled = 0f;
            int stuck = 0;

            while (travelled < lengthMetres && stuck < 6)
            {
                bool found = false;
                for (int attempt = 0; attempt < 16 && !found; attempt++)
                {
                    float leg = Mathf.Lerp(minLeg, maxLeg, (float)rng.NextDouble());
                    // Widen the search as attempts fail, so a dead end can still turn.
                    float spread = maxTurn * (1f + attempt / 4f);
                    float turn = Mathf.Lerp(-spread, spread, (float)rng.NextDouble());
                    Vector3 d = Quaternion.AngleAxis(turn, Vector3.up) * dir;

                    Vector3 toStart = start - p; toStart.y = 0f;
                    if (toStart.magnitude > radius)              // too far out: bend back home
                        d = Vector3.Slerp(d, toStart.normalized, 0.6f).normalized;

                    if (!LegIsDriveable(p, d, leg, startY, ignore, maxSlopeDeg, maxRise, out Vector3 q))
                    {
                        RejectedLegs++;
                        continue;
                    }
                    _route.Add(q);
                    travelled += leg;
                    dir = d;
                    p = q;
                    found = true;
                }
                if (found) stuck = 0;
                else { stuck++; dir = -dir; }
            }
            WaypointIndex = 0;
        }

        /// <summary>Legs rejected for slope or height while planning (for meta.json).</summary>
        public int RejectedLegs { get; private set; }

        static bool LegIsDriveable(Vector3 from, Vector3 dir, float length, float startY,
                                   ICollection<Transform> ignore, float maxSlopeDeg, float maxRise,
                                   out Vector3 end)
        {
            end = default;
            const float step = 0.5f;
            float minNormalY = Mathf.Cos(maxSlopeDeg * Mathf.Deg2Rad);
            float maxStepRise = step * Mathf.Tan(maxSlopeDeg * Mathf.Deg2Rad) * 1.5f;
            float prevY = float.NaN;
            for (float s = step; s <= length + 1e-3f; s += step)
            {
                if (!Ground.Find(from + dir * Mathf.Min(s, length), ignore, out RaycastHit hit)) return false;
                if (hit.normal.y < minNormalY) return false;                 // too steep here
                if (Mathf.Abs(hit.point.y - startY) > maxRise) return false; // climbing out of the valley
                if (!float.IsNaN(prevY) && Mathf.Abs(hit.point.y - prevY) > maxStepRise) return false; // a ledge
                prevY = hit.point.y;
                end = hit.point;
            }
            return true;
        }

        /// <summary>One control step: steer at the current waypoint. False once the route is done.</summary>
        public bool Step(float arriveRadius = 1.2f)
        {
            if (WaypointIndex >= _route.Count) { _rc.SetCommand(0f, 0f, 0f); return false; }

            Vector3 pos = _chassis.position;
            Vector3 to = _route[WaypointIndex] - pos; to.y = 0f;
            if (to.magnitude < arriveRadius)
            {
                WaypointIndex++;
                return Step(arriveRadius);
            }

            Vector3 fwd = Forward();
            // Signed heading error, positive = target to the left. Unity is left-handed,
            // so the cross product's y is negative for a counter-clockwise turn.
            float err = Vector3.SignedAngle(fwd, to.normalized, Vector3.up) * -Mathf.Deg2Rad;

            float wz = Mathf.Clamp(1.2f * err, -_maxYaw, _maxYaw);
            // Slow down for sharp corrections so the arc stays inside the turning circle.
            float vx = _speed * Mathf.Clamp(Mathf.Cos(err), 0.35f, 1f);
            _rc.SetCommand(vx, 0f, wz);
            return true;
        }

        public void Stop() => _rc.SetCommand(0f, 0f, 0f);
    }
}
