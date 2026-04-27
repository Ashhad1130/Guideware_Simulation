using System.Collections.Generic;
using UnityEngine;

namespace GuidewireSim
{
    /**
     * Represents a vessel as a polyline centerline with an (inner) radius defined at each point.
     * Collision queries operate by projecting to the closest point on the polyline and comparing radial distance to radius.
     */
    public class VesselCenterline : MonoBehaviour
    {
        [Tooltip("Ordered list of transforms that define the vessel centerline in world space.")]
        public List<Transform> points = new List<Transform>();

        [Tooltip("Inner radius (same count as points). If empty or mismatched, uses defaultRadius for all.")]
        public List<float> radii = new List<float>();

        [Tooltip("Fallback radius (in Unity units) used when no per-point radii provided.")]
        public float defaultRadius = 10f;

        /**
         * Finds the closest point to p on the polyline and returns the outward radial normal and radius at that point.
         * @return true if a valid segment is found; false if not enough points.
         */
        public bool FindClosest(Vector3 p, out Vector3 closestPoint, out Vector3 radialNormal, out float radiusAtPoint)
        {
            closestPoint = Vector3.zero;
            radialNormal = Vector3.forward;
            radiusAtPoint = defaultRadius;

            if (points == null || points.Count < 2)
            {
                return false;
            }

            float bestDistSqr = float.PositiveInfinity;
            int bestSeg = -1;
            float bestT = 0f;
            Vector3 bestClosest = Vector3.zero;

            for (int i = 0; i < points.Count - 1; i++)
            {
                Vector3 a = points[i].position;
                Vector3 b = points[i + 1].position;
                Vector3 ab = b - a;
                float abLenSqr = Mathf.Max(1e-12f, ab.sqrMagnitude);
                float t = Mathf.Clamp01(Vector3.Dot(p - a, ab) / abLenSqr);
                Vector3 s = a + t * ab;
                float d2 = (p - s).sqrMagnitude;
                if (d2 < bestDistSqr)
                {
                    bestDistSqr = d2;
                    bestSeg = i;
                    bestT = t;
                    bestClosest = s;
                }
            }

            if (bestSeg < 0)
            {
                return false;
            }

            closestPoint = bestClosest;
            Vector3 diff = p - closestPoint;
            if (diff.sqrMagnitude < 1e-12f)
            {
                // Fallback: choose any normal perpendicular to segment direction
                Vector3 a = points[bestSeg].position;
                Vector3 b = points[bestSeg + 1].position;
                Vector3 dir = (b - a).normalized;
                Vector3 up = Vector3.up;
                if (Mathf.Abs(Vector3.Dot(dir, up)) > 0.9f) up = Vector3.right;
                radialNormal = Vector3.Cross(dir, up).normalized;
            }
            else
            {
                radialNormal = diff.normalized;
            }

            float r0 = SampleRadius(bestSeg);
            float r1 = SampleRadius(bestSeg + 1);
            radiusAtPoint = Mathf.Lerp(r0, r1, bestT);
            return true;
        }

        private float SampleRadius(int pointIndex)
        {
            if (radii != null && radii.Count == points.Count)
            {
                if (pointIndex >= 0 && pointIndex < radii.Count)
                {
                    return Mathf.Max(0f, radii[pointIndex]);
                }
            }
            return Mathf.Max(0f, defaultRadius);
        }
    }
}

