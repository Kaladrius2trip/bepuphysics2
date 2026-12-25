using BepuPhysics.Collidables;
using BepuUtilities;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace BepuPhysics.CollisionDetection.CollisionTasks
{
    public static class ConvexHullTestHelper
    {
        /// <summary>
        /// Gets the distance from a point on the hull to the planes of faces, measured along the contact normal. That's how callers project contacts onto the chosen face.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> GetDistanceAlongNormal(in Vector<float> planeError, in Vector<float> faceDot, in Vector<float> planeEpsilon)
        {
            var error = Vector.Abs(planeError);
            //Errors below the epsilon are noise. Raising them to the epsilon makes the best aligned face win among all faces that touch the point.
            //It also keeps a face that is nearly perpendicular to the contact normal from winning just because its error happens to be zero,
            //for example the top face of two hulls that stand next to each other at the same height.
            //The minimum keeps a division by a tiny dot product from overflowing into the range of the faces below.
            var distance = Vector.Min(Vector.Max(error, planeEpsilon) / faceDot, new Vector<float>(float.MaxValue * 0.25f));
            //Contacts can't be projected onto faces that are perpendicular to the contact normal or face away from it, so they are worse than all others.
            //The dummy data beyond the actual face count has an error of float.MaxValue and must stay worse still:
            //extremely thin hulls can lack faces, so it's possible that no face looks along the contact normal.
            var unusable = Vector.Max(error, new Vector<float>(float.MaxValue * 0.5f));
            return Vector.ConditionalSelect(Vector.GreaterThan(faceDot, Vector<float>.Zero), distance, unusable);
        }

        //[MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void PickRepresentativeFace(ref ConvexHull hull, int slotIndex, ref Vector3Wide localNormal, in Vector3Wide closestOnHull, in Vector<int> slotOffsetIndices,
            ref Vector<float> boundingPlaneEpsilon, out Vector3 slotFaceNormal, out Vector3 slotLocalNormal, out int bestFaceIndex)
        {
            //Pick the representative face from the set of faces touching the best sampled support point.
            //The representative face is chosen based on:
            //1) the closest hull point is on the face's plane and 
            //2) of all faces touching the hull point, the face's normal is most aligned with the contact normal.
            //Both are covered by the distance from the closest hull point to the face's plane along the contact normal: the face with the smallest one is chosen.
            Vector3Wide.ReadSlot(ref localNormal, slotIndex, out slotLocalNormal);
            Vector3Wide.Broadcast(slotLocalNormal, out var slotLocalNormalBundle);
            ref var boundingPlaneBundle = ref hull.BoundingPlanes[0];
            var slotBoundingPlaneEpsilonBundle = new Vector<float>(boundingPlaneEpsilon[slotIndex]);
            Vector3Wide.Rebroadcast(closestOnHull, slotIndex, out var slotClosestOnHull);
            Vector3Wide.Dot(boundingPlaneBundle.Normal, slotLocalNormalBundle, out var bestFaceDotBundle);
            Vector3Wide.Dot(boundingPlaneBundle.Normal, slotClosestOnHull, out var closestOnHullDot);
            var bestDistanceBundle = GetDistanceAlongNormal(closestOnHullDot - boundingPlaneBundle.Offset, bestFaceDotBundle, slotBoundingPlaneEpsilonBundle);
            var bestIndices = slotOffsetIndices;
            for (int i = 1; i < hull.BoundingPlanes.Length; ++i)
            {
                var slotIndices = new Vector<int>(i << BundleIndexing.VectorShift) + slotOffsetIndices;
                //Face normals point outward.
                //(Bundle slots beyond actual face count contain dummy data chosen to avoid being picked.)
                boundingPlaneBundle = ref hull.BoundingPlanes[i];
                Vector3Wide.Dot(boundingPlaneBundle.Normal, slotLocalNormalBundle, out var dot);
                Vector3Wide.Dot(boundingPlaneBundle.Normal, slotClosestOnHull, out closestOnHullDot);
                var distance = GetDistanceAlongNormal(closestOnHullDot - boundingPlaneBundle.Offset, dot, slotBoundingPlaneEpsilonBundle);
                //If distances are equal, the better aligned face wins. That also gives a valid result if no face looks along the contact normal.
                var useCandidate = Vector.BitwiseOr(
                    Vector.LessThan(distance, bestDistanceBundle),
                    Vector.BitwiseAnd(Vector.Equals(distance, bestDistanceBundle), Vector.GreaterThan(dot, bestFaceDotBundle)));
                bestFaceDotBundle = Vector.ConditionalSelect(useCandidate, dot, bestFaceDotBundle);
                bestDistanceBundle = Vector.ConditionalSelect(useCandidate, distance, bestDistanceBundle);
                bestIndices = Vector.ConditionalSelect(useCandidate, slotIndices, bestIndices);
            }
            var bestFaceDot = bestFaceDotBundle[0];
            var bestDistance = bestDistanceBundle[0];
            bestFaceIndex = bestIndices[0];
            for (int i = 1; i < Vector<float>.Count; ++i)
            {
                var dot = bestFaceDotBundle[i];
                var distance = bestDistanceBundle[i];
                if (distance < bestDistance || (distance == bestDistance && dot > bestFaceDot))
                {
                    bestFaceDot = dot;
                    bestDistance = distance;
                    bestFaceIndex = bestIndices[i];
                }
            }
            Debug.Assert(bestFaceIndex >= 0 && bestFaceIndex < hull.FaceToVertexIndicesStart.Length);
            BundleIndexing.GetBundleIndices(bestFaceIndex, out var faceBundleIndex, out var faceInnerIndex);
            Vector3Wide.ReadSlot(ref hull.BoundingPlanes[faceBundleIndex].Normal, faceInnerIndex, out slotFaceNormal);
        }

        /// <summary>
        /// Finds the lanes in which the shapes are close enough for contacts, but clipping against the representative face created none.
        /// </summary>
        /// <remarks>
        /// One face can't always stand in for the hull around the closest point. On thin hulls, the planes of several faces pass close to that point and the shapes can miss the chosen face.
        /// The closest point and the depth don't depend on the face, so they are a valid contact for these lanes.
        /// </remarks>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Vector<int> GetLanesMissingContacts(in Vector<int> anyContactExists, in Vector<int> inactiveLanes, in Vector<float> depth, in Vector<float> depthThreshold)
        {
            return Vector.AndNot(Vector.GreaterThanOrEqual(depth, depthThreshold), Vector.BitwiseOr(anyContactExists, inactiveLanes));
        }

        /// <summary>
        /// Puts a contact at the closest point into the first slot of all lanes that should have contacts, but have none within the depth threshold.
        /// </summary>
        public static void AddMissingContacts(in Vector3Wide localClosestPoint, in Vector<float> depth, in Vector<float> depthThreshold, in Vector<int> inactiveLanes,
            in Matrix3x3Wide hullOrientation, in Vector3Wide offsetB, ref Convex4ContactManifoldWide manifold)
        {
            //Contacts on the side of a cylinder exist even if they are too far away to matter, so check the depths too.
            var contact0Matters = Vector.BitwiseAnd(manifold.Contact0Exists, Vector.GreaterThanOrEqual(manifold.Depth0, depthThreshold));
            var contact1Matters = Vector.BitwiseAnd(manifold.Contact1Exists, Vector.GreaterThanOrEqual(manifold.Depth1, depthThreshold));
            var contact2Matters = Vector.BitwiseAnd(manifold.Contact2Exists, Vector.GreaterThanOrEqual(manifold.Depth2, depthThreshold));
            var contact3Matters = Vector.BitwiseAnd(manifold.Contact3Exists, Vector.GreaterThanOrEqual(manifold.Depth3, depthThreshold));
            var anyContactExists = Vector.BitwiseOr(Vector.BitwiseOr(contact0Matters, contact1Matters), Vector.BitwiseOr(contact2Matters, contact3Matters));
            var missing = GetLanesMissingContacts(anyContactExists, inactiveLanes, depth, depthThreshold);
            if (Vector.EqualsAll(missing, Vector<int>.Zero))
                return;
            Matrix3x3Wide.TransformWithoutOverlap(localClosestPoint, hullOrientation, out var offsetA);
            Vector3Wide.Add(offsetA, offsetB, out offsetA);
            Vector3Wide.ConditionalSelect(missing, offsetA, manifold.OffsetA0, out manifold.OffsetA0);
            manifold.Depth0 = Vector.ConditionalSelect(missing, depth, manifold.Depth0);
            manifold.FeatureId0 = Vector.ConditionalSelect(missing, Vector<int>.Zero, manifold.FeatureId0);
            manifold.Contact0Exists = Vector.BitwiseOr(manifold.Contact0Exists, missing);
            //Any other contact in these lanes is too far away to matter.
            manifold.Contact1Exists = Vector.AndNot(manifold.Contact1Exists, missing);
            manifold.Contact2Exists = Vector.AndNot(manifold.Contact2Exists, missing);
            manifold.Contact3Exists = Vector.AndNot(manifold.Contact3Exists, missing);
        }
    }
}
