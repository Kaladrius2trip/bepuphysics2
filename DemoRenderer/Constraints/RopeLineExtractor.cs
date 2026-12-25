using BepuUtilities.Collections;
using BepuPhysics;
using BepuPhysics.Constraints;
using System.Numerics;
using BepuUtilities;

namespace DemoRenderer.Constraints
{
    struct RopeLineExtractor : IConstraintLineExtractor<RopePrestepData>
    {
        public static int LinesPerConstraint => RopePoints.Capacity - 1;

        public static unsafe void ExtractLines(ref RopePrestepData prestepBundle, int setIndex, int* bodyIndices,
            Bodies bodies, ref Vector3 tint, ref QuickList<LineInstance> lines)
        {
            var packedColor = Helpers.PackColor(new Vector3(0.2f, 0.2f, 1f) * tint);
            var previous = default(Vector3);
            for (int i = 0; i < RopePoints.Capacity; ++i)
            {
                ref var point = ref prestepBundle.Points[i];
                var body = GatherScatter.GetFirst(ref point.Body);
                if (body < 0)
                {
                    //Unused points still need lines.
                    if (i > 0)
                        lines.AllocateUnsafely() = new LineInstance(new Vector3(float.MinValue), new Vector3(float.MinValue), 0, 0);
                    continue;
                }
                Vector3Wide.ReadFirst(point.LocalOffset, out var localOffset);
                RigidPose.Transform(localOffset, bodies.Sets[setIndex].DynamicsState[bodyIndices[body]].Motion.Pose, out var position);
                if (i > 0)
                    lines.AllocateUnsafely() = new LineInstance(previous, position, packedColor, 0);
                previous = position;
            }
        }
    }
}
