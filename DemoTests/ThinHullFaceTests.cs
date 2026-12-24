using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuUtilities;
using BepuUtilities.Memory;
using System;
using System.Numerics;
using Xunit;

namespace DemoTests;

public static class ThinHullFaceTests
{
    static Vector3 FindSupport(in ConvexHull hull, Vector3 direction)
    {
        var best = float.MinValue;
        Vector3 support = default;
        for (int i = 0; i < hull.Points.Length * Vector<float>.Count; ++i)
        {
            hull.GetPoint(i, out var point);
            var dot = Vector3.Dot(point, direction);
            if (dot > best)
            {
                best = dot;
                support = point;
            }
        }
        return support;
    }

    /// <summary>
    /// Extremely thin hulls can lack faces, so that no face looks towards the contact normal. The unused slots of the last bundle of
    /// bounding planes must not be chosen then, because callers read the vertices of the chosen face.
    /// </summary>
    [Fact]
    public static void ChosenFaceExists()
    {
        var pool = new BufferPool();
        var random = new Random(3);
        Helpers.FillVectorWithLaneIndices(out var laneIndices);
        int invalidCount = 0;
        for (int hullIndex = 0; hullIndex < 1000; ++hullIndex)
        {
            var points = new Vector3[random.Next(5, 40)];
            for (int i = 0; i < points.Length; ++i)
                points[i] = new Vector3(random.NextSingle() * 2 - 1, (random.NextSingle() * 2 - 1) * 1e-3f, random.NextSingle() * 2 - 1);
            if (!ConvexHullHelper.CreateShape(points, pool, out _, out var hull))
                continue;
            for (int i = 0; i < 100; ++i)
            {
                var normal = Vector3.Normalize(new Vector3(random.NextSingle() - 0.5f, (random.NextSingle() - 0.5f) * 0.01f, random.NextSingle() - 0.5f));
                var support = FindSupport(hull, normal);
                Vector3Wide.Broadcast(normal, out var wideNormal);
                Vector3Wide.Broadcast(support, out var wideSupport);
                var epsilon = new Vector<float>(1e-3f);
                ConvexHullTestHelper.PickRepresentativeFace(ref hull, 0, ref wideNormal, wideSupport, laneIndices, ref epsilon, out _, out _, out var faceIndex);
                if (faceIndex < 0 || faceIndex >= hull.FaceToVertexIndicesStart.Length)
                    ++invalidCount;
            }
            hull.Dispose(pool);
        }
        pool.Clear();
        Assert.Equal(0, invalidCount);
    }
}
