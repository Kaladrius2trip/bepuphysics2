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

    /// <summary>
    /// The face choice must not depend on how well the hull builder works, so this takes the faces that look along the contact normal away from an intact hull.
    /// The number of faces leaves unused slots in a bundle for all vector widths. The best aligned of the remaining faces must be chosen, whatever bundle it is in.
    /// </summary>
    [Theory]
    [InlineData(1, 2, 3)]
    [InlineData(-3, 2, 1)]
    [InlineData(-1, -2, -3)]
    [InlineData(3, 1, -2)]
    public static void ChosenFaceExistsWhenNoFaceLooksAlongNormal(float x, float y, float z)
    {
        var pool = new BufferPool();
        Helpers.FillVectorWithLaneIndices(out var laneIndices);
        const int sides = 32;
        var points = new Vector3[sides * 2];
        for (int i = 0; i < sides; ++i)
        {
            var (sin, cos) = MathF.SinCos(i * MathF.Tau / sides);
            points[2 * i] = new Vector3(cos, 1, sin);
            points[2 * i + 1] = new Vector3(cos, -1, sin);
        }
        Assert.True(ConvexHullHelper.CreateShape(points, pool, out _, out var hull));
        var normal = Vector3.Normalize(new Vector3(x, y, z));
        int faceCount = hull.FaceToVertexIndicesStart.Length;
        var bestDot = float.MinValue;
        for (int i = 0; i < faceCount; ++i)
        {
            BundleIndexing.GetBundleIndices(i, out var bundleIndex, out var innerIndex);
            Vector3Wide.ReadSlot(ref hull.BoundingPlanes[bundleIndex].Normal, innerIndex, out var faceNormal);
            if (Vector3.Dot(faceNormal, normal) > 0)
                Vector3Wide.WriteSlot(-faceNormal, innerIndex, ref hull.BoundingPlanes[bundleIndex].Normal);
            bestDot = MathF.Max(bestDot, -MathF.Abs(Vector3.Dot(faceNormal, normal)));
        }
        Vector3Wide.Broadcast(normal, out var wideNormal);
        Vector3Wide.Broadcast(FindSupport(hull, normal), out var wideSupport);
        var epsilon = new Vector<float>(1e-3f);
        ConvexHullTestHelper.PickRepresentativeFace(ref hull, 0, ref wideNormal, wideSupport, laneIndices, ref epsilon, out var chosenNormal, out _, out var faceIndex);
        Assert.InRange(faceIndex, 0, faceCount - 1);
        Assert.Equal(bestDot, Vector3.Dot(chosenNormal, normal), 5);
        hull.Dispose(pool);
        pool.Clear();
    }
}
