using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities.Memory;
using Xunit;

namespace DemoTests;

public class ConvexHullHelperTests
{
    static float Range(Random random, float min, float max) => min + (max - min) * random.NextSingle();

    static Vector3 RandomVector(Random random, float extent) => new(Range(random, -extent, extent), Range(random, -extent, extent), Range(random, -extent, extent));

    /// <summary>
    /// The points are close to two parallel planes, but a bit off, so faces are merged while the hull is built. The hull used to stop after the first plane.
    /// </summary>
    [Fact]
    public static void HullsWithMergedFacesHaveVolume()
    {
        var pool = new BufferPool();
        int failures = 0;
        const int count = 5000;
        for (int seed = 0; seed < count; ++seed)
        {
            var random = new Random(seed);
            var points = new Vector3[random.Next(12, 64)];
            for (int i = 0; i < points.Length; ++i)
                points[i] = new Vector3(i % 2 == 0 ? -1 : 1, Range(random, -1, 1), Range(random, -1, 1)) + RandomVector(random, 1e-4f);
            ConvexHullHelper.ComputeHull(points, pool, out var hull);
            if (hull.FaceStartIndices.Length < 4)
                ++failures;
            hull.Dispose(pool);
        }
        Assert.True(failures == 0, $"{failures} of {count} hulls have no volume.");
        pool.Clear();
    }

    /// <summary>
    /// These sets have slivers, so the same face is found twice with different normals. That must not end the search.
    /// </summary>
    [Theory]
    [InlineData(61051)]
    [InlineData(347109)]
    [InlineData(430258)]
    public static void HullsWithSliversHaveVolume(int seed)
    {
        var pool = new BufferPool();
        var random = new Random(seed);
        var points = new Vector3[random.Next(5, 16)];
        for (int i = 0; i < points.Length; ++i)
            points[i] = i switch
            {
                0 => new Vector3(1),
                1 => new Vector3(1.1f, 1, 1),
                2 => new Vector3(1, 1.1f, 1),
                3 => new Vector3(1, 1, 1.1f),
                _ => 2 * new Vector3(random.NextSingle(), random.NextSingle(), random.NextSingle())
            };
        ConvexHullHelper.ComputeHull(points, pool, out var hull);
        Assert.True(hull.FaceStartIndices.Length >= 4);
        hull.Dispose(pool);
        pool.Clear();
    }

    /// <summary>
    /// Faces are merged while these hulls are built. An enlarged face used to stay next to the smaller ones that it covers, and edges that lost a face were not tested again.
    /// Every edge must end up between two faces.
    /// </summary>
    [Theory]
    [InlineData(false, 208)]
    [InlineData(false, 10669)]
    [InlineData(false, 10717)]
    [InlineData(true, 104)]
    [InlineData(true, 10046)]
    [InlineData(true, 10917)]
    public static void HullsWithMergedFacesAreClosed(bool isThin, int seed)
    {
        var pool = new BufferPool();
        var random = new Random(seed);
        var points = new Vector3[random.Next(6, 13)];
        for (int i = 0; i < points.Length; ++i)
            points[i] = isThin ? new Vector3(Range(random, -1, 1), Range(random, -1e-3f, 1e-3f), Range(random, -1, 1)) :
                new Vector3(i % 2 == 0 ? -1 : 1, Range(random, -1, 1), Range(random, -1, 1)) + RandomVector(random, 1e-4f);
        ConvexHullHelper.ComputeHull(points, pool, out var hull);
        var faceCounts = new Dictionary<(int, int), int>();
        for (int i = 0; i < hull.FaceStartIndices.Length; ++i)
        {
            hull.GetFace(i, out var face);
            for (int j = 0; j < face.VertexCount; ++j)
            {
                int a = face[j], b = face[(j + 1) % face.VertexCount];
                var edge = (Math.Min(a, b), Math.Max(a, b));
                faceCounts[edge] = faceCounts.GetValueOrDefault(edge) + 1;
            }
        }
        Assert.All(faceCounts, edge => Assert.Equal(2, edge.Value));
        hull.Dispose(pool);
        pool.Clear();
    }

    [Fact]
    public static void HullsReturnTheirMemory()
    {
        var pool = new BufferPool();
        var random = new Random(5);
        var points = new Vector3[32];
        for (int i = 0; i < points.Length; ++i)
            points[i] = RandomVector(random, 1);
        ulong expected = 0;
        for (int i = 0; i < 10000; ++i)
        {
            ConvexHullHelper.ComputeHull(points, pool, out var hull);
            hull.Dispose(pool);
            if (i == 0)
                expected = pool.GetTotalAllocatedByteCount();
        }
        Assert.Equal(expected, pool.GetTotalAllocatedByteCount());
        pool.Clear();
    }

    /// <summary>
    /// Points on a coarse grid are often collinear or repeated. The corners must still end up on the hull.
    /// </summary>
    [Fact]
    public static void HullsContainAllPoints()
    {
        var pool = new BufferPool();
        for (int seed = 0; seed < 5000; ++seed)
        {
            var random = new Random(seed);
            var points = new Vector3[random.Next(20, 64)];
            for (int i = 0; i < points.Length; ++i)
                points[i] = new Vector3(random.Next(6), random.Next(6), random.Next(6)) * 0.5f;
            ConvexHullHelper.ComputeHull(points, pool, out var hull);
            for (int i = 0; i < hull.FaceStartIndices.Length; ++i)
            {
                hull.GetFace(i, out var face);
                Vector3 Corner(int index) => points[face[index]];
                var normal = Vector3.Zero;
                for (int j = 2; j < face.VertexCount; ++j)
                    normal += Vector3.Cross(Corner(j - 1) - Corner(0), Corner(j) - Corner(0));
                normal = Vector3.Normalize(normal);
                foreach (var point in points)
                {
                    var distance = Vector3.Dot(point - Corner(0), normal);
                    Assert.True(distance < 1e-3f, $"Set {seed}: {point} is {distance} outside of the hull.");
                }
            }
            hull.Dispose(pool);
        }
        pool.Clear();
    }
}
