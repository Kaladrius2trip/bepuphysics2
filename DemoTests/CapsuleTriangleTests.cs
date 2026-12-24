using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuUtilities;
using Xunit;

namespace DemoTests;

public class CapsuleTriangleTests
{
    static float Range(Random random, float min, float max) => min + (max - min) * random.NextSingle();

    static QuaternionWide Wide(Quaternion q)
    {
        QuaternionWide.Broadcast(q, out var wide);
        return wide;
    }

    static Vector3 First(in Vector3Wide v) => new(v.X[0], v.Y[0], v.Z[0]);

    /// <summary>
    /// The axis of the capsule lies on an edge of the triangle, so neither the offset nor the cross product between them gives a normal.
    /// </summary>
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public static void CapsuleOnTriangleEdgeHasContacts(int edge)
    {
        var random = new Random(5);
        int failures = 0;
        string example = null;
        for (int i = 0; i < 1000; ++i)
        {
            //Everything is axis aligned, so that the offset and the cross product are exactly zero.
            var length = Range(random, 1, 3);
            Vector3 start = default, end = new(0, length, 0), other = new(Range(random, 1, 3), 0, 0);
            var triangle = edge switch { 0 => new Triangle(start, end, other), 1 => new Triangle(other, start, end), _ => new Triangle(end, other, start) };
            const float radius = 0.25f;
            CapsuleWide capsuleWide = default;
            capsuleWide.Broadcast(new Capsule(radius, 0.5f));
            TriangleWide triangleWide = default;
            triangleWide.Broadcast(triangle);
            var margin = new Vector<float>(0.1f);
            var offsetB = Vector3Wide.Broadcast(new Vector3(0, -0.5f * length, 0));
            var orientation = Wide(Quaternion.Identity);
            CapsuleTriangleTester.Test(ref capsuleWide, ref triangleWide, ref margin, ref offsetB, ref orientation, ref orientation, Vector<float>.Count, out var manifold);
            var normal = First(manifold.Normal);
            if (manifold.Contact0Exists[0] >= 0 || !(MathF.Abs(normal.Length() - 1) < 1e-3f) || !(MathF.Abs(manifold.Depth0[0] - radius) < 1e-3f))
            {
                ++failures;
                example ??= $"exists {manifold.Contact0Exists[0]}, normal {normal}, depth {manifold.Depth0[0]}";
            }
        }
        Assert.True(failures == 0, $"{failures} of 1000 are wrong, first: {example}");
    }
}
