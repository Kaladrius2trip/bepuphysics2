using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuUtilities;
using Xunit;

namespace DemoTests;

public class SphereTriangleTests
{
    static float Range(Random random, float min, float max) => min + (max - min) * random.NextSingle();

    static Vector3 RandomVector(Random random, float extent) => new(Range(random, -extent, extent), Range(random, -extent, extent), Range(random, -extent, extent));

    static Quaternion RandomOrientation(Random random) =>
        Quaternion.Normalize(new Quaternion(Range(random, -1, 1), Range(random, -1, 1), Range(random, -1, 1), Range(random, 0.01f, 1)));

    static QuaternionWide Wide(Quaternion q)
    {
        QuaternionWide.Broadcast(q, out var wide);
        return wide;
    }

    /// <summary>
    /// Rotating a pair as a whole must not change whether there is a contact.
    /// </summary>
    [Fact]
    public static void SphereTriangleContactsDoNotDependOnOrientation()
    {
        var random = new Random(5);
        int mismatches = 0, contacts = 0;
        for (int i = 0; i < 10000; ++i)
        {
            var triangle = new Triangle(RandomVector(random, 1), RandomVector(random, 1), RandomVector(random, 1));
            var normal = Vector3.Cross(triangle.C - triangle.A, triangle.B - triangle.A);
            if (normal.Length() < 0.1f)
                continue;
            normal = Vector3.Normalize(normal);
            //Stay away from the plane and from the edges, where rounding could decide.
            var center = (triangle.A + triangle.B + triangle.C) / 3;
            var side = random.Next(2) * 2 - 1;
            var sphereCenter = center + normal * (side * Range(random, 0.1f, 0.4f));
            var orientation = RandomOrientation(random);
            SphereWide sphereWide = default;
            sphereWide.Broadcast(new Sphere(0.5f));
            TriangleWide triangleWide = default;
            triangleWide.Broadcast(triangle);
            var margin = Vector<float>.Zero;
            var offsetB = Vector3Wide.Broadcast(QuaternionEx.Transform(-sphereCenter, orientation));
            var orientationB = Wide(orientation);
            SphereTriangleTester.Test(ref sphereWide, ref triangleWide, ref margin, ref offsetB, ref orientationB, Vector<float>.Count, out var manifold);
            var exists = manifold.ContactExists[0] < 0;
            if (exists != (side > 0))
                ++mismatches;
            contacts += exists ? 1 : 0;
        }
        Assert.True(contacts > 1000);
        Assert.Equal(0, mismatches);
    }
}
