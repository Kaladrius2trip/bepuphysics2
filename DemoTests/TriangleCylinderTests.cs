using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.CollisionDetection.CollisionTasks;
using BepuUtilities;
using Xunit;

namespace DemoTests;

public class TriangleCylinderTests
{
    static float Range(Random random, float min, float max) => min + (max - min) * random.NextSingle();

    static Vector3 RandomVector(Random random, float extent) => new(Range(random, -extent, extent), Range(random, -extent, extent), Range(random, -extent, extent));

    static QuaternionWide Wide(Quaternion q)
    {
        QuaternionWide.Broadcast(q, out var wide);
        return wide;
    }

    static Vector3 First(in Vector3Wide v) => new(v.X[0], v.Y[0], v.Z[0]);

    /// <summary>
    /// A contact on the triangle belongs to the point on the cylinder that is reached along the normal.
    /// </summary>
    [Fact]
    public static void TriangleCylinderContactsProjectOntoCylinder()
    {
        var random = new Random(5);
        int tests = 0, failures = 0;
        float worst = 0;
        const float radius = 0.5f, halfLength = 0.5f;
        for (int i = 0; i < 100000; ++i)
        {
            var triangle = new Triangle(RandomVector(random, 1), RandomVector(random, 1), RandomVector(random, 1));
            TriangleWide triangleWide = default;
            triangleWide.Broadcast(triangle);
            CylinderWide cylinderWide = default;
            cylinderWide.Broadcast(new Cylinder(radius, 2 * halfLength));
            var margin = new Vector<float>(0.1f);
            var offset = RandomVector(random, 1);
            var offsetB = Vector3Wide.Broadcast(offset);
            var orientation = Wide(Quaternion.Identity);
            TriangleCylinderTester.Test(ref triangleWide, ref cylinderWide, ref margin, ref offsetB, ref orientation, ref orientation, Vector<float>.Count, out var manifold);
            var normal = First(manifold.Normal);
            for (int j = 0; j < 4; ++j)
            {
                if (Unsafe.Add(ref manifold.Contact0Exists, j)[0] >= 0)
                    continue;
                //Contacts that come from the interior of the cap have these ids.
                var featureId = Unsafe.Add(ref manifold.FeatureId0, j)[0] & ~MeshReduction.FaceCollisionFlag;
                if (featureId < 8)
                    continue;
                ++tests;
                var onCylinder = First(Unsafe.Add(ref manifold.OffsetA0, j)) + normal * Unsafe.Add(ref manifold.Depth0, j)[0] - offset;
                var error = MathF.Max(new Vector2(onCylinder.X, onCylinder.Z).Length() - radius, MathF.Abs(MathF.Abs(onCylinder.Y) - halfLength));
                worst = MathF.Max(worst, error);
                if (error > 1e-3f)
                    ++failures;
            }
        }
        Assert.True(tests > 1000);
        Assert.True(failures == 0, $"{failures} of {tests} are off the cylinder, by up to {worst}.");
    }
}
