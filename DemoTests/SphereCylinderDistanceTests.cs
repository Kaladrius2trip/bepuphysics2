using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection.SweepTasks;
using BepuUtilities;
using Xunit;

namespace DemoTests;

public class SphereCylinderDistanceTests
{
    static QuaternionWide Wide(Quaternion q)
    {
        QuaternionWide.Broadcast(q, out var wide);
        return wide;
    }

    [Fact]
    public static void SphereCylinderDistanceReportsPointOnSphere()
    {
        SphereWide sphere = default;
        sphere.Broadcast(new Sphere(0.5f));
        CylinderWide cylinder = default;
        cylinder.Broadcast(new Cylinder(1, 2));
        default(SphereCylinderDistanceTester).Test(sphere, cylinder, Vector3Wide.Broadcast(new Vector3(3, 0, 0)), Wide(Quaternion.Identity), Wide(Quaternion.Identity),
            Vector<int>.Zero, out _, out var distance, out var closestA, out var normal);
        Assert.Equal(1.5f, distance[0], 4);
        Assert.Equal(-1, normal.X[0], 4);
        Assert.Equal(0.5f, closestA.X[0], 4);
    }
}
