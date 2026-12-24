using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public class StaticShapeTests
{
    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    [Fact]
    public static void StaticSetShapeStoresShape()
    {
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1));
        var small = simulation.Shapes.Add(new Sphere(1));
        var large = simulation.Shapes.Add(new Sphere(2));
        var handle = simulation.Statics.Add(new StaticDescription(Vector3.Zero, small));
        simulation.Statics[handle].SetShape(large);
        Assert.Equal(large.Packed, simulation.Statics[handle].Shape.Packed);
        Assert.Equal(2, simulation.Statics[handle].BoundingBox.Max.X, 3);
        simulation.Dispose();
        pool.Clear();
    }
}
