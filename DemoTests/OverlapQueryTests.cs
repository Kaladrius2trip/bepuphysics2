using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuPhysics.Trees;
using BepuUtilities;
using BepuUtilities.Collections;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public class OverlapQueryTests
{
    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    struct StoppingEnumerator : IBreakableForEach<CollidableReference>
    {
        public int Count, StopAfter;
        public bool LoopBody(CollidableReference i) => ++Count < StopAfter;
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(2, 2)]
    [InlineData(3, 3)]
    [InlineData(100, 4)]
    public static void BroadPhaseOverlapQueryStopsWhenAsked(int stopAfter, int expected)
    {
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1));
        var sphere = simulation.Shapes.Add(new Sphere(1));
        for (int i = 0; i < 2; ++i)
        {
            simulation.Statics.Add(new StaticDescription(new Vector3(i, 0, 0), sphere));
            simulation.Bodies.Add(BodyDescription.CreateKinematic(new Vector3(i, 0, 0), sphere, -1));
        }
        var enumerator = new StoppingEnumerator { StopAfter = stopAfter };
        simulation.BroadPhase.GetOverlaps(new Vector3(-5), new Vector3(5), pool, ref enumerator);
        Assert.Equal(expected, enumerator.Count);
        enumerator.Count = 0;
        simulation.BroadPhase.GetOverlaps(new BoundingBox(new Vector3(-5), new Vector3(5)), pool, ref enumerator);
        Assert.Equal(expected, enumerator.Count);
        simulation.Dispose();
        pool.Clear();
    }
}
