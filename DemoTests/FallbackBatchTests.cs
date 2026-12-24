using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public class FallbackBatchTests
{
    const float Dt = 1 / 60f;

    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    /// <summary>
    /// The narrow phase removes all constraints of the fallback batch in one timestep while one of them is connected to a kinematic body.
    /// </summary>
    [Fact]
    public static void RemovingLastFallbackConstraintsWithKinematicsWorks()
    {
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1, fallbackBatchThreshold: 1));
        var box = simulation.Shapes.Add(new Box(1, 1, 1));
        var sphere = new Sphere(0.5f);
        var a = simulation.Bodies.Add(BodyDescription.CreateDynamic(Vector3.Zero, sphere.ComputeInertia(1), simulation.Shapes.Add(sphere), -1));
        for (int i = 0; i < 3; ++i)
            simulation.Bodies.Add(BodyDescription.CreateKinematic(i switch { 0 => new Vector3(0.99f, 0, 0), 1 => new Vector3(-0.99f, 0, 0), _ => new Vector3(0, 0.99f, 0) }, box, -1));
        simulation.Timestep(Dt);
        Assert.Equal(2, simulation.Solver.ActiveSet.Batches.Count);
        simulation.Bodies[a].Pose.Position = new Vector3(0, -100, 0);
        simulation.Bodies[a].UpdateBounds();
        simulation.Timestep(Dt);
        Assert.Equal(0, simulation.Solver.CountConstraints());
        simulation.Timestep(Dt);
        simulation.Dispose();
        pool.Clear();
    }
}
