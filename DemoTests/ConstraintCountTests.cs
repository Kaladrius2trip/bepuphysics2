using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public class ConstraintCountTests
{
    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    static BodyInertia Inertia(float x, float y, float z) => new() { InverseMass = 1, InverseInertiaTensor = new Symmetric3x3 { XX = 1 / x, YY = 1 / y, ZZ = 1 / z } };

    [Fact]
    public static void ConstraintSetCountsConstraints()
    {
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1));
        for (int i = 0; i < 20; ++i)
            simulation.Solver.Add(simulation.Bodies.Add(BodyDescription.CreateDynamic(Vector3.Zero, Inertia(1, 1, 1), default, -1)), new OneBodyAngularMotor { Settings = new MotorSettings(1, 1) });
        Assert.Equal(20, simulation.Solver.ActiveSet.ConstraintCount);
        Assert.Equal(BundleIndexing.GetBundleCount(20), simulation.Solver.ActiveSet.BundleCount);
        simulation.Dispose();
        pool.Clear();
    }
}
