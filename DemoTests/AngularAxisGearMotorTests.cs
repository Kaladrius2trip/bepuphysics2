using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public static class AngularAxisGearMotorTests
{
    /// <summary>
    /// A motor that never reaches its target speed must apply its maximum force, no matter how many iterations the solver uses.
    /// </summary>
    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    [InlineData(8)]
    public static void MotorRespectsItsForceLimit(int iterations)
    {
        const float dt = 1 / 60f;
        var pool = new BufferPool();
        var simulation = Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), new SolveDescription(iterations, 8));
        var inertia = new BodyInertia { InverseMass = 1, InverseInertiaTensor = new Symmetric3x3 { XX = 1, YY = 1, ZZ = 1 } };
        var driven = simulation.Bodies.Add(BodyDescription.CreateDynamic(Vector3.Zero, inertia, default, -1));
        var driver = simulation.Bodies.Add(BodyDescription.CreateKinematic(new Vector3(5, 0, 0), new BodyVelocity(default, Vector3.UnitX * 1000), default, -1));
        simulation.Solver.Add(driven, driver, new AngularAxisGearMotor { LocalAxisA = Vector3.UnitX, VelocityScale = 1, Settings = new MotorSettings(1, 0) });
        for (int i = 0; i < 60; ++i)
            simulation.Timestep(dt);
        //A torque of 1 on an inertia of 1 for 1 second.
        var speed = simulation.Bodies[driven].Velocity.Angular.X;
        Assert.True(MathF.Abs(speed - 1) < 0.01f, $"The motor accelerated the body to {speed} instead of 1.");
        simulation.Dispose();
        pool.Clear();
    }
}
