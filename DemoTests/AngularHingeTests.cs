using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public class AngularHingeTests
{
    const float Dt = 1 / 60f;

    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    static BodyInertia Inertia(float x, float y, float z) => new() { InverseMass = 1, InverseInertiaTensor = new Symmetric3x3 { XX = 1 / x, YY = 1 / y, ZZ = 1 / z } };

    /// <summary>
    /// A constant torque has to bend a hinge by torque / (inertia * angularFrequency^2), as for any other spring.
    /// </summary>
    [Theory]
    [InlineData(1f)]
    [InlineData(5f)]
    [InlineData(30f)]
    public static void AngularHingeHasRequestedStiffness(float frequency)
    {
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1));
        var a = simulation.Bodies.Add(BodyDescription.CreateKinematic(Vector3.Zero, default, -1));
        var b = simulation.Bodies.Add(BodyDescription.CreateDynamic(new Vector3(5, 0, 0), Inertia(1, 1, 1), default, -1));
        simulation.Solver.Add(a, b, new AngularHinge { LocalHingeAxisA = Vector3.UnitY, LocalHingeAxisB = Vector3.UnitY, SpringSettings = new SpringSettings(frequency, 1) });
        var angularFrequency = frequency * MathHelper.TwoPi;
        const float expectedAngle = 0.05f;
        var torque = expectedAngle * angularFrequency * angularFrequency;
        simulation.Solver.Add(b, new OneBodyAngularMotor { TargetVelocity = new Vector3(1e6f, 0, 0), Settings = new MotorSettings(torque, 0) });
        for (int i = 0; i < 600; ++i)
            simulation.Timestep(Dt);
        var axis = QuaternionEx.Transform(Vector3.UnitY, simulation.Bodies[b].Pose.Orientation);
        Assert.InRange(MathF.Atan2(axis.Z, axis.Y), 0.97f * expectedAngle, 1.03f * expectedAngle);
        simulation.Dispose();
        pool.Clear();
    }
}
