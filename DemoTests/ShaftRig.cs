using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

/// <summary>
/// Shafts without shapes that only constraints act on.
/// </summary>
sealed class ShaftRig : IDisposable
{
    public const float Dt = 1 / 60f;
    public const int Substeps = 8;

    public readonly BufferPool Pool = new();
    public readonly Simulation Simulation;
    int count;

    public ShaftRig(int substeps = Substeps, int iterations = 1)
    {
        Simulation = Simulation.Create(Pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), new SolveDescription(iterations, substeps));
    }

    public static BodyInertia Inertia(float inertia, float mass = 1) => new()
    {
        InverseMass = 1 / mass,
        InverseInertiaTensor = new Symmetric3x3 { XX = 1 / inertia, YY = 1 / inertia, ZZ = 1 / inertia }
    };

    //Bodies have no shapes and don't share positions, so nothing but the constraints can act on them.
    public BodyHandle Shaft(float inertia) => Simulation.Bodies.Add(BodyDescription.CreateDynamic(new Vector3(++count * 5, 0, 0), Inertia(inertia), default, -1));
    public BodyHandle Fixed() => Simulation.Bodies.Add(BodyDescription.CreateKinematic(new Vector3(0, 20, ++count * 5), default, -1));

    public void Torque(BodyHandle shaft, Vector3 axis, float torque) =>
        Simulation.Solver.Add(shaft, new OneBodyAngularMotor { TargetVelocity = axis * MathF.CopySign(1e6f, torque), Settings = new MotorSettings(MathF.Abs(torque), 0) });
    //Motor damping acts relative to the body's inertia.
    public void Drag(BodyHandle shaft, float inertia, float drag) =>
        Simulation.Solver.Add(shaft, new OneBodyAngularMotor { Settings = new MotorSettings(float.MaxValue, inertia / drag) });

    public float Spin(BodyHandle shaft, Vector3 axis) => Vector3.Dot(Simulation.Bodies[shaft].Velocity.Angular, axis);

    public void Run(float duration, Action beforeStep = null)
    {
        var steps = (int)MathF.Round(duration / Dt);
        for (int i = 0; i < steps; ++i)
        {
            beforeStep?.Invoke();
            Simulation.Timestep(Dt);
        }
    }

    public void Dispose()
    {
        Simulation.Dispose();
        Pool.Clear();
    }

    public static void Close(float expected, float actual, float relativeTolerance, string name)
    {
        Assert.True(MathF.Abs(expected - actual) <= relativeTolerance * MathF.Max(1, MathF.Abs(expected)), $"{name}: expected {expected}, got {actual}");
    }
}
