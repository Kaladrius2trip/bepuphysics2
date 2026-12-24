using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Demos.Demos.Cars;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

public class RearDifferentialCarTests
{
    private readonly ITestOutputHelper _output;
    public RearDifferentialCarTests(ITestOutputHelper output) => _output = output;

    /// <summary>
    /// Gets how far the car drove forward.
    /// </summary>
    static float ForwardTravel(Simulation sim, BodyHandle body, Vector3 start)
    {
        var pose = sim.Bodies[body].Pose;
        return Vector3.Dot(pose.Position - start, QuaternionEx.Transform(Vector3.UnitZ, pose.Orientation));
    }

    [Fact]
    public void RearDifferential_OpenSlips_LockedDrives()
    {
        var pool = new BufferPool();
        var properties = new CollidableProperty<CarBodyProperties>();
        var sim = Simulation.Create(pool, new CarCallbacks { Properties = properties }, new DemoPoseIntegratorCallbacks(new Vector3(0, -10, 0)), new SolveDescription(8, 4));
        sim.Statics.Add(new StaticDescription(new Vector3(0, -0.5f, 0), sim.Shapes.Add(new Box(2000, 1, 2000))));

        var bodyShape = new Box(1.85f, 0.7f, 4.73f);
        var bodyInertia = bodyShape.ComputeInertia(10f);
        var bodyShapeIndex = sim.Shapes.Add(bodyShape);
        var wheelShape = new Cylinder(0.4f, 0.18f);
        var wheelInertia = wheelShape.ComputeInertia(0.25f);
        var wheelShapeIndex = sim.Shapes.Add(wheelShape);

        const float slip = 0.05f;
        var open = RearDifferentialCar.Add(sim, properties, new RigidPose(new Vector3(0, 1.2f, 0), Quaternion.Identity), false, slip, bodyShapeIndex, bodyInertia, wheelShapeIndex, wheelInertia);
        var locked = RearDifferentialCar.Add(sim, properties, new RigidPose(new Vector3(30, 1.2f, 0), Quaternion.Identity), true, slip, bodyShapeIndex, bodyInertia, wheelShapeIndex, wheelInertia);

        //The cars face +Z, so their left side is +X.
        foreach (var car in new[] { open.Car, locked.Car })
        {
            var center = sim.Bodies[car.Body].Pose.Position.X;
            Assert.True(sim.Bodies[car.FrontLeftWheel.Wheel].Pose.Position.X > center && sim.Bodies[car.BackLeftWheel.Wheel].Pose.Position.X > center, "left wheels");
            Assert.True(sim.Bodies[car.FrontRightWheel.Wheel].Pose.Position.X < center && sim.Bodies[car.BackRightWheel.Wheel].Pose.Position.X < center, "right wheels");
        }

        const float dt = 1 / 60f;
        for (int i = 0; i < 60; i++)
            sim.Timestep(dt);

        var openStart = sim.Bodies[open.Car.Body].Pose.Position;
        var lockedStart = sim.Bodies[locked.Car.Body].Pose.Position;

        const float engineSpeed = 60f, engineForce = 10f;
        for (int i = 0; i < 400; i++)
        {
            RearDifferentialCar.Drive(sim, open.Engine, engineSpeed, engineForce);
            RearDifferentialCar.Drive(sim, locked.Engine, engineSpeed, engineForce);
            sim.Timestep(dt);
        }

        float openBL = RearDifferentialCar.GetWheelSpeed(sim, open.Car.BackLeftWheel), openBR = RearDifferentialCar.GetWheelSpeed(sim, open.Car.BackRightWheel);
        float lockedBL = RearDifferentialCar.GetWheelSpeed(sim, locked.Car.BackLeftWheel), lockedBR = RearDifferentialCar.GetWheelSpeed(sim, locked.Car.BackRightWheel);
        float openTravel = ForwardTravel(sim, open.Car.Body, openStart);
        float lockedTravel = ForwardTravel(sim, locked.Car.Body, lockedStart);

        _output.WriteLine($"slip-wheel friction={slip}, engine speed={engineSpeed} force={engineForce}");
        _output.WriteLine($"OPEN   rear spin L={openBL:0.0} R={openBR:0.0}  |diff|={MathF.Abs(openBR - openBL):0.0}  travel={openTravel:0.00}");
        _output.WriteLine($"LOCKED rear spin L={lockedBL:0.0} R={lockedBR:0.0}  |diff|={MathF.Abs(lockedBR - lockedBL):0.0}  travel={lockedTravel:0.00}");

        Assert.True(MathF.Abs(openBR) > MathF.Abs(openBL) + 5f, $"open diff: slip wheel should spin faster than grip wheel (L={openBL}, R={openBR})");
        Assert.True(MathF.Abs(lockedBR - lockedBL) < MathF.Abs(openBR - openBL), "locked axle should keep rear wheels closer in speed than the open diff");
        Assert.True(openTravel > 0, $"a positive engine speed should drive the car forward ({openTravel})");
        Assert.True(lockedTravel > openTravel, $"locked axle should drive farther than the open diff on a slippery wheel (open={openTravel}, locked={lockedTravel})");

        sim.Dispose();
        pool.Clear();
    }
}
