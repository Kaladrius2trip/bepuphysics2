using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;

namespace Demos.Demos.Cars;

/// <summary>
/// A classic rear wheel drive car: an engine turns a longitudinal driveshaft, and a single <see cref="Differential"/> splits it between the rear wheels.
/// </summary>
public struct RearWheelDriveCar
{
    /// <summary>
    /// Driveshaft turns per turn of the ring gear.
    /// </summary>
    public const float FinalDriveRatio = 4;

    public SimpleCar Car;
    public BodyHandle Driveshaft;
    public ConstraintHandle Engine;
    public ConstraintHandle Differential;

    //Wheels are cylinders spinning about their local Y axis. With this sign, positive spin rolls the car toward +Z.
    static readonly Vector3 wheelAxis = new(0, -1, 0);
    static readonly Vector3 driveshaftAxis = new(0, 0, 1);

    public static RearWheelDriveCar Create(Simulation simulation, CollidableProperty<CarBodyProperties> properties, in RigidPose pose)
    {
        var bodyShape = new Box(1.85f, 0.7f, 4.73f);
        var wheelShape = new Cylinder(0.4f, 0.18f);
        const float x = 0.9f, y = -0.1f, frontZ = 1.7f, backZ = -1.7f;
        RearWheelDriveCar car;
        car.Car = SimpleCar.Create(simulation, properties, pose, simulation.Shapes.Add(bodyShape), bodyShape.ComputeInertia(10), 0.5f, simulation.Shapes.Add(wheelShape), wheelShape.ComputeInertia(0.25f), 1.5f,
            new Vector3(-x, y, frontZ), new Vector3(x, y, frontZ), new Vector3(-x, y, backZ), new Vector3(x, y, backZ),
            new Vector3(0, -1, 0), 0.25f, new SpringSettings(5, 0.7f), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f));

        //The driveshaft has no shape. Its inertia stands in for everything that turns with it: engine, shaft and ring gear.
        var driveshaftOffset = new Vector3(0, y, 0);
        RigidPose.Transform(driveshaftOffset, pose, out var driveshaftPosition);
        car.Driveshaft = simulation.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(driveshaftPosition, pose.Orientation), new Sphere(0.1f).ComputeInertia(0.5f), default, 0.01f));
        simulation.Solver.Add(car.Car.Body, car.Driveshaft, new Hinge
        {
            LocalOffsetA = driveshaftOffset,
            LocalHingeAxisA = driveshaftAxis,
            LocalHingeAxisB = driveshaftAxis,
            SpringSettings = new SpringSettings(30, 1)
        });
        car.Engine = simulation.Solver.Add(car.Driveshaft, car.Car.Body, CreateEngineDescription(0, 0));
        car.Differential = simulation.Solver.Add(car.Car.BackLeftWheel.Wheel, car.Car.BackRightWheel.Wheel, car.Driveshaft, car.Car.Body,
            new Differential(wheelAxis, wheelAxis, driveshaftAxis, FinalDriveRatio));
        return car;
    }

    static AngularAxisMotor CreateEngineDescription(float targetSpeed, float maximumTorque)
    {
        return new AngularAxisMotor { LocalAxisA = driveshaftAxis, TargetVelocity = targetSpeed, Settings = new MotorSettings(maximumTorque, 1e-6f) };
    }

    /// <summary>
    /// Sets the driveshaft speed that the engine tries to reach and the torque that it can use to get there.
    /// </summary>
    public readonly void SetEngine(Simulation simulation, float targetSpeed, float maximumTorque)
    {
        simulation.Solver.ApplyDescription(Engine, CreateEngineDescription(targetSpeed, maximumTorque));
    }

    /// <summary>
    /// Changes the friction between the rear wheels without disturbing the gears.
    /// </summary>
    public readonly void SetLock(Simulation simulation, float preload, float bias)
    {
        simulation.Solver.GetDescription(Differential, out Differential description);
        description.LockPreload = preload;
        description.LockBias = bias;
        simulation.Solver.ApplyDescription(Differential, description);
    }

    /// <summary>
    /// Gets the speed of a wheel relative to the car body. Positive values roll the car forward.
    /// </summary>
    public readonly float GetWheelSpin(Simulation simulation, BodyHandle wheel)
    {
        var body = simulation.Bodies[wheel];
        return Vector3.Dot(body.Velocity.Angular - simulation.Bodies[Car.Body].Velocity.Angular, QuaternionEx.Transform(wheelAxis, body.Pose.Orientation));
    }
}
