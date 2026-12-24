using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;

namespace Demos.Demos.Cars;

/// <summary>
/// Builds a <see cref="SimpleCar"/> whose rear axle is driven through a real differential instead of by independent
/// per-wheel motors. A shapeless "driveshaft" carrier is hinged to the chassis so it spins about the lateral axle axis;
/// an <see cref="AngularAxisMotor"/> on it is the (finite-torque) engine; and a <see cref="PlanetaryGearConstraint"/>
/// splits that drive to the two rear wheels (TeethA == TeethB, so wBackLeft + wBackRight = 2 * wCarrier). Passing
/// locked = true also welds the two rear wheels to a 1:1 ratio with a <see cref="GearConstraint"/>, turning the open
/// differential into a locked axle. The right rear wheel is given a low friction so the difference is visible: an open
/// diff lets that wheel spin away while the car barely moves; a locked axle drives off the gripping left wheel.
/// </summary>
public static class RearDifferentialCar
{
    public struct Handles
    {
        public SimpleCar Car;
        public BodyHandle Carrier;
        public ConstraintHandle Engine;
    }

    static readonly Vector3 SpinAxis = new(0, 1, 0);

    /// <summary>
    /// Local axis of the wheels and the carrier about which they turn when the car drives forward, toward its local +Z.
    /// </summary>
    static readonly Vector3 ForwardSpinAxis = new(0, -1, 0);

    public static Handles Add(Simulation simulation, CollidableProperty<CarBodyProperties> properties, in RigidPose pose,
        bool locked, float slipWheelFriction, TypedIndex bodyShape, BodyInertia bodyInertia, TypedIndex wheelShape, BodyInertia wheelInertia)
    {
        //The car faces +Z, so its left side is +X.
        const float x = 0.9f, y = -0.1f, frontZ = 1.7f, backZ = -1.7f;
        var localWheelOrientation = QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f);

        var car = SimpleCar.Create(simulation, properties, pose, bodyShape, bodyInertia, 0.5f, wheelShape, wheelInertia, 2f,
            new Vector3(x, y, frontZ), new Vector3(-x, y, frontZ), new Vector3(x, y, backZ), new Vector3(-x, y, backZ),
            new Vector3(0, -1, 0), 0.25f, new SpringSettings(5f, 0.7f), localWheelOrientation);

        properties[car.BackRightWheel.Wheel].Friction = slipWheelFriction;

        QuaternionEx.ConcatenateWithoutOverlap(localWheelOrientation, pose.Orientation, out var carrierOrientation);
        RigidPose.Transform(new Vector3(0, y, backZ), pose, out var carrierPosition);
        var carrierInertia = new Box(0.1f, 0.1f, 0.4f).ComputeInertia(0.5f);
        var carrier = simulation.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(carrierPosition, carrierOrientation), carrierInertia, default, new BodyActivityDescription(0.01f)));

        QuaternionEx.TransformUnitY(localWheelOrientation, out var chassisLateral);
        simulation.Solver.Add(car.Body, carrier, new Hinge
        {
            LocalOffsetA = new Vector3(0, y, backZ),
            LocalHingeAxisA = chassisLateral,
            LocalOffsetB = default,
            LocalHingeAxisB = SpinAxis,
            SpringSettings = new SpringSettings(30, 1)
        });

        var engine = simulation.Solver.Add(carrier, car.Body, new AngularAxisMotor
        {
            LocalAxisA = ForwardSpinAxis,
            Settings = new MotorSettings(0f, 1e-6f),
            TargetVelocity = 0
        });

        simulation.Solver.Add(car.BackLeftWheel.Wheel, car.BackRightWheel.Wheel, carrier, new PlanetaryGearConstraint
        {
            LocalAxisA = SpinAxis, LocalAxisB = SpinAxis, LocalAxisC = SpinAxis, TeethA = 1, TeethB = 1, SpringSettings = new SpringSettings(60, 1)
        });

        if (locked)
        {
            simulation.Solver.Add(car.BackLeftWheel.Wheel, car.BackRightWheel.Wheel, new GearConstraint
            {
                LocalAxisA = SpinAxis, LocalAxisB = SpinAxis, Ratio = 1f, SpringSettings = new SpringSettings(60, 1)
            });
        }

        return new Handles { Car = car, Carrier = carrier, Engine = engine };
    }

    public static void Drive(Simulation simulation, ConstraintHandle engine, float targetSpeed, float force)
    {
        simulation.Solver.ApplyDescription(engine, new AngularAxisMotor
        {
            LocalAxisA = ForwardSpinAxis,
            Settings = new MotorSettings(force, 1e-6f),
            TargetVelocity = targetSpeed
        });
    }

    /// <summary>
    /// Gets how fast a wheel turns. Positive when it drives the car forward.
    /// </summary>
    public static float GetWheelSpeed(Simulation simulation, in WheelHandles wheel)
    {
        var body = simulation.Bodies[wheel.Wheel];
        QuaternionEx.Transform(ForwardSpinAxis, body.Pose.Orientation, out var axis);
        return Vector3.Dot(body.Velocity.Angular, axis);
    }
}
