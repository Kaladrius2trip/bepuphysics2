using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// A rear wheel drive tractor with an open frame: an engine turns a longitudinal driveshaft, and a single <see cref="Differential"/> splits it between the big rear wheels.
/// The gears drawn between the rear wheels have no bodies of their own. They show the actual rotation of the wheels and the driveshaft.
/// </summary>
/// <remarks>The tractor faces +Z, so its left side is +X.</remarks>
public struct Tractor
{
    /// <summary>
    /// Driveshaft turns per turn of the ring gear.
    /// </summary>
    public const float FinalDriveRatio = 4;
    /// <summary>
    /// Height of the body's origin when the tractor stands on flat ground.
    /// </summary>
    public const float RideHeight = 1;

    public BodyHandle Body;
    public WheelHandles FrontLeftWheel;
    public WheelHandles FrontRightWheel;
    public WheelHandles BackLeftWheel;
    public WheelHandles BackRightWheel;
    public BodyHandle Driveshaft;
    public ConstraintHandle Engine;
    public ConstraintHandle Differential;

    AngularHinge wheelHinge;
    float leftTurn, rightTurn;

    const float RearRadius = 0.85f, FrontRadius = 0.42f;
    static readonly Vector3 differentialOffset = new(0, RearRadius - RideHeight, -1.1f);
    //Wheels are cylinders spinning about their local Y axis. With this sign, positive spin rolls the tractor toward +Z.
    static readonly Vector3 wheelAxis = new(0, -1, 0);
    static readonly Vector3 driveshaftAxis = new(0, 0, 1);

    static TypedIndex CreateFrame(Simulation simulation, BufferPool pool)
    {
        Span<(Vector3 Size, Vector3 Position)> boxes = stackalloc (Vector3, Vector3)[]
        {
            (new(0.08f, 0.1f, 3.05f), new(-0.42f, 0.02f, -0.03f)), //rails
            (new(0.08f, 0.1f, 3.05f), new(0.42f, 0.02f, -0.03f)),
            (new(0.6f, 0.55f, 1.35f), new(0, 0.35f, 0.85f)), //engine
            (new(0.25f, 0.6f, 0.15f), new(0, -0.27f, 1.3f)), //front axle
            (new(1.05f, 0.08f, 0.1f), new(0, FrontRadius - RideHeight, 1.3f)),
            (new(0.84f, 0.06f, 0.3f), new(0, 0.1f, -0.45f)), //seat
            (new(0.12f, 0.3f, 0.12f), new(0, 0.27f, -0.45f)),
            (new(0.45f, 0.07f, 0.42f), new(0, 0.45f, -0.45f)),
            (new(0.45f, 0.45f, 0.06f), new(0, 0.68f, -0.66f)),
        };
        pool.Take<CompoundChild>(boxes.Length + 2, out var children);
        for (int i = 0; i < boxes.Length; ++i)
            children[i] = new CompoundChild(boxes[i].Position, simulation.Shapes.Add(new Box(boxes[i].Size.X, boxes[i].Size.Y, boxes[i].Size.Z)));
        children[boxes.Length] = new CompoundChild(new Vector3(0.18f, 0.85f, 1.1f), simulation.Shapes.Add(new Cylinder(0.04f, 0.5f))); //exhaust
        children[boxes.Length + 1] = new CompoundChild(new RigidPose(new Vector3(0, 0.75f, 0.1f), QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, -0.6f)), simulation.Shapes.Add(new Cylinder(0.17f, 0.03f))); //steering wheel
        return simulation.Shapes.Add(new Compound(children));
    }

    public static Tractor Create(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, in RigidPose pose)
    {
        Tractor tractor = default;
        //The weight sits low between the axles, whatever the shape of the frame.
        tractor.Body = simulation.Bodies.Add(BodyDescription.CreateDynamic(pose, new Box(1.2f, 0.6f, 3).ComputeInertia(10), new(CreateFrame(simulation, pool), 0.5f), 0.01f));
        ref var bodyProperties = ref properties.Allocate(tractor.Body);
        bodyProperties = new CarBodyProperties { Friction = 0.5f, Filter = new SubgroupCollisionFilter(tractor.Body.Value, 0) };
        tractor.wheelHinge = new AngularHinge { LocalHingeAxisA = -Vector3.UnitX, LocalHingeAxisB = Vector3.UnitY, SpringSettings = new SpringSettings(30, 1) };

        var rearShape = new Cylinder(RearRadius, 0.4f);
        var frontShape = new Cylinder(FrontRadius, 0.2f);
        var rearIndex = simulation.Shapes.Add(rearShape);
        var frontIndex = simulation.Shapes.Add(frontShape);
        const float suspensionLength = 0.25f;
        WheelHandles AddWheel(in RigidPose pose, TypedIndex shape, BodyInertia inertia, Vector3 center, ref SubgroupCollisionFilter bodyFilter) =>
            SimpleCar.CreateWheel(simulation, properties, pose, shape, inertia, 1.5f, tractor.Body, ref bodyFilter,
                center + new Vector3(0, suspensionLength, 0), -Vector3.UnitY, suspensionLength, tractor.wheelHinge, new SpringSettings(10, 1), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f));
        const float rearX = 0.85f, frontX = 0.65f, frontY = FrontRadius - RideHeight, frontZ = 1.3f;
        var rearInertia = rearShape.ComputeInertia(1);
        var frontInertia = frontShape.ComputeInertia(0.3f);
        tractor.BackLeftWheel = AddWheel(pose, rearIndex, rearInertia, differentialOffset + new Vector3(rearX, 0, 0), ref bodyProperties.Filter);
        tractor.BackRightWheel = AddWheel(pose, rearIndex, rearInertia, differentialOffset - new Vector3(rearX, 0, 0), ref bodyProperties.Filter);
        tractor.FrontLeftWheel = AddWheel(pose, frontIndex, frontInertia, new Vector3(frontX, frontY, frontZ), ref bodyProperties.Filter);
        tractor.FrontRightWheel = AddWheel(pose, frontIndex, frontInertia, new Vector3(-frontX, frontY, frontZ), ref bodyProperties.Filter);

        //The driveshaft can't collide with anything. Its inertia stands in for everything that turns with it: engine, shaft and ring gear.
        RigidPose.Transform(differentialOffset, pose, out var driveshaftPosition);
        tractor.Driveshaft = simulation.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(driveshaftPosition, pose.Orientation), new Sphere(0.15f).ComputeInertia(0.5f), default, 0.01f));
        simulation.Solver.Add(tractor.Body, tractor.Driveshaft, new Hinge
        {
            LocalOffsetA = differentialOffset,
            LocalHingeAxisA = driveshaftAxis,
            LocalHingeAxisB = driveshaftAxis,
            SpringSettings = new SpringSettings(30, 1)
        });
        tractor.Engine = simulation.Solver.Add(tractor.Driveshaft, tractor.Body, CreateEngineDescription(0, 0));
        tractor.Differential = simulation.Solver.Add(tractor.BackLeftWheel.Wheel, tractor.BackRightWheel.Wheel, tractor.Driveshaft, tractor.Body,
            new Differential(wheelAxis, wheelAxis, driveshaftAxis, FinalDriveRatio));
        return tractor;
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
    /// Turns the front wheels. Positive angles steer to the left.
    /// </summary>
    public readonly void Steer(Simulation simulation, float angle)
    {
        var hinge = wheelHinge;
        hinge.LocalHingeAxisA = QuaternionEx.Transform(wheelHinge.LocalHingeAxisA, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, angle));
        simulation.Solver.ApplyDescription(FrontLeftWheel.Hinge, hinge);
        simulation.Solver.ApplyDescription(FrontRightWheel.Hinge, hinge);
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
    /// Gets the speed of a wheel relative to the body. Positive values roll the tractor forward.
    /// </summary>
    public readonly float GetWheelSpin(Simulation simulation, BodyHandle wheel)
    {
        var body = simulation.Bodies[wheel];
        return Vector3.Dot(body.Velocity.Angular - simulation.Bodies[Body].Velocity.Angular, QuaternionEx.Transform(wheelAxis, body.Pose.Orientation));
    }

    readonly void AccumulateTurn(Simulation simulation, BodyHandle wheel, ref float turn)
    {
        //The wheel's local X axis points up in the body's space when the turn is zero.
        var worldDirection = QuaternionEx.Transform(Vector3.UnitX, simulation.Bodies[wheel].Pose.Orientation);
        var direction = QuaternionEx.Transform(worldDirection, QuaternionEx.Conjugate(simulation.Bodies[Body].Pose.Orientation));
        turn += MathF.IEEERemainder(MathF.Atan2(direction.Z, direction.Y) - turn, MathF.Tau);
    }

    /// <summary>
    /// Follows the rotation of the rear wheels. Call it once per frame: the drawn cage turns by the average of both wheels, so full turns have to be counted.
    /// </summary>
    public void UpdateGears(Simulation simulation)
    {
        AccumulateTurn(simulation, BackLeftWheel.Wheel, ref leftTurn);
        AccumulateTurn(simulation, BackRightWheel.Wheel, ref rightTurn);
    }

    /// <summary>
    /// Draws the driveshaft, the half shafts and the gears of the differential.
    /// </summary>
    public readonly void DrawGears(Simulation simulation, Renderer renderer, DifferentialGears gears)
    {
        RigidPose.MultiplyWithoutOverlap(new RigidPose(differentialOffset), simulation.Bodies[Body].Pose, out var center);
        //The pinion follows the driveshaft's own body, so it would visibly slip on the ring gear if the constraint did.
        var worldDirection = QuaternionEx.Transform(Vector3.UnitX, simulation.Bodies[Driveshaft].Pose.Orientation);
        var direction = QuaternionEx.Transform(worldDirection, QuaternionEx.Conjugate(center.Orientation));
        gears.Draw(renderer, simulation.Shapes, center, leftTurn, rightTurn, MathF.Atan2(direction.Y, direction.X));
    }
}
