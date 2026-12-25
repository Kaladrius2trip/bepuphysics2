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

    /// <summary>
    /// Units per meter.
    /// </summary>
    public float Scale;
    /// <summary>
    /// Factor for all torques that comes from the scale and the mass.
    /// </summary>
    public float TorqueScale;

    AngularHinge wheelHinge;
    float leftTurn, rightTurn;

    const float RearRadius = 0.85f, FrontRadius = 0.42f;
    static readonly Vector3 differentialOffset = new(0, RearRadius - RideHeight, -1.1f);
    //Wheels are cylinders spinning about their local Y axis. With this sign, positive spin rolls the tractor toward +Z.
    static readonly Vector3 wheelAxis = new(0, -1, 0);
    static readonly Vector3 driveshaftAxis = new(0, 0, 1);

    static TypedIndex CreateFrame(Simulation simulation, BufferPool pool, float scale)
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
            children[i] = new CompoundChild(boxes[i].Position * scale, simulation.Shapes.Add(new Box(boxes[i].Size.X * scale, boxes[i].Size.Y * scale, boxes[i].Size.Z * scale)));
        children[boxes.Length] = new CompoundChild(new Vector3(0.18f, 0.85f, 1.1f) * scale, simulation.Shapes.Add(new Cylinder(0.04f * scale, 0.5f * scale))); //exhaust
        children[boxes.Length + 1] = new CompoundChild(new RigidPose(new Vector3(0, 0.75f, 0.1f) * scale, QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, -0.6f)), simulation.Shapes.Add(new Cylinder(0.17f * scale, 0.03f * scale))); //steering wheel
        return simulation.Shapes.Add(new Compound(children));
    }

    /// <summary>
    /// Adds a tractor to the simulation.
    /// </summary>
    /// <param name="scale">Units per meter, for scenes that don't use meters.</param>
    /// <param name="massScale">Factor for the mass of all parts. With 1, the frame has 10 units of mass.</param>
    public static Tractor Create(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, in RigidPose pose, float scale = 1, float massScale = 1)
    {
        Tractor tractor = default;
        //The reference to the properties of the body must stay valid while the wheels are added.
        properties.EnsureBodyCapacity(simulation.Bodies.HandlePool.HighestPossiblyClaimedId + 1 + 5);
        tractor.Scale = scale;
        tractor.TorqueScale = massScale * scale * scale;
        var differentialOffset = Tractor.differentialOffset * scale;
        //The weight sits low between the axles, whatever the shape of the frame.
        tractor.Body = simulation.Bodies.Add(BodyDescription.CreateDynamic(pose, new Box(1.2f * scale, 0.6f * scale, 3 * scale).ComputeInertia(10 * massScale), new(CreateFrame(simulation, pool, scale), 0.5f * scale), 0.01f));
        ref var bodyProperties = ref properties.Allocate(tractor.Body);
        bodyProperties = new CarBodyProperties { Friction = 0.5f, Filter = new SubgroupCollisionFilter(tractor.Body.Value, 0) };
        tractor.wheelHinge = new AngularHinge { LocalHingeAxisA = -Vector3.UnitX, LocalHingeAxisB = Vector3.UnitY, SpringSettings = new SpringSettings(30, 1) };

        var rearShape = new Cylinder(RearRadius * scale, 0.4f * scale);
        var frontShape = new Cylinder(FrontRadius * scale, 0.2f * scale);
        var rearIndex = simulation.Shapes.Add(rearShape);
        var frontIndex = simulation.Shapes.Add(frontShape);
        var suspensionLength = 0.25f * scale;
        WheelHandles AddWheel(in RigidPose pose, TypedIndex shape, BodyInertia inertia, Vector3 center, ref SubgroupCollisionFilter bodyFilter) =>
            SimpleCar.CreateWheel(simulation, properties, pose, shape, inertia, 1.5f, tractor.Body, ref bodyFilter,
                center + new Vector3(0, suspensionLength, 0), -Vector3.UnitY, suspensionLength, tractor.wheelHinge, new SpringSettings(10, 1), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f));
        float rearX = 0.85f * scale, frontX = 0.65f * scale, frontY = (FrontRadius - RideHeight) * scale, frontZ = 1.3f * scale;
        var rearInertia = rearShape.ComputeInertia(massScale);
        var frontInertia = frontShape.ComputeInertia(0.3f * massScale);
        tractor.BackLeftWheel = AddWheel(pose, rearIndex, rearInertia, differentialOffset + new Vector3(rearX, 0, 0), ref bodyProperties.Filter);
        tractor.BackRightWheel = AddWheel(pose, rearIndex, rearInertia, differentialOffset - new Vector3(rearX, 0, 0), ref bodyProperties.Filter);
        tractor.FrontLeftWheel = AddWheel(pose, frontIndex, frontInertia, new Vector3(frontX, frontY, frontZ), ref bodyProperties.Filter);
        tractor.FrontRightWheel = AddWheel(pose, frontIndex, frontInertia, new Vector3(-frontX, frontY, frontZ), ref bodyProperties.Filter);

        //The driveshaft can't collide with anything. Its inertia stands in for everything that turns with it: engine, shaft and ring gear.
        RigidPose.Transform(differentialOffset, pose, out var driveshaftPosition);
        tractor.Driveshaft = simulation.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(driveshaftPosition, pose.Orientation), new Sphere(0.15f * scale).ComputeInertia(0.5f * massScale), default, 0.01f));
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
    /// Sets the driveshaft speed that the engine tries to reach and the torque that it can use to get there. The torque is that of a tractor without any scale.
    /// </summary>
    public readonly void SetEngine(Simulation simulation, float targetSpeed, float maximumTorque)
    {
        simulation.Solver.ApplyDescription(Engine, CreateEngineDescription(targetSpeed, maximumTorque * TorqueScale));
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
        description.LockPreload = MathF.Min(float.MaxValue, preload * TorqueScale);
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

    static void AccumulateTurn(in RigidPose body, in RigidPose wheel, ref float turn)
    {
        //The wheel's local X axis points up in the body's space when the turn is zero.
        var worldDirection = QuaternionEx.Transform(Vector3.UnitX, wheel.Orientation);
        var direction = QuaternionEx.Transform(worldDirection, QuaternionEx.Conjugate(body.Orientation));
        turn += MathF.IEEERemainder(MathF.Atan2(direction.Z, direction.Y) - turn, MathF.Tau);
    }

    /// <summary>
    /// Follows the rotation of the rear wheels. Call it once per frame: the drawn cage turns by the average of both wheels, so full turns have to be counted.
    /// </summary>
    public void UpdateGears(Simulation simulation) => UpdateGears(handle => simulation.Bodies[handle].Pose);

    /// <summary>
    /// Follows the rotation of the rear wheels, given the poses at which the bodies are drawn.
    /// </summary>
    public void UpdateGears(Func<BodyHandle, RigidPose> getPose)
    {
        var body = getPose(Body);
        AccumulateTurn(body, getPose(BackLeftWheel.Wheel), ref leftTurn);
        AccumulateTurn(body, getPose(BackRightWheel.Wheel), ref rightTurn);
    }

    /// <summary>
    /// Draws the driveshaft, the half shafts and the gears of the differential.
    /// </summary>
    public readonly void DrawGears(Simulation simulation, Renderer renderer, DifferentialGears gears) => DrawGears(simulation, renderer, gears, handle => simulation.Bodies[handle].Pose);

    /// <summary>
    /// Center of the differential in the space of the body.
    /// </summary>
    public readonly Vector3 DifferentialCenter => differentialOffset * Scale;

    /// <summary>
    /// Draws the driveshaft, the half shafts and the gears of the differential, given the poses at which the bodies are drawn.
    /// </summary>
    public readonly void DrawGears(Simulation simulation, Renderer renderer, DifferentialGears gears, Func<BodyHandle, RigidPose> getPose)
    {
        RigidPose.MultiplyWithoutOverlap(new RigidPose(DifferentialCenter), getPose(Body), out var center);
        //The pinion follows the driveshaft's own body, so it would visibly slip on the ring gear if the constraint did.
        var worldDirection = QuaternionEx.Transform(Vector3.UnitX, getPose(Driveshaft).Orientation);
        var direction = QuaternionEx.Transform(worldDirection, QuaternionEx.Conjugate(center.Orientation));
        gears.Draw(renderer, simulation.Shapes, center, leftTurn, rightTurn, MathF.Atan2(direction.Y, direction.X), Scale);
    }

    /// <summary>
    /// Rear left, rear right, front left, front right.
    /// </summary>
    public readonly BodyHandle GetWheel(int index) => index switch { 0 => BackLeftWheel.Wheel, 1 => BackRightWheel.Wheel, 2 => FrontLeftWheel.Wheel, _ => FrontRightWheel.Wheel };

    /// <summary>
    /// Creates the soft tire for a wheel. See <see cref="GetWheel"/> for the index.
    /// </summary>
    public readonly TireDescription CreateTireDescription(int wheel)
    {
        var radius = wheel < 2 ? RearRadius : FrontRadius;
        //Loads are those of the standing tractor. The soft tires of a slow vehicle are compressed by about 7% of their radius.
        var tire = TireDescription.Create(radius, wheel < 2 ? 0.4f : 0.2f, wheel < 2 ? 40 : 26, radius * 0.07f);
        tire.DampingTime *= 2;
        //Big wheels with little load would stretch very far before they grip.
        tire.RelaxationLength = 0.3f;
        return tire.Rescale(Scale, TorqueScale / (Scale * Scale));
    }

    /// <summary>
    /// Adds friction to the bearings of the front wheels. Without it, a front wheel that hangs in the air would spin for minutes and keep the tractor awake.
    /// </summary>
    public readonly void AddBearingFriction(Simulation simulation)
    {
        var bearing = new AngularAxisMotor { LocalAxisA = Vector3.UnitY, Settings = new MotorSettings(0.02f * TorqueScale, 1e-4f) };
        simulation.Solver.ApplyDescription(FrontLeftWheel.Motor, bearing);
        simulation.Solver.ApplyDescription(FrontRightWheel.Motor, bearing);
    }
}
