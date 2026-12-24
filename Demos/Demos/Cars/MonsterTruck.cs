using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;

namespace Demos.Demos.Cars;

/// <summary>
/// A monster truck: a light body on two solid axles with long, soft suspension, huge soft tires, four driven and four steered wheels. One unit is 10 cm.
/// </summary>
/// <remarks>
/// <para>Like in <see cref="KinematicRcCar"/>, physics is only where it matters: the chassis, the axles, the wheels, the springs and the differentials. Links, shocks and shafts are only drawn between these.</para>
/// <para>The axles are bodies because their weight and the way they tilt are what makes such a truck move the way it does. Each one slides up and down in the chassis and rolls, but can't turn in any other way.</para>
/// <para>The truck faces +Z, so its left side is +X. Corners: front left, front right, rear left, rear right.</para>
/// </remarks>
public sealed class MonsterTruck
{
    public const float Gravity = RcCar.Gravity;
    public const float WheelRadius = 8.4f, WheelWidth = 10;
    public const float HalfBase = 17.5f, HalfTrack = 13.5f;
    /// <summary>
    /// How far the tires are compressed when the truck stands.
    /// </summary>
    public const float TireDeflection = 0.9f;
    /// <summary>
    /// Height of the axles relative to the origin of the chassis when the truck stands.
    /// </summary>
    public const float AxleHeight = -7;
    /// <summary>
    /// Height of the chassis' origin above the ground when the truck stands.
    /// </summary>
    public const float RideHeight = WheelRadius - TireDeflection - AxleHeight;
    /// <summary>
    /// A real truck weighs ten times as much. The other vehicles are not that heavy either, and the solver prefers bodies that touch each other to have similar masses.
    /// </summary>
    const float ChassisMass = 240, AxleMass = 30, WheelMass = 25;
    public const float TotalMass = ChassisMass + 2 * AxleMass + 4 * WheelMass;
    /// <summary>
    /// Distance of the springs from the middle of the axle.
    /// </summary>
    public const float SpringX = 9;
    /// <summary>
    /// Travel of an axle at the springs, down and up from its place on the standing truck, until it reaches the rubber stops.
    /// </summary>
    public const float Droop = 3.5f, Bump = 3.5f;
    public const float DefaultFrequency = 1.1f, DefaultDamping = 0.35f;
    /// <summary>
    /// Largest steering angle of the front axle. The rear axle turns the other way, less and less with speed.
    /// </summary>
    public const float MaximumSteeringAngle = 0.5f;
    const float RearSteering = 0.6f;
    /// <summary>
    /// Speed of the wheels without load and torque of all wheels together when they stand still.
    /// </summary>
    const float FreeSpeed = 280 / WheelRadius, StallTorque = 330000;
    const float BrakeTorque = 130000, DragTorque = 4000;

    static readonly SpringSettings jointSpring = new(60, 1);

    readonly Simulation simulation;
    readonly RigidPose startPose;
    readonly List<(BodyHandle Body, RigidPose Pose)> bodies = new();
    readonly BodyHandle[] axles = new BodyHandle[2], wheels = new BodyHandle[4];
    readonly ConstraintHandle[] springs = new ConstraintHandle[4], stops = new ConstraintHandle[4], hinges = new ConstraintHandle[4], differentials = new ConstraintHandle[2];
    readonly float[] steeringAngles = new float[4];
    float springMass;

    /// <summary>
    /// Bodies of the truck and their poses at the start: chassis, front axle, rear axle, wheels.
    /// </summary>
    public IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Bodies => bodies;
    public BodyHandle Chassis { get; }
    /// <param name="index">0 for the front, 1 for the rear.</param>
    public BodyHandle GetAxle(int index) => axles[index];
    public BodyHandle GetWheel(int corner) => wheels[corner];
    public BodyReference Body => simulation.Bodies[Chassis];
    /// <summary>
    /// Current steering angle of the front axle. Positive angles steer to the left.
    /// </summary>
    public float Steering { get; private set; }
    /// <summary>
    /// Frequency at which the body bounces on its springs. Lower values are softer. The truck stands at the same height with any value.
    /// </summary>
    public float SuspensionFrequency { get; private set; } = DefaultFrequency;
    public float SuspensionDamping { get; private set; } = DefaultDamping;
    /// <summary>
    /// Whether the differentials keep the wheels of an axle at the same speed.
    /// </summary>
    public bool Locked { get; private set; }

    static Vector3 GetSide(int corner) => RcCarBase.GetSide(corner);

    public MonsterTruck(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, in RigidPose pose)
    {
        this.simulation = simulation;
        startPose = pose;
        SubgroupCollisionFilter filter = default;
        BodyHandle Add(in BodyInertia inertia, in RigidPose local, TypedIndex shape, float friction)
        {
            RigidPose.MultiplyWithoutOverlap(local, startPose, out var world);
            var handle = simulation.Bodies.Add(BodyDescription.CreateDynamic(world, inertia, new CollidableDescription(shape, 2), new BodyActivityDescription(0.03f)));
            if (bodies.Count == 0)
                filter = new SubgroupCollisionFilter(handle.Value, 0) { CollidableSubgroups = 0 };
            bodies.Add((handle, world));
            properties.Allocate(handle) = new CarBodyProperties { Friction = friction, Filter = filter };
            return handle;
        }

        pool.Take<CompoundChild>(4, out var children);
        children[0] = new CompoundChild(new Vector3(0, 0, 0), simulation.Shapes.Add(new Box(10, 2, 40))); //frame
        children[1] = new CompoundChild(new Vector3(0, 5.2f, 0), simulation.Shapes.Add(new Box(19, 6, 17))); //body between the wheels
        children[2] = new CompoundChild(new Vector3(0, 7, 0), simulation.Shapes.Add(new Box(19, 3, 52))); //hood and bed
        children[3] = new CompoundChild(new Vector3(0, 11.3f, -0.5f), simulation.Shapes.Add(new Box(16, 6, 12))); //cab
        Chassis = Add(new Box(16, 9, 44).ComputeInertia(ChassisMass), RigidPose.Identity, simulation.Shapes.Add(new Compound(children)), 0.4f);

        var alongX = QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f);
        var axleShape = new Capsule(2, 16);
        var axleShapeIndex = simulation.Shapes.Add(axleShape);
        pool.Take<CompoundChild>(1, out var axleChildren);
        axleChildren[0] = new CompoundChild(new RigidPose(default, alongX), axleShapeIndex);
        var axleCompound = simulation.Shapes.Add(new Compound(axleChildren));
        for (int i = 0; i < 2; ++i)
            axles[i] = Add(new Box(20, 4, 4).ComputeInertia(AxleMass), new Vector3(0, AxleHeight, i == 0 ? HalfBase : -HalfBase), axleCompound, 0.4f);

        var wheelShape = new Cylinder(WheelRadius, WheelWidth);
        var wheelShapeIndex = simulation.Shapes.Add(wheelShape);
        var wheelInertia = wheelShape.ComputeInertia(WheelMass);
        //The motor turns with the wheels.
        const float drivetrainInertia = 200;
        wheelInertia.InverseInertiaTensor.YY = 1 / (1 / wheelInertia.InverseInertiaTensor.YY + drivetrainInertia);
        for (int i = 0; i < 4; ++i)
            wheels[i] = Add(wheelInertia, new RigidPose(new Vector3(HalfTrack, AxleHeight, HalfBase) * GetSide(i), RcCarBase.WheelOrientation), wheelShapeIndex, 1);

        for (int i = 0; i < 2; ++i)
        {
            simulation.Solver.Add(Chassis, axles[i], new PointOnLineServo
            {
                LocalDirection = Vector3.UnitY,
                LocalOffsetA = new Vector3(0, AxleHeight, i == 0 ? HalfBase : -HalfBase),
                ServoSettings = ServoSettings.Default,
                SpringSettings = jointSpring
            });
            //Leaves only the rotation around the truck's long axis.
            simulation.Solver.Add(Chassis, axles[i], new AngularHinge { LocalHingeAxisA = Vector3.UnitZ, LocalHingeAxisB = Vector3.UnitZ, SpringSettings = jointSpring });
        }
        for (int i = 0; i < 4; ++i)
        {
            var axle = axles[i / 2];
            RigidPose.Transform(GetSpringOffset(i), startPose, out var springPosition);
            springMass = RcCarBase.GetEffectiveMass(simulation, Chassis, axle, springPosition, springPosition, QuaternionEx.Transform(Vector3.UnitY, startPose.Orientation));
            springs[i] = simulation.Solver.Add(Chassis, axle, CreateSpring(i));
            stops[i] = simulation.Solver.Add(Chassis, axle, CreateStop(i));
            hinges[i] = simulation.Solver.Add(axle, wheels[i], CreateHinge(i));
        }
        for (int i = 0; i < 2; ++i)
            differentials[i] = simulation.Solver.Add(wheels[i * 2], wheels[i * 2 + 1], axles[i], CreateDifferential(0, 0));
    }

    static Vector3 GetSpringOffset(int corner) => new Vector3(SpringX, AxleHeight, HalfBase) * GetSide(corner);
    static Vector3 GetSpringOffsetOnAxle(int corner) => new(SpringX * GetSide(corner).X, 0, 0);

    /// <summary>
    /// Bepu's springs are relative to the mass that they move, which depends on the levers. This converts from regular units.
    /// </summary>
    SpringSettings CreateSpringSettings(float stiffness, float dampingRatio)
    {
        var angularFrequency = MathF.Sqrt(stiffness / springMass);
        var damping = 2 * dampingRatio * MathF.Sqrt(stiffness * ChassisMass / 4);
        return new SpringSettings(angularFrequency / MathF.Tau, damping / (2 * springMass * angularFrequency));
    }

    float SpringStiffness => ChassisMass / 4 * SuspensionFrequency * SuspensionFrequency * MathF.Tau * MathF.Tau;

    LinearAxisServo CreateSpring(int corner) => new()
    {
        LocalPlaneNormal = Vector3.UnitY,
        LocalOffsetA = GetSpringOffset(corner),
        LocalOffsetB = GetSpringOffsetOnAxle(corner),
        //Preload that carries the standing truck.
        TargetOffset = -ChassisMass / 4 * Gravity / SpringStiffness,
        ServoSettings = ServoSettings.Default,
        SpringSettings = CreateSpringSettings(SpringStiffness, SuspensionDamping)
    };

    LinearAxisLimit CreateStop(int corner) => new()
    {
        LocalAxis = Vector3.UnitY,
        LocalOffsetA = GetSpringOffset(corner),
        LocalOffsetB = GetSpringOffsetOnAxle(corner),
        MinimumOffset = -Droop,
        MaximumOffset = Bump,
        SpringSettings = CreateSpringSettings(ChassisMass / 4 * 700, 0.6f)
    };

    Hinge CreateHinge(int corner) => new()
    {
        LocalOffsetA = new Vector3(HalfTrack * GetSide(corner).X, 0, 0),
        LocalHingeAxisA = QuaternionEx.Transform(Vector3.UnitX, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, steeringAngles[corner])),
        LocalHingeAxisB = -Vector3.UnitY,
        SpringSettings = jointSpring
    };

    //Wheels are cylinders spinning about their local Y axis. With this sign, positive spin rolls the truck toward +Z.
    DifferentialMotor CreateDifferential(float targetSpeed, float torque) =>
        new(-Vector3.UnitY, -Vector3.UnitY, targetSpeed, new MotorSettings(torque, 1e-5f)) { LockPreload = Locked ? float.MaxValue : 3000, LockBias = 0.25f };

    public void SetSuspension(float frequency, float damping)
    {
        SuspensionFrequency = frequency;
        SuspensionDamping = damping;
        simulation.Awakener.AwakenBody(Chassis);
        for (int i = 0; i < 4; ++i)
            simulation.Solver.ApplyDescription(springs[i], CreateSpring(i));
    }

    public void SetLock(bool value)
    {
        Locked = value;
        simulation.Awakener.AwakenBody(Chassis);
        foreach (var differential in differentials)
            simulation.Solver.ApplyDescription(differential, CreateDifferential(0, 0));
    }

    /// <summary>
    /// Speed over the ground in the direction in which the truck points.
    /// </summary>
    public float Speed => Vector3.Dot(Body.Velocity.Linear, QuaternionEx.Transform(Vector3.UnitZ, Body.Pose.Orientation));

    /// <summary>
    /// How far a spring is compressed from its length on the standing truck.
    /// </summary>
    public float GetTravel(int corner)
    {
        RigidPose.Transform(GetSpringOffsetOnAxle(corner), simulation.Bodies[axles[corner / 2]].Pose, out var world);
        RigidPose.TransformByInverse(world, Body.Pose, out var local);
        return local.Y - AxleHeight;
    }

    /// <summary>
    /// Turns the wheels toward an angle. Call it once per timestep. Positive angles steer to the left.
    /// </summary>
    public void Steer(float angle, float dt)
    {
        var step = 1.5f * dt;
        var next = Steering + Math.Clamp(Math.Clamp(angle, -MaximumSteeringAngle, MaximumSteeringAngle) - Steering, -step, step);
        //At low speed, the opposite angle of the rear wheels nearly halves the turning circle. At high speed, it would make the truck spin.
        SetSteering(next, -next * RearSteering / (1 + MathF.Abs(Speed) * MathF.Abs(Speed) / (60 * 60)));
    }

    void SetSteering(float front, float rear)
    {
        Steering = front;
        for (int i = 0; i < 4; ++i)
        {
            var side = GetSide(i);
            float tanFront = MathF.Tan(front), tanRear = MathF.Tan(rear), angle = 0;
            if (MathF.Abs(tanFront - tanRear) > 1e-4f)
            {
                //All wheels roll around the same point, so the inner ones turn more.
                var centerX = 2 * HalfBase / (tanFront - tanRear);
                var centerZ = HalfBase - tanFront * centerX;
                angle = MathF.Atan((side.Z * HalfBase - centerZ) / (centerX - side.X * HalfTrack));
            }
            if (MathF.Abs(angle - steeringAngles[i]) < 1e-5f)
                continue;
            steeringAngles[i] = angle;
            simulation.Solver.ApplyDescription(hinges[i], CreateHinge(i));
        }
    }

    float GetSpin(int corner) => Vector3.Dot(simulation.Bodies[wheels[corner]].Velocity.Angular - simulation.Bodies[axles[corner / 2]].Velocity.Angular,
        QuaternionEx.Transform(-Vector3.UnitY, simulation.Bodies[wheels[corner]].Pose.Orientation));

    /// <summary>
    /// Sets the torque of the engine or the brakes. Call it once per timestep.
    /// </summary>
    /// <param name="throttle">From -1 for full reverse to 1 for full power.</param>
    public void Drive(float throttle, bool brake, float dt)
    {
        if (brake || throttle == 0)
        {
            foreach (var differential in differentials)
                simulation.Solver.ApplyDescription(differential, CreateDifferential(0, brake ? BrakeTorque : DragTorque));
            return;
        }
        float front = (GetSpin(0) + GetSpin(1)) * 0.5f, rear = (GetSpin(2) + GetSpin(3)) * 0.5f;
        var direction = MathF.Sign(throttle);
        var torque = StallTorque * MathF.Abs(throttle) * Math.Clamp(1 - (front + rear) * 0.5f * direction / FreeSpeed, 0, 1);
        //The transfer case drives both axles. Its clutch moves torque from the faster to the slower axle, at most as much as makes them equally fast.
        const float axleInertia = 4500;
        var friction = MathF.Min(5000 + 0.3f * torque, MathF.Abs(front - rear) * axleInertia / dt * 0.25f) * MathF.Sign(front - rear);
        var half = torque * 0.5f * direction;
        ApplyTorque(0, half - friction);
        ApplyTorque(1, half + friction);
    }

    //The motor of the constraint never reaches this speed, so it always delivers all of the torque.
    void ApplyTorque(int axle, float torque) => simulation.Solver.ApplyDescription(differentials[axle], CreateDifferential(MathF.Sign(torque) * 1e4f, MathF.Abs(torque)));

    /// <summary>
    /// Straightens the wheels, for example after the truck was put somewhere else.
    /// </summary>
    public void ResetSteering() => SetSteering(0, 0);

    /// <summary>
    /// Tires of the truck, for use with <see cref="Tires"/>.
    /// </summary>
    public static TireDescription CreateTireDescription()
    {
        var tire = TireDescription.Create(WheelRadius, WheelWidth, TotalMass / 4 * Gravity, TireDeflection);
        //The defaults assume that one unit is a meter.
        tire.DampingTime = 0.24f / MathF.Sqrt(1.5f * Gravity / TireDeflection);
        tire.SlidingSpeed = 30;
        tire.RelaxationLength = 3;
        //Small rims leave a lot of rubber to compress.
        tire.RimRadius = WheelRadius * 0.45f;
        tire.RollingResistance = 0.025f;
        return tire;
    }
}
