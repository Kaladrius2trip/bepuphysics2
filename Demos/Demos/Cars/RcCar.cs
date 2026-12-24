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
/// A remote controlled buggy whose mechanism is simulated part by part: double wishbones, coilover shocks, steering from the arm of the servo to the wheels, and four wheel drive with three differentials.
/// </summary>
/// <remarks>
/// <para>One unit is 10 cm, so gravity is about 100. Masses are in kilograms: 10 units of force are 1 N, and 100 units of torque are 1 Nm.</para>
/// <para>The car faces +Z, so its left side is +X. Positions in this file are in the space of the chassis, whose origin lies between the wheel centers of the standing car.</para>
/// </remarks>
public sealed class RcCar : RcCarBase
{
    public const float Gravity = 98.1f;
    public const float WheelRadius = 0.75f, WheelWidth = 0.62f;
    public const float WheelMass = 0.38f;
    /// <summary>
    /// The paper gives a ratio of 1:760 between the servo arm and the wheels.
    /// </summary>
    public const float ServoArmMass = WheelMass / 760;
    /// <summary>
    /// Compression of the tires of the standing car.
    /// </summary>
    public const float TireDeflection = WheelRadius * 0.07f;
    /// <summary>
    /// Height of the chassis' origin when the car stands on flat ground.
    /// </summary>
    public const float RideHeight = WheelRadius - TireDeflection;
    /// <summary>
    /// Turns of a differential's input shaft per turn of its ring gear.
    /// </summary>
    public const float FinalDriveRatio = 4;
    public const float HalfBase = 1.65f, HalfTrack = 1.45f;
    public const float MaximumServoAngle = 0.6f;
    /// <summary>
    /// Way that the weight of the car would compress its springs, measured at the wheel.
    /// </summary>
    public const float SuspensionSag = 0.2f;
    /// <summary>
    /// Speed of the motor's shaft without load, and its torque at rest.
    /// </summary>
    public const float FreeSpeed = 90 / WheelRadius * FinalDriveRatio, StallTorque = 110;

    //Suspension of the front left wheel. Other corners are mirrored.
    public static readonly Vector3 LowerInner = new(0.3f, -0.24f, HalfBase), LowerOuter = new(1, -0.26f, HalfBase);
    public static readonly Vector3 UpperInner = new(0.38f, 0.1f, HalfBase), UpperOuter = new(0.96f, 0.16f, HalfBase);
    public static readonly Vector3 KnuckleCenter = new(1.02f, -0.02f, HalfBase), WheelCenter = new(HalfTrack, 0, HalfBase);
    public static readonly Vector3 ShockTop = new(0.44f, 0.62f, HalfBase + 0.16f), ShockBottom = new(0.8f, -0.2f, HalfBase + 0.16f);
    //The ends of the tie rods lie on the lines between the ends of the arms. This keeps the wheels from steering when the suspension moves.
    public static readonly Vector3 TieInner = new(0.385f, 0.12f, 1.34f), TieOuter = new(0.964f, 0.12f, HalfBase - 0.28f);
    //Steering: the servo arm pushes a rod, which turns the left crank. A link connects it with the right crank and both tie rods.
    public static readonly Vector3 ServoAxle = new(0.66f, -0.18f, 0.35f), ServoArmTip = new(0.66f, 0.12f, 0.35f);
    public static readonly Vector3 CrankAxle = new(0.36f, 0.12f, 1.1f), CrankInput = new(0.66f, 0.12f, 1.1f), CrankOutput = new(0.36f, 0.12f, 1.34f);
    public static readonly Vector3 CenterDifferential = new(0, -0.05f, -0.2f), FrontDifferential = new(0, -0.05f, HalfBase), RearDifferential = new(0, -0.05f, -HalfBase);

    public struct Corner
    {
        public BodyHandle LowerArm, UpperArm, Knuckle, Wheel;
        public ConstraintHandle Shock;
        /// <summary>
        /// 1 or -1 for each axis along which the corner is mirrored.
        /// </summary>
        public Vector3 Side;
        public Vector3 ShockOffsetOnArm, TieOffsetOnKnuckle;
    }

    /// <summary>
    /// Solver settings for simulations with this car, together with timesteps of 1/288 s.
    /// </summary>
    /// <remarks>
    /// The servo holds the heavy wheels through a long chain of light parts. If the solver doesn't get a force through the whole chain within a substep, the rest of it arrives late and pushes in the wrong phase.
    /// With 4 substeps and 8 iterations, this added more energy than the joints took away: the front wheels of a car held in the air started to swing on their own, up to 40 degrees to each side.
    /// Short substeps help more than iterations: this costs twice as many solves as those settings, and the swinging dies out.
    /// </remarks>
    public static SolveDescription SolveDescription => new(4, 16);
    public override float StepDuration => 1 / 288f;

    /// <summary>
    /// Front left, front right, rear left, rear right.
    /// </summary>
    public Corner[] Corners { get; } = new Corner[4];
    public BodyHandle ServoArm { get; }
    /// <summary>
    /// The left crank consists of two levers. They only turn against each other when the wheels are hit harder than the servo saver holds.
    /// </summary>
    public BodyHandle InputCrank { get; }
    public BodyHandle OutputCrank { get; }
    public BodyHandle IdlerCrank { get; }
    public BodyHandle SteeringLink { get; }
    public BodyHandle MotorShaft { get; }
    public BodyHandle FrontShaft { get; }
    public BodyHandle RearShaft { get; }
    readonly ConstraintHandle servo, motor;
    /// <summary>
    /// Length of the shocks when the car stands on flat ground.
    /// </summary>
    public static float ShockLength => Vector3.Distance(ShockTop, ShockBottom);

    //Bepu's springs are defined by their frequency, which makes them softer for lighter bodies. The parts of this car are very light compared to the loads that they carry,
    //so their joints need frequencies far above what the solver can resolve. Such a joint is simply as hard as the solver can make it.
    static readonly SpringSettings suspensionSpring = new(500, 1), steeringSpring = new(1500, 1), servoSpring = new(5000, 1);
    const float CrankMass = 0.012f;

    static Vector3 Mirror(Vector3 position, Vector3 side) => position * side;

    //The solver never lets the light parts rest completely. Whether the car stands still is up to the chassis, so the other parts may tremble when it falls asleep.
    const float ChassisSleepThreshold = 0.02f, PartSleepThreshold = 0.3f;

    BodyHandle AddPart(in BodyInertia inertia, Vector3 position, TypedIndex shape = default, Quaternion? orientation = null)
    {
        RigidPose.MultiplyWithoutOverlap(new RigidPose(position, orientation ?? Quaternion.Identity), startPose, out var pose);
        var collidable = shape.Exists ? new CollidableDescription(shape, 0.3f) : default;
        var handle = simulation.Bodies.Add(BodyDescription.CreateDynamic(pose, inertia, collidable, new BodyActivityDescription(bodies.Count == 0 ? ChassisSleepThreshold : PartSleepThreshold)));
        bodies.Add((handle, pose));
        TotalMass += 1 / inertia.InverseMass;
        return handle;
    }

    BodyHandle AddPart(Vector3 size, float mass, Vector3 position) => AddPart(new Box(size.X, size.Y, size.Z).ComputeInertia(mass), position);

    ConstraintHandle Add<TDescription>(BodyHandle a, BodyHandle b, TDescription description) where TDescription : unmanaged, ITwoBodyConstraintDescription<TDescription>
    {
        ++JointCount;
        return simulation.Solver.Add(a, b, description);
    }

    Vector3 ToLocal(BodyHandle body, Vector3 position)
    {
        RigidPose.Transform(position, startPose, out var world);
        RigidPose.TransformByInverse(world, simulation.Bodies[body].Pose, out var local);
        return local;
    }

    void AddHinge(BodyHandle a, BodyHandle b, Vector3 position, Vector3 axisA, Vector3 axisB, SpringSettings? spring = null) => Add(a, b, new Hinge
    {
        LocalOffsetA = ToLocal(a, position), LocalHingeAxisA = axisA, LocalOffsetB = ToLocal(b, position), LocalHingeAxisB = axisB, SpringSettings = spring ?? suspensionSpring
    });

    void AddBall(BodyHandle a, BodyHandle b, Vector3 position, SpringSettings? spring = null) => Add(a, b, new BallSocket { LocalOffsetA = ToLocal(a, position), LocalOffsetB = ToLocal(b, position), SpringSettings = spring ?? suspensionSpring });

    /// <summary>
    /// Adds a massless rod with a ball joint at both ends.
    /// </summary>
    void AddRod(BodyHandle a, BodyHandle b, Vector3 start, Vector3 end) => Add(a, b, new DistanceServo(ToLocal(a, start), ToLocal(b, end), Vector3.Distance(start, end), steeringSpring));

    //X axis of the basis is where the angle is zero, Z is the axis of rotation.
    static Quaternion CreateTwistBasis(Vector3 x, Vector3 z)
    {
        Matrix3x3 basis;
        basis.X = x;
        basis.Y = Vector3.Cross(z, x);
        basis.Z = z;
        return QuaternionEx.CreateFromRotationMatrix(basis);
    }

    static TwistServo CreateServo(float angle) => new()
    {
        LocalBasisA = CreateTwistBasis(Vector3.UnitY, Vector3.UnitX),
        LocalBasisB = CreateTwistBasis(Vector3.UnitY, Vector3.UnitX),
        TargetAngle = angle,
        SpringSettings = servoSpring,
        //About as strong as a good hobby servo: 2.5 Nm. The speed is limited by moving the target: a limit in these settings would also limit the force on such a light arm.
        ServoSettings = new ServoSettings(float.MaxValue, 0, 250)
    };

    static AngularAxisMotor CreateMotor(float targetSpeed, float torque) => new() { LocalAxisA = Vector3.UnitZ, TargetVelocity = targetSpeed, Settings = new MotorSettings(torque, 1e-5f) };

    public static TypedIndex CreateChassisShape(Simulation simulation, BufferPool pool)
    {
        Span<(Vector3 Size, Vector3 Position)> boxes = stackalloc (Vector3, Vector3)[]
        {
            (new(1.5f, 0.05f, 1.9f), new(0, -0.32f, 0)), //plate
            (new(0.8f, 0.05f, 1), new(0, -0.32f, 1.4f)),
            (new(0.8f, 0.05f, 1), new(0, -0.32f, -1.4f)),
            (new(0.7f, 0.25f, 0.3f), new(0, -0.15f, 2.1f)), //bumper
            (new(0.95f, 0.75f, 0.1f), new(0, 0.3f, HalfBase + 0.16f)), //shock towers
            (new(0.95f, 0.75f, 0.1f), new(0, 0.3f, -HalfBase - 0.16f)),
            (new(1.6f, 0.05f, 0.5f), new(0, 1.12f, -2.15f)), //wing
        };
        Span<(Vector3 A, Vector3 B)> tubes = stackalloc (Vector3, Vector3)[CageTubes.Length];
        CageTubes.CopyTo(tubes);
        pool.Take<CompoundChild>(boxes.Length + tubes.Length, out var children);
        for (int i = 0; i < boxes.Length; ++i)
            children[i] = new CompoundChild(boxes[i].Position, simulation.Shapes.Add(new Box(boxes[i].Size.X, boxes[i].Size.Y, boxes[i].Size.Z)));
        for (int i = 0; i < tubes.Length; ++i)
        {
            var (a, b) = tubes[i];
            QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, Vector3.Normalize(b - a), out var orientation);
            children[boxes.Length + i] = new CompoundChild(new RigidPose((a + b) * 0.5f, orientation), simulation.Shapes.Add(new Capsule(CageRadius, Vector3.Distance(a, b))));
        }
        return simulation.Shapes.Add(new Compound(children));
    }

    public const float CageRadius = 0.045f;
    /// <summary>
    /// Center lines of the roll cage's tubes.
    /// </summary>
    public static readonly (Vector3 A, Vector3 B)[] CageTubes = CreateCage();

    static (Vector3, Vector3)[] CreateCage()
    {
        var tubes = new List<(Vector3, Vector3)>();
        for (int side = -1; side <= 1; side += 2)
        {
            Vector3 nose = new(0.3f * side, 0.2f, 2.05f), hood = new(0.42f * side, 0.36f, 0.75f), front = new(0.34f * side, 0.98f, -0.1f), back = new(0.34f * side, 0.98f, -0.75f),
                tail = new(0.3f * side, 0.5f, -1.75f), side1 = new(0.72f * side, -0.28f, 0.3f), side2 = new(0.72f * side, -0.28f, -0.7f);
            tubes.AddRange([(nose, hood), (hood, front), (front, back), (back, tail), (hood, side1), (back, side2)]);
        }
        foreach (var (y, z, x) in new[] { (0.2f, 2.05f, 0.3f), (0.36f, 0.75f, 0.42f), (0.98f, -0.1f, 0.34f), (0.98f, -0.75f, 0.34f), (0.5f, -1.75f, 0.3f) })
            tubes.Add((new(-x, y, z), new(x, y, z)));
        return tubes.ToArray();
    }

    public RcCar(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, in RigidPose pose) : base(simulation, pose)
    {
        //The battery and the motor lie on the plate, so the weight sits low whatever the shape of the cage.
        Chassis = AddPart(new Box(1, 0.6f, 3.2f).ComputeInertia(2.8f), default, CreateChassisShape(simulation, pool));
        //Parts of the car don't collide with each other.
        var filter = new SubgroupCollisionFilter(Chassis.Value, 0) { CollidableSubgroups = 0 };
        properties.Allocate(Chassis) = new CarBodyProperties { Friction = 0.4f, Filter = filter };

        var wheelShape = new Cylinder(WheelRadius, WheelWidth);
        var wheelShapeIndex = simulation.Shapes.Add(wheelShape);
        for (int i = 0; i < 4; ++i)
        {
            ref var corner = ref Corners[i];
            var side = corner.Side = GetSide(i);
            Vector3 lowerInner = Mirror(LowerInner, side), lowerOuter = Mirror(LowerOuter, side), upperInner = Mirror(UpperInner, side), upperOuter = Mirror(UpperOuter, side);
            corner.LowerArm = AddPart(new Vector3(0.7f, 0.08f, 0.4f), 0.05f, (lowerInner + lowerOuter) * 0.5f);
            corner.UpperArm = AddPart(new Vector3(0.6f, 0.06f, 0.3f), 0.03f, (upperInner + upperOuter) * 0.5f);
            corner.Knuckle = AddPart(new Vector3(0.2f, 0.45f, 0.3f), 0.06f, Mirror(KnuckleCenter, side));
            corner.Wheel = AddPart(wheelShape.ComputeInertia(WheelMass), Mirror(WheelCenter, side), wheelShapeIndex, WheelOrientation);
            properties.Allocate(corner.Wheel) = new CarBodyProperties { Friction = 1, Filter = filter };
        }

        ServoArm = AddPart(new Vector3(0.06f, 0.34f, 0.08f), ServoArmMass, (ServoAxle + ServoArmTip) * 0.5f);
        InputCrank = AddPart(new Vector3(0.34f, 0.05f, 0.1f), CrankMass, (CrankAxle + CrankInput) * 0.5f);
        OutputCrank = AddPart(new Vector3(0.1f, 0.05f, 0.28f), CrankMass, (CrankAxle + CrankOutput) * 0.5f);
        IdlerCrank = AddPart(new Vector3(0.1f, 0.05f, 0.28f), CrankMass, Mirror((CrankAxle + CrankOutput) * 0.5f, new Vector3(-1, 1, 1)));
        SteeringLink = AddPart(new Vector3(0.8f, 0.05f, 0.08f), CrankMass * 1.5f, CrankOutput * new Vector3(0, 1, 1));

        //Shafts can't collide with anything. The motor's inertia includes the gears that slow it down.
        MotorShaft = AddPart(new Sphere(0.35f).ComputeInertia(0.1f), CenterDifferential);
        FrontShaft = AddPart(new Sphere(0.2f).ComputeInertia(0.05f), (CenterDifferential + FrontDifferential) * 0.5f);
        RearShaft = AddPart(new Sphere(0.2f).ComputeInertia(0.05f), (CenterDifferential + RearDifferential) * 0.5f);

        //The springs carry everything but the wheels, the knuckles and half of the arms.
        for (int i = 0; i < 4; ++i)
            AddCorner(ref Corners[i], (TotalMass / 4 - WheelMass - 0.1f) * Gravity);

        AddHinge(Chassis, ServoArm, ServoAxle, Vector3.UnitX, Vector3.UnitX, steeringSpring);
        servo = Add(Chassis, ServoArm, CreateServo(0));
        AddRod(ServoArm, InputCrank, ServoArmTip, CrankInput);
        AddHinge(Chassis, InputCrank, CrankAxle, Vector3.UnitY, Vector3.UnitY, steeringSpring);
        AddHinge(Chassis, OutputCrank, CrankAxle, Vector3.UnitY, Vector3.UnitY, steeringSpring);
        AddHinge(Chassis, IdlerCrank, Mirror(CrankAxle, new Vector3(-1, 1, 1)), Vector3.UnitY, Vector3.UnitY, steeringSpring);
        AddHinge(OutputCrank, SteeringLink, CrankOutput, Vector3.UnitY, Vector3.UnitY, steeringSpring);
        AddBall(IdlerCrank, SteeringLink, Mirror(CrankOutput, new Vector3(-1, 1, 1)), steeringSpring);
        //The spring of the servo saver is preloaded, so both levers move as one until a hit exceeds the preload.
        Add(InputCrank, OutputCrank, new TwistServo
        {
            LocalBasisA = CreateTwistBasis(Vector3.UnitX, Vector3.UnitY),
            LocalBasisB = CreateTwistBasis(Vector3.UnitX, Vector3.UnitY),
            SpringSettings = servoSpring,
            ServoSettings = new ServoSettings(float.MaxValue, 0, 90)
        });

        AddHinge(Chassis, MotorShaft, CenterDifferential, Vector3.UnitZ, Vector3.UnitZ);
        AddHinge(Chassis, FrontShaft, (CenterDifferential + FrontDifferential) * 0.5f, Vector3.UnitZ, Vector3.UnitZ);
        AddHinge(Chassis, RearShaft, (CenterDifferential + RearDifferential) * 0.5f, Vector3.UnitZ, Vector3.UnitZ);
        motor = Add(MotorShaft, Chassis, CreateMotor(0, 0));
        AddDifferential(FrontShaft, RearShaft, MotorShaft, Vector3.UnitZ, 1, 0.15f);
        //Wheels are cylinders spinning about their local Y axis. With this sign, positive spin rolls the car toward +Z.
        AddDifferential(Corners[0].Wheel, Corners[1].Wheel, FrontShaft, -Vector3.UnitY, FinalDriveRatio, 0.1f);
        AddDifferential(Corners[2].Wheel, Corners[3].Wheel, RearShaft, -Vector3.UnitY, FinalDriveRatio, 0.1f);
    }

    void AddDifferential(BodyHandle a, BodyHandle b, BodyHandle input, Vector3 outputAxis, float ratio, float lockBias)
    {
        ++JointCount;
        simulation.Solver.Add(a, b, input, Chassis, new Differential(outputAxis, outputAxis, Vector3.UnitZ, ratio) { SpringSettings = new SpringSettings(200, 1), LockPreload = 2, LockBias = lockBias });
    }

    void AddCorner(ref Corner corner, float load)
    {
        var side = corner.Side;
        AddHinge(Chassis, corner.LowerArm, Mirror(LowerInner, side), Vector3.UnitZ, Vector3.UnitZ);
        AddHinge(Chassis, corner.UpperArm, Mirror(UpperInner, side), Vector3.UnitZ, Vector3.UnitZ);
        AddBall(corner.LowerArm, corner.Knuckle, Mirror(LowerOuter, side));
        AddBall(corner.UpperArm, corner.Knuckle, Mirror(UpperOuter, side));
        AddHinge(corner.Knuckle, corner.Wheel, Mirror(WheelCenter, side), Vector3.UnitX, -Vector3.UnitY);
        Vector3 tieInner = Mirror(TieInner, side), tieOuter = Mirror(TieOuter, side);
        AddRod(side.Z > 0 ? SteeringLink : Chassis, corner.Knuckle, tieInner, tieOuter);
        corner.TieOffsetOnKnuckle = ToLocal(corner.Knuckle, tieOuter);
        //Steering stop. Without it, a hard hit could turn a wheel so far that its tie rod flips over.
        if (side.Z > 0)
            Add(Chassis, corner.Knuckle, new SwingLimit { AxisLocalA = Vector3.UnitZ, AxisLocalB = Vector3.UnitZ, MaximumSwingAngle = 0.75f, SpringSettings = new SpringSettings(60, 1) });

        //The spring and the damper are given at the wheel, like they would be measured on a real car. The lever of the arm makes the shock stiffer than that.
        Vector3 top = Mirror(ShockTop, side), bottom = Mirror(ShockBottom, side), inner = Mirror(LowerInner, side);
        var direction = Vector3.Normalize(top - bottom);
        var arm = bottom - inner;
        var leverRatio = MathF.Abs(arm.X * direction.Y - arm.Y * direction.X) / MathF.Abs(LowerOuter.X - LowerInner.X);
        const float dampingRatio = 0.4f;
        var stiffness = load / SuspensionSag;
        var damping = 2 * dampingRatio * MathF.Sqrt(stiffness * load / Gravity);
        stiffness /= leverRatio * leverRatio;
        damping /= leverRatio * leverRatio;
        RigidPose.Transform(top, startPose, out var worldTop);
        RigidPose.Transform(bottom, startPose, out var worldBottom);
        var mass = GetEffectiveMass(Chassis, corner.LowerArm, worldTop, worldBottom, Vector3.Normalize(worldBottom - worldTop));
        var angularFrequency = MathF.Sqrt(stiffness / mass);
        var spring = new SpringSettings(angularFrequency / MathF.Tau, damping / (2 * mass * angularFrequency));
        corner.ShockOffsetOnArm = ToLocal(corner.LowerArm, bottom);
        corner.Shock = Add(Chassis, corner.LowerArm, new DistanceServo(top, corner.ShockOffsetOnArm, ShockLength + load / leverRatio / stiffness, spring));
        //Ends of the travel.
        Add(Chassis, corner.LowerArm, new DistanceLimit(top, corner.ShockOffsetOnArm, ShockLength - 0.24f, ShockLength + 0.15f, new SpringSettings(60, 1)));
    }

    public override BodyHandle GetWheel(int corner) => Corners[corner].Wheel;

    public override void GetPartPoses(float weight, Span<RigidPose> poses)
    {
        for (int i = 0; i < bodies.Count; ++i)
            poses[i] = GetBodyPose(i, weight);
    }

    public override void Steer(float servoAngle, float dt)
    {
        //60 degrees in 0.1 s.
        var step = 10 * dt;
        ServoTarget += Math.Clamp(Math.Clamp(servoAngle, -MaximumServoAngle, MaximumServoAngle) - ServoTarget, -step, step);
        simulation.Solver.ApplyDescription(servo, CreateServo(ServoTarget));
    }

    public override void Drive(float throttle, bool brake)
    {
        if (brake)
        {
            simulation.Solver.ApplyDescription(motor, CreateMotor(0, 60));
            return;
        }
        if (throttle == 0)
        {
            //The magnets of the motor hold a little.
            simulation.Solver.ApplyDescription(motor, CreateMotor(0, 5));
            return;
        }
        var direction = MathF.Sign(throttle);
        var speed = Vector3.Dot(simulation.Bodies[MotorShaft].Velocity.Angular - Body.Velocity.Angular, QuaternionEx.Transform(Vector3.UnitZ, Body.Pose.Orientation)) * direction;
        var torque = StallTorque * MathF.Abs(throttle) * Math.Clamp(1 - speed / FreeSpeed, 0, 1);
        simulation.Solver.ApplyDescription(motor, CreateMotor(FreeSpeed * direction, torque));
    }

    public Vector3 ToWorld(BodyHandle body, Vector3 local)
    {
        RigidPose.Transform(local, simulation.Bodies[body].Pose, out var world);
        return world;
    }

    public override float GetServoAngle()
    {
        var up = GetDirection(ServoArm, Vector3.UnitY);
        return MathF.Atan2(up.Z, up.Y);
    }

    public override float GetSteeringAngle(int corner)
    {
        var forward = GetDirection(Corners[corner].Knuckle, Vector3.UnitZ);
        return MathF.Atan2(forward.X, forward.Z);
    }

    /// <summary>
    /// How far the lever that the servo pushes and the one that steers the wheels are turned against each other.
    /// </summary>
    public float GetSaverAngle()
    {
        Vector3 input = GetDirection(InputCrank, Vector3.UnitZ), output = GetDirection(OutputCrank, Vector3.UnitZ);
        return MathF.Asin(Math.Clamp(Vector3.Cross(input, output).Y, -1, 1));
    }

    public float GetShockLength(in Corner corner) => Vector3.Distance(ToWorld(Chassis, Mirror(ShockTop, corner.Side)), ToWorld(corner.LowerArm, corner.ShockOffsetOnArm));

    /// <summary>
    /// Largest distance between the two halves of any ball joint or hinge of the suspension and the steering.
    /// </summary>
    public override float GetJointError()
    {
        var error = 0f;
        void Check(BodyHandle a, BodyHandle b, Vector3 position)
        {
            //Local positions come from the start, where all parts fit together.
            RigidPose.Transform(position, startPose, out var world);
            Vector3 Follow(BodyHandle body)
            {
                foreach (var (handle, start) in bodies)
                {
                    if (handle.Value == body.Value)
                    {
                        RigidPose.TransformByInverse(world, start, out var local);
                        return ToWorld(body, local);
                    }
                }
                return default;
            }
            error = MathF.Max(error, Vector3.Distance(Follow(a), Follow(b)));
        }
        foreach (var corner in Corners)
        {
            Check(Chassis, corner.LowerArm, Mirror(LowerInner, corner.Side));
            Check(Chassis, corner.UpperArm, Mirror(UpperInner, corner.Side));
            Check(corner.LowerArm, corner.Knuckle, Mirror(LowerOuter, corner.Side));
            Check(corner.UpperArm, corner.Knuckle, Mirror(UpperOuter, corner.Side));
            Check(corner.Knuckle, corner.Wheel, Mirror(WheelCenter, corner.Side));
        }
        Check(Chassis, ServoArm, ServoAxle);
        Check(Chassis, InputCrank, CrankAxle);
        Check(Chassis, OutputCrank, CrankAxle);
        Check(OutputCrank, SteeringLink, CrankOutput);
        Check(IdlerCrank, SteeringLink, Mirror(CrankOutput, new Vector3(-1, 1, 1)));
        return error;
    }
}
