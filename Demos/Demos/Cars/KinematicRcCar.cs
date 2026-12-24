using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;

namespace Demos.Demos.Cars;

/// <summary>
/// The car of <see cref="RcCar"/> with physics only where it matters: the chassis, the wheels, the springs, and the torque of the differentials. All other parts are animated from the state of these.
/// </summary>
/// <remarks>
/// <para>Every wheel slides up and down in the chassis on a spring. The steering linkage is solved with a few angles per timestep, which gives the front wheels the same steering angles as the simulated linkage.
/// So the servo always wins against the ground: hits at the wheels don't turn them.</para>
/// <para>The front and the rear differential are constraints. The center differential doesn't need a body or a constraint: it only decides how much of the motor's torque goes to each axle.</para>
/// <para>The arms, the shocks and the shafts only follow the wheels. They are computed when they are drawn, not in every timestep.</para>
/// </remarks>
public sealed class KinematicRcCar : RcCarBase
{
    /// <summary>
    /// Mass of a wheel with the knuckle and half of the arms, and of everything else. The sums are those of <see cref="RcCar"/>.
    /// </summary>
    const float UnsprungMass = RcCar.WheelMass + 0.1f, SprungMass = 5.1345f - 4 * UnsprungMass;
    /// <summary>
    /// Travel of the wheel, down and up from its place on the standing car, until it reaches the rubber stops. The stops give way too, so a hard landing pushes the wheel a little further.
    /// </summary>
    public const float Droop = 0.35f, Bump = 0.3f;
    const float StopStiffness = 4, StopDamping = 0.5f;
    /// <summary>
    /// Even softer springs let the wheels rest on their stops for much of the course: about 7% of the time with this stiffness, 20% with half of it.
    /// </summary>
    public const float DefaultStiffness = 0.2f, DefaultDamping = 0.4f;
    /// <summary>
    /// The wheels turn about the line through the ball joints, which is practically vertical.
    /// </summary>
    static readonly Vector3 SteeringAxis = new((RcCar.LowerOuter.X + RcCar.UpperOuter.X) * 0.5f, 0, RcCar.HalfBase);

    /// <remarks>
    /// Without chains of light parts, one iteration is enough. The car also drives the whole course with a single substep, but the wheels are guided more precisely with a few.
    /// </remarks>
    public static SolveDescription SolveDescription => new(1, 4);
    public override float StepDuration => 1 / 144f;

    static readonly SpringSettings jointSpring = new(60, 1);

    readonly BodyHandle[] wheels = new BodyHandle[4];
    readonly ConstraintHandle[] tracks = new ConstraintHandle[4], hinges = new ConstraintHandle[4], differentials = new ConstraintHandle[2];
    readonly ConstraintHandle[] springs = new ConstraintHandle[4], stops = new ConstraintHandle[4];
    float cornerMass;
    readonly float[] steeringAngles = new float[4];
    float previousServoAngle;

    public override BodyHandle GetWheel(int corner) => wheels[corner];

    public KinematicRcCar(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, in RigidPose pose) : base(simulation, pose)
    {
        BodyHandle Add(in BodyInertia inertia, in RigidPose local, TypedIndex shape)
        {
            RigidPose.MultiplyWithoutOverlap(local, startPose, out var world);
            var handle = simulation.Bodies.Add(BodyDescription.CreateDynamic(world, inertia, new CollidableDescription(shape, 0.3f), new BodyActivityDescription(0.02f)));
            bodies.Add((handle, world));
            TotalMass += 1 / inertia.InverseMass;
            return handle;
        }
        Chassis = Add(new Box(1, 0.6f, 3.2f).ComputeInertia(SprungMass), RigidPose.Identity, RcCar.CreateChassisShape(simulation, pool));
        var filter = new SubgroupCollisionFilter(Chassis.Value, 0) { CollidableSubgroups = 0 };
        properties.Allocate(Chassis) = new CarBodyProperties { Friction = 0.4f, Filter = filter };
        var wheelShape = new Cylinder(RcCar.WheelRadius, RcCar.WheelWidth);
        var wheelShapeIndex = simulation.Shapes.Add(wheelShape);
        var wheelInertia = wheelShape.ComputeInertia(RcCar.WheelMass);
        wheelInertia.InverseMass = 1 / UnsprungMass;
        //The motor and the shafts turn with the wheels, FinalDriveRatio times as fast.
        const float drivetrainInertia = 0.026f;
        wheelInertia.InverseInertiaTensor.YY = 1 / (1 / wheelInertia.InverseInertiaTensor.YY + drivetrainInertia);
        for (int i = 0; i < 4; ++i)
        {
            wheels[i] = Add(wheelInertia, GetStandingPose(RcCarPart.Wheel(i)), wheelShapeIndex);
            properties.Allocate(wheels[i]) = new CarBodyProperties { Friction = 1, Filter = filter };
        }

        for (int i = 0; i < 4; ++i)
        {
            tracks[i] = simulation.Solver.Add(Chassis, wheels[i], CreateTrack(i));
            hinges[i] = simulation.Solver.Add(Chassis, wheels[i], CreateHinge(i));
            var worldCenter = simulation.Bodies[wheels[i]].Pose.Position;
            cornerMass = GetEffectiveMass(Chassis, wheels[i], worldCenter, worldCenter, QuaternionEx.Transform(Vector3.UnitY, startPose.Orientation));
            springs[i] = simulation.Solver.Add(Chassis, wheels[i], CreateSpring(i));
            stops[i] = simulation.Solver.Add(Chassis, wheels[i], CreateStop(i));
        }
        for (int i = 0; i < 2; ++i)
            differentials[i] = simulation.Solver.Add(wheels[i * 2], wheels[i * 2 + 1], Chassis, CreateDifferential(0, 0));
        JointCount = 4 * 4 + 2;
    }

    /// <summary>
    /// Wheel center in the space of the chassis, for a wheel that is steered but at its height on the standing car.
    /// </summary>
    Vector3 GetWheelCenter(int corner)
    {
        var side = GetSide(corner);
        var center = RcCar.WheelCenter * side;
        var axis = SteeringAxis * side;
        return axis + QuaternionEx.Transform(center - axis, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, steeringAngles[corner]));
    }

    /// <summary>
    /// Weight that each spring carries when the car stands.
    /// </summary>
    static float Load => SprungMass / 4 * RcCar.Gravity;

    /// <summary>
    /// Force of a spring per distance that its wheel moves, relative to that of <see cref="RcCar"/>. The car stands at the same height with any value.
    /// </summary>
    public float SuspensionStiffness { get; private set; } = DefaultStiffness;
    /// <summary>
    /// Damping of the springs. At 1, the body returns to its height without swinging.
    /// </summary>
    public float SuspensionDamping { get; private set; } = DefaultDamping;

    public void SetSuspension(float stiffness, float damping)
    {
        SuspensionStiffness = stiffness;
        SuspensionDamping = damping;
        simulation.Awakener.AwakenBody(Chassis);
        for (int i = 0; i < 4; ++i)
            simulation.Solver.ApplyDescription(springs[i], CreateSpring(i));
    }

    /// <summary>
    /// How far a wheel is above its place on the standing car.
    /// </summary>
    public float GetTravel(int corner)
    {
        RigidPose.TransformByInverse(simulation.Bodies[wheels[corner]].Pose.Position, Body.Pose, out var local);
        return local.Y;
    }

    /// <summary>
    /// Bepu's springs are relative to the mass that they move, which changes with the lever between the wheel and the center of the chassis. This converts from regular units.
    /// </summary>
    SpringSettings CreateSpringSettings(float stiffness, float dampingRatio)
    {
        var angularFrequency = MathF.Sqrt(stiffness / cornerMass);
        var damping = 2 * dampingRatio * MathF.Sqrt(stiffness * SprungMass / 4);
        return new SpringSettings(angularFrequency / MathF.Tau, damping / (2 * cornerMass * angularFrequency));
    }

    LinearAxisServo CreateSpring(int corner)
    {
        var stiffness = SuspensionStiffness * Load / RcCar.SuspensionSag;
        return new()
        {
            LocalPlaneNormal = Vector3.UnitY,
            LocalOffsetA = RcCar.WheelCenter * GetSide(corner),
            //Preload: the spring carries the standing car at the same height, however soft it is.
            TargetOffset = -Load / stiffness,
            ServoSettings = ServoSettings.Default,
            SpringSettings = CreateSpringSettings(stiffness, SuspensionDamping)
        };
    }

    LinearAxisLimit CreateStop(int corner) => new()
    {
        LocalAxis = Vector3.UnitY,
        LocalOffsetA = RcCar.WheelCenter * GetSide(corner),
        MinimumOffset = -Droop,
        MaximumOffset = Bump,
        SpringSettings = CreateSpringSettings(StopStiffness * Load / RcCar.SuspensionSag, StopDamping)
    };

    PointOnLineServo CreateTrack(int corner) => new()
    {
        LocalDirection = Vector3.UnitY,
        LocalOffsetA = GetWheelCenter(corner),
        ServoSettings = ServoSettings.Default,
        SpringSettings = jointSpring
    };

    AngularHinge CreateHinge(int corner) => new()
    {
        LocalHingeAxisA = QuaternionEx.Transform(Vector3.UnitX, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, steeringAngles[corner])),
        LocalHingeAxisB = -Vector3.UnitY,
        SpringSettings = jointSpring
    };

    //Wheels are cylinders spinning about their local Y axis. With this sign, positive spin rolls the car toward +Z.
    static DifferentialMotor CreateDifferential(float targetSpeed, float torque) =>
        new(-Vector3.UnitY, -Vector3.UnitY, targetSpeed, new MotorSettings(torque, 1e-5f)) { LockPreload = 2, LockBias = 0.1f };

    /// <summary>
    /// Turns a lever about the Y axis until its end is at a given distance from a point.
    /// </summary>
    /// <param name="lever">Lever at rest, from the axis to its end.</param>
    /// <param name="target">Point relative to the axis.</param>
    static float SolveLever(Vector3 lever, Vector3 target, float length)
    {
        //|target - turned lever| = length leads to a * cos(angle) + b * sin(angle) = c.
        var a = lever.X * target.X + lever.Z * target.Z;
        var b = lever.Z * target.X - lever.X * target.Z;
        var height = target.Y - lever.Y;
        var c = 0.5f * (lever.X * lever.X + lever.Z * lever.Z + target.X * target.X + target.Z * target.Z + height * height - length * length);
        var middle = MathF.Atan2(b, a);
        var offset = MathF.Acos(Math.Clamp(c / MathF.Sqrt(a * a + b * b), -1, 1));
        //Of the two solutions, the one closer to rest is on the side where the linkage was built.
        float first = MathF.IEEERemainder(middle - offset, MathF.Tau), second = MathF.IEEERemainder(middle + offset, MathF.Tau);
        return MathF.Abs(first) < MathF.Abs(second) ? first : second;
    }

    static Quaternion TurnY(float angle) => QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, angle);

    /// <summary>
    /// Angle of the cranks for an angle of the servo.
    /// </summary>
    static float GetCrankAngle(float servoAngle)
    {
        var tip = RcCar.ServoAxle + QuaternionEx.Transform(RcCar.ServoArmTip - RcCar.ServoAxle, QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, servoAngle));
        return SolveLever(RcCar.CrankInput - RcCar.CrankAxle, tip - RcCar.CrankAxle, Vector3.Distance(RcCar.ServoArmTip, RcCar.CrankInput));
    }

    /// <summary>
    /// Way of the steering link for an angle of the cranks. Both cranks are equal, so the link doesn't turn.
    /// </summary>
    static Vector3 GetLinkOffset(float crankAngle)
    {
        var lever = RcCar.CrankOutput - RcCar.CrankAxle;
        return QuaternionEx.Transform(lever, TurnY(crankAngle)) - lever;
    }

    public override void Steer(float servoAngle, float dt)
    {
        //60 degrees in 0.1 s.
        var step = 10 * dt;
        var next = ServoTarget + Math.Clamp(Math.Clamp(servoAngle, -RcCar.MaximumServoAngle, RcCar.MaximumServoAngle) - ServoTarget, -step, step);
        if (next == ServoTarget)
            return;
        ServoTarget = next;
        ApplySteering();
    }

    void ApplySteering()
    {
        var linkOffset = GetLinkOffset(GetCrankAngle(ServoTarget));
        for (int i = 0; i < 2; ++i)
        {
            var side = GetSide(i);
            Vector3 axis = SteeringAxis * side, inner = RcCar.TieInner * side, outer = RcCar.TieOuter * side;
            steeringAngles[i] = SolveLever(outer - axis, inner + linkOffset - axis, Vector3.Distance(inner, outer));
            simulation.Solver.ApplyDescription(tracks[i], CreateTrack(i));
            simulation.Solver.ApplyDescription(hinges[i], CreateHinge(i));
        }
    }

    float GetSpin(int corner) => Vector3.Dot(simulation.Bodies[wheels[corner]].Velocity.Angular - Body.Velocity.Angular, QuaternionEx.Transform(-Vector3.UnitY, simulation.Bodies[wheels[corner]].Pose.Orientation));

    public override void Drive(float throttle, bool brake)
    {
        const float ratio = RcCar.FinalDriveRatio;
        if (brake || throttle == 0)
        {
            //The magnets of the motor hold a little even without the brake.
            var torque = (brake ? 60 : 5) * ratio * 0.5f;
            foreach (var differential in differentials)
                simulation.Solver.ApplyDescription(differential, CreateDifferential(0, torque));
            return;
        }
        float front = (GetSpin(0) + GetSpin(1)) * 0.5f, rear = (GetSpin(2) + GetSpin(3)) * 0.5f;
        var direction = MathF.Sign(throttle);
        var speed = (front + rear) * 0.5f * ratio * direction;
        var motorTorque = RcCar.StallTorque * MathF.Abs(throttle) * Math.Clamp(1 - speed / RcCar.FreeSpeed, 0, 1);
        //Center differential: both axles get the same torque. Its friction moves some of it from the faster to the slower axle, at most as much as makes them equally fast.
        const float lockPreload = 2, lockBias = 0.15f;
        var friction = MathF.Min((lockPreload + lockBias * motorTorque) * ratio, MathF.Abs(front - rear) * axleInertia / StepDuration * 0.25f) * MathF.Sign(front - rear);
        var half = motorTorque * ratio * 0.5f * direction;
        ApplyTorque(0, half - friction);
        ApplyTorque(1, half + friction);
    }

    const float axleInertia = 0.25f;

    //The motor of the constraint never reaches this speed, so it always delivers all of the torque.
    void ApplyTorque(int axle, float torque) => simulation.Solver.ApplyDescription(differentials[axle], CreateDifferential(MathF.Sign(torque) * 1e4f, MathF.Abs(torque)));

    public override void Place(in RigidPose pose)
    {
        base.Place(pose);
        ApplySteering();
    }

    public override void RecordPoses()
    {
        base.RecordPoses();
        previousServoAngle = ServoTarget;
    }

    public override float GetServoAngle() => ServoTarget;

    public override float GetSteeringAngle(int corner)
    {
        var axle = GetDirection(wheels[corner], -Vector3.UnitY);
        return MathF.Atan2(-axle.Z, axle.X);
    }

    /// <summary>
    /// Pose of a part that is turned about a point from its place on the standing car.
    /// </summary>
    static RigidPose TurnAround(int part, Vector3 center, Quaternion turn) => new(center + QuaternionEx.Transform(GetStandingPose(part).Position - center, turn), turn);

    /// <summary>
    /// Finds the poses of the arms and the knuckle in the space of the chassis for a given height of the wheel.
    /// </summary>
    static void SolveWishbones(int corner, float wheelHeight, float steeringAngle, out RigidPose lowerArm, out RigidPose upperArm, out RigidPose knuckle)
    {
        var side = GetSide(corner);
        Vector3 lowerInner = RcCar.LowerInner * side, lowerOuter = RcCar.LowerOuter * side, upperInner = RcCar.UpperInner * side, upperOuter = RcCar.UpperOuter * side;
        Vector3 lower = lowerOuter - lowerInner, upper = upperOuter - upperInner, upright = upperOuter - lowerOuter, axle = RcCar.WheelCenter * side - lowerOuter;
        static Quaternion TurnZ(float angle) => QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, angle);
        static float GetAngle(Vector3 from, Vector3 to) => MathF.Atan2(from.X * to.Y - from.Y * to.X, from.X * to.X + from.Y * to.Y);
        float lowerAngle = 0, tilt = 0;
        Vector3 lowerBall = lowerOuter, upperBall = upperOuter;
        //Turn the lower arm until the wheel is at the right height. The arms and the upright always fit together.
        for (int i = 0; i < 4; ++i)
        {
            var error = wheelHeight - (lowerBall.Y + QuaternionEx.Transform(axle, TurnZ(tilt)).Y);
            lowerAngle += error / lower.X;
            lowerBall = lowerInner + QuaternionEx.Transform(lower, TurnZ(lowerAngle));
            //The upper ball joint is where the circles of the upper arm and of the upright meet.
            var between = lowerBall - upperInner;
            var distanceSquared = between.LengthSquared();
            var along = (upper.LengthSquared() - upright.LengthSquared() + distanceSquared) / (2 * distanceSquared);
            var across = MathF.Sqrt(MathF.Max(0, upper.LengthSquared() / distanceSquared - along * along));
            upperBall = upperInner + between * along + new Vector3(-between.Y, between.X, 0) * (across * side.X);
            tilt = GetAngle(upright, upperBall - lowerBall);
        }
        lowerArm = TurnAround(RcCarPart.LowerArm(corner), lowerInner, TurnZ(lowerAngle));
        upperArm = TurnAround(RcCarPart.UpperArm(corner), upperInner, TurnZ(GetAngle(upper, upperBall - upperInner)));
        knuckle.Orientation = QuaternionEx.Concatenate(QuaternionEx.CreateFromAxisAngle(Vector3.Normalize(upright), steeringAngle), TurnZ(tilt));
        knuckle.Position = lowerBall + QuaternionEx.Transform(RcCar.KnuckleCenter * side - lowerOuter, knuckle.Orientation);
    }

    public override void GetPartPoses(float weight, Span<RigidPose> poses)
    {
        poses[RcCarPart.Chassis] = RigidPose.Identity;
        var chassis = GetBodyPose(0, weight);
        RigidPose.Invert(chassis, out var toChassis);
        //Everything is computed in the space of the chassis first.
        Span<float> turns = stackalloc float[4];
        for (int i = 0; i < 4; ++i)
        {
            var side = GetSide(i);
            RigidPose.MultiplyWithoutOverlap(GetBodyPose(i + 1, weight), toChassis, out var wheel);
            var x = QuaternionEx.Transform(-Vector3.UnitY, wheel.Orientation);
            var z = Vector3.Normalize(Vector3.Cross(x, Vector3.UnitY));
            var spinReference = QuaternionEx.Transform(Vector3.UnitZ, wheel.Orientation);
            turns[i] = MathF.Atan2(-Vector3.Dot(spinReference, Vector3.Cross(z, x)), Vector3.Dot(spinReference, z));
            SolveWishbones(i, wheel.Position.Y, MathF.Atan2(-x.Z, x.X), out poses[RcCarPart.LowerArm(i)], out poses[RcCarPart.UpperArm(i)], out poses[RcCarPart.Knuckle(i)]);
            poses[RcCarPart.Wheel(i)] = wheel;
        }

        var servoAngle = float.Lerp(previousServoAngle, ServoTarget, weight);
        var crankAngle = GetCrankAngle(servoAngle);
        poses[RcCarPart.ServoArm] = TurnAround(RcCarPart.ServoArm, RcCar.ServoAxle, QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, servoAngle));
        poses[RcCarPart.InputCrank] = TurnAround(RcCarPart.InputCrank, RcCar.CrankAxle, TurnY(crankAngle));
        poses[RcCarPart.OutputCrank] = TurnAround(RcCarPart.OutputCrank, RcCar.CrankAxle, TurnY(crankAngle));
        poses[RcCarPart.IdlerCrank] = TurnAround(RcCarPart.IdlerCrank, RcCar.CrankAxle * new Vector3(-1, 1, 1), TurnY(crankAngle));
        poses[RcCarPart.SteeringLink] = GetStandingPose(RcCarPart.SteeringLink).Position + GetLinkOffset(crankAngle);

        //A differential's input turns with the average of its outputs. A full turn of one output moves the input by whole turns too, so the jump of the angle doesn't show.
        float front = (turns[0] + turns[1]) * 0.5f * RcCar.FinalDriveRatio, rear = (turns[2] + turns[3]) * 0.5f * RcCar.FinalDriveRatio;
        RigidPose GetShaft(int part, float turn) => new(GetStandingPose(part).Position, QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, turn));
        poses[RcCarPart.FrontShaft] = GetShaft(RcCarPart.FrontShaft, front);
        poses[RcCarPart.RearShaft] = GetShaft(RcCarPart.RearShaft, rear);
        poses[RcCarPart.MotorShaft] = GetShaft(RcCarPart.MotorShaft, (front + rear) * 0.5f);

        for (int i = 0; i < RcCarPart.Count; ++i)
        {
            var local = poses[i];
            RigidPose.MultiplyWithoutOverlap(local, chassis, out poses[i]);
        }
    }

    /// <summary>
    /// The wheels move on straight lines and the arms swing on circles, so this is how far the end of an animated axle is from the axis of its wheel.
    /// </summary>
    public override float GetJointError()
    {
        Span<RigidPose> poses = stackalloc RigidPose[RcCarPart.Count];
        GetPartPoses(1, poses);
        var error = 0f;
        for (int i = 0; i < 4; ++i)
        {
            RigidPose.Transform((RcCar.WheelCenter - RcCar.KnuckleCenter) * GetSide(i), poses[RcCarPart.Knuckle(i)], out var end);
            var wheel = poses[RcCarPart.Wheel(i)];
            error = MathF.Max(error, Vector3.Cross(end - wheel.Position, QuaternionEx.Transform(Vector3.UnitY, wheel.Orientation)).Length());
        }
        return error;
    }
}
