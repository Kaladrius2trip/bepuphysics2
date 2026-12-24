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
/// A trailer with one axle on leaf springs that a <see cref="MonsterTruck"/> pulls, loaded with crates that nothing but the walls and friction hold. One unit is 10 cm.
/// </summary>
/// <remarks>
/// <para>The hitch is a ball joint, so the trailer steers, pitches and rolls on its own. The axle is located like those of the truck: it slides up and down below the bed and rolls, but can't turn in any other way.</para>
/// <para>The origin of the bed is the middle of its floor. The hitch lies ahead of it at +Z, the axle a bit behind it, so a part of the load rests on the truck. Without that, a trailer starts to sway.</para>
/// </remarks>
public sealed class Trailer
{
    public const float WheelRadius = 7, WheelWidth = 7, HalfTrack = 15.5f;
    /// <summary>
    /// How far the tires are compressed when the loaded trailer stands.
    /// </summary>
    const float TireDeflection = 0.7f;
    /// <summary>
    /// Height of the bed's origin above the ground when the loaded trailer stands.
    /// </summary>
    public const float RideHeight = 13;
    /// <summary>
    /// Place of the axle in the space of the bed when the loaded trailer stands.
    /// </summary>
    public static readonly Vector3 AxlePosition = new(0, WheelRadius - TireDeflection - RideHeight, -3);
    /// <summary>
    /// Place of the hitch in the space of the truck's chassis. It lies behind the wheels, so the trailer can swing far to the side.
    /// </summary>
    public static readonly Vector3 HitchOnTruck = new(0, -3, -30);
    /// <summary>
    /// Place of the hitch in the space of the bed.
    /// </summary>
    public static readonly Vector3 HitchOnBed = new(0, MonsterTruck.RideHeight + HitchOnTruck.Y - RideHeight, 33);
    /// <summary>
    /// Largest angle between the truck and the trailer. It keeps the bed about 10 degrees away from the rear wheels of the truck.
    /// </summary>
    const float MaximumHitchAngle = 1.13f;

    public const float InnerWidth = 19, InnerLength = 32, WallThickness = 0.8f, FloorThickness = 0.8f, WallHeight = 9;
    public const float CrateSize = 6;
    const float CrateSpacing = CrateSize + 0.1f;

    const float BedMass = 70, AxleMass = 20, WheelMass = 15, CrateMass = 5;
    const int CrateColumns = 3, BottomRows = 5, TopRows = 3;
    public const int CrateCount = CrateColumns * (BottomRows + TopRows);

    /// <summary>
    /// Distance of the springs from the middle of the axle.
    /// </summary>
    public const float SpringX = 8;
    /// <summary>
    /// Travel of the axle at the springs, down and up from its place below the loaded trailer, until it reaches the rubber stops.
    /// </summary>
    public const float Droop = 3, Bump = 3;
    /// <summary>
    /// Frequency at which the loaded bed bounces. Leaf springs are stiffer than the long coils of the truck, and the friction between the leaves damps them.
    /// </summary>
    const float SuspensionFrequency = 1.4f, SuspensionDamping = 0.3f;
    const float BrakeTorque = 45000, DragTorque = 300;

    static readonly SpringSettings jointSpring = new(60, 1);

    readonly Simulation simulation;
    readonly List<(BodyHandle Body, RigidPose Pose)> bodies = new();
    readonly BodyHandle[] wheels = new BodyHandle[2], crates = new BodyHandle[CrateCount];
    readonly ConstraintHandle[] brakes = new ConstraintHandle[2];
    float springMass;
    bool braking;

    /// <summary>
    /// Bodies of the trailer and the crates, with their poses at the start.
    /// </summary>
    public IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Bodies => bodies;
    public BodyHandle Bed { get; }
    public BodyHandle Axle { get; }
    /// <param name="index">0 for the left, 1 for the right.</param>
    public BodyHandle GetWheel(int index) => wheels[index];
    public ReadOnlySpan<BodyHandle> Crates => crates;

    /// <summary>
    /// Mass above one spring of the loaded trailer. The hitch carries the rest.
    /// </summary>
    static float CarriedMass => (BedMass + CrateCount * CrateMass) * HitchOnBed.Z / (HitchOnBed.Z - AxlePosition.Z) * 0.5f;

    static float GetSide(int index) => index == 0 ? 1 : -1;

    /// <summary>
    /// Creates the trailer behind a truck that stands straight.
    /// </summary>
    public Trailer(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, BodyHandle truck)
    {
        this.simulation = simulation;
        RigidPose.MultiplyWithoutOverlap(new RigidPose(HitchOnTruck - HitchOnBed), simulation.Bodies[truck].Pose, out var bedPose);
        BodyHandle Add(in BodyInertia inertia, in RigidPose local, TypedIndex shape, float friction)
        {
            RigidPose.MultiplyWithoutOverlap(local, bedPose, out var world);
            var handle = simulation.Bodies.Add(BodyDescription.CreateDynamic(world, inertia, new CollidableDescription(shape, 2), new BodyActivityDescription(0.03f)));
            bodies.Add((handle, world));
            properties.Allocate(handle) = new CarBodyProperties { Friction = friction };
            return handle;
        }

        const float outerWidth = InnerWidth + 2 * WallThickness, outerLength = InnerLength + 2 * WallThickness, wallY = FloorThickness * 0.5f + WallHeight * 0.5f;
        pool.Take<CompoundChild>(8, out var children);
        children[0] = new CompoundChild(RigidPose.Identity, simulation.Shapes.Add(new Box(outerWidth, FloorThickness, outerLength)));
        var sideWall = simulation.Shapes.Add(new Box(WallThickness, WallHeight, outerLength));
        var endWall = simulation.Shapes.Add(new Box(InnerWidth, WallHeight, WallThickness));
        var fender = simulation.Shapes.Add(new Box(8, 0.5f, 15));
        for (int i = 0; i < 2; ++i)
        {
            var side = GetSide(i);
            children[1 + i] = new CompoundChild(new Vector3((InnerWidth + WallThickness) * 0.5f * side, wallY, 0), sideWall);
            children[3 + i] = new CompoundChild(new Vector3(0, wallY, (InnerLength + WallThickness) * 0.5f * side), endWall);
            children[5 + i] = new CompoundChild(new Vector3(14.3f * side, 3.8f, AxlePosition.Z), fender);
        }
        children[7] = new CompoundChild(new Vector3(0, -1, 24.3f), simulation.Shapes.Add(new Box(3, 1.2f, 15))); //drawbar
        Bed = Add(new Box(outerWidth, 6, outerLength + 6).ComputeInertia(BedMass), RigidPose.Identity, simulation.Shapes.Add(new Compound(children)), 0.6f);

        //The parts of the trailer ignore each other, but not the truck, which the bed can reach.
        var filter = new SubgroupCollisionFilter(Bed.Value, 0) { CollidableSubgroups = 0 };
        properties[Bed].Filter = filter;

        pool.Take<CompoundChild>(1, out var axleChildren);
        axleChildren[0] = new CompoundChild(new RigidPose(default, RcCarBase.WheelOrientation), simulation.Shapes.Add(new Capsule(1.2f, 20)));
        Axle = Add(new Box(24, 3, 3).ComputeInertia(AxleMass), AxlePosition, simulation.Shapes.Add(new Compound(axleChildren)), 0.4f);
        properties[Axle].Filter = filter;

        var wheelShape = new Cylinder(WheelRadius, WheelWidth);
        var wheelShapeIndex = simulation.Shapes.Add(wheelShape);
        for (int i = 0; i < 2; ++i)
        {
            wheels[i] = Add(wheelShape.ComputeInertia(WheelMass), new RigidPose(AxlePosition + new Vector3(HalfTrack * GetSide(i), 0, 0), RcCarBase.WheelOrientation), wheelShapeIndex, 1);
            properties[wheels[i]].Filter = filter;
        }

        simulation.Solver.Add(truck, Bed, new BallSocket { LocalOffsetA = HitchOnTruck, LocalOffsetB = HitchOnBed, SpringSettings = jointSpring });
        simulation.Solver.Add(truck, Bed, new SwingLimit { AxisLocalA = Vector3.UnitZ, AxisLocalB = Vector3.UnitZ, MaximumSwingAngle = MaximumHitchAngle, SpringSettings = new SpringSettings(20, 1) });
        simulation.Solver.Add(Bed, Axle, new PointOnLineServo { LocalDirection = Vector3.UnitY, LocalOffsetA = AxlePosition, ServoSettings = ServoSettings.Default, SpringSettings = jointSpring });
        //Leaves only the rotation around the trailer's long axis.
        simulation.Solver.Add(Bed, Axle, new AngularHinge { LocalHingeAxisA = Vector3.UnitZ, LocalHingeAxisB = Vector3.UnitZ, SpringSettings = jointSpring });
        for (int i = 0; i < 2; ++i)
        {
            Vector3 onAxle = new(SpringX * GetSide(i), 0, 0), onBed = AxlePosition + onAxle;
            RigidPose.Transform(onBed, bedPose, out var springPosition);
            springMass = RcCarBase.GetEffectiveMass(simulation, Bed, Axle, springPosition, springPosition, QuaternionEx.Transform(Vector3.UnitY, bedPose.Orientation));
            var angularFrequency = SuspensionFrequency * MathF.Tau;
            var stiffness = CarriedMass * angularFrequency * angularFrequency;
            simulation.Solver.Add(Bed, Axle, new LinearAxisServo
            {
                LocalPlaneNormal = Vector3.UnitY,
                LocalOffsetA = onBed,
                LocalOffsetB = onAxle,
                //Preload that carries the loaded trailer.
                TargetOffset = -CarriedMass * MonsterTruck.Gravity / stiffness,
                ServoSettings = ServoSettings.Default,
                SpringSettings = CreateSpringSettings(stiffness, SuspensionDamping)
            });
            simulation.Solver.Add(Bed, Axle, new LinearAxisLimit
            {
                LocalAxis = Vector3.UnitY,
                LocalOffsetA = onBed,
                LocalOffsetB = onAxle,
                MinimumOffset = -Droop,
                MaximumOffset = Bump,
                SpringSettings = CreateSpringSettings(CarriedMass * 900, 0.6f)
            });
            simulation.Solver.Add(Axle, wheels[i], new Hinge
            {
                LocalOffsetA = new Vector3(HalfTrack * GetSide(i), 0, 0),
                LocalHingeAxisA = Vector3.UnitX,
                LocalHingeAxisB = -Vector3.UnitY,
                SpringSettings = jointSpring
            });
            brakes[i] = simulation.Solver.Add(Axle, wheels[i], CreateBrake(DragTorque));
        }

        var crate = new Box(CrateSize, CrateSize, CrateSize);
        var crateShape = simulation.Shapes.Add(crate);
        for (int i = 0; i < CrateCount; ++i)
        {
            var top = i >= CrateColumns * BottomRows;
            int row = i / CrateColumns - (top ? BottomRows : 0), rows = top ? TopRows : BottomRows;
            var position = new Vector3((i % CrateColumns - (CrateColumns - 1) * 0.5f) * CrateSpacing, FloorThickness * 0.5f + CrateSize * (top ? 1.5f : 0.5f), (row - (rows - 1) * 0.5f) * CrateSpacing);
            crates[i] = Add(crate.ComputeInertia(CrateMass), position, crateShape, 0.8f);
            properties[crates[i]].Filter = new SubgroupCollisionFilter(crates[i].Value, 0);
        }
    }

    /// <summary>
    /// Bepu's springs are relative to the mass that they move, which depends on the levers. This converts from regular units.
    /// </summary>
    SpringSettings CreateSpringSettings(float stiffness, float dampingRatio)
    {
        var angularFrequency = MathF.Sqrt(stiffness / springMass);
        var damping = 2 * dampingRatio * MathF.Sqrt(stiffness * CarriedMass);
        return new SpringSettings(angularFrequency / MathF.Tau, damping / (2 * springMass * angularFrequency));
    }

    static AngularAxisMotor CreateBrake(float torque) => new() { LocalAxisA = Vector3.UnitX, Settings = new MotorSettings(torque, 1e-5f) };

    /// <summary>
    /// Presses or releases the brakes of the trailer.
    /// </summary>
    public void Brake(bool value)
    {
        if (braking == value)
            return;
        braking = value;
        foreach (var brake in brakes)
            simulation.Solver.ApplyDescription(brake, CreateBrake(braking ? BrakeTorque : DragTorque));
    }

    /// <summary>
    /// How far a spring is compressed from its length below the loaded trailer.
    /// </summary>
    public float GetTravel(int index)
    {
        RigidPose.Transform(new Vector3(SpringX * GetSide(index), 0, 0), simulation.Bodies[Axle].Pose, out var world);
        RigidPose.TransformByInverse(world, simulation.Bodies[Bed].Pose, out var local);
        return local.Y - AxlePosition.Y;
    }

    /// <summary>
    /// Angle between the truck and the trailer, positive when the trailer points further to the left.
    /// </summary>
    public float GetHitchAngle(BodyHandle truck)
    {
        var forward = QuaternionEx.Transform(QuaternionEx.Transform(Vector3.UnitZ, simulation.Bodies[Bed].Pose.Orientation), QuaternionEx.Conjugate(simulation.Bodies[truck].Pose.Orientation));
        return MathF.Atan2(forward.X, forward.Z);
    }

    /// <summary>
    /// Counts the crates that are still on the bed.
    /// </summary>
    public int CountLoadedCrates()
    {
        var count = 0;
        var bed = simulation.Bodies[Bed].Pose;
        foreach (var crate in crates)
        {
            RigidPose.TransformByInverse(simulation.Bodies[crate].Pose.Position, bed, out var local);
            if (MathF.Abs(local.X) < InnerWidth * 0.5f && MathF.Abs(local.Z) < InnerLength * 0.5f && local.Y is > 0 and < 4 * CrateSize)
                ++count;
        }
        return count;
    }

    /// <summary>
    /// Tires of the trailer, for use with <see cref="Tires"/>.
    /// </summary>
    public static TireDescription CreateTireDescription()
    {
        var tire = TireDescription.Create(WheelRadius, WheelWidth, (CarriedMass + AxleMass * 0.5f + WheelMass) * MonsterTruck.Gravity, TireDeflection);
        //The defaults assume that one unit is a meter.
        tire.DampingTime = 0.24f / MathF.Sqrt(1.5f * MonsterTruck.Gravity / TireDeflection);
        tire.SlidingSpeed = 30;
        tire.RelaxationLength = 3;
        tire.RimRadius = WheelRadius * 0.5f;
        tire.RollingResistance = 0.02f;
        return tire;
    }
}
