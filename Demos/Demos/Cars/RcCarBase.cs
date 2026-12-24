using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;

namespace Demos.Demos.Cars;

/// <summary>
/// Indices of the parts of the remote controlled car that <see cref="RcCarModel"/> draws.
/// </summary>
public static class RcCarPart
{
    public const int Chassis = 0;
    //Four corners with four parts each: front left, front right, rear left, rear right.
    public static int LowerArm(int corner) => 1 + corner * 4;
    public static int UpperArm(int corner) => 2 + corner * 4;
    public static int Knuckle(int corner) => 3 + corner * 4;
    public static int Wheel(int corner) => 4 + corner * 4;
    public const int ServoArm = 17, InputCrank = 18, OutputCrank = 19, IdlerCrank = 20, SteeringLink = 21, MotorShaft = 22, FrontShaft = 23, RearShaft = 24;
    public const int Count = 25;
}

/// <summary>
/// What the two versions of the remote controlled car have in common: <see cref="RcCar"/> simulates every part, <see cref="KinematicRcCar"/> only the chassis and the wheels.
/// </summary>
public abstract class RcCarBase
{
    protected readonly Simulation simulation;
    protected readonly RigidPose startPose;
    protected readonly List<(BodyHandle Body, RigidPose Pose)> bodies = new();

    /// <summary>
    /// Bodies of the car and their poses at the start, where all parts fit together. The first one is the chassis.
    /// </summary>
    public IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Parts => bodies;
    public BodyHandle Chassis { get; protected set; }
    public int JointCount { get; protected set; }
    public float TotalMass { get; protected set; }
    public float ServoTarget { get; protected set; }

    protected RcCarBase(Simulation simulation, in RigidPose pose)
    {
        this.simulation = simulation;
        startPose = pose;
    }

    /// <summary>
    /// 1 or -1 for each axis along which a corner is mirrored.
    /// </summary>
    public static Vector3 GetSide(int corner) => new(corner % 2 == 0 ? 1 : -1, 1, corner < 2 ? 1 : -1);

    /// <summary>
    /// Pose of a part of the standing car in the space of the chassis.
    /// </summary>
    public static RigidPose GetStandingPose(int part)
    {
        var mirror = new Vector3(-1, 1, 1);
        switch (part)
        {
            case RcCarPart.Chassis: return RigidPose.Identity;
            case RcCarPart.ServoArm: return (RcCar.ServoAxle + RcCar.ServoArmTip) * 0.5f;
            case RcCarPart.InputCrank: return (RcCar.CrankAxle + RcCar.CrankInput) * 0.5f;
            case RcCarPart.OutputCrank: return (RcCar.CrankAxle + RcCar.CrankOutput) * 0.5f;
            case RcCarPart.IdlerCrank: return (RcCar.CrankAxle + RcCar.CrankOutput) * 0.5f * mirror;
            case RcCarPart.SteeringLink: return RcCar.CrankOutput * new Vector3(0, 1, 1);
            case RcCarPart.MotorShaft: return RcCar.CenterDifferential;
            case RcCarPart.FrontShaft: return (RcCar.CenterDifferential + RcCar.FrontDifferential) * 0.5f;
            case RcCarPart.RearShaft: return (RcCar.CenterDifferential + RcCar.RearDifferential) * 0.5f;
        }
        var side = GetSide((part - 1) / 4);
        return ((part - 1) % 4) switch
        {
            0 => (RcCar.LowerInner + RcCar.LowerOuter) * 0.5f * side,
            1 => (RcCar.UpperInner + RcCar.UpperOuter) * 0.5f * side,
            2 => RcCar.KnuckleCenter * side,
            _ => new RigidPose(RcCar.WheelCenter * side, WheelOrientation)
        };
    }

    /// <summary>
    /// The axle of a wheel is the Y axis of its cylinder.
    /// </summary>
    public static readonly Quaternion WheelOrientation = QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f);

    public abstract BodyHandle GetWheel(int corner);

    /// <summary>
    /// Duration of the timesteps that this car needs.
    /// </summary>
    public abstract float StepDuration { get; }

    /// <summary>
    /// Moves the servo toward an angle. Call it once per timestep. Positive angles steer to the left.
    /// </summary>
    public abstract void Steer(float servoAngle, float dt);

    /// <summary>
    /// Sets the motor's torque like an electric motor would produce it: less and less toward its highest speed.
    /// </summary>
    /// <param name="throttle">From -1 for full reverse to 1 for full power.</param>
    /// <param name="brake">Whether to brake all four wheels.</param>
    public abstract void Drive(float throttle, bool brake);

    /// <summary>
    /// Actual angle of the servo arm. Positive angles steer to the left.
    /// </summary>
    public abstract float GetServoAngle();

    /// <summary>
    /// Actual steering angle of a wheel. Positive angles steer to the left.
    /// </summary>
    public abstract float GetSteeringAngle(int corner);

    /// <summary>
    /// Largest distance between two parts that should touch each other at a joint.
    /// </summary>
    public abstract float GetJointError();

    RigidPose[] previousPoses;

    /// <summary>
    /// Remembers the state of the car. Call this before every timestep.
    /// </summary>
    public virtual void RecordPoses()
    {
        previousPoses ??= new RigidPose[bodies.Count];
        for (int i = 0; i < previousPoses.Length; ++i)
            previousPoses[i] = simulation.Bodies[bodies[i].Body].Pose;
    }

    /// <summary>
    /// Pose of a body between the last two timesteps.
    /// </summary>
    /// <param name="weight">0 for the state before the last timestep, 1 for the state after it.</param>
    protected RigidPose GetBodyPose(int index, float weight)
    {
        var current = simulation.Bodies[bodies[index].Body].Pose;
        if (weight >= 1)
            return current;
        ref var previous = ref previousPoses[index];
        return new RigidPose(Vector3.Lerp(previous.Position, current.Position, weight), Quaternion.Slerp(previous.Orientation, current.Orientation, weight));
    }

    /// <summary>
    /// Gets the poses of all parts between the last two timesteps.
    /// </summary>
    public abstract void GetPartPoses(float weight, Span<RigidPose> poses);

    /// <summary>
    /// Puts the whole car somewhere else, at rest and with straight wheels.
    /// </summary>
    public virtual void Place(in RigidPose pose)
    {
        simulation.Awakener.AwakenBody(Chassis);
        ServoTarget = 0;
        RigidPose.Invert(startPose, out var inverseStart);
        foreach (var (handle, start) in bodies)
        {
            RigidPose.MultiplyWithoutOverlap(start, inverseStart, out var local);
            var body = simulation.Bodies[handle];
            RigidPose.MultiplyWithoutOverlap(local, pose, out body.Pose);
            body.Velocity = default;
            if (body.Collidable.Shape.Exists)
                body.UpdateBounds();
        }
    }

    public BodyReference Body => simulation.Bodies[Chassis];

    /// <summary>
    /// Speed over the ground in the direction in which the car points.
    /// </summary>
    public float Speed => Vector3.Dot(Body.Velocity.Linear, QuaternionEx.Transform(Vector3.UnitZ, Body.Pose.Orientation));

    /// <summary>
    /// Transforms a direction from the space of a body into the space of the chassis.
    /// </summary>
    protected Vector3 GetDirection(BodyHandle handle, Vector3 local) =>
        QuaternionEx.Transform(QuaternionEx.Transform(local, simulation.Bodies[handle].Pose.Orientation), QuaternionEx.Conjugate(Body.Pose.Orientation));

    /// <summary>
    /// Mass that a force between two points of two bodies has to move along its direction. Bepu's springs are relative to it.
    /// </summary>
    protected float GetEffectiveMass(BodyHandle a, BodyHandle b, Vector3 worldA, Vector3 worldB, Vector3 direction) => GetEffectiveMass(simulation, a, b, worldA, worldB, direction);

    /// <summary>
    /// Mass that a force between two points of two bodies has to move along its direction.
    /// </summary>
    public static float GetEffectiveMass(Simulation simulation, BodyHandle a, BodyHandle b, Vector3 worldA, Vector3 worldB, Vector3 direction)
    {
        float GetInverse(BodyHandle handle, Vector3 position)
        {
            var body = simulation.Bodies[handle];
            body.ComputeInverseInertia(out var inverseInertia);
            var arm = Vector3.Cross(position - body.Pose.Position, direction);
            Symmetric3x3.TransformWithoutOverlap(arm, inverseInertia, out var turn);
            return body.LocalInertia.InverseMass + Vector3.Dot(arm, turn);
        }
        return 1 / (GetInverse(a, worldA) + GetInverse(b, worldB));
    }

    /// <summary>
    /// Tires of the car, for use with <see cref="Tires"/>.
    /// </summary>
    public TireDescription CreateTireDescription()
    {
        var load = TotalMass / 4 * RcCar.Gravity;
        var tire = TireDescription.Create(RcCar.WheelRadius, RcCar.WheelWidth, load, RcCar.TireDeflection);
        //The defaults assume that one unit is a meter.
        tire.DampingTime = 0.2f / MathF.Sqrt(1.5f * RcCar.Gravity / RcCar.TireDeflection);
        tire.SlidingSpeed = 30;
        tire.RelaxationLength = 0.4f;
        //Loose sand under rubber lugs.
        tire.LongitudinalFriction = 1;
        tire.LateralFriction = 0.95f;
        tire.RollingResistance = 0.02f;
        return tire;
    }
}
