using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuUtilities;
using DemoRenderer;
using DemoUtilities;
using Demos.Demos.Cars;

namespace Demos.Demos.Vehicles;

/// <summary>
/// Place from which the camera watches a vehicle.
/// </summary>
/// <param name="Focus">Point that the camera looks at, relative to <see cref="Vehicle.GetViewPose"/>.</param>
/// <param name="Yaw">Direction of the camera relative to that of the vehicle.</param>
/// <param name="ShowsMechanism">Whether the body is left out because it would hide what the view is about.</param>
public readonly record struct VehicleView(string Name, Vector3 Focus, float Distance, float Yaw, float Pitch, bool ShowsMechanism = false);

/// <summary>
/// A vehicle of the <see cref="VehicleParkDemo"/> that the player can take over. One unit is 10 cm.
/// </summary>
public abstract class Vehicle(Simulation simulation, Tires tires, Course course)
{
    protected readonly Simulation simulation = simulation;
    protected readonly Tires tires = tires;

    public abstract string Name { get; }
    public abstract BodyHandle Chassis { get; }
    public Course Course { get; } = course;
    public BodyReference Body => simulation.Bodies[Chassis];
    public bool Soft { get; private set; }

    /// <summary>
    /// All bodies that belong to the vehicle, first the chassis, with their poses relative to each other when it stands.
    /// </summary>
    public abstract IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Bodies { get; }
    public virtual int WheelCount => 4;
    public abstract BodyHandle GetWheel(int index);
    protected abstract TireDescription GetTireDescription(int index);
    /// <summary>
    /// Height of the chassis' origin above the ground when the vehicle stands.
    /// </summary>
    public abstract float RideHeight { get; }
    /// <summary>
    /// Distance between the axles.
    /// </summary>
    public abstract float WheelBase { get; }
    public abstract float MaximumSteeringAngle { get; }
    /// <summary>
    /// Speed at which the steering angle that the keys ask for is halved.
    /// </summary>
    public virtual float SteeringSpeed => float.PositiveInfinity;
    /// <summary>
    /// Throttle per difference between the wanted and the actual speed, for driving without a player.
    /// </summary>
    public abstract float ThrottleGain { get; }
    public abstract ReadOnlySpan<VehicleView> Views { get; }

    /// <summary>
    /// Solver settings and duration of the timesteps that the scene needs while this vehicle moves. A single setting applies to the whole simulation.
    /// </summary>
    public virtual SolveDescription SolveDescription => KinematicRcCar.SolveDescription;
    public virtual float StepDuration => 1 / 144f;

    /// <summary>
    /// Speed over the ground in the direction in which the vehicle points.
    /// </summary>
    public float Speed => Vector3.Dot(Body.Velocity.Linear, QuaternionEx.Transform(Vector3.UnitZ, Body.Pose.Orientation));

    /// <summary>
    /// Sets the controls. Call it once per timestep while the vehicle is awake.
    /// </summary>
    /// <param name="throttle">From -1 for full reverse to 1 for full power.</param>
    /// <param name="steeringAngle">Angle that the front wheels should reach. Positive angles steer to the left.</param>
    public abstract void Drive(float throttle, float steeringAngle, bool brake, float dt);

    /// <summary>
    /// Puts the vehicle somewhere else, at rest and with straight wheels.
    /// </summary>
    public abstract void Place(in RigidPose pose);

    /// <summary>
    /// Call this before every timestep.
    /// </summary>
    public virtual void RecordPoses() { }
    /// <summary>
    /// Prepares drawing between the last two timesteps.
    /// </summary>
    public abstract void Interpolate(PoseHistory poses);
    /// <summary>
    /// Pose at which the chassis is drawn.
    /// </summary>
    public abstract RigidPose DrawnPose { get; }
    /// <summary>
    /// Pose that a view and its labels are relative to. Usually that of the chassis.
    /// </summary>
    public virtual RigidPose GetViewPose(int view) => DrawnPose;
    public abstract void Draw(Renderer renderer, bool showBody);

    /// <summary>
    /// Handles keys that only this vehicle has.
    /// </summary>
    public abstract void HandleInput(Input input);
    /// <summary>
    /// Lines of text about the vehicle and its keys.
    /// </summary>
    /// <param name="stepDuration">Duration of the scene's current timesteps, which can change while the vehicle sleeps.</param>
    public abstract void GetStatus(List<string> lines, float stepDuration);
    /// <summary>
    /// Calls a function for every label of a view, with a point relative to <see cref="GetViewPose"/>.
    /// </summary>
    public virtual void GetLabels(int view, Action<Vector3, string> add) { }

    /// <summary>
    /// Changes between soft tires and regular rigid wheels.
    /// </summary>
    public void SetSoft(bool value)
    {
        if (Soft == value)
            return;
        Soft = value;
        simulation.Awakener.AwakenBody(Chassis);
        for (int i = 0; i < WheelCount; ++i)
        {
            if (Soft)
                tires.Add(GetWheel(i), GetTireDescription(i));
            else
                tires.Remove(GetWheel(i));
        }
    }

    /// <summary>
    /// Moves bodies as if they were one rigid object.
    /// </summary>
    protected static void Move(Simulation simulation, IReadOnlyList<(BodyHandle Body, RigidPose Pose)> bodies, in RigidPose pose)
    {
        RigidPose.Invert(bodies[0].Pose, out var inverseStart);
        foreach (var (handle, start) in bodies)
        {
            //A crate that fell off sleeps on its own.
            simulation.Awakener.AwakenBody(handle);
            RigidPose.MultiplyWithoutOverlap(start, inverseStart, out var local);
            var body = simulation.Bodies[handle];
            RigidPose.MultiplyWithoutOverlap(local, pose, out body.Pose);
            body.Velocity = default;
            if (body.Collidable.Shape.Exists)
                body.UpdateBounds();
        }
    }

    protected static float StepValue(float[] values, float current, int direction)
    {
        var index = 0;
        for (int i = 1; i < values.Length; ++i)
        {
            if (MathF.Abs(values[i] - current) < MathF.Abs(values[index] - current))
                index = i;
        }
        return values[Math.Clamp(index + direction, 0, values.Length - 1)];
    }
}
