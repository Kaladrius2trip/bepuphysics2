using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;

namespace Demos.Demos.Vehicles;

/// <summary>
/// Finds poses in which a vehicle can be put onto its course, so that it stands on whatever is there and touches nothing else.
/// </summary>
public sealed class PlaceFinder(Simulation simulation, BufferPool pool)
{
    /// <summary>
    /// Convex piece of a vehicle, relative to the chassis.
    /// </summary>
    readonly record struct Part(TypedIndex Shape, RigidPose Pose, bool IsWheel);

    readonly List<Part> parts = new();
    readonly HashSet<int> ignoredBodies = new();
    readonly List<(Vector3 Min, Vector3 Max)> obstacles = new();

    struct ClosestHit : ISweepHitHandler
    {
        public HashSet<int> IgnoredBodies;
        public float T;
        public bool IsStatic;

        public readonly bool AllowTest(CollidableReference collidable) => collidable.Mobility == CollidableMobility.Static || !IgnoredBodies.Contains(collidable.BodyHandle.Value);
        public readonly bool AllowTest(CollidableReference collidable, int childIndex) => true;
        public void OnHit(ref float maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable)
        {
            if (t >= T)
                return;
            maximumT = T = t;
            IsStatic = collidable.Mobility == CollidableMobility.Static;
        }
        public void OnHitAtZeroT(ref float maximumT, CollidableReference collidable) => OnHit(ref maximumT, 0, default, default, collidable);
    }

    void AddParts(TypedIndex shape, in RigidPose pose, bool isWheel)
    {
        if (shape.Type != Compound.Id)
        {
            parts.Add(new Part(shape, pose, isWheel));
            return;
        }
        ref var children = ref simulation.Shapes.GetShape<Compound>(shape.Index).Children;
        for (int i = 0; i < children.Length; ++i)
        {
            RigidPose.MultiplyWithoutOverlap(children[i].AsPose(), pose, out var childPose);
            AddParts(children[i].ShapeIndex, childPose, isWheel);
        }
    }

    /// <summary>
    /// Gets how far a part can move down before it touches something.
    /// </summary>
    float Drop(in Part part, in RigidPose vehiclePose, float range) => Drop(part, vehiclePose, range, out _);

    float Drop(in Part part, in RigidPose vehiclePose, float range, out bool ontoStatic)
    {
        RigidPose.MultiplyWithoutOverlap(part.Pose, vehiclePose, out var pose);
        var hit = new ClosestHit { IgnoredBodies = ignoredBodies, T = range };
        var velocity = new BodyVelocity(-Vector3.UnitY);
        var shapes = simulation.Shapes;
        switch (part.Shape.Type)
        {
            case Cylinder.Id: simulation.Sweep(shapes.GetShape<Cylinder>(part.Shape.Index), pose, velocity, range, pool, ref hit); break;
            case Capsule.Id: simulation.Sweep(shapes.GetShape<Capsule>(part.Shape.Index), pose, velocity, range, pool, ref hit); break;
            case Sphere.Id: simulation.Sweep(shapes.GetShape<Sphere>(part.Shape.Index), pose, velocity, range, pool, ref hit); break;
            case Box.Id: simulation.Sweep(shapes.GetShape<Box>(part.Shape.Index), pose, velocity, range, pool, ref hit); break;
            default:
                //A box around the shape is good enough for anything else.
                shapes[part.Shape.Type].ComputeBounds(part.Shape.Index, Quaternion.Identity, out var min, out var max);
                pose.Position += QuaternionEx.Transform((min + max) * 0.5f, pose.Orientation);
                simulation.Sweep(new Box(max.X - min.X, max.Y - min.Y, max.Z - min.Z), pose, velocity, range, pool, ref hit);
                break;
        }
        ontoStatic = hit.IsStatic;
        return hit.T;
    }

    /// <summary>
    /// Lets the vehicle down onto what is below a point of the course.
    /// </summary>
    /// <returns>False if the vehicle wouldn't really stand on its wheels there.</returns>
    bool TryStand(Vehicle vehicle, float distance, out RigidPose pose)
    {
        var startHeight = 3 * vehicle.WheelBase;
        var range = 2 * startHeight;
        pose = vehicle.Course.GetPose(distance, startHeight);

        //Lay a plane through the wheels to get the slope. They are placed symmetrically, so both directions can be handled on their own.
        var count = 0;
        Vector3 center = default;
        foreach (var part in parts)
        {
            if (!part.IsWheel)
                continue;
            ++count;
            center += part.Pose.Position;
        }
        center /= count;
        Vector2 slope = default, weight = default;
        foreach (var part in parts)
        {
            if (!part.IsWheel)
                continue;
            var offset = new Vector2(part.Pose.Position.X - center.X, part.Pose.Position.Z - center.Z);
            slope -= offset * Drop(part, pose, range);
            weight += offset * offset;
        }
        slope /= weight;
        var up = Vector3.Normalize(new Vector3(-slope.X, 1, -slope.Y));
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, up, out var tilt);
        pose.Orientation = QuaternionEx.Concatenate(tilt, pose.Orientation);

        float drop = range, wheelDrop = 0;
        foreach (var part in parts)
        {
            var partDrop = Drop(part, pose, range);
            drop = MathF.Min(drop, partDrop);
            if (part.IsWheel)
                wheelDrop = MathF.Max(wheelDrop, partDrop);
        }
        //A small gap, so nothing overlaps.
        pose.Position.Y += 0.02f * vehicle.RideHeight - drop;
        //On top of a wall, for example, the wheels would hang in the air or the vehicle would fall over.
        return up.Y > 0.8f && wheelDrop - drop < 0.3f * vehicle.WheelBase;
    }

    /// <summary>
    /// Gets whether the vehicle can drive on from a point of the course without a run-up. Jumps need one.
    /// </summary>
    bool CanStart(Vehicle vehicle, float distance)
    {
        //Heights are compared over a quarter of the distance between the axles. That includes the part right behind each wheel, because a wheel that has only started to climb an edge can't go on.
        const int samplesPerStep = 2, stepCount = 12;
        var step = 0.25f * vehicle.WheelBase;
        Span<float> heights = stackalloc float[(stepCount + 1) * samplesPerStep + 1];
        var startHeight = vehicle.WheelBase;
        foreach (var part in parts)
        {
            if (!part.IsWheel)
                continue;
            for (int i = 0; i < heights.Length; ++i)
            {
                var pose = vehicle.Course.GetPose(distance + ((float)i / samplesPerStep - 1) * step, startHeight);
                heights[i] = pose.Position.Y - Drop(part, pose, 2 * startHeight, out var ontoStatic);
                if (i < samplesPerStep)
                    continue;
                var rise = heights[i] - heights[i - samplesPerStep];
                //No wheel climbs the end of a ramp from below. Crates and wrecks give way to a vehicle that has some speed.
                if (ontoStatic && rise > 1.2f * step)
                    return false;
                //Any edge below the vehicle or close ahead would catch the chassis or tip it over.
                if (i <= 5 * samplesPerStep && MathF.Abs(rise) > 1.2f * step)
                    return false;
            }
        }
        return true;
    }

    /// <summary>
    /// Gets whether another vehicle is in the way at a point of the course or so close ahead that the vehicle couldn't get going.
    /// </summary>
    bool IsBlocked(Vehicle vehicle, float distance, Vector3 min, Vector3 max)
    {
        var halfWidth = MathF.Max(max.X, -min.X);
        var reach = halfWidth * 1.25f;
        for (var offset = min.Z; offset < max.Z + vehicle.WheelBase; offset += halfWidth * 0.5f)
        {
            var point = vehicle.Course.GetPoint(distance + offset);
            foreach (var (obstacleMin, obstacleMax) in obstacles)
            {
                var toObstacle = Vector3.Clamp(point, obstacleMin, obstacleMax) - point;
                toObstacle.Y = 0;
                if (toObstacle.LengthSquared() < reach * reach)
                    return true;
            }
        }
        return false;
    }

    /// <summary>
    /// Gets whether any part of the vehicle is above, below or inside another vehicle. In a curve, a long vehicle reaches far beyond its course.
    /// </summary>
    bool TouchesObstacle(in RigidPose vehiclePose)
    {
        foreach (var part in parts)
        {
            RigidPose.MultiplyWithoutOverlap(part.Pose, vehiclePose, out var pose);
            simulation.Shapes[part.Shape.Type].ComputeBounds(part.Shape.Index, pose, out var min, out var max);
            foreach (var (obstacleMin, obstacleMax) in obstacles)
            {
                if (min.X < obstacleMax.X && max.X > obstacleMin.X && min.Z < obstacleMax.Z && max.Z > obstacleMin.Z)
                    return true;
            }
        }
        return false;
    }

    /// <summary>
    /// Gets whether no other vehicle is above, below or inside the given vehicle if its chassis has the given pose.
    /// </summary>
    public bool IsFree(Vehicle vehicle, ReadOnlySpan<Vehicle> vehicles, in RigidPose pose)
    {
        Collect(vehicle, vehicles);
        return !TouchesObstacle(pose);
    }

    /// <summary>
    /// Collects the parts of a vehicle, and all other vehicles as obstacles.
    /// </summary>
    void Collect(Vehicle vehicle, ReadOnlySpan<Vehicle> vehicles)
    {
        parts.Clear();
        obstacles.Clear();
        ignoredBodies.Clear();
        RigidPose.Invert(vehicle.Bodies[0].Pose, out var inverseStart);
        var wheels = new HashSet<int>();
        for (int i = 0; i < vehicle.WheelCount; ++i)
            wheels.Add(vehicle.GetWheel(i).Value);
        foreach (var (handle, start) in vehicle.Bodies)
        {
            ignoredBodies.Add(handle.Value);
            var shape = simulation.Bodies[handle].Collidable.Shape;
            RigidPose.MultiplyWithoutOverlap(start, inverseStart, out var local);
            if (shape.Exists)
                AddParts(shape, local, wheels.Contains(handle.Value));
        }
        foreach (var other in vehicles)
        {
            if (other == vehicle)
                continue;
            foreach (var (handle, _) in other.Bodies)
            {
                ignoredBodies.Add(handle.Value);
                var body = simulation.Bodies[handle];
                var shape = body.Collidable.Shape;
                if (!shape.Exists)
                    continue;
                simulation.Shapes[shape.Type].ComputeBounds(shape.Index, body.Pose, out var bodyMin, out var bodyMax);
                obstacles.Add((bodyMin, bodyMax));
            }
        }
    }

    /// <summary>
    /// Finds a free place at a point of the vehicle's course or, if something is in the way there, at the next possible point.
    /// </summary>
    /// <param name="vehicles">All vehicles. The others are obstacles and not ground to stand on.</param>
    /// <param name="distance">Point of the course to start from. Returns the point that was chosen.</param>
    public RigidPose Find(Vehicle vehicle, ReadOnlySpan<Vehicle> vehicles, ref float distance)
    {
        Collect(vehicle, vehicles);
        Vector3 min = new(float.MaxValue), max = new(float.MinValue);
        foreach (var part in parts)
        {
            simulation.Shapes[part.Shape.Type].ComputeBounds(part.Shape.Index, part.Pose, out var partMin, out var partMax);
            min = Vector3.Min(min, partMin);
            max = Vector3.Max(max, partMax);
        }

        var course = vehicle.Course;
        RigidPose pose;
        for (var offset = 0f; offset < course.Length; offset += 0.25f * vehicle.WheelBase)
        {
            if (IsBlocked(vehicle, distance + offset, min, max) || !TryStand(vehicle, distance + offset, out pose) || TouchesObstacle(pose) || !CanStart(vehicle, distance + offset))
                continue;
            distance = course.Wrap(distance + offset);
            return pose;
        }
        //There is no good place on the whole course, so take the first one, on top of whatever is there.
        ignoredBodies.Clear();
        foreach (var (handle, _) in vehicle.Bodies)
            ignoredBodies.Add(handle.Value);
        TryStand(vehicle, distance, out pose);
        return pose;
    }
}
