using System;
using System.Numerics;
using BepuPhysics;
using BepuUtilities;
using Demos.Demos.Cars;

namespace Demos.Demos.Vehicles;

/// <summary>
/// Closed line that a vehicle can follow on its own.
/// </summary>
public abstract class Course
{
    public abstract float Length { get; }
    /// <summary>
    /// Gets a point on the line. The height is that of the ground without obstacles.
    /// </summary>
    public abstract Vector3 GetPoint(float distance);
    /// <summary>
    /// Speed at which a part of the course should be driven.
    /// </summary>
    public abstract float GetSpeed(float distance);

    public float Wrap(float distance) => distance - MathF.Floor(distance / Length) * Length;

    public RigidPose GetPose(float distance, float height)
    {
        var direction = GetPoint(distance + 0.1f) - GetPoint(distance - 0.1f);
        return new RigidPose(GetPoint(distance) + new Vector3(0, height, 0), QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.Atan2(direction.X, direction.Z)));
    }

    /// <summary>
    /// Finds the point on the line that is closest to a position.
    /// </summary>
    /// <param name="start">Where to start looking.</param>
    /// <param name="range">Length of the part to look at.</param>
    public float FindDistance(Vector3 position, float start, float range, float step)
    {
        float best = start, bestDistance = float.MaxValue;
        for (var offset = 0f; offset <= range; offset += step)
        {
            var toPoint = GetPoint(start + offset) - position;
            toPoint.Y = 0;
            if (toPoint.LengthSquared() < bestDistance)
            {
                bestDistance = toPoint.LengthSquared();
                best = start + offset;
            }
        }
        return Wrap(best);
    }
}

/// <summary>
/// The loop of the remote controlled car.
/// </summary>
public sealed class RcCourse : Course
{
    public override float Length => RcTrack.Length;
    public override Vector3 GetPoint(float distance)
    {
        var point = RcTrack.GetPoint(distance);
        return point with { Y = RcTrack.GetHeight(point.X, point.Z) };
    }
    public override float GetSpeed(float distance) => RcTrack.Sections[RcTrack.GetSection(distance)].Speed;
}

/// <summary>
/// Two straights along the Z axis, connected by half circles. The first one leads toward +Z.
/// </summary>
public sealed class StadiumCourse(float firstX, float secondX, float minimumZ, float maximumZ, float height, Func<Vector3, bool, float> getSpeed) : Course
{
    readonly float radius = MathF.Abs(secondX - firstX) * 0.5f;
    readonly float direction = MathF.Sign(secondX - firstX);
    float Straight => maximumZ - minimumZ;
    float Arc => radius * MathF.PI;
    public override float Length => 2 * (Straight + Arc);

    public override Vector3 GetPoint(float distance)
    {
        distance = Wrap(distance);
        if (distance < Straight)
            return new Vector3(firstX, height, minimumZ + distance);
        distance -= Straight;
        var middle = (firstX + secondX) * 0.5f;
        if (distance < Arc)
        {
            var (sin, cos) = MathF.SinCos(distance / radius);
            return new Vector3(middle - direction * radius * cos, height, maximumZ + radius * sin);
        }
        distance -= Arc;
        if (distance < Straight)
            return new Vector3(secondX, height, maximumZ - distance);
        {
            var (sin, cos) = MathF.SinCos((distance - Straight) / radius);
            return new Vector3(middle + direction * radius * cos, height, minimumZ - radius * sin);
        }
    }

    /// <summary>
    /// Asks the function given to the constructor, which gets the point and whether it is on the second straight.
    /// </summary>
    public override float GetSpeed(float distance)
    {
        distance = Wrap(distance);
        return getSpeed(GetPoint(distance), distance > Straight + Arc * 0.5f && distance < 2 * Straight + Arc * 1.5f);
    }
}
