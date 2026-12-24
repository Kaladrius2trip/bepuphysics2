using System;
using System.Numerics;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// Moves the camera with a vehicle. The camera hangs on soft springs, so it leaves out what the wheels do to the body.
/// </summary>
public struct FollowCamera
{
    /// <summary>
    /// Point that the camera looks at.
    /// </summary>
    public Vector3 Focus;
    public Vector3 Velocity;
    /// <summary>
    /// Direction in which the camera believes that the vehicle points.
    /// </summary>
    public float Heading;

    /// <summary>
    /// Turns the camera with the vehicle. The mouse still turns it relative to that.
    /// </summary>
    /// <param name="rate">Fraction of the remaining angle that is covered per second.</param>
    public void Turn(Camera camera, float heading, float rate, float dt)
    {
        var turn = MathF.IEEERemainder(heading - Heading, MathF.Tau) * (1 - MathF.Exp(-rate * dt));
        Heading += turn;
        camera.Yaw -= turn;
    }

    /// <summary>
    /// Moves the focus toward a target that moves with the vehicle.
    /// </summary>
    /// <param name="velocity">Velocity of the vehicle over the ground.</param>
    /// <param name="jumpDistance">Distance from which on the focus jumps to the target instead of moving there.</param>
    public void Follow(Vector3 target, Vector3 velocity, float sidewaysFrequency, float upwardFrequency, float jumpDistance, float dt)
    {
        //Sideways, the camera follows the vehicle's velocity and therefore doesn't fall behind. Upward, it follows the position only, which filters bumps much better.
        velocity.Y = 0;
        if (Vector3.DistanceSquared(target, Focus) > jumpDistance * jumpDistance)
        {
            Focus = target;
            Velocity = velocity;
        }
        var stepCount = (int)MathF.Ceiling(dt * 240);
        var step = dt / Math.Max(1, stepCount);
        var frequency = new Vector3(sidewaysFrequency, upwardFrequency, sidewaysFrequency);
        for (int i = 0; i < stepCount; ++i)
        {
            //The target moves on during the frame.
            var currentTarget = target - velocity * (dt - (i + 1) * step);
            Velocity += (frequency * frequency * (currentTarget - Focus) + 2 * frequency * (velocity - Velocity)) * step;
            Focus += Velocity * step;
        }
    }
}
