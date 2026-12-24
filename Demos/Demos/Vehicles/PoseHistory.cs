using System;
using System.Numerics;
using BepuPhysics;

namespace Demos.Demos.Vehicles;

/// <summary>
/// Poses of all bodies between the last two timesteps. The number of timesteps per frame varies, so without this, things would move by uneven amounts from frame to frame.
/// </summary>
public sealed class PoseHistory(Simulation simulation)
{
    RigidPose[] previous = new RigidPose[256];
    int[] recordedStep = new int[256];
    int step = 1;

    /// <summary>
    /// 0 for the state before the last timestep, 1 for the state after it.
    /// </summary>
    public float Weight { get; set; } = 1;

    /// <summary>
    /// Remembers the poses of all bodies that are awake. Call this before every timestep.
    /// </summary>
    public void Record()
    {
        ++step;
        ref var set = ref simulation.Bodies.ActiveSet;
        for (int i = 0; i < set.Count; ++i)
        {
            var handle = set.IndexToHandle[i].Value;
            if (handle >= previous.Length)
            {
                var size = Math.Max(handle + 1, previous.Length * 2);
                Array.Resize(ref previous, size);
                Array.Resize(ref recordedStep, size);
            }
            previous[handle] = set.DynamicsState[i].Motion.Pose;
            recordedStep[handle] = step;
        }
    }

    /// <summary>
    /// Forgets the last poses, so that nothing is drawn between the old and the new place of a body that was put somewhere else.
    /// </summary>
    public void Clear() => ++step;

    public RigidPose Get(BodyHandle handle)
    {
        var current = simulation.Bodies[handle].Pose;
        if (Weight >= 1 || handle.Value >= previous.Length || recordedStep[handle.Value] != step)
            return current;
        ref var last = ref previous[handle.Value];
        return new RigidPose(Vector3.Lerp(last.Position, current.Position, Weight), Quaternion.Slerp(last.Orientation, current.Orientation, Weight));
    }
}
