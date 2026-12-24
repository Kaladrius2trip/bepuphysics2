using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using Xunit;

namespace DemoTests;

public class LocalBoundsTests
{
    const float Dt = 1 / 60f;

    /// <summary>
    /// In the space of a rotating B, A swings around B. The bounds have to cover the whole arc.
    /// </summary>
    [Fact]
    public static void LocalBoundsCoverRotationOfB()
    {
        const float distance = 5, angularSpeed = 10;
        Vector3Wide min = default, max = default;
        BoundingBoxHelpers.ExpandLocalBoundingBoxes(ref min, ref max, Vector<float>.Zero, Vector3Wide.Broadcast(new Vector3(distance, 0, 0)), default, default,
            Vector3Wide.Broadcast(new Vector3(0, angularSpeed, 0)), Dt, Vector<float>.Zero, Vector<float>.Zero, new Vector<float>(float.MaxValue));
        Assert.True(max.Z[0] >= distance * MathF.Sin(angularSpeed * Dt), $"Bounds only reach {max.Z[0]}.");
        Assert.True(-min.Z[0] >= distance * MathF.Sin(angularSpeed * Dt), $"Bounds only reach {min.Z[0]}.");
        //The bounds should not be needlessly large either.
        Assert.True(max.Z[0] <= 1.01f * distance * angularSpeed * Dt, $"Bounds reach {max.Z[0]}.");
    }
}
