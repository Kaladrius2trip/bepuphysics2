using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using Xunit;

namespace DemoTests;

public class ServoSettingsTests
{
    const float Dt = 1 / 60f;

    static Vector3 First(in Vector3Wide v) => new(v.X[0], v.Y[0], v.Z[0]);

    [Fact]
    public static void ServoBaseSpeedAppliesToAllDimensions()
    {
        ServoSettingsWide settings;
        settings.BaseSpeed = new Vector<float>(2);
        settings.MaximumSpeed = new Vector<float>(3);
        settings.MaximumForce = new Vector<float>(float.MaxValue);
        //The first speed is below the base speed, the second between base and maximum, and the third above the maximum. In the last case, the base speed would overshoot.
        foreach (var (error, expected) in new[] { (0.1f, 2f), (0.25f, 2.5f), (1f, 3f), (0.01f, 0.6f) })
        {
            var positionErrorToVelocity = new Vector<float>(10);
            ServoSettingsWide.ComputeClampedBiasVelocity(new Vector<float>(error), positionErrorToVelocity, settings, Dt, 1 / Dt, out var bias1, out _);
            ServoSettingsWide.ComputeClampedBiasVelocity(new Vector2Wide { X = new(0.6f * error), Y = new(-0.8f * error) }, positionErrorToVelocity, settings, Dt, 1 / Dt, out var bias2, out _);
            ServoSettingsWide.ComputeClampedBiasVelocity(Vector3Wide.Broadcast(new Vector3(0, 0.6f, -0.8f) * error), positionErrorToVelocity, settings, Dt, 1 / Dt, out var bias3, out _);
            Assert.Equal(expected, bias1[0], 4);
            Assert.Equal(0.6f * expected, bias2.X[0], 4);
            Assert.Equal(-0.8f * expected, bias2.Y[0], 4);
            Assert.Equal(0.6f * expected, bias3.Y[0], 4);
            Assert.Equal(-0.8f * expected, bias3.Z[0], 4);
        }
        ServoSettingsWide.ComputeClampedBiasVelocity(default(Vector3Wide), new Vector<float>(10), settings, Dt, 1 / Dt, out var zeroBias, out _);
        Assert.Equal(Vector3.Zero, First(zeroBias));
    }
}
