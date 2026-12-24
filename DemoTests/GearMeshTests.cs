using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using Xunit;
using Xunit.Abstractions;
using static DemoTests.ShaftRig;

namespace DemoTests;

/// <summary>
/// Checks that <see cref="GearConstraint"/> keeps its teeth meshed under load.
/// </summary>
public class GearMeshTests
{
    static readonly Vector3 X = Vector3.UnitX;

    readonly ITestOutputHelper output;
    public GearMeshTests(ITestOutputHelper output) => this.output = output;

    [Theory]
    [InlineData(5f)]
    [InlineData(50f)]
    [InlineData(500f)]
    public void StayMeshedWhenOneIsGrabbed(float speed)
    {
        using var rig = new ShaftRig(4, 8);
        const float ratio = -4;
        BodyHandle a = rig.Shaft(0.5f), b = rig.Shaft(0.5f);
        var bodies = rig.Simulation.Bodies;
        var solver = rig.Simulation.Solver;
        bodies[a].Velocity.Angular = X * speed;
        bodies[b].Velocity.Angular = X * speed * ratio;
        var gear = solver.Add(a, b, new GearConstraint { LocalAxisA = X, LocalAxisB = X, Ratio = ratio, SpringSettings = new SpringSettings(60, 1) });
        rig.Run(1);
        //This is what grabbing a body with the mouse does to its rotation.
        solver.Add(a, new OneBodyAngularServo { TargetOrientation = bodies[a].Pose.Orientation, ServoSettings = new ServoSettings(float.MaxValue, 0, 150), SpringSettings = new SpringSettings(5, 2) });
        var largestSlip = 0f;
        rig.Run(4, () => largestSlip = MathF.Max(largestSlip, MathF.Abs(ratio * rig.Spin(a, X) - rig.Spin(b, X))));
        solver.GetDescription(gear, out GearConstraint description);
        output.WriteLine($"speed {speed}: slip {largestSlip}, phase error {description.PhaseError}");
        Assert.True(largestSlip < 3, $"gears slipped by {largestSlip} rad/s");
        Assert.True(MathF.Abs(description.PhaseError) < 0.05f, $"gears are left {description.PhaseError} rad out of phase");
    }

    [Fact]
    public void DoNotSlipUnderSustainedTorque()
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(0.02f), b = rig.Shaft(0.02f);
        rig.Torque(a, X, 10);
        rig.Drag(b, 0.02f, 0.5f);
        rig.Simulation.Solver.Add(a, b, new GearConstraint { LocalAxisA = X, LocalAxisB = X, Ratio = -2, SpringSettings = new SpringSettings(60, 1) });
        rig.Run(10);
        Close(-10, rig.Spin(b, X), 0.005f, "driven gear");
        Close(5, rig.Spin(a, X), 0.005f, "driving gear");
    }
}
