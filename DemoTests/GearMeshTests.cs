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

    /// <summary>
    /// Reading a description, changing it and applying it must not lose the motion that has not been measured yet.
    /// </summary>
    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void StayMeshedWhenTheDescriptionIsUpdatedEveryFrame(int substeps)
    {
        using var rig = new ShaftRig(substeps);
        var solver = rig.Simulation.Solver;
        BodyHandle a = rig.Shaft(1), b = rig.Shaft(1);
        rig.Torque(a, X, 10);
        rig.Drag(b, 1, 5);
        var gear = solver.Add(a, b, new GearConstraint { LocalAxisA = X, LocalAxisB = X, Ratio = 1, SpringSettings = new SpringSettings(10, 1) });
        int frame = 0;
        var slip = 0f;
        rig.Run(10, () =>
        {
            solver.GetDescription(gear, out GearConstraint description);
            description.SpringSettings = new SpringSettings(10 + frame++ % 2 * 0.1f, 1);
            solver.ApplyDescription(gear, description);
            slip += (rig.Spin(a, X) - rig.Spin(b, X)) * Dt;
        });
        output.WriteLine($"slip {slip}");
        Assert.True(MathF.Abs(slip) < 0.05f, $"The gears slipped by {slip} rad.");
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(20, 40)]
    public void PlanetaryGearsDoNotSlipUnderSustainedTorque(float teethA, float teethB)
    {
        //A soft coupling shows best whether the torque makes it slip.
        using var rig = new ShaftRig(4);
        BodyHandle a = rig.Shaft(1), b = rig.Shaft(1), carrier = rig.Shaft(1);
        rig.Torque(carrier, X, 10);
        rig.Drag(a, 1, 3);
        rig.Drag(b, 1, 5);
        var gears = rig.Simulation.Solver.Add(a, b, carrier, new PlanetaryGearConstraint
        {
            LocalAxisA = X, LocalAxisB = X, LocalAxisC = X, TeethA = teethA, TeethB = teethB, SpringSettings = new SpringSettings(10, 1)
        });
        float GetSlip() => (teethA * rig.Spin(a, X) + teethB * rig.Spin(b, X)) / (teethA + teethB) - rig.Spin(carrier, X);
        rig.Run(5);
        var slip = 0f;
        rig.Run(10, () => slip += GetSlip() * Dt);
        rig.Simulation.Solver.GetDescription(gears, out PlanetaryGearConstraint description);
        output.WriteLine($"slip {slip}, phase error {description.PhaseError}, carrier speed {rig.Spin(carrier, X)}");
        Assert.True(rig.Spin(carrier, X) > 0.5f, "The carrier should turn.");
        Assert.True(MathF.Abs(slip) < 0.01f, $"The gears slipped by {slip} rad.");
        Assert.True(MathF.Abs(description.PhaseError) < 0.1f, $"The gears are {description.PhaseError} rad out of phase.");
    }

    /// <summary>
    /// A velocity that is changed between timesteps says nothing about how far the shaft has already turned.
    /// </summary>
    [Theory]
    [InlineData(60)]
    [InlineData(120)]
    [InlineData(-120)]
    [InlineData(320)]
    public void ChangingTheSpeedOfAShaftDoesNotChangeItsPhase(float speed)
    {
        using var rig = new ShaftRig(1);
        var solver = rig.Simulation.Solver;
        BodyHandle a = rig.Shaft(1), b = rig.Shaft(1), c = rig.Shaft(1), d = rig.Shaft(1), carrier = rig.Shaft(1);
        var springs = new SpringSettings(5, 1);
        var gear = solver.Add(a, b, new GearConstraint { LocalAxisA = X, LocalAxisB = X, Ratio = 1, SpringSettings = springs });
        var planetaryGear = solver.Add(c, d, carrier, new PlanetaryGearConstraint { LocalAxisA = X, LocalAxisB = X, LocalAxisC = X, TeethA = 1, TeethB = 1, SpringSettings = springs });
        foreach (var shaft in new[] { a, b, c, d, carrier })
            rig.Simulation.Bodies[shaft].Velocity.Angular = X * speed;
        rig.Run(0.5f);
        rig.Simulation.Bodies[a].Velocity.Angular = default;
        rig.Simulation.Bodies[carrier].Velocity.Angular = default;
        rig.Run(Dt);
        solver.GetDescription(gear, out GearConstraint gearDescription);
        solver.GetDescription(planetaryGear, out PlanetaryGearConstraint planetaryDescription);
        output.WriteLine($"phase errors {gearDescription.PhaseError}, {planetaryDescription.PhaseError}");
        Assert.InRange(gearDescription.PhaseError, -0.01f, 0.01f);
        Assert.InRange(planetaryDescription.PhaseError, -0.01f, 0.01f);
    }

    /// <summary>
    /// A shaft that also swings turns about its axis exactly as far as its velocity along that axis says.
    /// </summary>
    [Theory]
    [InlineData(60, 60)]
    [InlineData(60, 100)]
    [InlineData(-60, 30)]
    [InlineData(5, 120)]
    [InlineData(200, 150)]
    [InlineData(5, 200)]
    [InlineData(-5, 200)]
    [InlineData(1, 370)]
    [InlineData(5, 900)]
    public void SwingingAShaftDoesNotChangeItsPhase(float spin, float swing)
    {
        using var rig = new ShaftRig(1);
        var solver = rig.Simulation.Solver;
        BodyHandle a = rig.Shaft(1), b = rig.Shaft(1), c = rig.Shaft(1), d = rig.Shaft(1), carrier = rig.Shaft(1);
        var springs = new SpringSettings(5, 1);
        var gear = solver.Add(a, b, new GearConstraint { LocalAxisA = X, LocalAxisB = X, Ratio = 1, SpringSettings = springs });
        var planetaryGear = solver.Add(c, d, carrier, new PlanetaryGearConstraint { LocalAxisA = X, LocalAxisB = X, LocalAxisC = X, TeethA = 1, TeethB = 1, SpringSettings = springs });
        foreach (var shaft in new[] { a, b, c, d, carrier })
            rig.Simulation.Bodies[shaft].Velocity.Angular = X * spin;
        rig.Simulation.Bodies[a].Velocity.Angular.Y = swing;
        rig.Simulation.Bodies[carrier].Velocity.Angular.Y = swing;
        //The first timestep only stores where the shafts are, the second one measures how far they turned.
        rig.Run(2 * Dt);
        solver.GetDescription(gear, out GearConstraint gearDescription);
        solver.GetDescription(planetaryGear, out PlanetaryGearConstraint planetaryDescription);
        output.WriteLine($"phase errors {gearDescription.PhaseError}, {planetaryDescription.PhaseError}");
        Assert.InRange(gearDescription.PhaseError, -0.001f, 0.001f);
        Assert.InRange(planetaryDescription.PhaseError, -0.001f, 0.001f);
    }
}
