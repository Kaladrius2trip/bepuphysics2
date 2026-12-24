using System;
using System.Numerics;
using BepuPhysics;
using BepuUtilities;
using DemoRenderer;
using Demos.Demos;
using Demos.Demos.Cars;
using Xunit;

namespace DemoTests;

/// <summary>
/// The compression maps that the tires are drawn from.
/// </summary>
public class TireMapTests
{
    const float StepDuration = 1 / 144f;

    static SoftTireDemo CreateDemo()
    {
        var demo = new SoftTireDemo();
        demo.Initialize(null, new Camera(1, 1, 0.1f, 100));
        return demo;
    }

    /// <summary>
    /// If the axes, the order of the cells or the hub were off, the drawn tire would float above the ground or sink into it.
    /// </summary>
    [Fact]
    public void DentsOfAStandingTireEndAtTheGround()
    {
        using var demo = CreateDemo();
        for (int i = 0; i < 200; ++i)
            demo.Simulation.Timestep(StepDuration);
        foreach (var wheel in demo.Wheels)
        {
            var description = demo.Tires.GetDescription(wheel);
            var pose = demo.Simulation.Bodies[wheel].Pose;
            QuaternionEx.TransformUnitY(pose.Orientation, out var axis);
            var compressions = demo.Tires.GetCellCompressions(wheel);
            var stride = description.Lanes + 2 * description.Rings;
            float deepest = 0;
            for (int sector = 0; sector < description.Sectors; ++sector)
            {
                var direction = Tires.GetSectorDirection(description, axis, sector);
                for (int lane = 0; lane < description.Lanes; ++lane)
                {
                    var relative = (lane + 0.5f) / description.Lanes * 2 - 1;
                    var radius = description.Radius - description.Crown * relative * relative;
                    var hub = pose.Position.Y + axis.Y * relative * description.Width * 0.5f;
                    var expected = direction.Y < 0 ? MathF.Max(0, radius + hub / direction.Y) : 0;
                    var compression = compressions[sector * stride + lane];
                    Assert.InRange(compression, expected - description.Radius * 5e-4f, expected + description.Radius * 5e-4f);
                    deepest = MathF.Max(deepest, compression);
                }
            }
            Assert.InRange(deepest, description.Radius * 0.03f, description.Radius * 0.15f);
        }
    }

    /// <summary>
    /// Frames between two timesteps blend the last two maps.
    /// </summary>
    [Fact]
    public void PreviousMapIsTheMapOfTheLastTimestep()
    {
        using var demo = CreateDemo();
        var last = new float[4][];
        for (int i = 0; i < 144 * 8; ++i)
        {
            demo.Update(null, new Camera(1, 1, 0.1f, 100), null, StepDuration);
            for (int j = 0; j < 4; ++j)
            {
                var wheel = demo.Wheels[j];
                if (!demo.Simulation.Bodies[wheel].Awake)
                {
                    last[j] = null;
                    continue;
                }
                if (last[j] != null)
                    Assert.True(demo.Tires.GetCellCompressions(wheel, true).SequenceEqual(last[j]), $"Wheel {j} in timestep {i}.");
                last[j] = demo.Tires.GetCellCompressions(wheel).ToArray();
            }
        }
    }

    /// <summary>
    /// The wheels are drawn at newer poses than those their maps were measured at. That must not turn the dents around the axle.
    /// </summary>
    [Fact]
    public void MapsStayInPlaceWhileTheTractorTipsOver()
    {
        using var demo = CreateDemo();
        var bodies = demo.Simulation.Bodies;
        var center = bodies[demo.Wheels[0]].Pose.Position;
        var spin = new BodyVelocity(new Vector3(0, 8, 0), new Vector3(0, 0, 3));
        for (int i = 0; i < bodies.ActiveSet.Count; ++i)
        {
            var body = bodies[bodies.ActiveSet.IndexToHandle[i]];
            if (!body.Kinematic)
                body.Velocity = new BodyVelocity(spin.Linear + Vector3.Cross(spin.Angular, body.Pose.Position - center), spin.Angular);
        }
        var measured = new Vector3[4];
        var measuredSectors = new Vector3[4];
        int changes = 0;
        for (int i = 0; i < 144; ++i)
        {
            for (int j = 0; j < 4; ++j)
            {
                QuaternionEx.TransformUnitY(bodies[demo.Wheels[j]].Pose.Orientation, out var axis);
                measured[j] = Tires.GetGridStart(axis);
                measuredSectors[j] = Tires.GetSectorDirection(demo.Tires.GetDescription(demo.Wheels[j]), axis, 0);
            }
            demo.Simulation.Timestep(StepDuration);
            for (int j = 0; j < 4; ++j)
            {
                QuaternionEx.TransformUnitY(bodies[demo.Wheels[j]].Pose.Orientation, out var axis);
                Assert.InRange(Vector3.Dot(demo.Tires.GetGridStart(demo.Wheels[j], axis), measured[j]), 0.98f, 1.001f);
                Assert.InRange(Vector3.Dot(demo.Tires.GetSectorDirection(demo.Wheels[j], axis, 0), measuredSectors[j]), 0.98f, 1.001f);
                if (Vector3.Dot(Tires.GetGridStart(axis), measured[j]) < 0.9f)
                    ++changes;
            }
        }
        Assert.True(changes > 0, "No wheel tipped far enough.");
    }
}
