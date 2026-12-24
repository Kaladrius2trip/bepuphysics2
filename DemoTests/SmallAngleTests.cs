using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

/// <summary>
/// Angular constraints must measure small errors precisely. Otherwise, stiff joints turn the rounding of the angle into motion that never ends.
/// </summary>
public class SmallAngleTests
{
    [Fact]
    public void Atan2IsPreciseAllAround()
    {
        for (int i = -20000; i <= 20000; ++i)
        {
            var angle = i / 20000d * Math.PI;
            var actual = MathHelper.Atan2(new Vector<float>((float)(3 * Math.Sin(angle))), new Vector<float>((float)(3 * Math.Cos(angle))))[0];
            Assert.True(Math.Abs(actual - angle) < 6e-7 || Math.Abs(Math.Abs(actual - angle) - Math.Tau) < 6e-7, $"{angle}: {actual}");
        }
        foreach (var angle in new[] { 1e-3f, 1e-5f, 1e-8f, -1e-8f })
            Assert.InRange(MathHelper.Atan2(new Vector<float>(angle), Vector<float>.One)[0] / angle, 0.99999f, 1.00001f);
        Assert.Equal(0, MathHelper.Atan2(Vector<float>.Zero, Vector<float>.Zero)[0]);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void StiffAngularJointComesToRest(bool servo)
    {
        var pool = new BufferPool();
        var simulation = Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default), new SolveDescription(8, 4));
        var inertia = new Box(1, 0.1f, 0.3f).ComputeInertia(1);
        var orientation = QuaternionEx.CreateFromAxisAngle(Vector3.Normalize(new Vector3(1, 2, 3)), 0.7f);
        //Bodies start slightly out of line, so the joint has to do some work.
        var a = simulation.Bodies.Add(BodyDescription.CreateDynamic(orientation, inertia, default(CollidableDescription), new BodyActivityDescription(-1)));
        var b = simulation.Bodies.Add(BodyDescription.CreateDynamic(QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, 0.05f) * orientation, inertia, default(CollidableDescription), new BodyActivityDescription(-1)));
        if (servo)
            simulation.Solver.Add(a, b, new TwistServo { LocalBasisA = Quaternion.Identity, LocalBasisB = Quaternion.Identity, SpringSettings = new SpringSettings(1000, 1), ServoSettings = ServoSettings.Default });
        simulation.Solver.Add(a, b, new Hinge { LocalHingeAxisA = Vector3.UnitZ, LocalHingeAxisB = Vector3.UnitZ, SpringSettings = new SpringSettings(1000, 1) });
        //Only the relative motion matters: the push at the start may leave the pair rotating as a whole.
        float GetMotion() => (simulation.Bodies[a].Velocity.Angular - simulation.Bodies[b].Velocity.Angular).Length();
        for (int i = 0; i < 600; ++i)
            simulation.Timestep(1 / 288f);
        var largest = 0f;
        for (int i = 0; i < 300; ++i)
        {
            simulation.Timestep(1 / 288f);
            simulation.Bodies[a].Velocity.Angular *= 0.98f;
            simulation.Bodies[b].Velocity.Angular *= 0.98f;
            if (i > 200)
                largest = MathF.Max(largest, GetMotion());
        }
        Assert.InRange(largest, 0, 0.01f);
        simulation.Dispose();
        pool.Clear();
    }
}
