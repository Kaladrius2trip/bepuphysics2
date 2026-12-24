using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

/// <summary>
/// Differentials under a real (finite) external load instead of hard velocity-forcing. The carrier is the driven input
/// (held at a fixed speed). A viscous brake - external angular impulse proportional to spin - is applied to the right
/// wheel, the way grippy ground would resist it. This is what makes the three diff modes visibly different and what
/// lets a limited-slip clamp actually matter (hard velocity-forcing is infinite torque, which would swamp any clamp).
/// </summary>
public class GearLoadTests
{
    private readonly ITestOutputHelper _output;
    public GearLoadTests(ITestOutputHelper output) => _output = output;

    static readonly Vector3 X = new(1, 0, 0);

    enum Coupling { Open, LimitedSlip, Locked }

    // Drives the carrier at carrierSpeed, applies a viscous brake to the right wheel, and returns the settled wheel spins.
    static (float left, float right) RunBrakedDiff(Coupling coupling, float lsdClampTorque, float drag, float carrierSpeed)
    {
        var pool = new BufferPool();
        var narrow = new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1), 2f, 1f);
        var pose = new DemoPoseIntegratorCallbacks(Vector3.Zero, 0f, 0f);
        var sim = Simulation.Create(pool, narrow, pose, new SolveDescription(8, 4));

        var shape = sim.Shapes.Add(new Sphere(0.5f));
        var inertia = new Sphere(0.5f).ComputeInertia(1f);
        var stiff = new SpringSettings(60, 1);

        BodyHandle Add(float x, bool kinematic, float spin)
        {
            var h = kinematic
                ? sim.Bodies.Add(BodyDescription.CreateKinematic(new RigidPose(new Vector3(x, 0, 0)), new CollidableDescription(shape), new BodyActivityDescription(-1f)))
                : sim.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(new Vector3(x, 0, 0)), inertia, new CollidableDescription(shape), new BodyActivityDescription(-1f)));
            sim.Bodies[h].Velocity.Angular = new Vector3(spin, 0, 0);
            return h;
        }

        var left = Add(0, false, 0);
        var right = Add(10, false, 0);
        var carrier = Add(20, true, carrierSpeed);

        sim.Solver.Add(left, right, carrier, new PlanetaryGearConstraint
        {
            LocalAxisA = X, LocalAxisB = X, LocalAxisC = X, TeethA = 1, TeethB = 1, SpringSettings = stiff
        });
        if (coupling == Coupling.LimitedSlip)
        {
            //Limited-slip: couple the two outputs up to a torque limit, then slip. Reuses the existing force-limited motor.
            sim.Solver.Add(left, right, new AngularAxisGearMotor { LocalAxisA = X, VelocityScale = 1f, Settings = new MotorSettings(lsdClampTorque, 0f) });
        }
        else if (coupling == Coupling.Locked)
        {
            sim.Solver.Add(left, right, new GearConstraint { LocalAxisA = X, LocalAxisB = X, Ratio = 1f, SpringSettings = stiff });
        }

        const float dt = 1 / 60f;
        for (int i = 0; i < 600; i++)
        {
            sim.Bodies[carrier].Velocity.Angular = new Vector3(carrierSpeed, 0, 0); //hold the input shaft
            var wR = sim.Bodies[right].Velocity.Angular.X;
            sim.Bodies[right].ApplyAngularImpulse(new Vector3(-drag * wR * dt, 0, 0)); //viscous external brake
            sim.Timestep(dt);
        }

        var l = sim.Bodies[left].Velocity.Angular.X;
        var r = sim.Bodies[right].Velocity.Angular.X;
        sim.Dispose();
        pool.Clear();
        return (l, r);
    }

    [Fact]
    public void LimitedSlip_ClampGovernsTheSplit()
    {
        const float carrierSpeed = 6f;
        const float drag = 3.0f;
        float Split((float left, float right) s) => MathF.Abs(s.left - s.right);

        var open = RunBrakedDiff(Coupling.Open, 0, drag, carrierSpeed);
        var locked = RunBrakedDiff(Coupling.Locked, 0, drag, carrierSpeed);
        float[] clamps = { 0.01f, 0.05f, 0.2f, 1f, 5f, 50f };
        var splits = new float[clamps.Length];

        _output.WriteLine($"carrier={carrierSpeed}, drag={drag} (viscous brake on right wheel)");
        _output.WriteLine($"  OPEN   L={open.left:0.0} R={open.right:0.0}  split={Split(open):0.00}");
        for (int i = 0; i < clamps.Length; i++)
        {
            var s = RunBrakedDiff(Coupling.LimitedSlip, clamps[i], drag, carrierSpeed);
            splits[i] = Split(s);
            _output.WriteLine($"  LSD clamp={clamps[i]:0.00}  L={s.left:0.0} R={s.right:0.0}  split={splits[i]:0.00}");
        }
        _output.WriteLine($"  LOCKED L={locked.left:0.0} R={locked.right:0.0}  split={Split(locked):0.00}");

        Assert.True(Split(locked) < 0.5f, $"locked should stay rigid, split={Split(locked)}");
        Assert.True(Split(open) > 6f, $"open should differentiate freely, split={Split(open)}");
        Assert.True(splits[0] > splits[^1] + 0.5f, $"clamp should govern slip: weakest-clamp split {splits[0]} should exceed strongest {splits[^1]}");
        Assert.True(splits[^1] < Split(open), $"strong LSD should resist differentiation more than open");
    }
}
