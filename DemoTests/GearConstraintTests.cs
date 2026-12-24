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
/// Headless verification of the gear/differential constraints (<see cref="GearConstraint"/>, <see cref="PlanetaryGearConstraint"/>).
/// All sims run with zero gravity and zero damping so the only thing acting on the bodies' spin is the constraint itself.
/// Bodies are spaced far apart and spin about X, so they never collide and never translate.
/// </summary>
public class GearConstraintTests
{
    private readonly ITestOutputHelper _output;
    public GearConstraintTests(ITestOutputHelper output) => _output = output;

    static readonly Vector3 X = new(1, 0, 0);

    static Simulation CreateSim(BufferPool pool)
    {
        //Zero gravity, zero damping: isolate the constraint behaviour.
        var narrow = new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1), maximumRecoveryVelocity: 2f, frictionCoefficient: 1f);
        var pose = new DemoPoseIntegratorCallbacks(Vector3.Zero, linearDamping: 0f, angularDamping: 0f);
        return Simulation.Create(pool, narrow, pose, new SolveDescription(8, 4));
    }

    static BodyHandle AddSpinner(Simulation sim, TypedIndex shape, BodyInertia inertia, float x, bool kinematic, float spinX)
    {
        var pose = new RigidPose(new Vector3(x, 0, 0), Quaternion.Identity);
        var collidable = new CollidableDescription(shape);
        var activity = new BodyActivityDescription(-1f); //never sleep
        var handle = kinematic
            ? sim.Bodies.Add(BodyDescription.CreateKinematic(pose, collidable, activity))
            : sim.Bodies.Add(BodyDescription.CreateDynamic(pose, inertia, collidable, activity));
        sim.Bodies[handle].Velocity.Angular = new Vector3(spinX, 0, 0);
        return handle;
    }

    static float SpinX(Simulation sim, BodyHandle h) => sim.Bodies[h].Velocity.Angular.X;

    [Fact]
    public void OpenDifferential_ConservesAndAverages()
    {
        //Three free dynamic shafts coupled by an open differential (TeethA == TeethB).
        //Constraint torques sum to zero about the axis (1 + 1 - 2 = 0), so total angular momentum is conserved.
        //Starting from (left=0, right=0, carrier=12) the system must converge to (4, 4, 4):
        //  - average law: left + right = 2*carrier
        //  - conservation: left + right + carrier = 12
        var pool = new BufferPool();
        var sim = CreateSim(pool);
        var shape = sim.Shapes.Add(new Sphere(0.5f));
        var inertia = new Sphere(0.5f).ComputeInertia(1f);

        var left = AddSpinner(sim, shape, inertia, 0, kinematic: false, spinX: 0);
        var right = AddSpinner(sim, shape, inertia, 10, kinematic: false, spinX: 0);
        var carrier = AddSpinner(sim, shape, inertia, 20, kinematic: false, spinX: 12);

        sim.Solver.Add(left, right, carrier, new PlanetaryGearConstraint
        {
            LocalAxisA = X,
            LocalAxisB = X,
            LocalAxisC = X,
            TeethA = 1,
            TeethB = 1,
            SpringSettings = new SpringSettings(60, 1)
        });

        for (int i = 0; i < 360; i++)
            sim.Timestep(1 / 60f);

        float l = SpinX(sim, left), r = SpinX(sim, right), c = SpinX(sim, carrier);
        _output.WriteLine($"open diff steady state: left={l:F3} right={r:F3} carrier={c:F3} (expect ~4,4,4)");
        _output.WriteLine($"average law residual |l+r-2c| = {MathF.Abs(l + r - 2 * c):F4}");

        Assert.True(MathF.Abs(l + r - 2 * c) < 0.2f, $"average law violated: l+r-2c = {l + r - 2 * c}");
        Assert.True(MathF.Abs(l - 4f) < 0.5f, $"left = {l}, expected ~4");
        Assert.True(MathF.Abs(r - 4f) < 0.5f, $"right = {r}, expected ~4");
        Assert.True(MathF.Abs(c - 4f) < 0.5f, $"carrier = {c}, expected ~4");

        sim.Dispose();
        pool.Clear();
    }

    [Fact]
    public void OpenDifferential_StoppedWheelDoublesTheOther()
    {
        //The signature open-diff behaviour: carrier driven at a fixed speed, one output stuck (e.g. wheel on grippy ground),
        //the other output spins at DOUBLE carrier speed (the "one wheel on ice" failure). carrier and left are kinematic
        //(re-driven every frame); right is dynamic and must converge to 2*carrier.
        var pool = new BufferPool();
        var sim = CreateSim(pool);
        var shape = sim.Shapes.Add(new Sphere(0.5f));
        var inertia = new Sphere(0.5f).ComputeInertia(1f);

        const float carrierSpeed = 6f;
        var left = AddSpinner(sim, shape, inertia, 0, kinematic: true, spinX: 0);       //stuck wheel
        var right = AddSpinner(sim, shape, inertia, 10, kinematic: false, spinX: 0);    //free wheel
        var carrier = AddSpinner(sim, shape, inertia, 20, kinematic: true, spinX: carrierSpeed);

        sim.Solver.Add(left, right, carrier, new PlanetaryGearConstraint
        {
            LocalAxisA = X, LocalAxisB = X, LocalAxisC = X, TeethA = 1, TeethB = 1, SpringSettings = new SpringSettings(60, 1)
        });

        for (int i = 0; i < 360; i++)
        {
            //Hold the kinematic driver + stuck wheel authoritative each frame.
            sim.Bodies[left].Velocity.Angular = Vector3.Zero;
            sim.Bodies[carrier].Velocity.Angular = new Vector3(carrierSpeed, 0, 0);
            sim.Timestep(1 / 60f);
        }

        float r = SpinX(sim, right);
        _output.WriteLine($"stuck-wheel test: left=0 carrier={carrierSpeed} right={r:F3} (expect ~{2 * carrierSpeed})");
        Assert.True(MathF.Abs(r - 2 * carrierSpeed) < 0.5f, $"right = {r}, expected ~{2 * carrierSpeed}");

        sim.Dispose();
        pool.Clear();
    }

    [Fact]
    public void GearConstraint_HoldsRatio()
    {
        //2-body gear: body A driven (kinematic) at 5 rad/s, body B dynamic, ratio -2 (meshing external gears spin opposite).
        //B must converge to ratio * A = -10.
        var pool = new BufferPool();
        var sim = CreateSim(pool);
        var shape = sim.Shapes.Add(new Sphere(0.5f));
        var inertia = new Sphere(0.5f).ComputeInertia(1f);

        const float driveSpeed = 5f;
        const float ratio = -2f;
        var a = AddSpinner(sim, shape, inertia, 0, kinematic: true, spinX: driveSpeed);
        var b = AddSpinner(sim, shape, inertia, 10, kinematic: false, spinX: 0);

        sim.Solver.Add(a, b, new GearConstraint
        {
            LocalAxisA = X, LocalAxisB = X, Ratio = ratio, SpringSettings = new SpringSettings(60, 1)
        });

        for (int i = 0; i < 360; i++)
        {
            sim.Bodies[a].Velocity.Angular = new Vector3(driveSpeed, 0, 0);
            sim.Timestep(1 / 60f);
        }

        float b1 = SpinX(sim, b);
        _output.WriteLine($"gear ratio test: A={driveSpeed} ratio={ratio} B={b1:F3} (expect ~{ratio * driveSpeed})");
        Assert.True(MathF.Abs(b1 - ratio * driveSpeed) < 0.5f, $"B = {b1}, expected ~{ratio * driveSpeed}");

        sim.Dispose();
        pool.Clear();
    }

    [Fact]
    public void LockedDifferential_BothOutputsEqual()
    {
        //Locked axle: open diff PLUS a 1:1 gear tying the two outputs together. carrier driven at 6;
        //both outputs forced equal AND their average = carrier, so both converge to 6 (no slip, unlike the open diff).
        var pool = new BufferPool();
        var sim = CreateSim(pool);
        var shape = sim.Shapes.Add(new Sphere(0.5f));
        var inertia = new Sphere(0.5f).ComputeInertia(1f);

        const float carrierSpeed = 6f;
        var left = AddSpinner(sim, shape, inertia, 0, kinematic: false, spinX: 0);
        var right = AddSpinner(sim, shape, inertia, 10, kinematic: false, spinX: 0);
        var carrier = AddSpinner(sim, shape, inertia, 20, kinematic: true, spinX: carrierSpeed);

        sim.Solver.Add(left, right, carrier, new PlanetaryGearConstraint
        {
            LocalAxisA = X, LocalAxisB = X, LocalAxisC = X, TeethA = 1, TeethB = 1, SpringSettings = new SpringSettings(60, 1)
        });
        //1:1 lock between the two outputs (same axis, same direction).
        sim.Solver.Add(left, right, new GearConstraint
        {
            LocalAxisA = X, LocalAxisB = X, Ratio = 1f, SpringSettings = new SpringSettings(60, 1)
        });

        for (int i = 0; i < 360; i++)
        {
            sim.Bodies[carrier].Velocity.Angular = new Vector3(carrierSpeed, 0, 0);
            sim.Timestep(1 / 60f);
        }

        float l = SpinX(sim, left), r = SpinX(sim, right);
        _output.WriteLine($"locked diff: left={l:F3} right={r:F3} (expect both ~{carrierSpeed})");
        Assert.True(MathF.Abs(l - r) < 0.3f, $"outputs not locked: left={l} right={r}");
        Assert.True(MathF.Abs(l - carrierSpeed) < 0.6f, $"left = {l}, expected ~{carrierSpeed}");

        sim.Dispose();
        pool.Clear();
    }
}
