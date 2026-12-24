using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Demos.Demos;
using Xunit;
using Xunit.Abstractions;
using static DemoTests.ShaftRig;

namespace DemoTests;

/// <summary>
/// Checks <see cref="Differential"/> against closed form solutions and in the situations a sandbox game would put it in.
/// </summary>
public class DifferentialTests
{
    static readonly Vector3 X = Vector3.UnitX, Z = Vector3.UnitZ;

    readonly ITestOutputHelper output;
    public DifferentialTests(ITestOutputHelper output) => this.output = output;

    static DifferentialTorques Torques(ShaftRig rig, ConstraintHandle differential) =>
        DifferentialTorques.Read(rig.Simulation, differential, Dt / rig.Simulation.Solver.SubstepCount);

    [Theory]
    [InlineData(1f, 1f, 1f)]
    [InlineData(1f, 3f, 1f)]
    [InlineData(3f, 1f, 1f)]
    [InlineData(1f, 40f, 1f)]
    [InlineData(0.02f, 0.06f, 0.02f)]
    public void OpenDifferential_LoadOnOneSideReachesEverything(float dragA, float dragB, float inertia)
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(inertia), b = rig.Shaft(inertia), input = rig.Shaft(0.1f * inertia), housing = rig.Fixed();
        rig.Drag(a, inertia, dragA);
        rig.Drag(b, inertia, dragB);
        const float inputTorque = 2, ratio = 4;
        rig.Torque(input, Z, inputTorque);
        var differential = rig.Simulation.Solver.Add(a, b, input, housing, new Differential(X, X, Z, ratio));
        rig.Run(15);

        var side = inputTorque * ratio / 2;
        var torques = Torques(rig, differential);
        Close(side, torques.OutputA, 0.002f, "torque A");
        Close(side, torques.OutputB, 0.002f, "torque B");
        Close(inputTorque, torques.InputLoad, 0.002f, "input load");
        float spinA = rig.Spin(a, X), spinB = rig.Spin(b, X), spinInput = rig.Spin(input, Z);
        Close(side / dragA, spinA, 0.005f, "spin A");
        Close(side / dragB, spinB, 0.005f, "spin B");
        Close(ratio * (spinA + spinB) / 2, spinInput, 0.0005f, "gear relation under load");
        Close(dragA * spinA * spinA + dragB * spinB * spinB, inputTorque * spinInput, 0.005f, "power");
    }

    [Theory]
    [InlineData(0f, 0f)]
    [InlineData(0.1f, 0.2f)]
    [InlineData(float.MaxValue, 0f)]
    public void SidesAreInterchangeable(float preload, float bias)
    {
        //The same scene twice with the outputs swapped. Any preference for the output that is solved first would make the results differ.
        (float Loaded, float Free, float Input) RunScene(bool swap)
        {
            using var rig = new ShaftRig();
            BodyHandle loaded = rig.Shaft(0.5f), free = rig.Shaft(0.5f), input = rig.Shaft(0.02f), housing = rig.Fixed();
            rig.Torque(input, Z, 3);
            var description = new Differential(X, X, Z, 4) { LockPreload = preload, LockBias = bias };
            rig.Simulation.Solver.Add(swap ? free : loaded, swap ? loaded : free, input, housing, description);
            var time = 0f;
            rig.Run(3, () =>
            {
                time += Dt;
                rig.Simulation.Bodies[loaded].ApplyAngularImpulse(X * (-20 * MathF.Max(0, MathF.Sin(time * 9)) * Dt));
            });
            return (rig.Spin(loaded, X), rig.Spin(free, X), rig.Spin(input, Z));
        }
        var normal = RunScene(false);
        var swapped = RunScene(true);
        output.WriteLine($"{normal} {swapped}");
        Close(normal.Loaded, swapped.Loaded, 1e-4f, "loaded side");
        Close(normal.Free, swapped.Free, 1e-4f, "free side");
        Close(normal.Input, swapped.Input, 1e-4f, "input");
    }

    [Theory]
    [InlineData(0f, 0.25f)]
    [InlineData(2f, 0f)]
    [InlineData(1f, 0.1f)]
    public void LimitedSlip_SendsTheSetTorqueToTheSlowerSide(float preload, float bias)
    {
        using var rig = new ShaftRig();
        BodyHandle spinning = rig.Shaft(1), held = rig.Fixed(), input = rig.Shaft(0.1f), housing = rig.Fixed();
        rig.Drag(spinning, 1, 1);
        rig.Torque(input, Z, 5);
        var differential = rig.Simulation.Solver.Add(spinning, held, input, housing, new Differential(X, X, Z, 4) { LockPreload = preload, LockBias = bias });
        rig.Run(20);
        var friction = preload + bias * 20;
        var torques = Torques(rig, differential);
        Close(10 - friction, torques.OutputA, 0.005f, "spinning side");
        Close(10 + friction, torques.OutputB, 0.005f, "held side");
        Close(5, torques.InputLoad, 0.005f, "input load");
    }

    [Fact]
    public void Locked_KeepsOutputsTogetherUnderUnevenLoad()
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(1), b = rig.Shaft(1), input = rig.Shaft(0.1f), housing = rig.Fixed();
        rig.Drag(a, 1, 0.1f);
        rig.Drag(b, 1, 3);
        rig.Torque(input, X, 10);
        rig.Simulation.Solver.Add(a, b, input, housing, new Differential(X, X, X) { LockPreload = float.MaxValue });
        var largestDifference = 0f;
        rig.Run(10, () => largestDifference = MathF.Max(largestDifference, MathF.Abs(rig.Spin(a, X) - rig.Spin(b, X))));
        Close(10 / 3.1f, rig.Spin(a, X), 0.005f, "spin");
        Assert.True(largestDifference < 0.05f, $"outputs differed by {largestDifference}");
    }

    [Fact]
    public void HousingTakesTheReaction()
    {
        //Nothing outside acts on this machine, so whatever its engine does, the total angular momentum has to stay zero.
        using var rig = new ShaftRig();
        var bodies = rig.Simulation.Bodies;
        var solver = rig.Simulation.Solver;
        var housing = bodies.Add(BodyDescription.CreateDynamic(RigidPose.Identity, ShaftRig.Inertia(20, 100), default, -1));
        BodyHandle Mount(float inertia, Vector3 offset, Vector3 axis)
        {
            var shaft = bodies.Add(BodyDescription.CreateDynamic(offset, ShaftRig.Inertia(inertia), default, -1));
            solver.Add(housing, shaft, new Hinge { LocalOffsetA = offset, LocalHingeAxisA = axis, LocalHingeAxisB = axis, SpringSettings = new SpringSettings(60, 1) });
            return shaft;
        }
        BodyHandle a = Mount(0.5f, -X, X), b = Mount(0.5f, X, X), input = Mount(0.1f, Z, Z);
        solver.Add(input, housing, new AngularAxisMotor { LocalAxisA = Z, TargetVelocity = 1e6f, Settings = new MotorSettings(2, 0) });
        solver.Add(a, b, input, housing, new Differential(X, X, Z, 4));
        rig.Run(2);

        Vector3 center = default, momentum = default;
        var totalMass = 0f;
        var all = new[] { housing, a, b, input };
        foreach (var handle in all)
        {
            var mass = 1 / bodies[handle].LocalInertia.InverseMass;
            center += mass * bodies[handle].Pose.Position;
            totalMass += mass;
        }
        center /= totalMass;
        foreach (var handle in all)
        {
            var body = bodies[handle];
            momentum += body.Velocity.Angular / body.LocalInertia.InverseInertiaTensor.XX + Vector3.Cross(body.Pose.Position - center, body.Velocity.Linear) / body.LocalInertia.InverseMass;
        }
        Assert.True(rig.Spin(input, Z) > 10, "the machine should be running");
        Assert.True(momentum.Length() < 0.01f, $"angular momentum appeared from nowhere: {momentum}");
    }

    [Theory]
    [InlineData(4)]
    [InlineData(8)]
    public void AllWheelDrive_ThreeDifferentialsSettleOnTheExactSpeeds(int substeps)
    {
        using var rig = new ShaftRig(substeps);
        BodyHandle engine = rig.Shaft(0.05f), front = rig.Shaft(0.05f), rear = rig.Shaft(0.05f), housing = rig.Fixed();
        BodyHandle[] wheels = { rig.Shaft(1), rig.Shaft(1), rig.Shaft(1), rig.Shaft(1) };
        float[] drags = { 1, 2, 4, 40 };
        for (int i = 0; i < 4; ++i)
            rig.Drag(wheels[i], 1, drags[i]);
        rig.Torque(engine, Z, 10);
        rig.Simulation.Solver.Add(front, rear, engine, housing, new Differential(Z, Z, Z) { TorqueShareA = 0.4f });
        rig.Simulation.Solver.Add(wheels[0], wheels[1], front, housing, new Differential(X, X, Z, 4));
        rig.Simulation.Solver.Add(wheels[2], wheels[3], rear, housing, new Differential(X, X, Z, 4));
        rig.Run(20);
        float[] torques = { 8, 8, 12, 12 };
        for (int i = 0; i < 4; ++i)
            Close(torques[i] / drags[i], rig.Spin(wheels[i], X), 0.005f, $"wheel {i}");
    }

    [Theory]
    [InlineData(5f)]
    [InlineData(100f)]
    [InlineData(1500f)]
    public void ViolentLoadsDoNotBreakTheGears(float speed)
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(0.1f), b = rig.Shaft(0.1f), input = rig.Shaft(0.01f), housing = rig.Fixed();
        var bodies = rig.Simulation.Bodies;
        bodies[a].Velocity.Angular = bodies[b].Velocity.Angular = X * speed;
        bodies[input].Velocity.Angular = Z * speed * 4;
        var differential = rig.Simulation.Solver.Add(a, b, input, housing, new Differential(X, X, Z, 4));
        var random = new Random(5);
        rig.Run(5, () =>
        {
            //Each frame, jerk one of the outputs hard enough to change its speed by up to 100 rad/s.
            bodies[random.Next(2) == 0 ? a : b].ApplyAngularImpulse(X * (10 * (2 * random.NextSingle() - 1)));
        });
        var before = bodies[a].Velocity.Angular.X + bodies[b].Velocity.Angular.X + 0.2f * bodies[input].Velocity.Angular.Z;
        rig.Run(2);
        rig.Simulation.Solver.GetDescription(differential, out Differential description);
        output.WriteLine($"phase error {description.PhaseError}");
        Assert.True(MathF.Abs(description.PhaseError) < 1e-3f, $"gears are left {description.PhaseError} rad out of phase");
        Close((rig.Spin(a, X) + rig.Spin(b, X)) * 2, rig.Spin(input, Z), 0.001f, "gear relation");
        //Energy must not be pumped into the machine once the jerking stops.
        var after = bodies[a].Velocity.Angular.X + bodies[b].Velocity.Angular.X + 0.2f * bodies[input].Velocity.Angular.Z;
        Assert.True(MathF.Abs(after) <= MathF.Abs(before) * 1.02f + 1, $"machine sped up on its own: {before} to {after}");
    }

    [Fact]
    public void ChangingTheLockKeepsThePhase()
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(0.1f), b = rig.Shaft(0.1f), input = rig.Shaft(0.01f), housing = rig.Fixed();
        rig.Drag(a, 0.1f, 1);
        rig.Drag(b, 0.1f, 2);
        rig.Torque(input, Z, 2);
        var solver = rig.Simulation.Solver;
        var differential = solver.Add(a, b, input, housing, new Differential(X, X, Z, 4));
        rig.Run(5);
        var toggle = false;
        rig.Run(5, () =>
        {
            solver.GetDescription(differential, out Differential description);
            description.LockPreload = (toggle = !toggle) ? 0.001f : 0;
            solver.ApplyDescription(differential, description);
        });
        Close((rig.Spin(a, X) + rig.Spin(b, X)) * 2, rig.Spin(input, Z), 0.002f, "gear relation");
        Close(2, Torques(rig, differential).InputLoad, 0.005f, "input load");
    }

    static Vector3[] RunCrowd(IThreadDispatcher dispatcher)
    {
        using var rig = new ShaftRig();
        var random = new Random(5);
        var tracked = new List<BodyHandle>();
        for (int i = 0; i < 500; ++i)
        {
            BodyHandle a = rig.Shaft(1), b = rig.Shaft(1), input = rig.Shaft(0.05f), housing = rig.Shaft(20);
            rig.Drag(a, 1, 1 + random.NextSingle());
            rig.Drag(b, 1, 1 + 5 * random.NextSingle());
            rig.Torque(input, Z, 1 + random.NextSingle());
            rig.Simulation.Solver.Add(a, b, input, housing, new Differential(X, X, Z, 4) { LockBias = i % 3 * 0.1f });
            tracked.Add(a);
            tracked.Add(input);
            tracked.Add(housing);
        }
        for (int i = 0; i < 120; ++i)
            rig.Simulation.Timestep(Dt, dispatcher);
        return tracked.ConvertAll(handle => rig.Simulation.Bodies[handle].Velocity.Angular).ToArray();
    }

    [Fact]
    public void MultithreadingGivesTheSameResult()
    {
        var single = RunCrowd(null);
        using var dispatcher = new ThreadDispatcher(4);
        var multiple = RunCrowd(dispatcher);
        for (int i = 0; i < single.Length; ++i)
            Assert.True((single[i] - multiple[i]).Length() <= 1e-3f * (1 + single[i].Length()), $"body {i}: {single[i]} vs {multiple[i]}");
    }

    [Theory]
    [InlineData(1f, 1f, 1f, 0.5f)]
    [InlineData(1f, 3f, 1f, 0.5f)]
    [InlineData(1f, 40f, 1f, 0.5f)]
    [InlineData(0.02f, 0.06f, 0.02f, 0.5f)]
    [InlineData(1f, 2f, 1f, 0.3f)]
    public void Motor_SplitsItsTorqueWhateverTheLoads(float dragA, float dragB, float inertia, float shareA)
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(inertia), b = rig.Shaft(2 * inertia), housing = rig.Fixed();
        rig.Drag(a, inertia, dragA);
        rig.Drag(b, 2 * inertia, dragB);
        //The target is out of reach, so the motor works at its limit.
        var differential = rig.Simulation.Solver.Add(a, b, housing, new DifferentialMotor(X, X, 1e6f, new MotorSettings(8, 0)) { TorqueShareA = shareA });
        rig.Run(20);
        var torques = DifferentialTorques.ReadMotor(rig.Simulation, differential, Dt / Substeps);
        Close(8 * shareA, torques.OutputA, 0.001f, "torque A");
        Close(8 * (1 - shareA), torques.OutputB, 0.001f, "torque B");
        Close(8 * shareA / dragA, rig.Spin(a, X), 0.005f, "spin A");
        Close(8 * (1 - shareA) / dragB, rig.Spin(b, X), 0.005f, "spin B");
    }

    [Theory]
    [InlineData(10f)]
    [InlineData(-10f)]
    public void Motor_HoldsTheAverageSpeed(float target)
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(1), b = rig.Shaft(1), housing = rig.Fixed();
        rig.Drag(a, 1, 1);
        rig.Drag(b, 1, 4);
        var differential = rig.Simulation.Solver.Add(a, b, housing, new DifferentialMotor(X, X, target, new MotorSettings(1000, 0)));
        rig.Run(10);
        //Equal torques and an average speed of 10: spinA = 4 * spinB.
        Close(target * 1.6f, rig.Spin(a, X), 0.002f, "lightly loaded output");
        Close(target * 0.4f, rig.Spin(b, X), 0.002f, "heavily loaded output");
        Close(target * 3.2f, DifferentialTorques.ReadMotor(rig.Simulation, differential, Dt / Substeps).InputLoad, 0.002f, "motor torque");
        //Without torque, the outputs coast independently.
        rig.Simulation.Solver.ApplyDescription(differential, new DifferentialMotor(X, X, target, new MotorSettings(0, 0)));
        rig.Run(10);
        Close(0, rig.Spin(a, X), 0.01f, "coasting output A");
        Close(0, rig.Spin(b, X), 0.01f, "coasting output B");
    }

    [Theory]
    [InlineData(0f, 0.25f, 1e6f)]
    [InlineData(2f, 0f, 1e6f)]
    [InlineData(1f, 0.1f, 1e6f)]
    [InlineData(1f, 0.1f, 3f)]
    public void Motor_LimitedSlipSendsTheSetTorqueToTheSlowerSide(float preload, float bias, float target)
    {
        using var rig = new ShaftRig();
        BodyHandle spinning = rig.Shaft(1), held = rig.Fixed(), housing = rig.Fixed();
        rig.Drag(spinning, 1, 1);
        var differential = rig.Simulation.Solver.Add(spinning, held, housing, new DifferentialMotor(X, X, target, new MotorSettings(20, 0)) { LockPreload = preload, LockBias = bias });
        rig.Run(20);
        var torques = DifferentialTorques.ReadMotor(rig.Simulation, differential, Dt / Substeps);
        var friction = preload + bias * torques.InputLoad;
        Close(torques.InputLoad / 2 - friction, torques.OutputA, 0.002f, "spinning side");
        Close(torques.InputLoad / 2 + friction, torques.OutputB, 0.002f, "held side");
        Close(torques.OutputA, rig.Spin(spinning, X), 0.005f, "spin");
        if (target > 100)
            Close(20, torques.InputLoad, 0.001f, "motor at its limit");
        else
            Close(2 * target, rig.Spin(spinning, X), 0.002f, "motor below its limit holds the average speed");
    }

    [Fact]
    public void Motor_LockedKeepsOutputsTogether()
    {
        using var rig = new ShaftRig();
        BodyHandle a = rig.Shaft(1), b = rig.Shaft(3), housing = rig.Fixed();
        rig.Drag(a, 1, 0.1f);
        rig.Drag(b, 3, 3);
        rig.Simulation.Solver.Add(a, b, housing, new DifferentialMotor(X, X, 1e6f, new MotorSettings(10, 0)) { LockPreload = float.MaxValue });
        var largestDifference = 0f;
        rig.Run(15, () => largestDifference = MathF.Max(largestDifference, MathF.Abs(rig.Spin(a, X) - rig.Spin(b, X))));
        Close(10 / 3.1f, rig.Spin(a, X), 0.005f, "spin");
        Assert.True(largestDifference < 0.05f, $"outputs differed by {largestDifference}");
    }

    [Theory]
    [InlineData(0f, 0f)]
    [InlineData(0.1f, 0.2f)]
    [InlineData(float.MaxValue, 0f)]
    public void Motor_SidesAreInterchangeableAndHousingTakesTheReaction(float preload, float bias)
    {
        (float Loaded, float Free, float Housing) RunScene(bool swap)
        {
            using var rig = new ShaftRig();
            BodyHandle loaded = rig.Shaft(0.5f), free = rig.Shaft(0.5f), housing = rig.Shaft(10);
            var description = new DifferentialMotor(X, X, 200, new MotorSettings(12, 0)) { LockPreload = preload, LockBias = bias };
            rig.Simulation.Solver.Add(swap ? free : loaded, swap ? loaded : free, housing, description);
            float time = 0, outside = 0;
            rig.Run(3, () =>
            {
                time += Dt;
                var impulse = -20 * MathF.Max(0, MathF.Sin(time * 9)) * Dt;
                outside += impulse;
                rig.Simulation.Bodies[loaded].ApplyAngularImpulse(X * impulse);
            });
            Close(outside, 0.5f * (rig.Spin(loaded, X) + rig.Spin(free, X)) + 10 * rig.Spin(housing, X), 0.001f, "angular momentum");
            return (rig.Spin(loaded, X), rig.Spin(free, X), rig.Spin(housing, X));
        }
        var normal = RunScene(false);
        var swapped = RunScene(true);
        output.WriteLine($"{normal} {swapped}");
        Close(normal.Loaded, swapped.Loaded, 1e-4f, "loaded side");
        Close(normal.Free, swapped.Free, 1e-4f, "free side");
        Close(normal.Housing, swapped.Housing, 1e-4f, "housing");
    }

    /// <summary>
    /// Solves one motorized differential with aligned axes and checks the result: both impulses are within their limits, and an impulse only leaves an error behind
    /// if it is at its limit and pushes in the direction that reduces the error.
    /// </summary>
    static bool MotorSolutionIsValid(float inverseInertiaA, float inverseInertiaB, float inverseInertiaHousing, float spinA, float spinB, float shareA, float target,
        float maximumMotor, float preload, float bias, out string result)
    {
        static BodyInertiaWide Wide(float inverseInertia)
        {
            var inertia = new BodyInertiaWide();
            inertia.InverseInertiaTensor.XX = inertia.InverseInertiaTensor.YY = inertia.InverseInertiaTensor.ZZ = new Vector<float>(inverseInertia);
            return inertia;
        }
        Vector3Wide.Broadcast(X, out var axis);
        QuaternionWide.Broadcast(Quaternion.Identity, out var orientation);
        Vector3Wide position = default;
        var prestep = new DifferentialMotorPrestepData
        {
            LocalAxisA = axis,
            LocalAxisB = axis,
            TorqueShareA = new Vector<float>(shareA),
            TargetVelocity = new Vector<float>(target),
            LockPreload = new Vector<float>(preload),
            LockBias = new Vector<float>(bias),
            Settings = new MotorSettingsWide { MaximumForce = new Vector<float>(maximumMotor), Damping = new Vector<float>(float.MaxValue) }
        };
        BodyVelocityWide a = default, b = default, housing = default;
        a.Angular.X = new Vector<float>(spinA);
        b.Angular.X = new Vector<float>(spinB);
        DifferentialMotorAccumulatedImpulses impulses = default;
        //With a time step of 1, forces and impulses are the same numbers.
        DifferentialMotorFunctions.Solve(position, orientation, Wide(inverseInertiaA), position, orientation, Wide(inverseInertiaB), position, orientation, Wide(inverseInertiaHousing),
            1, 1, ref prestep, ref impulses, ref a, ref b, ref housing);
        float motor = impulses.Motor[0], locking = impulses.Lock[0];
        float relativeA = a.Angular.X[0] - housing.Angular.X[0], relativeB = b.Angular.X[0] - housing.Angular.X[0];
        var motorError = target - (shareA * relativeA + (1 - shareA) * relativeB);
        var lockError = relativeB - relativeA;
        var maximumLock = preload + bias * MathF.Abs(motor);
        var tolerance = 1e-3f * (1 + MathF.Abs(target) + MathF.Abs(spinA) + MathF.Abs(spinB) + (inverseInertiaA + inverseInertiaB + inverseInertiaHousing) * (MathF.Abs(motor) + MathF.Abs(locking)));
        static bool RowIsValid(float impulse, float limit, float error, float tolerance) =>
            MathF.Abs(impulse) <= limit * 1.0001f + 1e-6f && (MathF.Abs(error) <= tolerance || (MathF.Abs(impulse) >= limit * 0.9999f - 1e-6f && impulse * error >= 0));
        result = $"motor {motor} of {maximumMotor}, error {motorError}; lock {locking} of {maximumLock}, error {lockError}";
        return RowIsValid(motor, maximumMotor, motorError, tolerance) && RowIsValid(locking, maximumLock, lockError, tolerance);
    }

    [Fact]
    public void Motor_StallsAgainstALockItCannotBreak()
    {
        //Only output A can move, so the lock holds it against the motor. The motor has to stop at its limit instead of turning the output.
        var valid = MotorSolutionIsValid(1, 0, 0, 0, 0, 0.5f, 1, 1e6f, 1e8f, 0, out var result);
        output.WriteLine(result);
        Assert.True(valid, result);
        Assert.StartsWith("motor 1000000 of", result);

        var random = new Random(5);
        float Range(float minimum, float maximum) => minimum + (maximum - minimum) * random.NextSingle();
        const int count = 100000;
        int failures = 0;
        for (int i = 0; i < count; ++i)
        {
            float inverse = MathF.Pow(10, Range(-2, 1)), spin = Range(-10, 10), shareA = Range(0.1f, 0.9f), target = Range(-10, 10);
            float maximum = MathF.Pow(10, Range(-2, 5)), preload = i % 4 == 0 ? 0 : MathF.Pow(10, Range(-2, 6)), bias = i % 3 == 0 ? Range(0, 1) : 0;
            bool aMoves = i % 2 == 0;
            if (!MotorSolutionIsValid(aMoves ? inverse : 0, aMoves ? 0 : inverse, 0, aMoves ? spin : 0, aMoves ? 0 : spin, shareA, target, maximum, preload, bias, out result) && failures++ < 5)
                output.WriteLine($"1/I {inverse}, A moves {aMoves}, spin {spin}, share {shareA}, target {target}, preload {preload}, bias {bias}: {result}");
        }
        Assert.Equal(0, failures);
    }

    /// <summary>
    /// If one output is much heavier than the other, both rows of the block nearly control the same motion. The lock still has to hold the outputs together.
    /// </summary>
    [Theory]
    [InlineData(1e-2f)]
    [InlineData(1e-3f)]
    [InlineData(1e-4f)]
    [InlineData(1e-5f)]
    [InlineData(2e-6f)]
    [InlineData(1e-7f)]
    public void Motor_LockHoldsVeryDifferentOutputsTogether(float inverseInertiaB)
    {
        foreach (var (inverseA, inverseB) in new[] { (1f, inverseInertiaB), (inverseInertiaB, 1f) })
        {
            foreach (var maximumMotor in new[] { 1e6f, 1e9f })
            {
                using var rig = new ShaftRig(1);
                BodyHandle a = rig.Shaft(1 / inverseA), b = rig.Shaft(1 / inverseB);
                rig.Simulation.Solver.Add(a, b, rig.Fixed(), new DifferentialMotor(X, X, 1, new MotorSettings(maximumMotor / Dt, 0)) { LockPreload = 1e8f / Dt });
                rig.Run(Dt);
                float spinA = rig.Spin(a, X), spinB = rig.Spin(b, X);
                output.WriteLine($"1/I {inverseA} and {inverseB}, motor {maximumMotor}: {spinA}, {spinB}");
                //With impulses in the millions, a float can't resolve the speed of the light output any better than this.
                Assert.InRange(MathF.Abs(spinA - spinB), 0, inverseInertiaB < 1e-6f ? 0.15f : 0.05f);
                Assert.InRange(spinA, 0, 1.05f);
                //The motor is strong enough to reach its speed in a single timestep, unless the shaft is too heavy.
                if (inverseInertiaB >= 1e-5f)
                    Assert.InRange(spinA, 0.95f, 1.05f);
            }
        }
    }

    [Fact]
    public void Motor_NeverPushesAwayFromItsTarget()
    {
        //Friction depends on the motor. Cutting the motor to its limit also cuts the friction, and the motor may then have to push the other way.
        var valid = MotorSolutionIsValid(0.2f, 10, 0, -8, 8, 0.8f, -6, 0.4f, 0.4f, 0.4f, out var result);
        output.WriteLine(result);
        Assert.True(valid, result);

        var random = new Random(5);
        float Range(float minimum, float maximum) => minimum + (maximum - minimum) * random.NextSingle();
        const int count = 200000;
        int failures = 0;
        for (int i = 0; i < count; ++i)
        {
            float inverseA = MathF.Pow(10, Range(-2, 1)), inverseB = MathF.Pow(10, Range(-2, 1)), inverseHousing = i % 2 == 0 ? 0 : MathF.Pow(10, Range(-3, 0));
            float spinA = Range(-10, 10), spinB = Range(-10, 10), shareA = i % 3 == 0 ? 0.5f : Range(0, 1), target = Range(-10, 10);
            float maximum = i % 5 == 0 ? float.MaxValue : MathF.Pow(10, Range(-2, 2)), preload = i % 4 == 0 ? 0 : Range(0, 2), bias = i % 7 == 0 ? 0 : Range(0, 1);
            if (!MotorSolutionIsValid(inverseA, inverseB, inverseHousing, spinA, spinB, shareA, target, maximum, preload, bias, out result) && failures++ < 5)
                output.WriteLine($"1/IA {inverseA}, 1/IB {inverseB}, 1/IH {inverseHousing}, spins {spinA} {spinB}, share {shareA}, target {target}, preload {preload}, bias {bias}: {result}");
        }
        Assert.True(failures == 0, $"{failures} of {count} random differentials were solved incorrectly");
    }

    [Fact]
    public void Motor_MatchesTheFullDifferential()
    {
        //A light input shaft behind the same motor has to give the same motion.
        (float A, float B) RunScene(bool full)
        {
            using var rig = new ShaftRig();
            BodyHandle a = rig.Shaft(1), b = rig.Shaft(1), housing = rig.Fixed();
            rig.Drag(a, 1, 0.5f);
            rig.Drag(b, 1, 2);
            if (full)
            {
                var input = rig.Shaft(1e-3f);
                rig.Torque(input, Z, 2);
                rig.Simulation.Solver.Add(a, b, input, housing, new Differential(X, X, Z, 4) { LockBias = 0.1f });
            }
            else
                rig.Simulation.Solver.Add(a, b, housing, new DifferentialMotor(X, X, 1e6f, new MotorSettings(8, 0)) { LockBias = 0.1f });
            rig.Run(1);
            return (rig.Spin(a, X), rig.Spin(b, X));
        }
        var full = RunScene(true);
        var motor = RunScene(false);
        output.WriteLine($"full {full}, motor {motor}");
        Close(full.A, motor.A, 0.01f, "output A");
        Close(full.B, motor.B, 0.01f, "output B");
    }
}
