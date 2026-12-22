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
using Demos.Demos.Cars;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

/// <summary>
/// Checks <see cref="Differential"/> against closed form solutions and in the situations a sandbox game would put it in.
/// </summary>
public class DifferentialTests
{
    const float Dt = 1 / 60f;
    const int Substeps = 8;
    static readonly Vector3 X = Vector3.UnitX, Z = Vector3.UnitZ;

    readonly ITestOutputHelper output;
    public DifferentialTests(ITestOutputHelper output) => this.output = output;

    sealed class Rig : IDisposable
    {
        public readonly BufferPool Pool = new();
        public readonly Simulation Simulation;
        int count;

        public Rig(int substeps = Substeps, int iterations = 1)
        {
            Simulation = Simulation.Create(Pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), new SolveDescription(iterations, substeps));
        }

        public static BodyInertia Inertia(float inertia, float mass = 1) => new()
        {
            InverseMass = 1 / mass,
            InverseInertiaTensor = new Symmetric3x3 { XX = 1 / inertia, YY = 1 / inertia, ZZ = 1 / inertia }
        };

        //Bodies have no shapes and don't share positions, so nothing but the constraints can act on them.
        public BodyHandle Shaft(float inertia) => Simulation.Bodies.Add(BodyDescription.CreateDynamic(new Vector3(++count * 5, 0, 0), Inertia(inertia), default, -1));
        public BodyHandle Fixed() => Simulation.Bodies.Add(BodyDescription.CreateKinematic(new Vector3(0, 20, ++count * 5), default, -1));

        public void Torque(BodyHandle shaft, Vector3 axis, float torque) =>
            Simulation.Solver.Add(shaft, new OneBodyAngularMotor { TargetVelocity = axis * MathF.CopySign(1e6f, torque), Settings = new MotorSettings(MathF.Abs(torque), 0) });
        //Motor damping acts relative to the body's inertia.
        public void Drag(BodyHandle shaft, float inertia, float drag) =>
            Simulation.Solver.Add(shaft, new OneBodyAngularMotor { Settings = new MotorSettings(float.MaxValue, inertia / drag) });

        public float Spin(BodyHandle shaft, Vector3 axis) => Vector3.Dot(Simulation.Bodies[shaft].Velocity.Angular, axis);
        public DifferentialTorques Torques(ConstraintHandle differential) => DifferentialTorques.Read(Simulation, differential, Dt / Simulation.Solver.SubstepCount);

        public void Run(float duration, Action beforeStep = null)
        {
            var steps = (int)MathF.Round(duration / Dt);
            for (int i = 0; i < steps; ++i)
            {
                beforeStep?.Invoke();
                Simulation.Timestep(Dt);
            }
        }

        public void Dispose()
        {
            Simulation.Dispose();
            Pool.Clear();
        }
    }

    static void Close(float expected, float actual, float relativeTolerance, string name)
    {
        Assert.True(MathF.Abs(expected - actual) <= relativeTolerance * MathF.Max(1, MathF.Abs(expected)), $"{name}: expected {expected}, got {actual}");
    }

    [Theory]
    [InlineData(1f, 1f, 1f)]
    [InlineData(1f, 3f, 1f)]
    [InlineData(3f, 1f, 1f)]
    [InlineData(1f, 40f, 1f)]
    [InlineData(0.02f, 0.06f, 0.02f)]
    public void OpenDifferential_LoadOnOneSideReachesEverything(float dragA, float dragB, float inertia)
    {
        using var rig = new Rig();
        BodyHandle a = rig.Shaft(inertia), b = rig.Shaft(inertia), input = rig.Shaft(0.1f * inertia), housing = rig.Fixed();
        rig.Drag(a, inertia, dragA);
        rig.Drag(b, inertia, dragB);
        const float inputTorque = 2, ratio = 4;
        rig.Torque(input, Z, inputTorque);
        var differential = rig.Simulation.Solver.Add(a, b, input, housing, new Differential(X, X, Z, ratio));
        rig.Run(15);

        var side = inputTorque * ratio / 2;
        var torques = rig.Torques(differential);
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
            using var rig = new Rig();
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
        using var rig = new Rig();
        BodyHandle spinning = rig.Shaft(1), held = rig.Fixed(), input = rig.Shaft(0.1f), housing = rig.Fixed();
        rig.Drag(spinning, 1, 1);
        rig.Torque(input, Z, 5);
        var differential = rig.Simulation.Solver.Add(spinning, held, input, housing, new Differential(X, X, Z, 4) { LockPreload = preload, LockBias = bias });
        rig.Run(20);
        var friction = preload + bias * 20;
        var torques = rig.Torques(differential);
        Close(10 - friction, torques.OutputA, 0.005f, "spinning side");
        Close(10 + friction, torques.OutputB, 0.005f, "held side");
        Close(5, torques.InputLoad, 0.005f, "input load");
    }

    [Fact]
    public void Locked_KeepsOutputsTogetherUnderUnevenLoad()
    {
        using var rig = new Rig();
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
        using var rig = new Rig();
        var bodies = rig.Simulation.Bodies;
        var solver = rig.Simulation.Solver;
        var housing = bodies.Add(BodyDescription.CreateDynamic(RigidPose.Identity, Rig.Inertia(20, 100), default, -1));
        BodyHandle Mount(float inertia, Vector3 offset, Vector3 axis)
        {
            var shaft = bodies.Add(BodyDescription.CreateDynamic(offset, Rig.Inertia(inertia), default, -1));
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
        using var rig = new Rig(substeps);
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
        using var rig = new Rig();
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
        using var rig = new Rig();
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
        Close(2, rig.Torques(differential).InputLoad, 0.005f, "input load");
    }

    static Vector3[] RunCrowd(IThreadDispatcher dispatcher)
    {
        using var rig = new Rig();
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

    sealed class Road : IDisposable
    {
        public readonly BufferPool Pool = new();
        public readonly Simulation Simulation;
        public readonly Tractor Tractor;
        public BodyHandle Left => Tractor.BackLeftWheel.Wheel;
        public BodyHandle Right => Tractor.BackRightWheel.Wheel;
        public BodyReference Body => Simulation.Bodies[Tractor.Body];

        public Road(float leftFriction, float rightFriction, float preload = 0, float bias = 0)
        {
            var properties = new CollidableProperty<CarBodyProperties>();
            Simulation = Simulation.Create(Pool, new CarCallbacks { Properties = properties }, new DemoPoseIntegratorCallbacks(new Vector3(0, -10, 0)), new SolveDescription(4, 8));
            Simulation.Statics.Add(new StaticDescription(new Vector3(0, -0.5f, 0), Simulation.Shapes.Add(new Box(2000, 1, 2000))));
            Tractor = Tractor.Create(Simulation, Pool, properties, new RigidPose(new Vector3(0, Tractor.RideHeight, 0)));
            properties[Left].Friction = leftFriction;
            properties[Right].Friction = rightFriction;
            Tractor.SetLock(Simulation, preload, bias);
            Run(1);
        }

        public void Run(float duration)
        {
            for (int i = 0; i < duration / Dt; ++i)
                Simulation.Timestep(Dt);
        }

        public void Dispose()
        {
            Simulation.Dispose();
            Pool.Clear();
        }
    }

    (float LeftSpin, float RightSpin, float Travel, float Sideways) DriveTractor(float leftFriction, float rightFriction, float preload = 0, float bias = 0)
    {
        using var road = new Road(leftFriction, rightFriction, preload, bias);
        var start = road.Body.Pose.Position;
        road.Tractor.SetEngine(road.Simulation, 60, 10);
        road.Run(2);
        var travel = road.Body.Pose.Position - start;
        var result = (road.Tractor.GetWheelSpin(road.Simulation, road.Left), road.Tractor.GetWheelSpin(road.Simulation, road.Right), travel.Z, travel.X);
        output.WriteLine($"friction {leftFriction}/{rightFriction}, preload {preload}, bias {bias}: {result}");
        return result;
    }

    [Fact]
    public void Tractor_BothWheelsBehaveTheSameOnEqualGround()
    {
        //High grip rolls, low grip spins both wheels. Either way, neither wheel may be treated differently.
        foreach (var friction in new[] { 1.5f, 0.05f })
        {
            var (left, right, travel, sideways) = DriveTractor(friction, friction);
            Close(left, right, 0.02f, "wheel speeds");
            //With friction 0.05 on half of the tractor's weight, 2 seconds are enough for about 0.5 m.
            Assert.True(travel > 0.45f, $"tractor should move forward, moved {travel}");
            Assert.True(MathF.Abs(sideways) < 0.05f * travel, $"tractor should go straight, drifted {sideways}");
        }
    }

    [Fact]
    public void Tractor_OneWheelOnIce()
    {
        var iceRight = DriveTractor(1.5f, 0.05f);
        var iceLeft = DriveTractor(0.05f, 1.5f);
        var limited = DriveTractor(1.5f, 0.05f, 0.5f, 0.3f);
        var locked = DriveTractor(1.5f, 0.05f, float.MaxValue);
        Assert.True(iceRight.RightSpin > iceRight.LeftSpin + 10, "the wheel on ice should spin up");
        Close(iceRight.RightSpin, iceLeft.LeftSpin, 0.03f, "ice on either side: spinning wheel");
        Close(iceRight.Travel, iceLeft.Travel, 0.03f, "ice on either side: travel");
        Assert.True(limited.Travel > iceRight.Travel * 1.2f, "limited slip should pull better than open");
        Assert.True(locked.Travel > limited.Travel, "locked should pull best");
        Close(locked.LeftSpin, locked.RightSpin, 0.01f, "locked wheels");
    }

    [Fact]
    public void Tractor_OuterWheelTurnsFasterInACorner()
    {
        using var road = new Road(1.5f, 1.5f);
        road.Tractor.SetEngine(road.Simulation, 12, 10);
        road.Tractor.Steer(road.Simulation, 0.4f);
        road.Run(3);
        float left = road.Tractor.GetWheelSpin(road.Simulation, road.Left), right = road.Tractor.GetWheelSpin(road.Simulation, road.Right);
        output.WriteLine($"left {left}, right {right}, position {road.Body.Pose.Position}");
        //The tractor starts facing +Z, so +X is on its left.
        Assert.True(road.Body.Pose.Position.X > 0.3f, "positive angles should steer to the left");
        Assert.True(right > left * 1.2f, "the wheel on the outside should turn faster");
        Close(3, (left + right) * 0.5f, 0.03f, "average speed set by the driveshaft");
    }

    [Fact]
    public void Tractor_SleepsAndDrivesOffAgain()
    {
        using var road = new Road(1.5f, 1.5f);
        road.Tractor.SetEngine(road.Simulation, 0, 1);
        road.Run(10);
        Assert.False(road.Body.Awake, "a parked tractor should fall asleep");
        var restingVelocity = road.Body.Velocity.Linear;
        var start = road.Body.Pose.Position;
        road.Simulation.Awakener.AwakenBody(road.Tractor.Body);
        road.Run(5 * Dt);
        Assert.True((road.Body.Velocity.Linear - restingVelocity).Length() < 0.02f, "waking up should not jolt the tractor");
        Assert.True(MathF.Abs(road.Tractor.GetWheelSpin(road.Simulation, road.Left)) < 0.01f, "waking up should not turn the wheels");
        road.Tractor.SetEngine(road.Simulation, 60, 10);
        road.Run(2);
        Assert.True(road.Body.Pose.Position.Z - start.Z > 1, "the tractor should drive off");
        Close(road.Tractor.GetWheelSpin(road.Simulation, road.Left), road.Tractor.GetWheelSpin(road.Simulation, road.Right), 0.02f, "wheel speeds");
    }

    [Fact]
    public void SandboxDemo_StandsKeepWorkingWhenAWheelIsGrabbed()
    {
        using var demo = new DifferentialSandboxDemo();
        demo.Initialize(null, new DemoRenderer.Camera(1, 1, 0.1f, 1000));
        var simulation = demo.Simulation;
        void Run(float duration)
        {
            for (int i = 0; i < duration / Dt; ++i)
                demo.Update(null, null, null, Dt);
        }
        float Spin(BodyHandle shaft)
        {
            var body = simulation.Bodies[shaft];
            return Vector3.Dot(body.Velocity.Angular, QuaternionEx.Transform(Vector3.UnitY, body.Pose.Orientation));
        }
        Run(5);
        var stands = demo.Stands;
        foreach (var stand in stands)
        {
            Close(5, Spin(stand.Left), 0.02f, $"{stand.Name} left");
            Close(5, Spin(stand.Right), 0.02f, $"{stand.Name} right");
            //Same constraints and limits as Grabber: pull on the rim and hold the orientation.
            var body = simulation.Bodies[stand.Left];
            var grabPoint = new Vector3(0.7f, 0.15f, 0);
            simulation.Solver.Add(stand.Left, new OneBodyLinearServo { LocalOffset = grabPoint, Target = body.Pose.Position + QuaternionEx.Transform(grabPoint, body.Pose.Orientation) + new Vector3(0, 0.5f, 0.5f), ServoSettings = new ServoSettings(float.MaxValue, 0, 360), SpringSettings = new SpringSettings(5, 2) });
            simulation.Solver.Add(stand.Left, new OneBodyAngularServo { TargetOrientation = body.Pose.Orientation, ServoSettings = new ServoSettings(float.MaxValue, 0, 130), SpringSettings = new SpringSettings(5, 2) });
        }
        Run(5);
        foreach (var stand in stands)
        {
            float left = Spin(stand.Left), right = Spin(stand.Right), input = stand.HasInputShaft ? Spin(stand.Input) : (left + right) * 2;
            var distance = (simulation.Bodies[stand.Left].Pose.Position - simulation.Bodies[stand.Right].Pose.Position).Length();
            output.WriteLine($"{stand.Name}: left {left}, right {right}, input {input}, distance between wheels {distance}");
            Close(0, left, 0.05f, $"{stand.Name} held wheel");
            Close((left + right) * 2, input, 0.01f, $"{stand.Name} gear relation");
            Assert.True(MathF.Abs(distance - 2) < 0.1f, $"{stand.Name} fell apart");
        }
        Close(10, Spin(stands[0].Right), 0.05f, "the free wheel of the open differential turns twice as fast");
        for (int i = 0; i < 3; ++i)
            Close(Spin(stands[i].Right), Spin(stands[i + 3].Right), 0.02f, $"{stands[i + 3].Name} does the same without an input shaft");
        Close(0, Spin(stands[2].Right), 0.05f, "the locked differential stops with the held wheel");
    }

    [Theory]
    [InlineData(1f, 1f, 1f, 0.5f)]
    [InlineData(1f, 3f, 1f, 0.5f)]
    [InlineData(1f, 40f, 1f, 0.5f)]
    [InlineData(0.02f, 0.06f, 0.02f, 0.5f)]
    [InlineData(1f, 2f, 1f, 0.3f)]
    public void Motor_SplitsItsTorqueWhateverTheLoads(float dragA, float dragB, float inertia, float shareA)
    {
        using var rig = new Rig();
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
        using var rig = new Rig();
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
        using var rig = new Rig();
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
        using var rig = new Rig();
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
            using var rig = new Rig();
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
            using var rig = new Rig();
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

    [Theory]
    [InlineData(5f)]
    [InlineData(50f)]
    [InlineData(500f)]
    public void Gears_StayMeshedWhenOneIsGrabbed(float speed)
    {
        using var rig = new Rig(4, 8);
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
    public void Gears_DoNotSlipUnderSustainedTorque()
    {
        using var rig = new Rig();
        BodyHandle a = rig.Shaft(0.02f), b = rig.Shaft(0.02f);
        rig.Torque(a, X, 10);
        rig.Drag(b, 0.02f, 0.5f);
        rig.Simulation.Solver.Add(a, b, new GearConstraint { LocalAxisA = X, LocalAxisB = X, Ratio = -2, SpringSettings = new SpringSettings(60, 1) });
        rig.Run(10);
        Close(-10, rig.Spin(b, X), 0.005f, "driven gear");
        Close(5, rig.Spin(a, X), 0.005f, "driving gear");
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    [InlineData(8)]
    public void GearMotor_RespectsItsForceLimit(int iterations)
    {
        using var rig = new Rig(Substeps, iterations);
        BodyHandle a = rig.Shaft(1), b = rig.Fixed();
        rig.Simulation.Bodies[b].Velocity.Angular = X * 1000;
        rig.Simulation.Solver.Add(a, b, new AngularAxisGearMotor { LocalAxisA = X, VelocityScale = 1, Settings = new MotorSettings(1, 0) });
        rig.Run(1);
        Close(1, rig.Spin(a, X), 0.01f, "speed gained from a torque of 1 in 1 second");
    }
}
