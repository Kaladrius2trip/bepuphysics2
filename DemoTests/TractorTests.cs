using System;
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
using static DemoTests.ShaftRig;

namespace DemoTests;

/// <summary>
/// Checks the differentials in the tractor and on the stands of <see cref="DifferentialSandboxDemo"/>.
/// </summary>
public class TractorTests(ITestOutputHelper output)
{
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
}
