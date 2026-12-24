using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Demos.Demos;
using Demos.Demos.Cars;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

public class MonsterTruckTests(ITestOutputHelper output)
{
    const float Dt = 1 / 144f;

    /// <summary>
    /// The truck on flat ground.
    /// </summary>
    sealed class Bench : IDisposable
    {
        public readonly BufferPool Pool = new();
        public readonly Simulation Simulation;
        public readonly MonsterTruck Truck;
        readonly Tires tires;

        public Bench()
        {
            var reference = new TiresReference();
            var properties = new CollidableProperty<CarBodyProperties>();
            Simulation = Simulation.Create(Pool, new CarCallbacks { Properties = properties, Tires = reference }, new DemoPoseIntegratorCallbacks(new Vector3(0, -MonsterTruck.Gravity, 0)), new SolveDescription(1, 4));
            reference.Value = tires = new Tires(Simulation);
            Simulation.Statics.Add(new StaticDescription(new Vector3(0, -5, 0), Simulation.Shapes.Add(new Box(20000, 10, 20000))));
            Truck = new MonsterTruck(Simulation, Pool, properties, new RigidPose(new Vector3(0, MonsterTruck.RideHeight, 0)));
            for (int i = 0; i < 4; ++i)
                tires.Add(Truck.GetWheel(i), MonsterTruck.CreateTireDescription());
        }

        public void Transform(in RigidPose pose)
        {
            RigidPose.Invert(Truck.Bodies[0].Pose, out var inverse);
            foreach (var (handle, start) in Truck.Bodies)
            {
                RigidPose.MultiplyWithoutOverlap(start, inverse, out var local);
                var body = Simulation.Bodies[handle];
                RigidPose.MultiplyWithoutOverlap(local, pose, out body.Pose);
                body.UpdateBounds();
            }
        }

        public void Run(float duration, Action step = null)
        {
            for (int i = 0; i < duration / Dt; ++i)
            {
                step?.Invoke();
                Simulation.Timestep(Dt);
            }
        }

        public float Motion
        {
            get
            {
                var fastest = 0f;
                foreach (var (handle, _) in Truck.Bodies)
                {
                    var velocity = Simulation.Bodies[handle].Velocity;
                    fastest = MathF.Max(fastest, velocity.Linear.Length() + velocity.Angular.Length() * 10);
                }
                return fastest;
            }
        }

        public void Dispose()
        {
            tires.Dispose();
            Simulation.Dispose();
            Pool.Clear();
        }
    }

    [Theory]
    [InlineData(0.6f)]
    [InlineData(1.1f)]
    [InlineData(2.5f)]
    public void DroppedTruckComesToRestAndFallsAsleep(float frequency)
    {
        var random = new Random(7);
        for (int i = 0; i < 5; ++i)
        {
            using var bench = new Bench();
            var truck = bench.Truck;
            truck.SetSuspension(frequency, MonsterTruck.DefaultDamping);
            bench.Transform(new RigidPose(new Vector3(0, MonsterTruck.RideHeight + 12, 0), QuaternionEx.CreateFromYawPitchRoll(random.NextSingle() * 6, random.NextSingle() * 0.5f - 0.25f, random.NextSingle() * 0.5f - 0.25f)));
            var angle = random.NextSingle() - 0.5f;
            var time = 0f;
            bench.Run(12, () =>
            {
                if (!truck.Body.Awake)
                    return;
                time += Dt;
                truck.Steer(angle, Dt);
                truck.Drive(0, true, Dt);
            });
            output.WriteLine($"{frequency} Hz, steering {angle:0.00}: {(truck.Body.Awake ? $"awake, moving at {bench.Motion}" : $"asleep after {time:0.0} s")}, height {truck.Body.Pose.Position.Y - MonsterTruck.RideHeight:0.00}, travel {truck.GetTravel(0):0.00} {truck.GetTravel(3):0.00}");
            Assert.False(truck.Body.Awake);
            Assert.InRange(truck.Body.Pose.Position.Y, MonsterTruck.RideHeight - 0.5f, MonsterTruck.RideHeight + 0.5f);
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(0.5f)]
    [InlineData(-0.5f)]
    public void WheelsOfTruckHeldInTheAirStopSwinging(float steering)
    {
        foreach (var roll in new[] { 0, MathF.PI, MathF.PI / 2 })
        {
            using var bench = new Bench();
            var truck = bench.Truck;
            bench.Transform(new RigidPose(new Vector3(0, 100, 0), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, roll)));
            truck.Body.BecomeKinematic();
            foreach (var (handle, _) in truck.Bodies)
                bench.Simulation.Bodies[handle].Activity.SleepThreshold = -1;
            bench.Run(5, () => { truck.Steer(steering, Dt); truck.Drive(0, false, Dt); });
            var motion = 0f;
            bench.Run(1, () => { truck.Steer(steering, Dt); truck.Drive(0, false, Dt); motion = MathF.Max(motion, bench.Motion); });
            output.WriteLine($"steering {steering}, roll {roll:0.0}: moves at {motion:0.0000}");
            Assert.InRange(motion, 0, 0.1f);
        }
    }

    [Fact]
    public void OverturnedTruckStopsMoving()
    {
        foreach (var roll in new[] { MathF.PI, MathF.PI * 0.8f, MathF.PI / 2, -MathF.PI / 2 })
        {
            foreach (var push in new[] { 0f, 2f, 4f })
            {
                using var bench = new Bench();
                var truck = bench.Truck;
                bench.Transform(new RigidPose(new Vector3(0, 25, 0), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, roll)));
                foreach (var (handle, _) in truck.Bodies)
                    bench.Simulation.Bodies[handle].Velocity.Angular = Vector3.UnitZ * push;
                var time = 0f;
                bench.Run(15, () =>
                {
                    if (!truck.Body.Awake)
                        return;
                    time += Dt;
                    truck.Drive(0, true, Dt);
                });
                output.WriteLine($"roll {roll:0.0}, push {push}: {(truck.Body.Awake ? $"awake, moves at {bench.Motion:0.000}" : $"asleep after {time:0.0} s")}");
                Assert.False(truck.Body.Awake);
            }
        }
    }

    [Fact]
    public void TruckDrivesTurnsAndBrakes()
    {
        using var bench = new Bench();
        var truck = bench.Truck;
        float pitch = 0;
        bench.Run(3, () => { truck.Steer(0, Dt); truck.Drive(1, false, Dt); pitch = MathF.Max(pitch, QuaternionEx.Transform(Vector3.UnitZ, truck.Body.Pose.Orientation).Y); });
        output.WriteLine($"speed after 3 s {truck.Speed * 0.36f:0} km/h, off the line by {truck.Body.Pose.Position.X}, nose up to {pitch * 57:0.0} degrees");
        Assert.InRange(truck.Speed, 100, 280);
        Assert.InRange(MathF.Abs(truck.Body.Pose.Position.X), 0, 2);
        Assert.InRange(pitch, 0.02f, 0.3f);
        bench.Run(6, () => { if (!truck.Body.Awake) return; truck.Steer(0, Dt); truck.Drive(0, true, Dt); });
        output.WriteLine($"speed after braking {truck.Speed}, awake {truck.Body.Awake}");
        Assert.InRange(MathF.Abs(truck.Speed), 0, 0.2f);
        bench.Simulation.Awakener.AwakenBody(truck.Chassis);
        float smallestUp = 1, yawRate = 0, speed = 0;
        bench.Run(6, () =>
        {
            truck.Steer(0.5f, Dt);
            truck.Drive(Math.Clamp((40 - truck.Speed) * 0.05f, -1, 1), false, Dt);
            smallestUp = MathF.Min(smallestUp, QuaternionEx.Transform(Vector3.UnitY, truck.Body.Pose.Orientation).Y);
            (yawRate, speed) = (truck.Body.Velocity.Angular.Y, truck.Body.Velocity.Linear.Length());
        });
        output.WriteLine($"turning radius {speed / yawRate:0} at {speed:0}, up {smallestUp}");
        Assert.InRange(speed / yawRate, 30, 70);
        Assert.InRange(smallestUp, 0.95f, 1);
    }

    /// <summary>
    /// One front wheel stands on a block. The axle tilts under the body, which stays much flatter.
    /// </summary>
    [Fact]
    public void AxlesTiltOverObstacles()
    {
        using var bench = new Bench();
        var truck = bench.Truck;
        bench.Simulation.Statics.Add(new StaticDescription(new Vector3(MonsterTruck.HalfTrack, 2, MonsterTruck.HalfBase), bench.Simulation.Shapes.Add(new Box(14, 8, 20))));
        bench.Transform(new RigidPose(new Vector3(0, MonsterTruck.RideHeight + 5, 0)));
        bench.Run(8, () => { if (truck.Body.Awake) truck.Drive(0, true, Dt); });
        float GetRoll(BodyHandle handle) => MathF.Asin(QuaternionEx.Transform(Vector3.UnitX, bench.Simulation.Bodies[handle].Pose.Orientation).Y) * 180 / MathF.PI;
        float front = GetRoll(truck.GetAxle(0)), rear = GetRoll(truck.GetAxle(1)), body = GetRoll(truck.Chassis);
        output.WriteLine($"roll in degrees: front axle {front:0.0}, body {body:0.0}, rear axle {rear:0.0}");
        Assert.InRange(front, 9, 16);
        Assert.InRange(body, front * 0.2f, front * 0.7f);
        Assert.False(truck.Body.Awake);
    }
}
