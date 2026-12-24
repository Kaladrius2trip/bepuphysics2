using System;
using System.Diagnostics;
using System.Numerics;
using BepuPhysics;
using BepuUtilities;
using DemoRenderer;
using Demos.Demos;
using Demos.Demos.Cars;
using Demos.Demos.Vehicles;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

public class VehicleParkTests(ITestOutputHelper output)
{
    const float Dt = 1 / 60f;

    static VehicleParkDemo Create(out Camera camera)
    {
        var demo = new VehicleParkDemo { TimestepBudget = double.PositiveInfinity };
        camera = new Camera(1, 1, 0.1f, 1000);
        demo.Initialize(null, camera);
        return demo;
    }

    static float GetUp(Vehicle vehicle) => QuaternionEx.Transform(Vector3.UnitY, vehicle.Body.Pose.Orientation).Y;

    [Theory]
    [InlineData(0, true)]
    [InlineData(1, true)]
    [InlineData(2, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    [InlineData(2, false)]
    public void EveryVehicleCompletesItsCourse(int index, bool soft)
    {
        using var demo = Create(out var camera);
        demo.SwitchTo(index, camera);
        var vehicle = demo.ActiveVehicle;
        vehicle.SetSoft(soft);
        demo.StartTour();
        float time = 0, smallestUp = 1, highest = 0, farthest = 0;
        var start = Stopwatch.GetTimestamp();
        //The second lap leads over crushed cars and the rest of the wall.
        for (; time < 240 && demo.TourDistance < 2 * vehicle.Course.Length; time += Dt)
        {
            demo.Update(null, camera, null, Dt);
            var position = vehicle.Body.Pose.Position;
            smallestUp = MathF.Min(smallestUp, GetUp(vehicle));
            highest = MathF.Max(highest, position.Y - vehicle.RideHeight);
            var nearest = vehicle.Course.GetPoint(vehicle.Course.FindDistance(position, 0, vehicle.Course.Length, 1));
            farthest = MathF.Max(farthest, (position - nearest with { Y = position.Y }).Length());
        }
        output.WriteLine($"{vehicle.Name}, soft {soft}: {time:0} s for {demo.TourDistance:0}, {Stopwatch.GetElapsedTime(start).TotalMilliseconds / time:0} ms per simulated second, " +
            $"recoveries {demo.RecoveryCount}, smallest up {smallestUp:0.00}, highest {highest:0.0}, off the line by up to {farthest:0.0}, damage {string.Join(" ", demo.Arena.Cars.ConvertAll(car => car.Damage.ToString("0.00")))}");
        Assert.True(demo.TourDistance >= 2 * vehicle.Course.Length);
        Assert.Equal(0, demo.RecoveryCount);
        Assert.InRange(smallestUp, 0.5f, 1);
        Assert.All(demo.Arena.Cars, car => Assert.InRange(car.Damage, index == 2 ? 0.8f : 0, index == 2 ? 1 : 0));
    }

    [Fact]
    public void ParkedVehiclesSleepAndWakeUpForTheDriver()
    {
        using var demo = Create(out var camera);
        void Run(float duration)
        {
            for (int i = 0; i < duration / Dt; ++i)
                demo.Update(null, camera, null, Dt);
        }
        Run(6);
        foreach (var vehicle in demo.Vehicles)
            Assert.False(vehicle.Body.Awake, $"{vehicle.Name} is awake.");
        //Only the stands never stop.
        output.WriteLine($"{demo.Simulation.Bodies.ActiveSet.Count} bodies awake");
        Assert.InRange(demo.Simulation.Bodies.ActiveSet.Count, 1, 21);
        for (int i = 0; i < demo.Vehicles.Length; ++i)
        {
            demo.SwitchTo(i, camera);
            var vehicle = demo.ActiveVehicle;
            demo.Controls = new() { Drive = 1 };
            Run(1.5f);
            output.WriteLine($"{vehicle.Name}: {vehicle.Speed * 0.36f:0} km/h after 1.5 s");
            Assert.InRange(vehicle.Speed, 10, 200);
            //The last vehicle is left behind while it drives.
            demo.Controls = default;
            demo.SwitchTo((i + 1) % 3, camera);
            Run(8);
            Assert.False(vehicle.Body.Awake, $"{vehicle.Name} doesn't stop.");
            Assert.InRange(GetUp(vehicle), 0.7f, 1);
        }
    }

    /// <summary>
    /// The stands turn like those in <see cref="DifferentialSandboxDemo"/>, although the solver takes fewer iterations here.
    /// </summary>
    [Fact]
    public void StandsTurn()
    {
        using var demo = Create(out var camera);
        for (int i = 0; i < 5 / Dt; ++i)
            demo.Update(null, camera, null, Dt);
        foreach (var stand in demo.Stands.All)
        {
            float left = demo.Stands.GetSpin(stand.Left), right = demo.Stands.GetSpin(stand.Right);
            output.WriteLine($"{stand.Name}: {left:0.000} {right:0.000}");
            Assert.InRange(left, 4.9f, 5.1f);
            Assert.InRange(right, 4.9f, 5.1f);
        }
    }

    [Fact]
    public void TruckSurvivesDrivingOverTheSmallCar()
    {
        using var demo = Create(out var camera);
        var car = demo.Vehicles[0];
        var truck = demo.Vehicles[2];
        var position = truck.Body.Pose.Position;
        car.Place(new RigidPose(new Vector3(position.X + MonsterTruck.HalfTrack, RcTrack.PlainHeight + car.RideHeight, position.Z + 45)));
        demo.Controls = new() { Drive = 0.3f };
        var fastest = 0f;
        for (int i = 0; i < 4 / Dt; ++i)
        {
            demo.Update(null, camera, null, Dt);
            fastest = MathF.Max(fastest, car.Body.Velocity.Linear.Length());
        }
        output.WriteLine($"truck at {truck.Body.Pose.Position}, up {GetUp(truck)}, car at {car.Body.Pose.Position}, up to {fastest}");
        Assert.True(truck.Body.Pose.Position.Z > position.Z + 60);
        Assert.InRange(GetUp(truck), 0.9f, 1);
        Assert.InRange(car.Body.Pose.Position.Y, RcTrack.PlainHeight, 10);
        Assert.InRange(fastest, 0, 300);
    }

    /// <summary>
    /// On a fast display, the first frames and many later ones pass without a timestep. The parts still have to move evenly.
    /// </summary>
    [Fact]
    public void FramesCanBeShorterThanTimesteps()
    {
        using var demo = Create(out var camera);
        for (int i = 0; i < demo.Vehicles.Length; ++i)
        {
            demo.SwitchTo(i, camera);
            demo.PutBack();
            demo.Controls = new() { Drive = 1 };
            const float dt = 1 / 1000f;
            for (int j = 0; j < 2000; ++j)
            {
                var previous = demo.ActiveVehicle.DrawnPose.Position;
                demo.Update(null, camera, null, dt);
                var moved = Vector3.Distance(previous, demo.ActiveVehicle.DrawnPose.Position);
                Assert.InRange(moved, 0, 200 * dt);
            }
        }
    }

    [Fact]
    public void ArenaIsRestored()
    {
        using var demo = Create(out var camera);
        demo.StartTour();
        for (int i = 0; i < 60 * 40 && demo.TourDistance < 460; ++i)
            demo.Update(null, camera, null, Dt);
        Assert.All(demo.Arena.Cars, car => Assert.InRange(car.Damage, 0.8f, 1));
        demo.StopTour();
        demo.Arena.Restore();
        for (int i = 0; i < 60 * 5; ++i)
            demo.Update(null, camera, null, Dt);
        Assert.All(demo.Arena.Cars, car => Assert.InRange(car.Damage, 0, 0.05f));
    }
}
