using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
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
    [InlineData(3, true)]
    [InlineData(4, true)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    [InlineData(2, false)]
    [InlineData(3, false)]
    [InlineData(4, false)]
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
        if (vehicle is TruckWithTrailerVehicle truck)
            Assert.Equal(Trailer.CrateCount, truck.Trailer.CountLoadedCrates());
    }

    [Fact]
    public void TrailerStandsAndSwingsOnItsHitch()
    {
        using var demo = Create(out var camera);
        demo.SwitchTo(3, camera);
        var vehicle = (TruckWithTrailerVehicle)demo.ActiveVehicle;
        var trailer = vehicle.Trailer;
        void Run(float duration)
        {
            for (int i = 0; i < duration / Dt; ++i)
                demo.Update(null, camera, null, Dt);
        }
        float GetGap()
        {
            RigidPose.Transform(Trailer.HitchOnTruck, vehicle.Body.Pose, out var a);
            RigidPose.Transform(Trailer.HitchOnBed, demo.Simulation.Bodies[trailer.Bed].Pose, out var b);
            return Vector3.Distance(a, b);
        }
        Run(5);
        var bed = demo.Simulation.Bodies[trailer.Bed].Pose;
        output.WriteLine($"standing: bed {bed.Position.Y - RcTrack.PlainHeight}, truck {vehicle.Body.Pose.Position.Y - RcTrack.PlainHeight}, travel {trailer.GetTravel(0)} {trailer.GetTravel(1)}, up {QuaternionEx.Transform(Vector3.UnitY, bed.Orientation)}, gap {GetGap()}");
        Assert.InRange(bed.Position.Y - RcTrack.PlainHeight, Trailer.RideHeight - 0.5f, Trailer.RideHeight + 0.5f);
        Assert.InRange(trailer.GetTravel(0), -0.5f, 0.5f);
        Assert.InRange(trailer.GetTravel(1), -0.5f, 0.5f);
        Assert.Equal(Trailer.CrateCount, trailer.CountLoadedCrates());

        //Tight circles forward, then backward until the trailer folds against the limit of the hitch.
        foreach (var drive in new[] { 0.3f, -0.6f })
        {
            demo.PutBack();
            demo.Controls = new() { Drive = drive, Steering = 1 };
            float largestAngle = 0, largestGap = 0, smallestUp = 1;
            for (int i = 0; i < 8 / Dt; ++i)
            {
                demo.Update(null, camera, null, Dt);
                largestAngle = MathF.Max(largestAngle, MathF.Abs(trailer.GetHitchAngle(vehicle.Chassis)));
                largestGap = MathF.Max(largestGap, GetGap());
                smallestUp = MathF.Min(smallestUp, QuaternionEx.Transform(Vector3.UnitY, demo.Simulation.Bodies[trailer.Bed].Pose.Orientation).Y);
            }
            output.WriteLine($"drive {drive}: angle up to {largestAngle}, gap up to {largestGap}, smallest up {smallestUp}, {trailer.CountLoadedCrates()} crates, speed {vehicle.Speed}");
            Assert.InRange(largestAngle, 0.3f, 1.3f);
            Assert.InRange(largestGap, 0, 0.5f);
            Assert.InRange(smallestUp, 0.8f, 1);
        }
        demo.Controls = default;
        demo.PutBack();
        Run(3);
        Assert.Equal(Trailer.CrateCount, trailer.CountLoadedCrates());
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
            demo.SwitchTo((i + 1) % demo.Vehicles.Length, camera);
            Run(8);
            Assert.False(vehicle.Body.Awake, $"{vehicle.Name} doesn't stop.");
            Assert.InRange(GetUp(vehicle), 0.7f, 1);
        }
    }

    /// <summary>
    /// Puts the vehicle back near a point of its course and checks that it lands softly on its wheels and can drive on.
    /// </summary>
    static string TryPutBack(VehicleParkDemo demo, Camera camera, float distance, ref float fastest, Action check = null)
    {
        var vehicle = demo.ActiveVehicle;
        demo.StopTour();
        demo.Arena.Restore();
        vehicle.Place(vehicle.Course.GetPose(distance, 5 * vehicle.WheelBase));
        demo.PutBack();
        check?.Invoke();
        demo.Controls = new() { Brake = true };
        float time = 0, speed = 0, smallestUp = 1;
        for (; time < 0.5f; time += Dt)
        {
            demo.Update(null, camera, null, Dt);
            speed = MathF.Max(speed, vehicle.Body.Velocity.Linear.Length());
            smallestUp = MathF.Min(smallestUp, GetUp(vehicle));
        }
        fastest = MathF.Max(fastest, speed);
        demo.Controls = default;
        var recoveries = demo.RecoveryCount;
        demo.StartTour();
        for (time = 0; time < 12 && demo.TourDistance < 4 * vehicle.WheelBase; time += Dt)
        {
            demo.Update(null, camera, null, Dt);
            smallestUp = MathF.Min(smallestUp, GetUp(vehicle));
        }
        //Gravity reaches this speed after falling by a fifth of the distance between the axles.
        var allowedSpeed = MathF.Sqrt(2 * RcCar.Gravity * 0.2f * vehicle.WheelBase);
        if (speed < allowedSpeed && smallestUp > 0.4f && demo.TourDistance >= 4 * vehicle.WheelBase && demo.RecoveryCount == recoveries)
            return null;
        return $"{distance:0}: up to {speed:0.0} of {allowedSpeed:0.0} while it settles, smallest up {smallestUp:0.00}, drove {demo.TourDistance:0.0}, recoveries {demo.RecoveryCount - recoveries}, now at {vehicle.Body.Pose.Position}";
    }

    [Theory]
    [InlineData(0, 3)]
    [InlineData(1, 8)]
    [InlineData(2, 11)]
    [InlineData(3, 17)]
    [InlineData(4, 9)]
    public void VehiclesCanBePutBackAnywhereOnTheirCourse(int index, float step)
    {
        using var demo = Create(out var camera);
        demo.SwitchTo(index, camera);
        var failures = new List<string>();
        var fastest = 0f;
        var count = 0;
        for (var distance = 0f; distance < demo.ActiveVehicle.Course.Length; distance += step, ++count)
        {
            if (TryPutBack(demo, camera, distance, ref fastest) is { } failure)
                failures.Add(failure);
        }
        output.WriteLine($"{demo.ActiveVehicle.Name}: {failures.Count} of {count} places fail, up to {fastest:0.0} while settling");
        Assert.True(failures.Count == 0, string.Join("\n", failures));
    }

    static (Vector3 Min, Vector3 Max) GetBounds(VehicleParkDemo demo, Vehicle vehicle)
    {
        Vector3 min = new(float.MaxValue), max = new(float.MinValue);
        foreach (var (handle, _) in vehicle.Bodies)
        {
            var body = demo.Simulation.Bodies[handle];
            if (!body.Collidable.Shape.Exists)
                continue;
            demo.Simulation.Shapes[body.Collidable.Shape.Type].ComputeBounds(body.Collidable.Shape.Index, body.Pose, out var bodyMin, out var bodyMax);
            min = Vector3.Min(min, bodyMin);
            max = Vector3.Max(max, bodyMax);
        }
        return (min, max);
    }

    /// <summary>
    /// A parked vehicle stands on the course. The active one must not be put onto it, into it or right behind it.
    /// </summary>
    [Theory]
    [InlineData(0, 1, 120)]
    [InlineData(1, 2, 500)]
    [InlineData(1, 0, 500)]
    [InlineData(2, 1, 850)]
    [InlineData(2, 0, 850)]
    [InlineData(0, 4, 120)]
    [InlineData(4, 0, 120)]
    public void VehiclesArePutBackClearOfOthers(int index, int otherIndex, float distance)
    {
        using var demo = Create(out var camera);
        demo.SwitchTo(index, camera);
        var vehicle = demo.ActiveVehicle;
        var other = demo.Vehicles[otherIndex];
        var reach = vehicle.WheelBase + other.WheelBase;
        var farthest = 0f;
        for (var offset = -2 * reach; offset <= 2 * reach; offset += reach * 0.2f)
        {
            other.Place(vehicle.Course.GetPose(distance, other.RideHeight * 1.2f));
            var fastest = 0f;
            var failure = TryPutBack(demo, camera, distance + offset, ref fastest, () =>
            {
                var (min, max) = GetBounds(demo, vehicle);
                var (otherMin, otherMax) = GetBounds(demo, other);
                Assert.False(min.X < otherMax.X && max.X > otherMin.X && min.Z < otherMax.Z && max.Z > otherMin.Z, $"{vehicle.Name} at {offset} from {other.Name} overlaps it.");
                var course = vehicle.Course;
                var moved = MathF.IEEERemainder(course.FindDistance(vehicle.Body.Pose.Position, 0, course.Length, 1) - distance - offset, course.Length);
                Assert.InRange(moved, -2, 4 * reach);
                farthest = MathF.Max(farthest, moved);
            });
            //From farther behind, the vehicle may drive up to the other one, but then it must get past it. A remote controlled car finds the other one parked beside the course.
            if (offset > -reach)
                Assert.True(failure == null, failure);
        }
        output.WriteLine($"{vehicle.Name} moved on by up to {farthest:0.0} because of {other.Name}");
    }

    /// <summary>
    /// The truck with its trailer is longer than the radius of its curves, so in a curve the trailer is placed far beside the course.
    /// </summary>
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void TrailerIsPutBackClearOfOthersInCurves(int otherIndex)
    {
        using var demo = Create(out var camera);
        demo.SwitchTo(3, camera);
        var vehicle = demo.ActiveVehicle;
        var other = demo.Vehicles[otherIndex];
        var course = vehicle.Course;
        for (var distance = 0f; distance < course.Length; distance += 40)
        {
            //Beside and behind the place where the truck would stand.
            foreach (var (side, back) in new[] { (0f, -60f), (-20, -60), (20, -60), (-35, -40), (35, -40) })
            {
                var pose = course.GetPose(distance, other.RideHeight * 1.2f);
                pose.Position += QuaternionEx.Transform(new Vector3(side, 0, back), pose.Orientation);
                pose.Position.Y = Arena.JumpPosition.Y + 40;
                other.Place(pose);
                vehicle.Place(course.GetPose(distance, 5 * vehicle.WheelBase));
                demo.PutBack();
                var otherBounds = GetPartBounds(demo, other);
                foreach (var a in GetPartBounds(demo, vehicle))
                {
                    foreach (var b in otherBounds)
                        Assert.False(a.Min.X < b.Max.X && a.Max.X > b.Min.X && a.Min.Z < b.Max.Z && a.Max.Z > b.Min.Z, $"The truck or its trailer overlaps {other.Name} at {distance}, {side}, {back}.");
                }
            }
        }
    }

    /// <summary>
    /// Gets the bounds of every convex piece. Those of a whole compound would include the gaps between them.
    /// </summary>
    static List<(Vector3 Min, Vector3 Max)> GetPartBounds(VehicleParkDemo demo, Vehicle vehicle)
    {
        var result = new List<(Vector3, Vector3)>();
        var shapes = demo.Simulation.Shapes;
        void Add(TypedIndex shape, RigidPose pose)
        {
            if (shape.Type == Compound.Id)
            {
                ref var children = ref shapes.GetShape<Compound>(shape.Index).Children;
                for (int i = 0; i < children.Length; ++i)
                {
                    RigidPose.MultiplyWithoutOverlap(children[i].AsPose(), pose, out var childPose);
                    Add(children[i].ShapeIndex, childPose);
                }
                return;
            }
            shapes[shape.Type].ComputeBounds(shape.Index, pose, out var min, out var max);
            result.Add((min, max));
        }
        foreach (var (handle, _) in vehicle.Bodies)
        {
            var body = demo.Simulation.Bodies[handle];
            if (body.Collidable.Shape.Exists)
                Add(body.Collidable.Shape, body.Pose);
        }
        return result;
    }

    /// <summary>
    /// A vehicle that drives into a parked one gets past it with the first recovery instead of getting stuck behind it over and over.
    /// </summary>
    [Theory]
    [InlineData(0, 1, 120)]
    [InlineData(1, 2, 500)]
    public void TourGetsPastAParkedVehicle(int index, int otherIndex, float distance)
    {
        using var demo = Create(out var camera);
        demo.SwitchTo(index, camera);
        var vehicle = demo.ActiveVehicle;
        var other = demo.Vehicles[otherIndex];
        other.Place(vehicle.Course.GetPose(distance, other.RideHeight * 1.2f));
        vehicle.Place(vehicle.Course.GetPose(distance - 3 * (vehicle.WheelBase + other.WheelBase), vehicle.RideHeight * 1.2f));
        demo.StartTour();
        float time = 0, position = 0;
        for (; time < 40 && position < 2 * other.WheelBase; time += Dt)
        {
            demo.Update(null, camera, null, Dt);
            position = MathF.IEEERemainder(vehicle.Course.FindDistance(vehicle.Body.Pose.Position, 0, vehicle.Course.Length, 1) - distance, vehicle.Course.Length);
        }
        output.WriteLine($"{vehicle.Name} passed {other.Name} after {time:0.0} s with {demo.RecoveryCount} recoveries");
        Assert.True(position >= 2 * other.WheelBase);
        Assert.InRange(demo.RecoveryCount, 0, 2);
    }

    /// <summary>
    /// The car that consists only of constraints needs a finer simulation, but the other vehicles must not pay for it or notice when it changes.
    /// </summary>
    [Fact]
    public void BothRcCarsUseTheirOwnSettings()
    {
        using var demo = Create(out var camera);
        void Run(float duration)
        {
            for (int i = 0; i < duration / Dt; ++i)
                demo.Update(null, camera, null, Dt);
        }
        var optimized = Assert.IsType<KinematicRcCarVehicle>(demo.Vehicles[0]);
        var constrained = Assert.IsType<ConstrainedRcCarVehicle>(demo.Vehicles[4]);
        Assert.True(constrained.JointCount > 2 * optimized.JointCount);
        void Check(SolveDescription settings, float stepDuration)
        {
            Assert.Equal(settings.SubstepCount, demo.Simulation.Solver.SubstepCount);
            Assert.Equal(settings.VelocityIterationCount, demo.Simulation.Solver.VelocityIterationCount);
            Assert.Equal(stepDuration, demo.StepDuration);
        }
        Run(8);
        foreach (var vehicle in demo.Vehicles)
            Assert.False(vehicle.Body.Awake, $"{vehicle.Name} is awake.");
        Check(KinematicRcCar.SolveDescription, 1 / 144f);

        demo.SwitchTo(4, camera);
        demo.Controls = new() { Drive = 1 };
        var largestError = 0f;
        for (int i = 0; i < 60; ++i)
        {
            demo.Update(null, camera, null, Dt);
            largestError = MathF.Max(largestError, constrained.JointError);
        }
        output.WriteLine($"{constrained.Name}: {constrained.Speed * 0.36f:0} km/h, joints open by up to {largestError}");
        Check(RcCar.SolveDescription, 1 / 288f);
        Assert.InRange(constrained.Speed, 5, 200);
        Assert.InRange(largestError, 0, 0.05f);

        //The other vehicles sleep on impulses of the longer substeps. Waking them up now must not throw them into the air.
        demo.Controls = default;
        for (int i = 0; i < 4; ++i)
        {
            demo.SwitchTo(i, camera);
            var vehicle = demo.ActiveVehicle;
            var start = vehicle.Body.Pose.Position;
            demo.Simulation.Awakener.AwakenBody(vehicle.Chassis);
            var fastest = 0f;
            for (int j = 0; j < 30; ++j)
            {
                demo.Update(null, camera, null, Dt);
                fastest = MathF.Max(fastest, MathF.Abs(vehicle.Body.Velocity.Linear.Y));
            }
            output.WriteLine($"{vehicle.Name}: moved by {Vector3.Distance(start, vehicle.Body.Pose.Position)}, up to {fastest}");
            Assert.InRange(MathF.Abs(vehicle.Body.Pose.Position.Y - start.Y), 0, 0.02f * vehicle.WheelBase);
            Assert.InRange(fastest, 0, 0.5f * MathF.Sqrt(vehicle.WheelBase));
        }
        Run(8);
        Assert.False(constrained.Body.Awake);
        Check(KinematicRcCar.SolveDescription, 1 / 144f);
    }

    /// <summary>
    /// Both remote controlled cars use the same course. The player leaves one of them in the middle of its tour, and the other one must be able to drive there.
    /// </summary>
    [Theory]
    [InlineData(0, 4)]
    [InlineData(4, 0)]
    public void OneRcCarDoesNotBlockTheTourOfTheOther(int first, int second)
    {
        foreach (var distance in new[] { 5, 45, 195, 345 })
        {
            using var demo = Create(out var camera);
            demo.SwitchTo(first, camera);
            demo.StartTour();
            for (int i = 0; i < 60 * 60 && demo.TourDistance < distance; ++i)
                demo.Update(null, camera, null, Dt);
            Assert.True(demo.TourDistance >= distance);
            demo.SwitchTo(second, camera);
            demo.StartTour();
            float time = 0, smallestUp = 1;
            var vehicle = demo.ActiveVehicle;
            for (; time < 60 && demo.TourDistance < vehicle.Course.Length; time += Dt)
            {
                demo.Update(null, camera, null, Dt);
                smallestUp = MathF.Min(smallestUp, GetUp(vehicle));
            }
            var left = demo.Vehicles[first].Body.Pose.Position;
            output.WriteLine($"{demo.Vehicles[first].Name} left after {distance}, now at {left}: {vehicle.Name} drove {demo.TourDistance:0} in {time:0.0} s, recoveries {demo.RecoveryCount}, smallest up {smallestUp:0.00}");
            Assert.True(demo.TourDistance >= vehicle.Course.Length);
            Assert.Equal(0, demo.RecoveryCount);
            Assert.InRange(smallestUp, 0.5f, 1);
            Assert.InRange(MathF.Abs(left.X), 3.5f, 4.5f);
            Assert.InRange(GetUp(demo.Vehicles[first]), 0.9f, 1);
        }
    }

    /// <summary>
    /// The car that is parked for the tour of the other one must stand straight beside the course and touch nothing. If that is not possible, it stays where it is.
    /// </summary>
    [Fact]
    public void RcCarIsParkedClearOfEverything()
    {
        void Check(string name, Action<VehicleParkDemo> prepare, bool bothPlacesTaken = false)
        {
            using var demo = Create(out var camera);
            demo.SwitchTo(0, camera);
            Vehicle active = demo.Vehicles[0], parked = demo.Vehicles[4];
            //Out on the course, unless the test puts it somewhere else.
            parked.Place(parked.Course.GetPose(120, parked.RideHeight * 1.2f));
            prepare(demo);
            var before = parked.Body.Pose.Position;
            demo.StartTour();
            var position = parked.Body.Pose.Position;
            if (bothPlacesTaken)
            {
                Assert.Equal(before, position);
                return;
            }
            Assert.True(MathF.Abs(MathF.Abs(position.X) - 4) < 0.4f && MathF.Abs(position.Z) < 0.4f, $"{name}: the car stands at {position}.");
            Assert.InRange(QuaternionEx.Transform(Vector3.UnitZ, parked.Body.Pose.Orientation).Z, 0.97f, 1);
            foreach (var other in demo.Vehicles)
            {
                if (other == parked)
                    continue;
                foreach (var a in GetPartBounds(demo, parked))
                {
                    foreach (var b in GetPartBounds(demo, other))
                        Assert.False(a.Min.X < b.Max.X && a.Max.X > b.Min.X && a.Min.Z < b.Max.Z && a.Max.Z > b.Min.Z, $"{name}: the car overlaps {other.Name}.");
                }
            }
        }
        RigidPose Turn(Vehicle vehicle, Vector3 position, float yaw) => new(position with { Y = vehicle.RideHeight }, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, yaw));
        Check("nothing around", demo => { });
        foreach (var yaw in new[] { -MathF.PI / 2, MathF.PI / 2 })
            Check("active car across the start, too close to both places", demo => demo.Vehicles[0].Place(Turn(demo.Vehicles[0], default, yaw)), true);
        foreach (var side in new[] { -4, 4 })
        {
            Check("active car on one of the places", demo => demo.Vehicles[0].Place(Turn(demo.Vehicles[0], new Vector3(side, 0, 0), 0)));
            Check("car across its place", demo => demo.Vehicles[4].Place(Turn(demo.Vehicles[4], new Vector3(side * 0.8f, 0, 0), MathF.PI / 2)));
            Check("car too close to the course", demo => demo.Vehicles[4].Place(Turn(demo.Vehicles[4], new Vector3(side * 0.8f, 0, 0), 0)));
            //A wheel of the trailer stands on one of the places, and its bed reaches over the other one.
            Check("trailer", demo =>
            {
                var truck = demo.Vehicles[3];
                var chassis = truck.Bodies[0].Pose;
                var wheel = truck.Bodies.Where(body => demo.Simulation.Bodies[body.Body].Collidable.Shape.Type == Cylinder.Id).Select(body => body.Pose.Position - chassis.Position).MinBy(offset => QuaternionEx.Transform(offset, Quaternion.Conjugate(chassis.Orientation)).Z);
                truck.Place(new RigidPose(new Vector3(side - wheel.X, chassis.Position.Y, -wheel.Z), chassis.Orientation));
            }, true);
        }
    }

    /// <summary>
    /// While the car that consists only of constraints is awake, the whole park is simulated with its expensive settings.
    /// </summary>
    [Fact]
    public void ConstrainedRcCarFallsAsleepWithRigidTires()
    {
        foreach (var distance in new[] { 0, 50, 120, 150, 300 })
        {
            using var demo = Create(out var camera);
            demo.SwitchTo(4, camera);
            var car = demo.ActiveVehicle;
            car.SetSoft(false);
            if (distance > 0)
                demo.StartTour();
            for (int i = 0; i < 60 * 60 && demo.TourDistance < distance; ++i)
                demo.Update(null, camera, null, Dt);
            demo.SwitchTo(2, camera);
            var time = 0f;
            for (; time < 10 && car.Body.Awake; time += Dt)
                demo.Update(null, camera, null, Dt);
            output.WriteLine($"left after {distance}: asleep after {time:0.0} s");
            Assert.False(car.Body.Awake, $"The car is still awake after it was left at {distance}.");
            demo.Update(null, camera, null, Dt);
            Assert.Equal(1 / 144f, demo.StepDuration);
            Assert.Equal(KinematicRcCar.SolveDescription.SubstepCount, demo.Simulation.Solver.SubstepCount);
            Assert.Equal(KinematicRcCar.SolveDescription.VelocityIterationCount, demo.Simulation.Solver.VelocityIterationCount);
        }
    }

    /// <summary>
    /// Vehicles sleep on the impulses of their last substep. When the duration of the substeps changes, those have to stand for the same forces as before.
    /// </summary>
    [Fact]
    public void SleepingVehiclesKeepTheirForcesWhenTheSettingsChange()
    {
        using var demo = Create(out var camera);
        //On its ramp, the brakes hold the tractor through the differential.
        demo.SwitchTo(1, camera);
        var tractor = demo.ActiveVehicle;
        tractor.Place(tractor.Course.GetPose(240, tractor.RideHeight));
        demo.PutBack();
        demo.SwitchTo(2, camera);
        for (int i = 0; i < 10 / Dt; ++i)
            demo.Update(null, camera, null, Dt);
        List<(string Vehicle, float Force)> GetForces()
        {
            var forces = new List<(string, float)>();
            foreach (var vehicle in demo.Vehicles)
            {
                Assert.False(vehicle.Body.Awake, $"{vehicle.Name} is awake.");
                foreach (var (handle, _) in vehicle.Bodies)
                {
                    ref var constraints = ref demo.Simulation.Bodies[handle].Constraints;
                    for (int i = 0; i < constraints.Count; ++i)
                        forces.Add((vehicle.Name, demo.Simulation.Solver.GetAccumulatedImpulseMagnitude(constraints[i].ConnectingConstraintHandle) * demo.Simulation.Solver.SubstepCount / demo.StepDuration));
                }
            }
            return forces;
        }
        float GetTireForce()
        {
            var tires = demo.Tires;
            var patches = new List<TirePatchForces>();
            for (int i = 0; i < tractor.WheelCount; ++i)
                tires.GetForces(tractor.GetWheel(i), tires.SubstepDuration, patches);
            return patches.Sum(patch => patch.Force.Length());
        }
        string GetStatus()
        {
            var lines = new List<string>();
            tractor.GetStatus(lines, demo.StepDuration);
            return string.Join("\n", lines);
        }
        var forces = GetForces();
        var status = GetStatus();
        var tireForce = GetTireForce();
        Assert.True(tireForce > 0);
        output.WriteLine(status);
        Assert.DoesNotContain("with 0.0 torque", status);
        foreach (var index in new[] { 4, 2 })
        {
            var previousSubstep = demo.StepDuration / demo.Simulation.Solver.SubstepCount;
            demo.SwitchTo(index, camera);
            var substep = demo.StepDuration / demo.Simulation.Solver.SubstepCount;
            output.WriteLine($"substeps of {previousSubstep * 1000} ms changed to {substep * 1000} ms");
            Assert.NotEqual(previousSubstep, substep);
            var newForces = GetForces();
            Assert.Equal(forces.Count, newForces.Count);
            for (int i = 0; i < forces.Count; ++i)
                Assert.True(MathF.Abs(newForces[i].Force - forces[i].Force) <= 1e-3f * forces[i].Force, $"{forces[i].Vehicle}: a force of {forces[i].Force} changed to {newForces[i].Force}.");
            Assert.Equal(status, GetStatus());
            Assert.InRange(GetTireForce(), 0.999f * tireForce, 1.001f * tireForce);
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
