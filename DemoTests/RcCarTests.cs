using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;
using Demos;
using Demos.Demos;
using Demos.Demos.Cars;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

public class RcCarTests(ITestOutputHelper output)
{
    /// <summary>
    /// The car on flat ground.
    /// </summary>
    sealed class Bench : IDisposable
    {
        public readonly BufferPool Pool = new();
        public readonly Simulation Simulation;
        public readonly RcCarBase Car;
        public readonly Tires Tires;
        public readonly CollidableProperty<CarBodyProperties> Properties = new();
        public float Rate => 1 / Car.StepDuration;

        public Bench(bool soft = true, bool animated = false)
        {
            var reference = new TiresReference();
            Simulation = Simulation.Create(Pool, new CarCallbacks { Properties = Properties, Tires = reference }, new DemoPoseIntegratorCallbacks(new Vector3(0, -RcCar.Gravity, 0)), animated ? KinematicRcCar.SolveDescription : RcCar.SolveDescription);
            reference.Value = Tires = new Tires(Simulation);
            Simulation.Statics.Add(new StaticDescription(new Vector3(0, -0.5f, 0), Simulation.Shapes.Add(new Box(5000, 1, 5000))));
            var pose = new RigidPose(new Vector3(0, RcCar.RideHeight, 0));
            Car = animated ? new KinematicRcCar(Simulation, Pool, Properties, pose) : new RcCar(Simulation, Pool, Properties, pose);
            if (soft)
            {
                for (int i = 0; i < 4; ++i)
                    Tires.Add(Car.GetWheel(i), Car.CreateTireDescription());
            }
        }

        public void Run(float duration, Action step = null)
        {
            for (int i = 0; i < duration * Rate; ++i)
            {
                step?.Invoke();
                Simulation.Timestep(1 / Rate);
            }
        }

        public void Dispose()
        {
            Tires.Dispose();
            Simulation.Dispose();
            Pool.Clear();
        }
    }

    [Theory]
    [InlineData(true, false)]
    [InlineData(false, false)]
    [InlineData(true, true)]
    [InlineData(false, true)]
    public void CarComesToRestAndFallsAsleep(bool soft, bool animated)
    {
        var random = new Random(7);
        for (int i = 0; i < 5; ++i)
        {
            using var bench = new Bench(soft, animated);
            //Dropped at an angle, with the servo somewhere else than in the middle.
            var orientation = QuaternionEx.CreateFromYawPitchRoll(random.NextSingle() * 6, random.NextSingle() * 0.3f - 0.15f, random.NextSingle() * 0.3f - 0.15f);
            bench.Car.Place(new RigidPose(new Vector3(0, RcCar.RideHeight + 0.6f, 0), orientation));
            var angle = random.NextSingle() - 0.5f;
            var time = 0f;
            bench.Run(6, () =>
            {
                if (!bench.Car.Body.Awake)
                    return;
                time += bench.Car.StepDuration;
                if (time < 1)
                    bench.Car.Steer(angle, bench.Car.StepDuration);
            });
            Assert.False(bench.Car.Body.Awake, $"The car is still awake with the servo at {angle}.");
            output.WriteLine($"soft {soft}, servo {angle:0.00}: asleep after {time:0.0} s, ride height {bench.Car.Body.Pose.Position.Y:0.000}");
            Assert.InRange(bench.Car.Body.Pose.Position.Y, RcCar.RideHeight - 0.1f, RcCar.RideHeight + 0.1f);
            Assert.InRange(bench.Car.GetJointError(), 0, 0.02f);
        }
    }

    [Fact]
    public void ServoArmTurnsWheelsThatAreHundredsOfTimesHeavier()
    {
        using var bench = new Bench();
        var car = (RcCar)bench.Car;
        Assert.InRange(RcCar.WheelMass / RcCar.ServoArmMass, 759, 761);
        foreach (var angle in new[] { 0.5f, -0.5f })
        {
            bench.Run(1, () => car.Steer(angle, bench.Car.StepDuration));
            output.WriteLine($"standing: servo {car.GetServoAngle():0.000}, wheels {car.GetSteeringAngle(0):0.000} {car.GetSteeringAngle(1):0.000}, saver {car.GetSaverAngle():0.000}, gap {car.GetJointError():0.0000}");
            Assert.InRange(car.GetServoAngle() / angle, 0.95f, 1.05f);
            Assert.InRange(car.GetSteeringAngle(0) / angle, 0.7f, 1.1f);
            Assert.InRange(car.GetSteeringAngle(1) / angle, 0.7f, 1.1f);
            Assert.InRange(car.GetJointError(), 0, 0.02f);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CarDrivesTurnsAndBrakes(bool animated)
    {
        using var bench = new Bench(animated: animated);
        var car = bench.Car;
        bench.Run(2, () => { car.Steer(0, bench.Car.StepDuration); car.Drive(0.5f, false); });
        output.WriteLine($"speed {car.Speed}");
        Assert.InRange(car.Speed, 30, 130);
        Assert.InRange(MathF.Abs(car.Body.Pose.Position.X), 0, 1.5f);
        //Positive angles steer to the left, which is +X for a car that faces +Z.
        bench.Run(0.7f, () => { car.Steer(0.2f, bench.Car.StepDuration); car.Drive(0, false); });
        output.WriteLine($"yaw rate {car.Body.Velocity.Angular.Y}");
        Assert.InRange(car.Body.Velocity.Angular.Y, 0.3f, 6);
        bench.Run(4, () => { if (car.Body.Awake) { car.Steer(0, bench.Car.StepDuration); car.Drive(0, true); } });
        Assert.InRange(MathF.Abs(car.Speed), 0, 0.1f);
        Assert.InRange(QuaternionEx.Transform(Vector3.UnitY, car.Body.Pose.Orientation).Y, 0.99f, 1);
    }

    [Theory]
    [InlineData(0.2f)]
    [InlineData(0.05f)]
    [InlineData(0.02f)]
    public void WheelsClimbOverThinBars(float thickness)
    {
        using var bench = new Bench();
        var car = bench.Car;
        //Three centimeters high, across the whole lane.
        bench.Simulation.Statics.Add(new StaticDescription(new Vector3(0, 0, 12), bench.Simulation.Shapes.Add(new Box(10, 0.6f, thickness))));
        var highest = 0f;
        bench.Run(2, () =>
        {
            car.Steer(0, bench.Car.StepDuration);
            car.Drive(Math.Clamp((20 - car.Speed) * 0.12f, 0, 1), false);
            highest = MathF.Max(highest, bench.Simulation.Bodies[car.GetWheel(0)].Pose.Position.Y);
        });
        output.WriteLine($"thickness {thickness}: wheel rose from {RcCar.RideHeight} to {highest}");
        Assert.True(car.Body.Pose.Position.Z > 16);
        //The tire wraps around a thin bar.
        Assert.InRange(highest, RcCar.WheelRadius + 0.05f, 2);
    }

    [Theory]
    [InlineData(true, false)]
    [InlineData(false, false)]
    [InlineData(true, true)]
    [InlineData(false, true)]
    public void CarCompletesTheTour(bool soft, bool animated)
    {
        using var demo = animated ? new KinematicRcCarDemo() : new RcCarDemo();
        demo.TimestepBudget = double.PositiveInfinity;
        var camera = new Camera(1, 1, 0.1f, 100);
        demo.Initialize(null, camera);
        demo.SetSoft(soft);
        float largestGap = 0, largestHeight = 0, time = 0;
        for (; time < 60 && demo.CompletedTours < 2; time += 1 / 60f)
        {
            demo.Update(null, camera, null, 1 / 60f);
            var pose = demo.Car.Body.Pose;
            var point = RcTrack.GetPoint(RcTrack.FindDistance(pose.Position));
            Assert.InRange(Vector3.Distance(pose.Position with { Y = 0 }, point), 0, 6);
            largestGap = MathF.Max(largestGap, demo.Car.GetJointError());
            largestHeight = MathF.Max(largestHeight, pose.Position.Y);
        }
        output.WriteLine($"soft {soft}, animated {animated}: two laps in {time:0.0} s, largest gap {largestGap:0.000}, highest point {largestHeight:0.0}");
        Assert.Equal(2, demo.CompletedTours);
        Assert.Equal(0, demo.RecoveryCount);
        Assert.InRange(largestGap, 0, 0.2f);
        //The jump really leaves the ground.
        Assert.InRange(largestHeight, 3.5f, 10);
    }

    [Fact]
    public void ParkedCarSleepsUntilTheDriverReturns()
    {
        using var demo = new RcCarDemo { TimestepBudget = double.PositiveInfinity };
        var camera = new Camera(1, 1, 0.1f, 100);
        demo.Initialize(null, camera);
        demo.StopTour(camera);
        void Run(float duration)
        {
            for (int i = 0; i < duration * 60; ++i)
                demo.Update(null, camera, null, 1 / 60f);
        }
        Run(4);
        Assert.False(demo.Car.Body.Awake);
        demo.Controls.Drive = 1;
        Run(1);
        Assert.InRange(demo.Car.Speed, 10, 150);
        demo.Controls = new() { Brake = true };
        Run(2);
        demo.Controls = default;
        Run(4);
        Assert.False(demo.Car.Body.Awake);
    }

    /// <summary>
    /// Nothing drives the wheels here, so any swinging must die out. It used to grow because the solver didn't get the forces through the steering linkage in time.
    /// </summary>
    [Theory]
    [InlineData(0, 0, false)]
    [InlineData(0, 0.3f, false)]
    [InlineData(0, 0.6f, false)]
    [InlineData(MathF.PI, 0, false)]
    [InlineData(MathF.PI, 0.6f, false)]
    [InlineData(0, 0, true)]
    [InlineData(0, 0.6f, true)]
    [InlineData(MathF.PI, 0.6f, true)]
    public void WheelsOfCarHeldInTheAirStopSwinging(float roll, float servoAngle, bool animated)
    {
        using var bench = new Bench(animated: animated);
        var car = bench.Car;
        car.Place(new RigidPose(new Vector3(0, 20, 0), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, roll)));
        bench.Simulation.Bodies[car.Chassis].BecomeKinematic();
        foreach (var (body, _) in car.Parts)
            bench.Simulation.Bodies[body].Activity.SleepThreshold = -1;
        float GetSwing(float duration)
        {
            float smallest = float.MaxValue, largest = float.MinValue;
            bench.Run(duration, () =>
            {
                car.Steer(servoAngle, bench.Car.StepDuration);
                car.Drive(0, false);
                var angle = car.GetSteeringAngle(0) * 180 / MathF.PI;
                smallest = MathF.Min(smallest, angle);
                largest = MathF.Max(largest, angle);
            });
            return largest - smallest;
        }
        GetSwing(1);
        float early = GetSwing(1);
        GetSwing(2);
        float late = GetSwing(1);
        output.WriteLine($"swing in degrees: {early:0.000}, 3 s later {late:0.000}");
        Assert.InRange(late, 0, 0.2f);
    }

    [Theory]
    [InlineData(true, false)]
    [InlineData(false, false)]
    [InlineData(true, true)]
    [InlineData(false, true)]
    public void OverturnedCarStopsMoving(bool soft, bool animated)
    {
        foreach (var roll in new[] { MathF.PI, MathF.PI * 0.8f, MathF.PI / 2, -MathF.PI / 2 })
        {
            foreach (var push in new[] { 0f, 4f, 10f })
            {
                using var bench = new Bench(soft, animated);
                var car = bench.Car;
                car.Place(new RigidPose(new Vector3(0, 2.2f, 0), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, roll)));
                foreach (var (body, _) in car.Parts)
                    bench.Simulation.Bodies[body].Velocity.Angular = Vector3.UnitZ * push;
                float time = 0, swing = 0;
                bench.Run(10, () =>
                {
                    if (!car.Body.Awake)
                        return;
                    car.Drive(0, false);
                    time += bench.Car.StepDuration;
                    if (time > 8)
                    {
                        foreach (var (body, _) in car.Parts)
                            swing = MathF.Max(swing, bench.Simulation.Bodies[body].Velocity.Angular.Length());
                    }
                });
                output.WriteLine($"soft {soft}, roll {roll:0.0}, push {push}: {(car.Body.Awake ? $"awake, turning at up to {swing:0.000}" : $"asleep after {time:0.0} s")}");
                Assert.InRange(swing, 0, 0.1f);
            }
        }
    }

    /// <summary>
    /// Pushes the standing car down and compares how far it gives way.
    /// </summary>
    [Fact]
    public void SpringsOfAnimatedCarAreSofter()
    {
        float GetHeight(bool animated, float force)
        {
            using var bench = new Bench(false, animated);
            var car = bench.Car;
            foreach (var (body, _) in car.Parts)
                bench.Simulation.Bodies[body].Activity.SleepThreshold = -1;
            bench.Run(4, () =>
            {
                car.Drive(0, false);
                car.Body.ApplyLinearImpulse(new Vector3(0, -force * car.StepDuration, 0));
            });
            return car.Body.Pose.Position.Y;
        }
        const float force = 60;
        float full = GetHeight(false, 0) - GetHeight(false, force), animated = GetHeight(true, 0) - GetHeight(true, force);
        var expected = force / 4 * RcCar.SuspensionSag / (KinematicRcCar.DefaultStiffness * (RcCar.Gravity * 0.8f));
        output.WriteLine($"6 N push the full car down by {full * 100:0.0} mm, the animated one by {animated * 100:0.0} mm, its springs alone by {expected * 100:0.0} mm");
        Assert.InRange(GetHeight(true, 0), RcCar.WheelRadius - 0.02f, RcCar.WheelRadius + 0.02f);
        Assert.InRange(animated / expected, 0.9f, 1.1f);
        Assert.True(animated > full * 3);
    }

    [Theory]
    [InlineData(KinematicRcCar.DefaultStiffness, KinematicRcCar.DefaultDamping, 0.1f)]
    [InlineData(0.05f, 0.1f, 1)]
    [InlineData(0.05f, 1.5f, 1)]
    [InlineData(1, 0.1f, 1)]
    [InlineData(1, 1.5f, 1)]
    public void AnimatedCarDrivesWithAllSprings(float stiffness, float damping, float allowedTimeOnStops)
    {
        using var demo = new KinematicRcCarDemo { TimestepBudget = double.PositiveInfinity };
        var camera = new Camera(1, 1, 0.1f, 100);
        demo.Initialize(null, camera);
        var car = (KinematicRcCar)demo.Car;
        car.SetSuspension(stiffness, damping);
        int onStops = 0, count = 0;
        for (int i = 0; i < 60 * 40 && demo.CompletedTours < 1; ++i)
        {
            demo.Update(null, camera, null, 1 / 60f);
            for (int j = 0; j < 4 && demo.TourDistance > 0; ++j)
            {
                ++count;
                if (car.GetTravel(j) is < -KinematicRcCar.Droop or > KinematicRcCar.Bump)
                    ++onStops;
            }
        }
        output.WriteLine($"stiffness {stiffness}, damping {damping}: wheels on their stops {100f * onStops / count:0.0}% of the time, recoveries {demo.RecoveryCount}");
        Assert.Equal(1, demo.CompletedTours);
        Assert.Equal(0, demo.RecoveryCount);
        Assert.InRange((float)onStops / count, 0, allowedTimeOnStops);
    }

    [Fact]
    public void AnimatedPartsMatchTheSimulatedOnes()
    {
        using var full = new Bench();
        using var animated = new Bench(animated: true);
        for (int i = 0; i < RcCarPart.Count; ++i)
        {
            var expected = full.Car.Parts[i].Pose.Position - full.Car.Parts[0].Pose.Position;
            Assert.InRange(Vector3.Distance(expected, RcCarBase.GetStandingPose(i).Position), 0, 1e-5f);
        }
        Assert.InRange(animated.Car.TotalMass / full.Car.TotalMass, 0.999f, 1.001f);
        foreach (var angle in new[] { 0, 0.6f, 0.3f, -0.3f, -0.6f })
        {
            Span<RigidPose> expected = stackalloc RigidPose[RcCarPart.Count], actual = stackalloc RigidPose[RcCarPart.Count];
            foreach (var bench in new[] { full, animated })
            {
                bench.Car.Place(new RigidPose(new Vector3(0, RcCar.RideHeight, 0)));
                bench.Run(2, () =>
                {
                    if (!bench.Car.Body.Awake)
                        return;
                    bench.Car.Steer(angle, bench.Car.StepDuration);
                    bench.Car.Drive(0, true);
                });
            }
            full.Car.GetPartPoses(1, expected);
            animated.Car.GetPartPoses(1, actual);
            output.WriteLine($"servo {angle}: wheels {full.Car.GetSteeringAngle(0):0.000} {full.Car.GetSteeringAngle(1):0.000}, animated {animated.Car.GetSteeringAngle(0):0.000} {animated.Car.GetSteeringAngle(1):0.000}, gap {animated.Car.GetJointError():0.000}");
            for (int i = 0; i < 2; ++i)
                Assert.InRange(animated.Car.GetSteeringAngle(i) - full.Car.GetSteeringAngle(i), -0.05f, 0.05f);
            for (int i = 0; i < RcCarPart.MotorShaft; ++i)
            {
                var distance = Vector3.Distance(expected[i].Position - expected[0].Position, actual[i].Position - actual[0].Position);
                Assert.InRange(distance, 0, 0.05f);
            }
        }
    }

    /// <summary>
    /// The chassis is held in the air, the motor runs, and some wheels are braked from outside. The speeds of all four wheels show what the three differentials do with that.
    /// </summary>
    [Theory]
    [InlineData(0, 0, 0, 0)]
    [InlineData(20, 0, 0, 0)]
    [InlineData(60, 60, 0, 0)]
    [InlineData(0, 0, 60, 60)]
    [InlineData(60, 0, 60, 0)]
    [InlineData(40, 50, 60, 0)]
    public void DifferentialsShareTheLoadLikeSimulatedOnes(float a, float b, float c, float d)
    {
        var loads = new[] { a, b, c, d };
        var speeds = new float[2][];
        for (int version = 0; version < 2; ++version)
        {
            using var bench = new Bench(animated: version == 1);
            var car = bench.Car;
            var simulation = bench.Simulation;
            car.Place(new RigidPose(new Vector3(0, 20, 0)));
            simulation.Bodies[car.Chassis].BecomeKinematic();
            float GetSpin(int i) => simulation.Bodies[car.GetWheel(i)].Velocity.Angular.X;
            for (int i = 0; i < 4; ++i)
            {
                //Friction that a dynamometer would apply.
                simulation.Solver.Add(car.GetWheel(i), car.Chassis, new BepuPhysics.Constraints.AngularAxisMotor
                {
                    LocalAxisA = -Vector3.UnitY, TargetVelocity = 0, Settings = new BepuPhysics.Constraints.MotorSettings(5 + loads[i], 1e-3f)
                });
            }
            bench.Run(8, () => { car.Steer(0, bench.Car.StepDuration); car.Drive(0.7f, false); });
            speeds[version] = [GetSpin(0), GetSpin(1), GetSpin(2), GetSpin(3)];
        }
        output.WriteLine($"loads {a} {b} {c} {d}: simulated {string.Join(" ", Array.ConvertAll(speeds[0], x => x.ToString("0.0")))}, animated {string.Join(" ", Array.ConvertAll(speeds[1], x => x.ToString("0.0")))}");
        for (int i = 0; i < 4; ++i)
            Assert.InRange(speeds[1][i] - speeds[0][i], -8, 8);
    }

    [Fact]
    public void DrivingOnFlatGroundDoesNotShakeTheCar()
    {
        using var bench = new Bench();
        var car = bench.Car;
        void Drive()
        {
            car.Steer(0, bench.Car.StepDuration);
            car.Drive(Math.Clamp((25 - car.Speed) * 0.12f, -0.6f, 1), false);
        }
        bench.Run(4, Drive);
        float shake = 0;
        bench.Run(1, () =>
        {
            Drive();
            var velocity = car.Body.Velocity;
            shake = MathF.Max(shake, MathF.Abs(velocity.Linear.Y) + velocity.Angular.Length());
        });
        output.WriteLine($"speed {car.Speed}, shake {shake}");
        Assert.InRange(shake, 0, 0.02f);
    }

    [Theory]
    [InlineData(30)]
    [InlineData(60)]
    [InlineData(120)]
    [InlineData(144)]
    [InlineData(360)]
    public void SpeedOfTimeDoesNotDependOnTheFrameRate(int frameRate)
    {
        using var demo = new RcCarDemo { TimestepBudget = double.PositiveInfinity };
        var camera = new Camera(1, 1, 0.1f, 100);
        demo.Initialize(null, camera);
        var steps = 0;
        demo.Simulation.Timestepper.BeforeCollisionDetection += (dt, dispatcher) => ++steps;
        for (int i = 0; i < 5 * frameRate; ++i)
            demo.Update(null, camera, null, 1f / frameRate);
        Assert.InRange(steps * demo.StepDuration, 4.99f, 5.01f);
    }

    [Theory]
    [InlineData(60, 0.25f)]
    [InlineData(60, 10)]
    [InlineData(144, 1)]
    public void FramePacerKeepsItsPaceAfterAHitch(float frameRate, float hitch)
    {
        var pacer = new FramePacer();
        for (int i = 0; i < 200; ++i)
            pacer.Update(1 / frameRate);
        Assert.InRange(pacer.Update(hitch), 0.8f / frameRate, 1.2f / frameRate);
        for (int i = 0; i < 200; ++i)
            Assert.InRange(pacer.Update(1 / frameRate), 0.8f / frameRate, 1.2f / frameRate);
    }

    /// <summary>
    /// Some frames start right after the one before. The long frames in between are no hitches, whatever came before.
    /// </summary>
    [Theory]
    [InlineData(1, 0.0005f, 0.0328f)]
    [InlineData(1, 0.003f, 0.0303f)]
    [InlineData(2, 0.004f, 0.0253f)]
    [InlineData(2, 0.006f, 0.038f)]
    [InlineData(2, 0.005f, 0.04f)]
    public void FramePacerLosesNoTimeInUnevenFrames(int shortCount, float shortFrame, float longFrame)
    {
        foreach (var (earlierFrame, earlierCount) in new[] { (0.0003f, 1), (0.001f, 10), (1 / 144f, 300), (1 / 60f, 300), (1 / 30f, 300) })
        {
            var pacer = new FramePacer();
            for (int i = 0; i < earlierCount; ++i)
                pacer.Update(earlierFrame);
            float real = 0, paced = 0;
            for (int i = 0; i < 1200; ++i)
            {
                var dt = i % (shortCount + 1) < shortCount ? shortFrame : longFrame;
                var result = pacer.Update(dt);
                //The pace needs a moment to follow.
                if (i < 600)
                    continue;
                real += dt;
                paced += result;
            }
            Assert.InRange(paced / real, 0.995f, 1.005f);
        }
    }

    /// <summary>
    /// The frame rate rises for good, for example because the window moved to a faster display.
    /// </summary>
    [Theory]
    [InlineData(30, 60, 0)]
    [InlineData(30, 144, 0)]
    [InlineData(60, 144, 0)]
    [InlineData(60, 240, 0)]
    [InlineData(30, 144, 0.002f)]
    [InlineData(60, 144, 0.002f)]
    public void FramePacerFollowsAHigherFrameRate(float slowRate, float fastRate, float jitter)
    {
        var pacer = new FramePacer();
        for (int i = 0; i < 200; ++i)
            pacer.Update(1 / slowRate);
        var random = new Random(1);
        float previousStart = 0, lead = 0, largestLead = 0, smallestLead = 0, fastest = 0, slowestLater = float.MaxValue, fastestLater = 0;
        for (int i = 1; i <= 400; ++i)
        {
            var start = i / fastRate + (random.NextSingle() - 0.5f) * jitter;
            var dt = start - previousStart;
            previousStart = start;
            var result = pacer.Update(dt);
            lead += result - dt;
            largestLead = MathF.Max(largestLead, lead);
            smallestLead = MathF.Min(smallestLead, lead);
            fastest = MathF.Max(fastest, result * fastRate);
            if (i > 30)
            {
                slowestLater = MathF.Min(slowestLater, result * fastRate);
                fastestLater = MathF.Max(fastestLater, result * fastRate);
            }
        }
        output.WriteLine($"{slowRate} to {fastRate}: up to {fastest:0.00} times too fast, ahead by up to {largestLead * 1000:0.0} ms, behind by up to {-smallestLead * 1000:0.0} ms, after 30 frames between {slowestLater:0.00} and {fastestLater:0.00}");
        Assert.InRange(fastest, 0, 1.75f);
        Assert.InRange(largestLead, 0, 0.004f);
        Assert.InRange(smallestLead, -0.004f, 0);
        Assert.InRange(slowestLater, 0.9f, 1);
        Assert.InRange(fastestLater, 1, 1.1f);
        Assert.Equal(0, pacer.SkippedTime);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void FreeCameraIsLeftAlone(bool stopTour)
    {
        using var demo = new RcCarDemo { TimestepBudget = double.PositiveInfinity };
        var camera = new Camera(1, 1, 0.1f, 100);
        demo.Initialize(null, camera);
        demo.Update(null, camera, null, 1 / 60f);
        demo.SetFollowCar(camera, false);
        (camera.Position, camera.Yaw, camera.Pitch) = (new Vector3(1, 2, 3), 0.4f, 0.5f);
        if (stopTour)
            demo.StopTour(camera);
        //The tour changes its view several times during a lap.
        for (int i = 0; i < 60 * (stopTour ? 2 : 60) && demo.CompletedTours < 1; ++i)
            demo.Update(null, camera, null, 1 / 60f);
        Assert.Equal((new Vector3(1, 2, 3), 0.4f, 0.5f), (camera.Position, camera.Yaw, camera.Pitch));
        demo.SetFollowCar(camera, true);
        demo.Update(null, camera, null, 1 / 60f);
        Assert.InRange(Vector3.Distance(camera.Position, demo.Car.Body.Pose.Position), 7, 9);
    }

    [Fact]
    public void SlowComputerGetsSlowerTimeInsteadOfMoreTimesteps()
    {
        //Without any budget, one timestep per frame is left.
        using var demo = new RcCarDemo { TimestepBudget = 0 };
        var camera = new Camera(1, 1, 0.1f, 100);
        demo.Initialize(null, camera);
        var steps = 0;
        demo.Simulation.Timestepper.BeforeCollisionDetection += (dt, dispatcher) => ++steps;
        for (int i = 0; i < 60; ++i)
            demo.Update(null, camera, null, 1 / 20f);
        Assert.InRange(steps, 30, 60);
    }

    [Fact]
    public void FramePacerEvensOutFramesWithoutLosingTime()
    {
        var pacer = new FramePacer();
        var random = new Random(1);
        float real = 0, paced = 0, largest = 0, smallest = 1;
        float previousStart = 0;
        for (int i = 1; i <= 1200; ++i)
        {
            //The display runs at 120 Hz, but the program starts its frames up to 2 ms too early or too late. Such errors don't add up.
            var start = i / 120f + (random.NextSingle() - 0.5f) * 0.004f;
            var dt = start - previousStart;
            previousStart = start;
            var result = pacer.Update(dt);
            real += dt;
            paced += result;
            if (i > 60)
            {
                largest = MathF.Max(largest, result);
                smallest = MathF.Min(smallest, result);
            }
        }
        output.WriteLine($"real {real}, paced {paced}, between {smallest} and {largest}");
        Assert.InRange(paced / real, 0.995f, 1.005f);
        Assert.InRange(largest - smallest, 0, 0.003f);

        //A hitch must not be followed by a burst.
        pacer.Update(0.25f);
        for (int i = 0; i < 100; ++i)
            Assert.InRange(pacer.Update(1 / 120f), 0, 0.03f);

        //Slower frames are followed, not dropped forever.
        for (int i = 0; i < 100; ++i)
            pacer.Update(1 / 30f);
        Assert.InRange(pacer.Update(1 / 30f), 0.032f, 0.035f);
    }

    [Fact]
    public void CameraDoesNotPassOnTheShakingOfTheCar()
    {
        using var demo = new RcCarDemo { TimestepBudget = double.PositiveInfinity };
        var camera = new Camera(1, 1, 0.1f, 100);
        demo.Initialize(null, camera);
        const float dt = 1 / 120f;
        while (demo.TourDistance < 24)
            demo.Update(null, camera, null, dt);
        Vector3 lastCamera = default, lastCar = default, lastCameraStep = default, lastCarStep = default;
        double cameraShake = 0, carShake = 0;
        var frames = 0;
        for (int i = 0; demo.TourDistance < 74; ++i)
        {
            demo.Update(null, camera, null, dt);
            //The point that the camera looks at. Turning around it is not shaking.
            var cameraPosition = demo.CameraFocus;
            var carPosition = demo.Car.Body.Pose.Position;
            Vector3 cameraStep = cameraPosition - lastCamera, carStep = carPosition - lastCar;
            //The automatic camera changes its view on the way.
            if (i > 2 && (cameraStep - lastCameraStep).Length() < 0.5f && lastCameraStep.Length() < 1)
            {
                cameraShake += MathF.Pow(cameraStep.Y - lastCameraStep.Y, 2);
                carShake += MathF.Pow(carStep.Y - lastCarStep.Y, 2);
                ++frames;
            }
            (lastCamera, lastCar, lastCameraStep, lastCarStep) = (cameraPosition, carPosition, cameraStep, carStep);
        }
        cameraShake = Math.Sqrt(cameraShake / frames);
        carShake = Math.Sqrt(carShake / frames);
        output.WriteLine($"vertical change of motion per frame: camera {cameraShake:0.00000}, car {carShake:0.00000}");
        Assert.InRange(cameraShake / carShake, 0, 0.25f);
    }
}
