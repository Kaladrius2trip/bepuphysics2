using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuUtilities;
using DemoRenderer;
using Demos.Demos;
using Demos.Demos.Cars;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

public class SoftTireDemoTests(ITestOutputHelper output)
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void TractorCompletesTheTour(bool soft)
    {
        using var demo = new SoftTireDemo();
        demo.Initialize(null, new Camera(1, 1, 0.1f, 100));
        demo.SetSoft(soft);
        var forces = new List<TirePatchForces>();
        var bodies = demo.Simulation.Bodies;
        const float dt = 1 / 60f;
        //A sleeping tractor can't creep.
        foreach (var handle in demo.TractorBodies)
        {
            var body = bodies[handle];
            body.Activity.SleepThreshold = -1;
        }
        int beamPatches = 0, sidePatches = 0;
        float slopeStart = 0, slopeDrift = 0, slopeTime = 0;
        for (int i = 0; i < 120 * 60 && demo.CompletedTours == 0; ++i)
        {
            demo.Update(null, new Camera(1, 1, 0.1f, 100), null, dt);
            var body = bodies[demo.Tractor.Body];
            QuaternionEx.TransformUnitY(body.Pose.Orientation, out var up);
            Assert.True(up.Y > 0.7f, $"The tractor fell over at {body.Pose.Position}.");
            Assert.True(MathF.Abs(body.Pose.Position.X) < 1.5f, $"The tractor left the course at {body.Pose.Position}.");
            if (demo.TourStopIndex == 4 && body.Pose.Position.Z < -24 && body.Velocity.Linear.Length() < 0.01f)
            {
                //Let the tractor stop rocking first.
                slopeTime += dt;
                if (slopeTime < 1.5f)
                    slopeStart = body.Pose.Position.Z;
                slopeDrift = MathF.Abs(body.Pose.Position.Z - slopeStart);
            }
            if (!soft)
                continue;
            forces.Clear();
            demo.Tires.GetForces(demo.Wheels[0], 1 / (144f * demo.Simulation.Solver.SubstepCount), forces);
            var axle = QuaternionEx.Transform(Vector3.UnitX, body.Pose.Orientation);
            foreach (var force in forces)
            {
                if (force.Normal > 5 && force.NormalDirection.Y < -0.8f)
                    ++beamPatches;
                if (force.Normal > 5 && Vector3.Dot(force.NormalDirection, axle) < -0.8f)
                    ++sidePatches;
            }
        }
        output.WriteLine($"frames with the beam {beamPatches}, with the block {sidePatches}; drift on the slope {slopeDrift * 1000} mm in {slopeTime} s");
        Assert.Equal(1, demo.CompletedTours);
        Assert.True(slopeTime > 3 && slopeDrift < 0.001f);
        if (soft)
            Assert.True(beamPatches > 0 && sidePatches > 0);
    }

    /// <summary>
    /// The demo's tractor on flat ground far away from the obstacles.
    /// </summary>
    sealed class Drive : IDisposable
    {
        public readonly SoftTireDemo Demo = new() { Touring = false };
        readonly Camera camera = new(1, 1, 0.1f, 100);
        readonly List<TirePatchForces> forces = new();

        public Drive(float friction, bool locked = false)
        {
            Demo.Initialize(null, camera);
            Demo.SetSurfaceFriction(friction);
            Demo.SetDifferentialLock(locked);
            foreach (var handle in Demo.TractorBodies)
            {
                var body = Demo.Simulation.Bodies[handle];
                body.Pose.Position += new Vector3(300, 0, 0);
                body.UpdateBounds();
            }
            Run(1);
        }

        public void Dispose() => Demo.Dispose();
        public BodyReference Body => Demo.Simulation.Bodies[Demo.Tractor.Body];
        public float Speed => Body.Velocity.Linear.Length();
        public Vector3 Forward => QuaternionEx.Transform(Vector3.UnitZ, Body.Pose.Orientation);
        public Vector3 Left => QuaternionEx.Transform(Vector3.UnitX, Body.Pose.Orientation);
        public float YawRate => Body.Velocity.Angular.Y;
        /// <summary>
        /// Angle between the direction in which the tractor points and the one in which its rear axle moves.
        /// </summary>
        public float Drift
        {
            get
            {
                var velocity = Body.Velocity.Linear + Vector3.Cross(Body.Velocity.Angular, Forward * -1.1f);
                return MathF.Atan2(MathF.Abs(Vector3.Dot(velocity, Left)), Vector3.Dot(velocity, Forward)) * 180 / MathF.PI;
            }
        }

        public void Run(float duration, Action step = null)
        {
            for (int i = 0; i < duration * 60; ++i)
            {
                Demo.Update(null, camera, null, 1 / 60f);
                Assert.True(QuaternionEx.Transform(Vector3.UnitY, Body.Pose.Orientation).Y > 0.8f, $"The tractor fell over at {Speed} m/s.");
                step?.Invoke();
            }
        }

        /// <summary>
        /// Drives at a constant speed, as well as the tires allow.
        /// </summary>
        public void Hold(float speed, float duration, Action step = null) => Run(duration, () =>
        {
            Demo.Controls.Drive = Vector3.Dot(Body.Velocity.Linear, Forward) < speed ? 1 : 0;
            step?.Invoke();
        });

        /// <summary>
        /// Sums the patches of the wheels from first to last: rear left, rear right, front left, front right.
        /// </summary>
        public (float Load, float Longitudinal, float Lateral, float Grip, float SpinSlip, float SideSlip) Wheels(int first, int last)
        {
            (float Load, float Longitudinal, float Lateral, float Grip, float SpinSlip, float SideSlip) sum = default;
            for (int i = first; i <= last; ++i)
            {
                forces.Clear();
                Demo.Tires.GetForces(Demo.Wheels[i], 1 / (144f * Demo.Simulation.Solver.SubstepCount), forces);
                foreach (var force in forces)
                {
                    sum.Load += force.Normal;
                    sum.Longitudinal += force.Longitudinal;
                    sum.Lateral += force.Lateral;
                    sum.Grip = MathF.Max(sum.Grip, force.GripUse);
                    sum.SpinSlip = MathF.Max(sum.SpinSlip, MathF.Abs(force.LongitudinalSlipSpeed));
                    sum.SideSlip = MathF.Max(sum.SideSlip, MathF.Abs(force.LateralSlipSpeed));
                }
            }
            return sum;
        }
    }

    /// <summary>
    /// Drives in a circle and returns its average radius, the acceleration toward its center, and how much of their grip the front tires use.
    /// </summary>
    (float Radius, float Acceleration, float FrontGrip) Turn(float friction, float speed)
    {
        using var drive = new Drive(friction);
        drive.Hold(speed, 5);
        drive.Demo.Controls.Steering = 0.3f;
        drive.Hold(speed, 3);
        float yawRate = 0, actualSpeed = 0, grip = 0;
        var count = 0;
        drive.Hold(speed, 3, () =>
        {
            yawRate += drive.YawRate;
            actualSpeed += drive.Speed;
            grip += drive.Wheels(2, 3).Grip;
            ++count;
        });
        var result = (actualSpeed / yawRate, actualSpeed * yawRate / (count * count), grip / count);
        output.WriteLine($"friction {friction}, {speed} m/s: {result}");
        return result;
    }

    [Fact]
    public void TiresSlideWhenATurnIsTooFast()
    {
        //Without any slip, the wheelbase and the steering angle give a radius of 2.4 / tan(0.3) = 7.8.
        foreach (var friction in new[] { 1, 0.5f })
        {
            var slow = Turn(friction, 2);
            Assert.InRange(slow.Radius, 7.4f, 8.8f);
            Assert.InRange(slow.FrontGrip, 0, 0.6f);
        }
        //8 m/s on this circle need 8 m/s^2. A wet road only gives about 5 at best and less while sliding, so the tractor runs wide.
        var dry = Turn(1, 8);
        var wet = Turn(0.5f, 8);
        Assert.InRange(dry.Radius, 7.8f, 10.5f);
        Assert.InRange(dry.Acceleration, 5.5f, 9);
        Assert.InRange(wet.Radius, 14, 30);
        Assert.InRange(wet.Acceleration, 2.5f, 5);
        Assert.True(wet.FrontGrip > 0.95f && dry.FrontGrip < 0.9f);
    }

    [Fact]
    public void WheelsSpinWhenTheEngineIsStrongerThanTheGrip()
    {
        (float Speed, float Slip, float Force) Accelerate(float friction, bool fullPower)
        {
            using var drive = new Drive(friction);
            drive.Demo.Controls.Drive = 1;
            drive.Demo.Controls.FullPower = fullPower;
            drive.Run(3);
            var rear = drive.Wheels(0, 1);
            var result = (drive.Speed, rear.SpinSlip, MathF.Abs(rear.Longitudinal) / rear.Load);
            output.WriteLine($"friction {friction}, full power {fullPower}: {result}");
            return result;
        }
        var dry = Accelerate(1, false);
        var wet = Accelerate(0.5f, false);
        var wetSpinning = Accelerate(0.5f, true);
        var ice = Accelerate(0.1f, false);
        var drySpinning = Accelerate(1, true);
        //Rubber always slips a little to pass on a force.
        Assert.InRange(dry.Slip / dry.Speed, 0.005f, 0.05f);
        Assert.InRange(wet.Slip / wet.Speed, 0.005f, 0.08f);
        Assert.True(wetSpinning.Slip > 5, "The wheels should spin.");
        Assert.True(wetSpinning.Speed < wet.Speed * 0.95f, "Spinning wheels should accelerate the tractor less than wheels that grip.");
        Assert.InRange(wetSpinning.Force, 0.3f, 0.5f);
        Assert.True(ice.Slip > 5, "The wheels should spin on ice even without full power.");
        Assert.InRange(ice.Force, 0.06f, 0.11f);
        Assert.True(drySpinning.Speed > 5);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpinningOrLockedRearWheelsLoseSideGrip(bool brake)
    {
        const float friction = 0.5f;
        using var drive = new Drive(friction, true);
        drive.Hold(3.5f, 4);
        drive.Demo.Controls.Steering = 0.3f;
        var steadyDrift = 0f;
        drive.Hold(3.5f, 2.5f, () => steadyDrift = MathF.Max(steadyDrift, drive.Drift));
        var steadyYawRate = drive.YawRate;

        drive.Demo.Controls.Drive = brake ? 0 : 1;
        drive.Demo.Controls.FullPower = !brake;
        drive.Demo.Controls.Brake = brake;
        float drift = 0, yawRate = 0;
        drive.Run(1.25f, () =>
        {
            drift = MathF.Max(drift, drive.Speed > 0.5f ? drive.Drift : 0);
            yawRate = MathF.Max(yawRate, drive.YawRate);
            var rear = drive.Wheels(0, 1);
            var force = MathF.Sqrt(rear.Longitudinal * rear.Longitudinal + rear.Lateral * rear.Lateral);
            Assert.True(force <= rear.Load * friction * 1.25f, "Both directions share one limit.");
        });
        output.WriteLine($"steady: drift {steadyDrift}, yaw rate {steadyYawRate}; then: drift {drift}, yaw rate {yawRate}");
        Assert.InRange(steadyDrift, 0, 4);
        if (brake)
            Assert.True(drift > steadyDrift * 1.5f);
        else
            Assert.True(drift > 30 && yawRate > steadyYawRate * 3, "The rear should break away.");
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void ComesToRestAndSleeps(int part)
    {
        //Put the tractor down all over the course, so that kerbs, stones and the ramp touch the tires in many different ways.
        var random = new Random(part);
        float worst = 0, longestAwake = 0;
        for (int i = 0; i < 24; ++i)
        {
            using var demo = new SoftTireDemo { Touring = false };
            demo.Initialize(null, new Camera(1, 1, 0.1f, 100));
            var simulation = demo.Simulation;
            var z = i % 6 == 0 ? -23.5f - 2 * random.NextSingle() : -5 - 11 * random.NextSingle();
            var offset = new Vector3(0.3f * (random.NextSingle() - 0.5f), z < -20 ? (-22 - z) * 0.255f + 0.6f : 0.25f, z);
            void Prepare(float sleepThreshold)
            {
                foreach (var handle in demo.TractorBodies)
                {
                    var body = simulation.Bodies[handle];
                    body.Activity.SleepThreshold = sleepThreshold;
                }
                demo.Tractor.SetEngine(simulation, 0, 30);
            }
            foreach (var handle in demo.TractorBodies)
            {
                var body = simulation.Bodies[handle];
                body.Pose.Position += offset;
                body.UpdateBounds();
            }
            //Without sleeping, it must still become quiet on its own.
            Prepare(-1);
            var speed = 0f;
            for (int step = 0; step < 144 * 8; ++step)
            {
                simulation.Timestep(1 / 144f);
                foreach (var handle in demo.TractorBodies)
                {
                    if (step >= 144 * 7)
                        speed = MathF.Max(speed, simulation.Bodies[handle].Velocity.Linear.Length());
                }
            }
            Assert.True(speed < 0.05f, $"Shakes at {speed} m/s, placed at {offset}.");
            worst = MathF.Max(worst, speed);
            Prepare(0.01f);
            var steps = 0;
            while (simulation.Bodies[demo.Tractor.Body].Awake && steps < 144 * 3)
            {
                simulation.Timestep(1 / 144f);
                ++steps;
            }
            Assert.True(steps < 144 * 3, $"Doesn't sleep, placed at {offset}.");
            longestAwake = MathF.Max(longestAwake, steps / 144f);
            for (int step = 0; step < 144; ++step)
            {
                simulation.Timestep(1 / 144f);
                Assert.False(simulation.Bodies[demo.Tractor.Body].Awake, "Nothing should wake it up.");
            }
        }
        output.WriteLine($"fastest motion at rest {worst * 1000} mm/s, asleep after {longestAwake} s");
    }
}
