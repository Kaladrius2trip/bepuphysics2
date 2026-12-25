using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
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
/// Checks soft tires on a rig that carries a quarter of a car: a wheel on a heavy carriage that can't tilt.
/// </summary>
public class TireTests
{
    const float Gravity = 10, Radius = 0.32f, Width = 0.2f, WheelMass = 20, Load = 4000, Deflection = 0.02f;
    static readonly Vector3 X = Vector3.UnitX, Y = Vector3.UnitY, Z = Vector3.UnitZ;

    readonly ITestOutputHelper output;
    public TireTests(ITestOutputHelper output) => this.output = output;

    /// <summary>
    /// Makes everything that the tires touch as soft as sand.
    /// </summary>
    struct SoftGroundCallbacks : INarrowPhaseCallbacks
    {
        public CarCallbacks Car;
        public float RollingResistance;
        public void Initialize(Simulation simulation) => Car.Initialize(simulation);
        public bool AllowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, ref float speculativeMargin) => Car.AllowContactGeneration(workerIndex, a, b, ref speculativeMargin);
        public bool AllowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) => true;
        public bool ConfigureContactManifold<TManifold>(int workerIndex, CollidablePair pair, ref TManifold manifold, out PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
        {
            pairMaterial = default;
            Car.Tires.Value.TryReport(workerIndex, pair, ref manifold, 1, RollingResistance);
            return false;
        }
        public bool ConfigureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ref ConvexContactManifold manifold) => true;
        public void Dispose() => Car.Dispose();
    }

    sealed class Rig : IDisposable
    {
        public readonly BufferPool Pool = new();
        public readonly Simulation Simulation;
        public readonly CollidableProperty<CarBodyProperties> Properties = new();
        public readonly Tires Tires;
        public readonly float Dt;
        public BodyHandle Wheel, Carriage;
        public ConstraintHandle Hinge, Motor;
        readonly List<TirePatchForces> forces = new();
        readonly ThreadDispatcher dispatcher;

        public Rig(float dt = 1 / 60f, int substeps = 8, int iterations = 1, Vector3? gravity = null, int threads = 1, float? surfaceRollingResistance = null)
        {
            Dt = dt;
            var reference = new TiresReference();
            var callbacks = new CarCallbacks { Properties = Properties, Tires = reference };
            var integrator = new DemoPoseIntegratorCallbacks(gravity ?? new Vector3(0, -Gravity, 0), 0, 0);
            var solve = new SolveDescription(iterations, substeps);
            Simulation = surfaceRollingResistance is float resistance ?
                Simulation.Create(Pool, new SoftGroundCallbacks { Car = callbacks, RollingResistance = resistance }, integrator, solve) :
                Simulation.Create(Pool, callbacks, integrator, solve);
            Tires = reference.Value = new Tires(Simulation);
            if (threads > 1)
                dispatcher = new ThreadDispatcher(threads);
        }

        public void Ground() => Static(new Box(400, 2, 400), new Vector3(0, -1, 0));
        public StaticHandle Static<TShape>(TShape shape, RigidPose pose) where TShape : unmanaged, IConvexShape =>
            Simulation.Statics.Add(new StaticDescription(pose.Position, pose.Orientation, Simulation.Shapes.Add(shape)));

        public BodyHandle Dynamic<TShape>(TShape shape, RigidPose pose, float mass, float friction = 1) where TShape : unmanaged, IConvexShape
        {
            var body = Simulation.Bodies.Add(BodyDescription.CreateDynamic(pose, shape.ComputeInertia(mass), new(Simulation.Shapes.Add(shape), 0.5f), 0.01f));
            Properties.Allocate(body) = new CarBodyProperties { Friction = friction, Filter = new SubgroupCollisionFilter(body.Value, 0) };
            return body;
        }

        /// <summary>
        /// Adds a wheel and a carriage without a shape that holds it upright. The axle points along X, and positive spin rolls the wheel toward +Z.
        /// </summary>
        public void AddWheel(Vector3 position, float mass = Load / Gravity, float friction = 1, TireDescription? tire = null)
        {
            var orientation = QuaternionEx.CreateFromAxisAngle(Z, -MathF.PI / 2);
            Wheel = Dynamic(new Cylinder(Radius, Width), new RigidPose(position, orientation), WheelMass, friction);
            Tires.Add(Wheel, tire ?? TireDescription.Create(Radius, Width, Load, Deflection));
            Carriage = Simulation.Bodies.Add(BodyDescription.CreateDynamic(position, new BodyInertia { InverseMass = 1 / (mass - WheelMass) }, default, 0.01f));
            Properties.Allocate(Carriage) = default;
            Simulation.Solver.Add(Carriage, Wheel, new BallSocket { SpringSettings = new SpringSettings(120, 1) });
            Hinge = Simulation.Solver.Add(Carriage, Wheel, new AngularHinge { LocalHingeAxisA = X, LocalHingeAxisB = Y, SpringSettings = new SpringSettings(120, 1) });
            Motor = Simulation.Solver.Add(Wheel, Carriage, new AngularAxisMotor { LocalAxisA = Y, Settings = new MotorSettings(0, 0) });
        }

        /// <summary>
        /// Drags the carriage at a constant velocity. It can still move up and down.
        /// </summary>
        public void Tow(Vector3 velocity)
        {
            var tow = Simulation.Bodies.Add(BodyDescription.CreateKinematic(C.Pose.Position, new BodyVelocity(velocity), default, -1));
            Simulation.Solver.Add(tow, Carriage, new PointOnLineServo { LocalDirection = Y, ServoSettings = ServoSettings.Default, SpringSettings = new SpringSettings(120, 1) });
        }

        public BodyReference W => Simulation.Bodies[Wheel];
        public BodyReference C => Simulation.Bodies[Carriage];
        public Vector3 Axle => QuaternionEx.Transform(Y, W.Pose.Orientation);
        public float Spin => Vector3.Dot(W.Velocity.Angular, Axle);
        public float SubstepDt => Dt / Simulation.Solver.SubstepCount;

        public List<TirePatchForces> Forces()
        {
            forces.Clear();
            Tires.GetForces(Wheel, SubstepDt, forces);
            return forces;
        }
        public Vector3 TotalForce()
        {
            Vector3 sum = default;
            foreach (var force in Forces())
                sum += force.Force;
            return sum;
        }

        public void Step() => Simulation.Timestep(Dt, dispatcher);
        public void Run(float duration, Action afterStep = null)
        {
            var steps = (int)MathF.Round(duration / Dt);
            for (int i = 0; i < steps; ++i)
            {
                Step();
                afterStep?.Invoke();
            }
        }

        public void Dispose()
        {
            Tires.Dispose();
            Simulation.Dispose();
            dispatcher?.Dispose();
            Pool.Clear();
        }
    }

    static float Energy(Rig rig)
    {
        var sum = 0f;
        for (int i = 0; i < rig.Simulation.Bodies.ActiveSet.Count; ++i)
        {
            var body = rig.Simulation.Bodies[rig.Simulation.Bodies.ActiveSet.IndexToHandle[i]];
            var inertia = body.LocalInertia;
            if (inertia.InverseMass == 0)
                continue;
            var mass = 1 / inertia.InverseMass;
            sum += 0.5f * mass * body.Velocity.Linear.LengthSquared() + mass * Gravity * body.Pose.Position.Y;
            if (inertia.InverseInertiaTensor.XX > 0)
            {
                var spin = QuaternionEx.Transform(body.Velocity.Angular, QuaternionEx.Conjugate(body.Pose.Orientation));
                sum += 0.5f * (spin.X * spin.X / inertia.InverseInertiaTensor.XX + spin.Y * spin.Y / inertia.InverseInertiaTensor.YY + spin.Z * spin.Z / inertia.InverseInertiaTensor.ZZ);
            }
        }
        return sum;
    }

    static void InRange(float minimum, float maximum, float actual, string name) =>
        Assert.True(actual >= minimum && actual <= maximum, $"{name}: expected {minimum} to {maximum}, got {actual}");

    static void Roll(Rig rig, float speed, float spinRadius = Radius)
    {
        rig.W.Velocity = new BodyVelocity(new Vector3(0, 0, speed), new Vector3(speed / spinRadius, 0, 0));
        rig.C.Velocity.Linear = rig.W.Velocity.Linear;
    }

    static void KeepAwake(Rig rig) => rig.W.Activity.SleepThreshold = rig.C.Activity.SleepThreshold = -1;

    [Theory]
    [InlineData(1 / 60f, 8, 1)]
    [InlineData(1 / 60f, 4, 1)]
    [InlineData(1 / 60f, 1, 8)]
    [InlineData(1 / 144f, 4, 8)]
    [InlineData(1 / 30f, 8, 1)]
    public void CompressionMatchesTheDescription(float dt, int substeps, int iterations)
    {
        var last = 0f;
        foreach (var load in new[] { 1000f, 2000, 4000, 8000 })
        {
            using var rig = new Rig(dt, substeps, iterations);
            rig.Ground();
            rig.AddWheel(new Vector3(0, Radius, 0), load / Gravity);
            KeepAwake(rig);
            rig.Run(5);
            var deflection = Radius - rig.W.Pose.Position.Y;
            output.WriteLine($"{load} N: {deflection * 1000:0.00} mm");
            var forces = Assert.Single(rig.Forces());
            InRange(load * 0.99f, load * 1.01f, forces.Normal, "normal force");
            if (load == Load)
                InRange(Deflection * 0.95f, Deflection * 1.05f, deflection, "compression at the reference load");
            Assert.True(deflection > last);
            last = deflection;
        }
    }

    [Theory]
    [InlineData(0.5f)]
    [InlineData(10f)]
    [InlineData(60f)]
    public void RollsSmoothly(float speed)
    {
        using var rig = new Rig();
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, -150));
        Roll(rig, speed, Radius - Deflection);
        rig.Run(2);
        float low = float.MaxValue, high = 0, lowLoad = float.MaxValue, highLoad = 0, start = rig.C.Velocity.Linear.Z;
        rig.Run(2, () =>
        {
            var height = rig.W.Pose.Position.Y;
            var load = rig.TotalForce().Y;
            low = MathF.Min(low, height);
            high = MathF.Max(high, height);
            lowLoad = MathF.Min(lowLoad, load);
            highLoad = MathF.Max(highLoad, load);
        });
        InRange(0, 1e-4f, high - low, "height variation");
        InRange(Load * 0.995f, Load * 1.005f, lowLoad, "lowest load");
        InRange(Load * 0.995f, Load * 1.005f, highLoad, "highest load");
        //The wheel's own inertia is rolled along, too.
        InRange(0.1f, 0.14f, (start - rig.C.Velocity.Linear.Z) / 2, "deceleration by rolling resistance");
        InRange(-1e-4f, 1e-4f, rig.W.Pose.Position.X, "sideways drift");
    }

    /// <summary>
    /// Leaves a wheel standing across a slope of 10 degrees for two seconds, where only the sideways grip holds it.
    /// </summary>
    static Vector3 StandOnSlope(Action<Rig> beforeStep = null)
    {
        var (sin, cos) = MathF.SinCos(MathF.PI / 18);
        using var rig = new Rig(gravity: new Vector3(sin, -cos, 0) * Gravity);
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        KeepAwake(rig);
        for (int i = 0; i < 120; ++i)
        {
            beforeStep?.Invoke(rig);
            rig.Step();
        }
        return rig.W.Pose.Position;
    }

    [Fact]
    public void ChangedTiresKeepTheirDeflection()
    {
        var still = StandOnSlope();
        InRange(-0.02f, 0.02f, still.X, "sideways motion");
        //The same tire again changes nothing at all.
        Assert.Equal(still, StandOnSlope(rig => rig.Tires.SetDescription(rig.Wheel, rig.Tires.GetDescription(rig.Wheel))));

        var leaking = StandOnSlope(rig =>
        {
            var tire = rig.Tires.GetDescription(rig.Wheel);
            tire.TreadStiffness *= 0.998f;
            rig.Tires.SetDescription(rig.Wheel, tire);
        });
        output.WriteLine($"still {still}, leaking {leaking}");
        InRange(-0.02f, 0.02f, leaking.X - still.X, "sideways motion because of the leak");
        InRange(-0.02f, -0.002f, leaking.Y - still.Y, "change in height because of the leak");

        //A new tire in every step forgets how far it was bent, and creeps down the slope.
        var replaced = StandOnSlope(rig =>
        {
            var tire = rig.Tires.GetDescription(rig.Wheel);
            rig.Tires.Remove(rig.Wheel);
            rig.Tires.Add(rig.Wheel, tire);
        });
        output.WriteLine($"replaced {replaced}");
        InRange(0.05f, 100, replaced.X - leaking.X, "sideways motion with new tires");
    }

    [Fact]
    public void ChangedTiresKeepTheirCells()
    {
        using var rig = new Rig();
        rig.AddWheel(default);
        var tire = rig.Tires.GetDescription(rig.Wheel);
        Assert.Throws<ArgumentException>(() => rig.Tires.SetDescription(rig.Wheel, tire with { Lanes = tire.Lanes + 1 }));
        //As many cells as before, but in another order.
        Assert.Throws<ArgumentException>(() => rig.Tires.SetDescription(rig.Wheel, tire with { Lanes = tire.Lanes + 2, Rings = tire.Rings - 1 }));
        rig.Tires.SetDescription(rig.Wheel, tire);
    }

    /// <summary>
    /// Speed and distance after a while on soft ground. The slope is height per length, and the ground can have low steps.
    /// </summary>
    static (float Speed, float Distance) RollOnSoftGround(float? resistance, float speed, float duration, float slope = 0, bool isUneven = false)
    {
        var angle = MathF.Atan(slope);
        using var rig = new Rig(gravity: new Vector3(0, -MathF.Cos(angle), MathF.Sin(angle)) * Gravity, surfaceRollingResistance: resistance);
        rig.Ground();
        for (int i = 0; isUneven && i < 30; ++i)
            rig.Static(new Box(4, 1, 0.5f), new Vector3(0, -0.49f, 2 + i));
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        KeepAwake(rig);
        Roll(rig, speed, Radius - Deflection);
        rig.Run(duration);
        return (rig.C.Velocity.Linear.Z, rig.C.Pose.Position.Z);
    }

    [Theory]
    [InlineData(0.1f, false)]
    [InlineData(0.3f, false)]
    [InlineData(0.1f, true)]
    [InlineData(0.3f, true)]
    public void SoftGroundSlowsWheelsDown(float resistance, bool isUneven)
    {
        const float mass = Load / Gravity;
        //The wheel turns like a disk, so half of its mass has to be slowed down in addition. The torque is relative to the full radius, but the wheel stands lower.
        var deceleration = resistance * Load / (mass + WheelMass * 0.5f) * (Radius / (Radius - Deflection));
        var (speed, _) = RollOnSoftGround(resistance, 10, 1, isUneven: isUneven);
        output.WriteLine($"{speed} m/s");
        //Steps cost some speed of their own. The same ride on hard ground shows how much.
        var lost = isUneven ? 10 - RollOnSoftGround(0, 10, 1, isUneven: true).Speed : 0;
        output.WriteLine($"expected {10 - deceleration}, steps cost {lost}");
        InRange(10 - deceleration - lost - 0.05f, 10 - deceleration + 0.05f, speed, "speed after a second");
    }

    [Fact]
    public void SoftGroundHoldsWheelsOnASlope()
    {
        var (speed, distance) = RollOnSoftGround(0.3f, 0, 10, 0.1f);
        InRange(-1e-3f, 1e-3f, speed, "speed on a slope that is flatter than the resistance");
        InRange(-0.02f, 0.02f, distance, "distance on a slope that is flatter than the resistance");
        InRange(1, 10, RollOnSoftGround(0.05f, 0, 10, 0.1f).Speed, "speed on a slope that is steeper than the resistance");
    }

    [Fact]
    public void HardGroundLeavesTheRollingResistanceToTheTire()
    {
        var usual = RollOnSoftGround(null, 10, 2);
        Assert.Equal(usual, RollOnSoftGround(0, 10, 2));
        //Less than what the tire has anyway.
        Assert.Equal(usual, RollOnSoftGround(0.001f, 10, 2));
    }

    /// <summary>
    /// Tows the wheel with a given slip, and returns the friction relative to the load.
    /// </summary>
    static (float Longitudinal, float Lateral, float Aligning, float Normal) MeasureSlip(float speed, float slipRatio, float slipAngle, float load = Load, float friction = 1, TireDescription? tire = null)
    {
        using var rig = new Rig();
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, -100), load / Gravity, friction, tire);
        Roll(rig, speed);
        rig.Tow(new Vector3(0, 0, speed));
        rig.Simulation.Solver.ApplyDescription(rig.Hinge, new AngularHinge
        {
            LocalHingeAxisA = new Vector3(MathF.Cos(slipAngle), 0, -MathF.Sin(slipAngle)),
            LocalHingeAxisB = Y,
            SpringSettings = new SpringSettings(120, 1)
        });
        rig.Run(1);
        var radius = rig.W.Pose.Position.Y;
        rig.Simulation.Solver.ApplyDescription(rig.Motor, new AngularAxisMotor { LocalAxisA = Y, TargetVelocity = speed * MathF.Cos(slipAngle) * (1 - slipRatio) / radius, Settings = new MotorSettings(1e9f, 0) });
        rig.Run(1);
        Vector4 sum = default;
        rig.Run(1, () =>
        {
            foreach (var forces in rig.Forces())
                sum += new Vector4(forces.Longitudinal, forces.Lateral, forces.Aligning, forces.Normal);
        });
        return (sum.X / sum.W, sum.Y / sum.W, sum.Z / sum.W, sum.W * rig.Dt);
    }

    [Theory]
    [InlineData(2f)]
    [InlineData(15f)]
    [InlineData(40f)]
    public void SlipCurvesHaveTheUsualShape(float speed)
    {
        float Brake(float slip) => MathF.Abs(MeasureSlip(speed, slip, 0).Longitudinal);
        float Side(float slip) => MathF.Abs(MeasureSlip(speed, 0, MathF.Atan(slip)).Lateral);
        foreach (var slip in new[] { 0, 0.01f, 0.02f, 0.05f, 0.1f, 0.15f, 0.25f, 0.5f, 1 })
            output.WriteLine($"slip {slip:0.00}: longitudinal {Brake(slip):0.000}, lateral {Side(slip):0.000}");
        InRange(0, 0.02f, Brake(0), "longitudinal at zero slip");
        InRange(0, 0.002f, Side(0), "lateral at zero slip");
        InRange(0.2f, 0.25f, Brake(0.01f), "longitudinal at 1%");
        InRange(0.14f, 0.18f, Side(0.01f), "lateral at 1%");
        InRange(1, 1.06f, Brake(0.13f), "longitudinal peak");
        InRange(0.94f, 1.01f, Side(0.15f), "lateral peak");
        Assert.True(Brake(1) < Brake(0.13f) - 0.05f && Side(1) < Side(0.15f) - 0.05f, "A sliding tire should have less grip than a rolling one.");
    }

    [Fact]
    public void BrakingAndCorneringShareGrip()
    {
        var side = MathF.Abs(MeasureSlip(15, 0, 0.1f).Lateral);
        var both = MeasureSlip(15, 0.15f, 0.1f);
        output.WriteLine($"side {side}, combined {both}");
        Assert.True(MathF.Abs(both.Lateral) < side * 0.8f);
        InRange(0.8f, 1.06f, new Vector2(both.Longitudinal / 1.05f, both.Lateral).Length(), "combined grip");
        //A locked wheel slides straight ahead, wherever it is steered.
        var locked = MeasureSlip(15, 1, 0.3f);
        var force = Vector2.Normalize(new Vector2(locked.Longitudinal, locked.Lateral));
        InRange(MathF.Cos(0.3f) - 0.03f, MathF.Cos(0.3f) + 0.03f, MathF.Abs(force.X), "direction of a locked wheel's friction");
    }

    [Fact]
    public void GripGrowsLessThanLoad()
    {
        float light = MathF.Abs(MeasureSlip(15, 0, 0.15f, Load / 2).Lateral), heavy = MathF.Abs(MeasureSlip(15, 0, 0.15f, Load * 2).Lateral);
        output.WriteLine($"{light} {heavy}");
        InRange(0.77f, 0.87f, heavy / light, "relative loss of grip");
        var ice = MathF.Abs(MeasureSlip(15, 0, 0.15f, Load, 0.1f).Lateral);
        InRange(0.07f, 0.105f, ice, "grip on ice");
    }

    [Fact]
    public void SideForceBuildsUpOverTheRelaxationLength()
    {
        foreach (var speed in new[] { 2f, 10, 30 })
        {
            using var rig = new Rig(1 / 240f);
            rig.Ground();
            rig.AddWheel(new Vector3(0, Radius - Deflection, -100));
            Roll(rig, speed, Radius - Deflection);
            rig.Run(1);
            //Dragging it sideways changes the slip at once, without turning the wheel.
            rig.C.Velocity.Linear.X = rig.W.Velocity.Linear.X = speed * 0.02f;
            rig.Tow(new Vector3(speed * 0.02f, 0, rig.C.Velocity.Linear.Z));
            var start = rig.W.Pose.Position.Z;
            var distance = 0f;
            var steady = 0.31f * Load;
            rig.Run(4 * Radius / speed, () =>
            {
                if (distance == 0 && MathF.Abs(rig.TotalForce().X) > steady * 0.632f)
                    distance = rig.W.Pose.Position.Z - start;
            });
            output.WriteLine($"{speed} m/s: {distance} m");
            InRange(Radius * 0.6f, Radius * 1.4f, distance, "relaxation length");
        }
    }

    [Fact]
    public void AligningTorquePeaksBeforeGripDoes()
    {
        //The torque of the side force's lever arm is not part of the reported forces. Measure it at a wheel that is free to steer.
        float SteerRate(float angle)
        {
            using var rig = new Rig(1 / 240f, gravity: default(Vector3));
            rig.Ground();
            rig.AddWheel(new Vector3(0, Radius - Deflection, -100));
            rig.Simulation.Solver.Remove(rig.Hinge);
            Roll(rig, 15, Radius - Deflection);
            rig.Tow(new Vector3(0, 0, 15));
            var steer = QuaternionEx.CreateFromAxisAngle(Y, angle);
            var orientation = QuaternionEx.CreateFromAxisAngle(Z, -MathF.PI / 2);
            //Hold the pose until the side force has built up.
            rig.Run(0.2f, () =>
            {
                rig.W.Pose.Orientation = QuaternionEx.Concatenate(orientation, steer);
                rig.W.Pose.Position.Y = Radius - Deflection;
                rig.W.Velocity.Linear.Y = 0;
                rig.W.Velocity.Angular = QuaternionEx.Transform(new Vector3(15 * MathF.Cos(angle) / (Radius - Deflection), 0, 0), steer);
            });
            rig.Step();
            return rig.W.Velocity.Angular.Y - Vector3.Dot(QuaternionEx.Transform(new Vector3(15 * MathF.Cos(angle) / (Radius - Deflection), 0, 0), steer), Y);
        }
        float small = SteerRate(0.03f), large = SteerRate(0.25f), none = SteerRate(0), opposite = SteerRate(-0.03f);
        output.WriteLine($"{none} {small} {opposite} {large}");
        Assert.True(small < -0.01f, "The torque should turn the wheel back toward its direction of travel.");
        InRange(-small * 0.95f, -small * 1.05f, opposite, "opposite angle");
        Assert.True(MathF.Abs(large) < MathF.Abs(small) * 0.5f, "The torque should fade when the tire slides.");
    }

    [Theory]
    [InlineData(true, 8, 1)]
    [InlineData(false, 8, 1)]
    [InlineData(true, 4, 8)]
    [InlineData(false, 4, 8)]
    public void HoldsStillOnASlope(bool sideways, int substeps, int iterations)
    {
        //23 degrees.
        using var rig = new Rig(substeps: substeps, iterations: iterations, gravity: new Vector3(0, -MathF.Cos(0.4f), 0) * Gravity + (sideways ? X : Z) * (Gravity * MathF.Sin(0.4f)));
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        KeepAwake(rig);
        rig.Simulation.Solver.ApplyDescription(rig.Motor, new AngularAxisMotor { LocalAxisA = Y, Settings = new MotorSettings(1e6f, 0) });
        rig.Run(2);
        var position = rig.W.Pose.Position;
        rig.Run(60);
        var drift = (rig.W.Pose.Position - position).Length();
        output.WriteLine($"{drift * 1000} mm");
        InRange(0, 1e-3f, drift, "creep within a minute");
    }

    [Theory]
    [InlineData(0.03f)]
    [InlineData(0.08f)]
    [InlineData(0.15f)]
    public void KerbDoesNotReachTheAxleOrAddEnergy(float height)
    {
        foreach (var (dt, substeps, iterations) in new[] { (1 / 60f, 8, 1), (1 / 60f, 4, 1), (1 / 60f, 1, 8), (1 / 144f, 4, 8), (1 / 30f, 8, 1) })
        {
            foreach (var speed in new[] { 1f, 3, 10, 25, 50 })
            {
                using var rig = new Rig(dt, substeps, iterations);
                rig.Ground();
                rig.Static(new Box(4, 1, 100), new Vector3(0, height - 0.5f, 51));
                rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
                Roll(rig, speed);
                float initial = Energy(rig), highest = 0, distance = float.MaxValue;
                rig.Run(2, () =>
                {
                    highest = MathF.Max(highest, Energy(rig));
                    var position = rig.W.Pose.Position;
                    distance = MathF.Min(distance, new Vector2(MathF.Max(0, 1 - position.Z), MathF.Max(0, position.Y - height)).Length());
                });
                output.WriteLine($"dt {dt:0.0000}, {substeps}/{iterations}, {speed} m/s: closest {distance:0.000} m, energy {initial:0} J, highest {highest:0} J, end {rig.W.Pose.Position}");
                InRange(0, initial * 1.01f, highest, $"energy at {speed} m/s");
                InRange(Radius * 0.4f, Radius, distance, $"distance from the axle at {speed} m/s");
            }
        }
    }

    /// <summary>
    /// A round tire looks the same after any turn about its axle. Without friction, a spinning wheel must therefore move just like one that doesn't spin, even if only its front or rear touches something.
    /// </summary>
    [Theory]
    [InlineData(10f, 0.05f)]
    [InlineData(30f, 0.05f)]
    [InlineData(30f, -0.05f)]
    [InlineData(30f, 0.01f)]
    public void SpinDoesNotLiftTheTireAtAnEdge(float speed, float steerAngle)
    {
        const float iceHeight = 0.015f;
        var tire = TireDescription.Create(Radius, Width, Load, Radius * 0.09f) with { RollingResistance = 0 };
        (float Height, float Force, float Spin) RollAlongIce(float x, float spin)
        {
            using var rig = new Rig(iterations: 2);
            rig.Ground();
            rig.Static(new Box(2, 0.02f, 400), new Vector3(1, iceHeight - 0.01f, 0));
            rig.AddWheel(new Vector3(x, Radius * 0.91f, -100), friction: 0, tire: tire);
            Roll(rig, speed);
            rig.W.Pose.Orientation = QuaternionEx.Concatenate(rig.W.Pose.Orientation, QuaternionEx.CreateFromAxisAngle(Y, steerAngle));
            rig.W.Velocity.Angular = rig.Axle * spin;
            rig.Simulation.Solver.ApplyDescription(rig.Hinge, new AngularHinge
            {
                LocalHingeAxisA = rig.Axle,
                LocalHingeAxisB = Y,
                SpringSettings = new SpringSettings(120, 1)
            });
            rig.Tow(new Vector3(0, 0, speed));
            float height = 0, force = 0;
            rig.Run(1, () =>
            {
                height = MathF.Max(height, rig.W.Pose.Position.Y);
                force = MathF.Max(force, rig.TotalForce().Y);
            });
            return (height, force, rig.Spin);
        }
        var spin = speed / Radius;
        var highestStill = Vector2.Zero;
        var highestSpinning = Vector2.Zero;
        //The edge of the ice moves from the shoulder of the tire to the middle of its tread.
        for (int i = 0; i <= 12; ++i)
        {
            var x = -0.12f + i * 0.01f;
            var still = RollAlongIce(x, 0);
            var spinning = RollAlongIce(x, spin);
            output.WriteLine($"{x:0.00} m: still {still}, spinning {spinning}");
            highestStill = Vector2.Max(highestStill, new Vector2(still.Height, still.Force));
            highestSpinning = Vector2.Max(highestSpinning, new Vector2(spinning.Height, spinning.Force));
            InRange(spin * 0.999f, spin * 1.001f, spinning.Spin, $"spin at {x} m");
        }
        //Climbing the edge is sensitive to tiny differences, so only compare the whole ranges.
        InRange(0, highestStill.X + 0.005f, highestSpinning.X, "highest point of the axle");
        InRange(0, highestStill.Y * 1.25f, highestSpinning.Y, "highest force");
    }

    /// <summary>
    /// A small step must cost a rolling wheel only a little speed, no matter how far it moves in one timestep.
    /// </summary>
    [Theory]
    [InlineData(0.01f, 10f, 0.97f)]
    [InlineData(0.01f, 20f, 0.97f)]
    [InlineData(0.03f, 3f, 0.85f)]
    [InlineData(0.03f, 10f, 0.95f)]
    [InlineData(0.03f, 20f, 0.95f)]
    [InlineData(0.06f, 10f, 0.92f)]
    public void SmallStepsDontStopTheWheel(float height, float speed, float lowestShare)
    {
        foreach (var (dt, substeps, iterations) in new[] { (1 / 60f, 8, 1), (1 / 144f, 4, 8), (1 / 1000f, 4, 8) })
        {
            float kept = 0, highest = 0;
            const int count = 10;
            for (int i = 0; i < count; ++i)
            {
                using var rig = new Rig(dt, substeps, iterations);
                rig.Ground();
                rig.Static(new Box(4, 1, 100), new Vector3(0, height - 0.5f, 50.5f));
                rig.AddWheel(new Vector3(0, Radius - Deflection, i * -0.0131f));
                Roll(rig, speed, Radius - Deflection);
                rig.Run(1, () => highest = MathF.Max(highest, rig.W.Pose.Position.Y));
                kept += rig.C.Velocity.Linear.Z / (speed * count);
            }
            output.WriteLine($"dt {dt:0.0000}: {kept * 100:0.0}% of the speed left, axle up to {highest:0.000} m");
            InRange(lowestShare, 1, kept, "share of the speed that is left");
            InRange(0, Radius + 3 * height + 0.01f, highest, "highest point of the axle");
        }
    }

    /// <summary>
    /// A wheel that stands still or turns backward slides onto a small step. It must not be thrown up.
    /// </summary>
    [Theory]
    [InlineData(0)]
    [InlineData(-1)]
    [InlineData(0.5f)]
    [InlineData(3)]
    public void StepsDontThrowTheWheelUpWhateverItsSpin(float shareOfRolling)
    {
        foreach (var friction in new[] { 0, 1f })
        {
            foreach (var height in new[] { 0.01f, 0.03f, 0.06f })
            {
                foreach (var speed in new[] { 10f, 20, 30 })
                {
                    float highest = 0;
                    for (int i = 0; i < 5; ++i)
                    {
                        using var rig = new Rig();
                        rig.Ground();
                        rig.Static(new Box(4, 1, 100), new Vector3(0, height - 0.5f, 51));
                        rig.AddWheel(new Vector3(0, Radius - Deflection, i * -0.0262f), friction: friction);
                        Roll(rig, speed, Radius - Deflection);
                        rig.W.Velocity.Angular *= shareOfRolling;
                        rig.Simulation.Solver.ApplyDescription(rig.Motor, new AngularAxisMotor { LocalAxisA = Y, TargetVelocity = rig.Spin, Settings = new MotorSettings(1e9f, 0) });
                        rig.Run(1, () => highest = MathF.Max(highest, rig.W.Pose.Position.Y));
                    }
                    InRange(0, Radius + 3 * height + 0.05f, highest, $"highest point of the axle at {speed} m/s on {height} m with friction {friction}");
                }
            }
        }
    }

    /// <summary>
    /// A wheel with an ordinary suspension crosses a kerb. How far it is thrown must not depend on how often the solver runs: at 30 m/s it covers half a meter per timestep, and must not hit the kerb with its rim just because of that.
    /// </summary>
    [Theory]
    [InlineData(0.03f, MathF.PI / 2, 30)]
    [InlineData(0.06f, MathF.PI / 2, 15)]
    [InlineData(0.06f, MathF.PI / 2, 30)]
    [InlineData(0.1f, 0.8f, 15)]
    [InlineData(0.1f, MathF.PI / 2, 30)]
    [InlineData(0.15f, 0.8f, 30)]
    [InlineData(0.15f, MathF.PI / 2, 15)]
    [InlineData(0.2f, MathF.PI / 2, 30)]
    public void KerbsLiftASuspendedWheelTheSameAtAnyTimestep(float height, float angle, float speed)
    {
        float GetHighest(float dt, int substeps, int iterations)
        {
            using var rig = new Rig(dt, substeps, iterations);
            rig.Ground();
            var orientation = QuaternionEx.CreateFromAxisAngle(Y, -angle);
            rig.Static(new Box(4, height * 2, 200), new RigidPose(QuaternionEx.Transform(X, orientation) * 2.35f, orientation));
            var start = new Vector3(-0.3f * angle, Radius - Deflection, 0);
            rig.Wheel = rig.Dynamic(new Cylinder(Radius, Width), new RigidPose(start, QuaternionEx.CreateFromAxisAngle(Z, -MathF.PI / 2)), WheelMass, 0);
            rig.Tires.Add(rig.Wheel, TireDescription.Create(Radius, Width, Load, Deflection));
            var bodyMass = Load / Gravity - WheelMass;
            rig.Carriage = rig.Simulation.Bodies.Add(BodyDescription.CreateDynamic(start + new Vector3(0, 0.5f, 0), new BodyInertia { InverseMass = 1 / bodyMass }, default, -1));
            rig.Properties.Allocate(rig.Carriage) = default;
            var solver = rig.Simulation.Solver;
            var suspension = new SpringSettings(5, 0.7f);
            var reducedMass = bodyMass * WheelMass / (bodyMass + WheelMass);
            var sag = bodyMass * Gravity / (reducedMass * suspension.AngularFrequency * suspension.AngularFrequency);
            solver.Add(rig.Carriage, rig.Wheel, new PointOnLineServo { LocalDirection = Y, ServoSettings = ServoSettings.Default, SpringSettings = new SpringSettings(60, 1) });
            solver.Add(rig.Carriage, rig.Wheel, new LinearAxisServo { LocalPlaneNormal = -Y, TargetOffset = 0.5f + sag, ServoSettings = ServoSettings.Default, SpringSettings = suspension });
            solver.Add(rig.Carriage, rig.Wheel, new AngularHinge { LocalHingeAxisA = X, LocalHingeAxisB = Y, SpringSettings = new SpringSettings(120, 1) });
            Roll(rig, speed, Radius - Deflection);
            float highest = 0;
            rig.Run(1, () => highest = MathF.Max(highest, rig.W.Pose.Position.Y));
            return highest;
        }
        var expected = GetHighest(1 / 1920f, 1, 8);
        foreach (var (substeps, iterations) in new[] { (4, 1), (8, 1), (8, 4) })
        {
            var highest = GetHighest(1 / 60f, substeps, iterations);
            output.WriteLine($"{substeps} substeps, {iterations} iterations: {highest:0.000} m, {expected:0.000} m with tiny timesteps");
            InRange(expected - 0.1f, expected + 0.1f, highest, $"highest point of the axle with {substeps} substeps and {iterations} iterations");
        }
    }

    /// <summary>
    /// A frictionless kerb that the wheel meets at an angle must not speed it up.
    /// </summary>
    [Fact]
    public void ScrapingAlongAKerbAddsNoEnergy()
    {
        foreach (var height in new[] { 0.1f, 0.15f, 0.25f })
        {
            foreach (var angle in new[] { 0.1f, 0.3f })
            {
                foreach (var speed in new[] { 5f, 15 })
                {
                    using var rig = new Rig();
                    rig.Ground();
                    var orientation = QuaternionEx.CreateFromAxisAngle(Y, -angle);
                    rig.Static(new Box(4, height * 2, 200), new RigidPose(QuaternionEx.Transform(X, orientation) * 2.35f, orientation));
                    rig.AddWheel(new Vector3(0, Radius - Deflection, 0), friction: 0);
                    KeepAwake(rig);
                    Roll(rig, speed, Radius - Deflection);
                    float start = Energy(rig), highest = 0;
                    rig.Run(2, () => highest = MathF.Max(highest, Energy(rig)));
                    InRange(0, start * 1.001f, highest, $"energy at {speed} m/s, {angle} rad, {height} m");
                }
            }
        }
    }

    /// <summary>
    /// A wheel that meets a kerb at an angle climbs it and rolls on.
    /// </summary>
    [Theory]
    [InlineData(0.06f, 0.5f, 14f, 0.85f)]
    [InlineData(0.1f, 0.5f, 8f, 0.75f)]
    [InlineData(0.12f, 0.5f, 8f, 0.7f)]
    [InlineData(0.15f, 0.4f, 8f, 0.55f)]
    public void KerbsAtAnAngleDontStopTheWheel(float height, float angle, float speed, float lowestShare)
    {
        foreach (var (dt, substeps) in new[] { (1 / 60f, 8), (1 / 240f, 4), (1 / 1000f, 4) })
        {
            float kept = 0;
            const int count = 6;
            for (int i = 0; i < count; ++i)
            {
                using var rig = new Rig(dt, substeps);
                rig.Ground();
                var orientation = QuaternionEx.CreateFromAxisAngle(Y, -angle);
                rig.Static(new Box(4, height * 2, 200), new RigidPose(QuaternionEx.Transform(X, orientation) * 2.35f, orientation));
                rig.AddWheel(new Vector3(-0.3f * angle, Radius - Deflection, i * -0.0217f));
                Roll(rig, speed, Radius - Deflection);
                rig.Run(2);
                kept += rig.C.Velocity.Linear.Z / (speed * count);
            }
            output.WriteLine($"dt {dt:0.0000}: {kept * 100:0}% of the speed left");
            InRange(lowestShare, 1, kept, $"share of the speed that is left, dt {dt}");
        }
    }

    /// <summary>
    /// A wheel in a round hollow, which touches much of its tread, comes to rest.
    /// </summary>
    [Theory]
    [InlineData(0.33f, 1.5f)]
    [InlineData(0.35f, 1.5f)]
    [InlineData(0.35f, 0.7f)]
    [InlineData(0.4f, 1.5f)]
    public void WheelComesToRestInARoundHollow(float radius, float halfAngle)
    {
        foreach (var friction in new[] { 0.5f, 1 })
        {
            using var rig = new Rig();
            const int count = 64;
            var mesh = DemoMeshHelper.CreateDeformedPlane(2, count + 1, (int i, int j) =>
            {
                var angle = halfAngle * (2f * j / count - 1);
                return new Vector3(i * 2 - 1, -radius * MathF.Cos(angle), radius * MathF.Sin(angle));
            }, Vector3.One, rig.Pool);
            rig.Simulation.Statics.Add(new StaticDescription(Vector3.Zero, rig.Simulation.Shapes.Add(mesh)));
            rig.AddWheel(new Vector3(0, Radius - radius, 0.01f), friction: friction);
            KeepAwake(rig);
            rig.Run(4.5f);
            var fastest = 0f;
            rig.Run(1.5f, () => fastest = MathF.Max(fastest, rig.W.Velocity.Linear.Length()));
            output.WriteLine($"friction {friction}: {fastest:0.000} m/s");
            InRange(0, 0.05f, fastest, $"speed of the wheel with friction {friction}");
        }
    }

    /// <summary>
    /// A smooth straight kerb can only push at right angles to itself, however the wheel is turned.
    /// </summary>
    [Theory]
    [InlineData(0.1f, 0.5f, 0f, 0f, 1.5f)]
    [InlineData(0.06f, 1.1f, 0f, 0f, 1.5f)]
    [InlineData(0.1f, 0f, 0.5f, 0f, 20f)]
    [InlineData(0.06f, 0f, 1f, 0f, 10f)]
    [InlineData(0.06f, 0.3f, 0.2f, 0.2f, 10f)]
    [InlineData(0.15f, 0.8f, 0f, 0f, 8f)]
    public void SmoothKerbsDontPushAlongThemselves(float height, float angle, float steerAngle, float camber, float speed)
    {
        foreach (var (dt, substeps) in new[] { (1 / 60f, 8), (1 / 1000f, 4) })
        {
            var largest = 0f;
            for (int i = 0; i < 4; ++i)
            {
                using var rig = new Rig(dt, substeps);
                rig.Ground();
                var kerb = QuaternionEx.CreateFromAxisAngle(Y, angle);
                rig.Static(new Box(200, height * 2, 4), new RigidPose(QuaternionEx.Transform(Z, kerb) * 2.5f, kerb));
                rig.AddWheel(new Vector3(0, Radius - Deflection, i * -0.0217f), friction: 0);
                Roll(rig, speed, Radius - Deflection);
                var turn = QuaternionEx.Concatenate(QuaternionEx.CreateFromAxisAngle(Z, camber), QuaternionEx.CreateFromAxisAngle(Y, steerAngle));
                rig.W.Pose.Orientation = QuaternionEx.Concatenate(rig.W.Pose.Orientation, turn);
                rig.W.Velocity.Angular = rig.Axle * speed / Radius;
                rig.Simulation.Solver.ApplyDescription(rig.Hinge, new AngularHinge { LocalHingeAxisA = rig.Axle, LocalHingeAxisB = Y, SpringSettings = new SpringSettings(120, 1) });
                var along = QuaternionEx.Transform(X, kerb);
                var start = Vector3.Dot(rig.C.Velocity.Linear, along);
                rig.Run(1, () => largest = MathF.Max(largest, MathF.Abs(Vector3.Dot(rig.C.Velocity.Linear, along) - start)));
            }
            output.WriteLine($"dt {dt:0.0000}: speed along the kerb changes by {largest:0.000} m/s");
            InRange(0, 0.01f * speed, largest, $"change of the speed along the kerb, dt {dt}");
        }
    }

    /// <summary>
    /// A wheel at rest whose axle is past a ledge must fall off it.
    /// </summary>
    [Theory]
    [InlineData(0.02f)]
    [InlineData(0.04f)]
    [InlineData(0.06f)]
    public void WheelFallsOffALedge(float offset)
    {
        foreach (var friction in new[] { 0, 1f })
        {
            foreach (var (dt, substeps) in new[] { (1 / 60f, 8), (1 / 1000f, 4) })
            {
                using var rig = new Rig(dt, substeps);
                rig.Static(new Box(4, 1, 10), new Vector3(0, -0.5f, -5));
                rig.AddWheel(new Vector3(0, Radius - Deflection, offset), friction: friction);
                KeepAwake(rig);
                rig.Run(4);
                InRange(float.MinValue, -Radius, rig.W.Pose.Position.Y, $"height with friction {friction}, dt {dt}");
            }
        }
    }

    /// <summary>
    /// A driven wheel that slowly climbs a loose board must not tip it up.
    /// </summary>
    [Theory]
    [InlineData(50f, 0.1f, 0.6f, 0.3f)]
    [InlineData(20f, 0.05f, 0.6f, 1f)]
    [InlineData(25f, 0.05f, 1f, 0.3f)]
    [InlineData(10f, 0.03f, 1f, 0.3f)]
    public void LooseBoardStaysDownWhenAWheelSlowlyClimbsIt(float mass, float thickness, float length, float speed)
    {
        for (int i = 0; i < 6; ++i)
        {
            using var rig = new Rig();
            rig.Ground();
            rig.AddWheel(new Vector3(0, Radius - Deflection, i * -0.0087f));
            var board = rig.Dynamic(new Box(0.6f, thickness, length), new Vector3(0, thickness * 0.5f, 0.35f + length * 0.5f), mass);
            Roll(rig, speed, Radius - Deflection);
            rig.Simulation.Solver.ApplyDescription(rig.Motor, new AngularAxisMotor { LocalAxisA = Y, TargetVelocity = speed / Radius, Settings = new MotorSettings(2000, 1e-4f) });
            var up = 1f;
            rig.Run((0.35f + length * 0.4f) / speed, () => up = MathF.Min(up, QuaternionEx.Transform(Y, rig.Simulation.Bodies[board].Pose.Orientation).Y));
            InRange(0, 0.1f, MathF.Acos(MathF.Min(1, up)), "tilt of the board");
        }
    }

    /// <summary>
    /// A wheel that falls into a gap narrower than itself gets caught by both edges, about where it is with very short timesteps. The widest gap squeezes the rubber as far as the rim, and friction holds the wheel there.
    /// </summary>
    [Theory]
    [InlineData(0.52f, 0.6f, 0.07f)]
    [InlineData(0.52f, 3f, -0.05f)]
    [InlineData(0.46f, 4f, 0.04f)]
    [InlineData(0.4f, 6f, 0.1f)]
    [InlineData(0.3f, 10f, 0.2f)]
    public void WheelDoesNotFallIntoANarrowGap(float gap, float speed, float lowest)
    {
        foreach (var (dt, substeps) in new[] { (1 / 60f, 8), (1 / 1000f, 4) })
        {
            using var rig = new Rig(dt, substeps);
            foreach (var side in new[] { -1, 1 })
                rig.Static(new Box(4, 1, 10), new Vector3(0, -0.5f, side * (5 + gap * 0.5f)));
            rig.AddWheel(new Vector3(0, Radius + 0.02f, 0));
            KeepAwake(rig);
            rig.W.Velocity.Linear = rig.C.Velocity.Linear = new Vector3(0, -speed, 0);
            rig.Run(1.5f);
            output.WriteLine($"dt {dt:0.0000}: axle at {rig.W.Pose.Position.Y:0.000} m");
            InRange(lowest, Radius, rig.W.Pose.Position.Y, $"height of the axle, dt {dt}");
        }
    }

    /// <summary>
    /// Rolling over a frictionless step must not add energy, whatever the timestep.
    /// </summary>
    [Theory]
    [InlineData(0.04f, 3f)]
    [InlineData(0.06f, 5f)]
    [InlineData(0.1f, 10f)]
    public void ClimbingAStepAddsNoEnergy(float height, float speed)
    {
        foreach (var (dt, substeps) in new[] { (1 / 60f, 8), (1 / 1000f, 4) })
        {
            float gain = 0, start = 0;
            const int count = 8;
            for (int i = 0; i < count; ++i)
            {
                using var rig = new Rig(dt, substeps);
                rig.Ground();
                rig.Static(new Box(4, 1, 100), new Vector3(0, height - 0.5f, 50.5f));
                rig.AddWheel(new Vector3(0, Radius - Deflection, i * -0.0131f), friction: 0);
                KeepAwake(rig);
                Roll(rig, speed, Radius - Deflection);
                start = Energy(rig);
                rig.Run(1);
                gain += (Energy(rig) - start) / count;
            }
            output.WriteLine($"dt {dt:0.0000}: {gain:0} of {start:0} J");
            //The tire stores up to 40 J under its load.
            InRange(float.MinValue, 40 + 0.002f * start, gain, $"energy gain, dt {dt}");
        }
    }

    /// <summary>
    /// Neither a loose box nor the wheel may fly up when the wheel reaches the edge of the box. At 20 m/s, a few boxes tip over, and light ones do so under a rigid wheel, too.
    /// </summary>
    [Theory]
    [InlineData(200f, 10f)]
    [InlineData(200f, 20f)]
    [InlineData(50f, 10f)]
    public void LooseBoxStaysDownWhenAWheelRollsOverIt(float mass, float speed)
    {
        int tipped = 0;
        float highest = 0;
        const int count = 40;
        for (int i = 0; i < count; ++i)
        {
            using var rig = new Rig();
            rig.Ground();
            rig.AddWheel(new Vector3(0, Radius - Deflection, i * -0.0083f));
            var box = rig.Dynamic(new Box(0.6f, 0.1f, 0.2f), new Vector3(0, 0.05f, 0.6f), mass);
            Roll(rig, speed, Radius - Deflection);
            float height = 0, lowestUp = 1;
            rig.Run(1.5f, () =>
            {
                lowestUp = MathF.Min(lowestUp, QuaternionEx.Transform(Y, rig.Simulation.Bodies[box].Pose.Orientation).Y);
                height = MathF.Max(height, rig.W.Pose.Position.Y);
            });
            highest += height / count;
            if (!(lowestUp > 0.7f))
                ++tipped;
        }
        output.WriteLine($"{tipped} of {count} boxes tipped over, axle up to {highest:0.00} m");
        InRange(0, speed > 15 ? count * 0.2f : 0, tipped, "boxes that tipped over");
        //At 20 m/s, a rigid wheel rises to more than 1 m.
        InRange(0, (speed > 15 ? 2.5f : 2) * Radius, highest, "highest point of the axle");
    }

    [Theory]
    [InlineData(0.05f)]
    [InlineData(0.1f)]
    [InlineData(2f)]
    public void SidewallTakesSideHits(float height)
    {
        foreach (var speed in new[] { 4f, 10 })
        {
            using var rig = new Rig();
            rig.Ground();
            rig.Static(new Box(4, 4, 60), new Vector3(2.15f, height - 2, 0));
            rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
            rig.C.Velocity.Linear = rig.W.Velocity.Linear = new Vector3(speed, 0, 0);
            float initial = Energy(rig), highest = 0, intrusion = 0;
            rig.Run(3, () =>
            {
                highest = MathF.Max(highest, Energy(rig));
                intrusion = MathF.Max(intrusion, rig.W.Pose.Position.X + Width / 2 - 0.15f);
            });
            output.WriteLine($"{speed} m/s: intrusion {intrusion * 1000:0} mm, end {rig.W.Pose.Position}");
            InRange(0, initial * 1.01f, highest, "energy");
            if (height > 1)
                InRange(0.002f, Width / 2, intrusion, "compression of the sidewall");
            InRange(-20, 20, rig.W.Pose.Position.X, "end");
        }
    }

    [Fact]
    public void SmallThingsDontSlipBetweenTheCells()
    {
        foreach (var size in new[] { 0.01f, 0.02f, 0.05f })
        {
            for (int i = 0; i < 9; ++i)
            {
                //The wheel falls onto a pin and can't slide off.
                using var rig = new Rig();
                rig.Static(new Box(size, 0.4f, size), new Vector3(i % 3 * 0.023f, 0, i / 3 * 0.004f));
                rig.AddWheel(new Vector3(0, Radius + 0.4f, 0));
                rig.Tow(default);
                rig.Simulation.Solver.ApplyDescription(rig.Motor, new AngularAxisMotor { LocalAxisA = Y, Settings = new MotorSettings(1e6f, 0) });
                var closest = float.MaxValue;
                rig.Run(4, () => closest = MathF.Min(closest, rig.W.Pose.Position.Y - 0.2f));
                output.WriteLine($"pin {size} at {i}: closest {closest:0.000}, end {rig.W.Pose.Position.Y - 0.2f:0.000}");
                InRange(Radius * 0.4f, Radius, closest, $"distance of pin {size} at {i} from the axle");
                InRange(0, Radius + 0.21f, rig.W.Pose.Position.Y - 0.2f, "height after bouncing");
            }
        }
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(3f)]
    [InlineData(8f)]
    public void BeamFromAboveMakesASecondPatch(float speed)
    {
        using var rig = new Rig();
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        var beam = rig.Dynamic(new Box(2, 0.1f, 0.1f), new Vector3(0, 2 * Radius + 0.07f, 0), 200);
        rig.Simulation.Bodies[beam].Velocity.Linear = new Vector3(0, -speed, 0);
        var closest = float.MaxValue;
        var opposite = false;
        rig.Run(0.4f, () =>
        {
            closest = MathF.Min(closest, rig.Simulation.Bodies[beam].Pose.Position.Y - 0.05f - rig.W.Pose.Position.Y);
            var forces = rig.Forces();
            opposite |= forces.Count == 2 && Vector3.Dot(forces[0].NormalDirection, forces[1].NormalDirection) < -0.99f && forces[0].Normal > 100 && forces[1].Normal > 100;
        });
        output.WriteLine($"closest {closest}");
        Assert.True(opposite, "The road and the beam should push in opposite directions.");
        InRange(Radius * 0.55f, Radius, closest, "distance from the axle");
    }

    [Fact]
    public void ConservesMomentum()
    {
        //Equal inertia about all axes makes angular momentum independent of how the bodies are oriented while they fly.
        //Contacts keep their offsets for a whole timestep, so the timestep must be short for a precise comparison.
        using var rig = new Rig(1 / 1000f, gravity: default(Vector3));
        rig.AddWheel(default);
        rig.Simulation.Bodies.Remove(rig.Carriage);
        var box = rig.Dynamic(new Box(0.5f, 0.4f, 0.6f), new Vector3(0.12f, -0.1f, 1.2f), 50);
        rig.W.LocalInertia = new BodyInertia { InverseMass = 1 / WheelMass, InverseInertiaTensor = new Symmetric3x3 { XX = 1, YY = 1, ZZ = 1 } };
        rig.Simulation.Bodies[box].LocalInertia = new BodyInertia { InverseMass = 1 / 50f, InverseInertiaTensor = new Symmetric3x3 { XX = 0.5f, YY = 0.5f, ZZ = 0.5f } };
        rig.W.Velocity.Angular = new Vector3(30, 1, 2);
        rig.Simulation.Bodies[box].Velocity = new BodyVelocity(new Vector3(-0.3f, 0, -5), new Vector3(1, 2, 0.5f));
        (Vector3 Linear, Vector3 Angular) Momentum()
        {
            BodyReference wheel = rig.W, other = rig.Simulation.Bodies[box];
            return (wheel.Velocity.Linear * WheelMass + other.Velocity.Linear * 50,
                wheel.Velocity.Angular + other.Velocity.Angular * 2 + Vector3.Cross(wheel.Pose.Position, wheel.Velocity.Linear) * WheelMass + Vector3.Cross(other.Pose.Position, other.Velocity.Linear) * 50);
        }
        var before = Momentum();
        rig.Run(0.6f);
        var after = Momentum();
        output.WriteLine($"{before} {after}, wheel {rig.W.Velocity.Linear}");
        Assert.True(rig.W.Velocity.Linear.Length() > 1, "They should have collided.");
        InRange(0, 0.05f, (before.Linear - after.Linear).Length(), "change of linear momentum");
        InRange(0, 0.3f, (before.Angular - after.Angular).Length(), "change of angular momentum");
    }

    [Fact]
    public void RollsOverMeshesCompoundsAndRoundThings()
    {
        using var rig = new Rig();
        const int size = 33;
        var mesh = DemoMeshHelper.CreateDeformedPlane(size, size, (int x, int y) => new Vector3(x - 16, 0.15f * MathF.Sin(x * 0.7f) * MathF.Cos(y * 0.6f), y - 16), Vector3.One, rig.Pool);
        rig.Simulation.Statics.Add(new StaticDescription(Vector3.Zero, rig.Simulation.Shapes.Add(mesh)));
        rig.Static(new Cylinder(0.1f, 3), new RigidPose(new Vector3(0, 0, 3), QuaternionEx.CreateFromAxisAngle(Z, MathF.PI / 2)));
        rig.Static(new Sphere(0.15f), new Vector3(0.1f, 0, 5));
        rig.Static(new Capsule(0.1f, 2), new RigidPose(new Vector3(0, 0, 7), QuaternionEx.CreateFromAxisAngle(Z, 1.4f)));
        rig.Pool.Take<CompoundChild>(2, out var children);
        children[0] = new CompoundChild(new Vector3(-0.3f, 0, 0), rig.Simulation.Shapes.Add(new Box(0.5f, 0.2f, 0.5f)));
        children[1] = new CompoundChild(new Vector3(0.3f, 0.05f, 0), rig.Simulation.Shapes.Add(new Box(0.5f, 0.2f, 0.5f)));
        rig.Simulation.Statics.Add(new StaticDescription(new Vector3(0, 0, -3), rig.Simulation.Shapes.Add(new Compound(children))));
        rig.AddWheel(new Vector3(0, 1, -8));
        KeepAwake(rig);
        rig.Simulation.Solver.ApplyDescription(rig.Motor, new AngularAxisMotor { LocalAxisA = Y, TargetVelocity = 12, Settings = new MotorSettings(1600, 1e-4f) });
        var lowest = float.MaxValue;
        rig.Run(8, () => lowest = MathF.Min(lowest, rig.W.Pose.Position.Y));
        output.WriteLine($"end {rig.W.Pose.Position}, lowest {lowest}");
        InRange(6, 16, rig.W.Pose.Position.Z, "distance");
        InRange(0, 1, lowest, "lowest height");
    }

    [Fact]
    public void ThreadsGiveTheSameResultEveryTime()
    {
        //The wheels touch several boxes and each other, so that threads find many pairs per tire.
        Vector3[] RunScene(int threads)
        {
            using var rig = new Rig(threads: threads);
            rig.Simulation.Deterministic = true;
            rig.Ground();
            for (int i = 0; i < 120; ++i)
                rig.Static(new Box(8, 1, 0.24f), new Vector3(0, -0.46f + i % 3 * 0.01f, i * 0.25f));
            var wheels = new BodyHandle[96];
            for (int i = 0; i < wheels.Length; ++i)
            {
                rig.AddWheel(new Vector3((i % 8 - 3.5f) * 0.5f, Radius + 0.1f, i / 8 * 0.6f));
                Roll(rig, 6 + i % 5);
                wheels[i] = rig.Wheel;
            }
            var touching = 0;
            rig.Run(2, () =>
            {
                foreach (var wheel in wheels)
                {
                    var forces = new List<TirePatchForces>();
                    rig.Tires.GetForces(wheel, rig.SubstepDt, forces);
                    if (forces.Count > 1)
                        ++touching;
                }
            });
            Assert.True(touching > 10, "The wheels should touch several things at once.");
            return Array.ConvertAll(wheels, wheel => rig.Simulation.Bodies[wheel].Pose.Position);
        }
        //Without a dispatcher, the engine itself finds pairs in another order, and wheels that hit each other end up elsewhere even as rigid cylinders.
        var expected = RunScene(8);
        for (int i = 0; i < 5; ++i)
            Assert.Equal(expected, RunScene(8));
    }

    /// <summary>
    /// The center of pressure under a wide sidewall moves as the wheel rocks. That must not keep the wheel in motion.
    /// </summary>
    [Theory]
    [InlineData(1 / 60f, 8, 4000)]
    [InlineData(1 / 60f, 8, 200)]
    [InlineData(1 / 60f, 32, 200)]
    [InlineData(1 / 144f, 8, 4000)]
    [InlineData(1 / 240f, 8, 4000)]
    public void ToppledWheelComesToRest(float dt, int substeps, float load)
    {
        using var rig = new Rig(dt, substeps);
        rig.Ground();
        rig.AddWheel(new Vector3(0, 0.35f, 0), tire: TireDescription.Create(Radius, Width, load, Deflection));
        rig.Simulation.Bodies.Remove(rig.Carriage);
        rig.W.Pose.Orientation = QuaternionEx.CreateFromAxisAngle(Z, 0.6f);
        rig.Run(5);
        output.WriteLine($"{rig.W.Pose.Position}, {rig.W.Velocity.Linear}, {rig.W.Velocity.Angular}");
        Assert.False(rig.W.Awake, "The wheel should sleep.");
        InRange(0.95f, 1.001f, MathF.Abs(rig.Axle.Y), "direction of the axle");
        //The same without falling asleep.
        rig.Simulation.Awakener.AwakenBody(rig.Wheel);
        rig.W.Activity.SleepThreshold = -1;
        rig.Run(3);
        var fastest = 0f;
        rig.Run(2, () => fastest = MathF.Max(fastest, rig.W.Velocity.Linear.Length() + rig.W.Velocity.Angular.Length() * Radius));
        InRange(0, 0.005f, fastest, "speed of the resting wheel");
    }

    /// <summary>
    /// Without a sliding speed, grip falls to its lower value as soon as the tire slides.
    /// </summary>
    [Fact]
    public void SlidingSpeedCanBeZero()
    {
        using var rig = new Rig();
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius, 0), tire: TireDescription.Create(Radius, Width, Load, Deflection) with { SlidingSpeed = 0 });
        KeepAwake(rig);
        rig.Run(3);
        InRange(Radius - 2 * Deflection, Radius, rig.W.Pose.Position.Y, "height");
        InRange(Load * 0.99f, Load * 1.01f, rig.TotalForce().Y, "load");

        //While it rolls without sliding, it has the same grip as any other tire. Beyond that, it has less.
        float Side(float slidingSpeed, float slipAngle) =>
            MathF.Abs(MeasureSlip(15, 0, slipAngle, tire: TireDescription.Create(Radius, Width, Load, Deflection) with { SlidingSpeed = slidingSpeed }).Lateral);
        foreach (var slipAngle in new[] { 0.02f, 0.05f })
        {
            var expected = Side(0.001f, slipAngle);
            InRange(expected * 0.99f, expected * 1.01f, Side(0, slipAngle), $"side force at a slip angle of {slipAngle}");
        }
        InRange(0, Side(3, 0.5f), Side(0, 0.5f), "side force while sliding");
    }

    /// <summary>
    /// A round tire can spin and turn about the normal without being compressed. A leaning wheel does both all the time, and that must not cost it energy.
    /// </summary>
    [Fact]
    public void LeaningWheelKeepsItsEnergy()
    {
        foreach (var (dt, substeps) in new[] { (1 / 60f, 8), (1 / 60f, 2), (1 / 240f, 8), (1 / 1000f, 1) })
        {
            using var rig = new Rig(dt, substeps);
            rig.Ground();
            const float lean = 0.9f;
            rig.AddWheel(new Vector3(0, Radius * MathF.Cos(lean) + Width * 0.5f * MathF.Sin(lean), 0), tire: TireDescription.Create(Radius, Width, Load, Deflection) with { RollingResistance = 0 });
            rig.Simulation.Bodies.Remove(rig.Carriage);
            Vector3 axle = new(MathF.Cos(lean), MathF.Sin(lean), 0);
            QuaternionEx.GetQuaternionBetweenNormalizedVectors(Y, axle, out rig.W.Pose.Orientation);
            rig.W.Velocity = new BodyVelocity(new Vector3(0, 0, 4), axle * (4 / Radius));
            var start = Energy(rig);
            rig.Run(2);
            output.WriteLine($"dt {dt:0.0000}, {substeps} substeps: {start:0.0} J, then {Energy(rig):0.0} J, axle {rig.Axle}");
            InRange(0.75f * start, start, Energy(rig), "energy");
        }
    }

    [Fact]
    public void BodiesAndTiresCanBeRemovedAnyTime()
    {
        using var rig = new Rig();
        rig.Ground();
        var plate = rig.Dynamic(new Box(2, 0.2f, 2), new Vector3(0, 0.1f, 0), 100);
        rig.AddWheel(new Vector3(0, Radius + 0.2f, 0));
        rig.Run(0.5f);
        Assert.Single(rig.Forces());
        rig.Simulation.Bodies.Remove(plate);
        rig.Run(1);
        InRange(0.29f, 0.31f, rig.W.Pose.Position.Y, "height after the plate is gone");
        //Asleep or not, the constraints go away together with the tire. A rigid cylinder remains.
        rig.Run(10);
        rig.Tires.Remove(rig.Wheel);
        rig.Simulation.Awakener.AwakenBody(rig.Wheel);
        rig.Run(1);
        InRange(0.31f, 0.33f, rig.W.Pose.Position.Y, "height of the rigid wheel");
        rig.Simulation.Bodies.Remove(rig.Wheel);
        rig.Run(0.1f);
    }

    [Fact]
    public void SurvivesAbuse()
    {
        var random = new Random(5);
        foreach (var (dt, substeps, iterations) in new[] { (1 / 60f, 8, 1), (1 / 60f, 1, 4), (1 / 30f, 2, 2), (1 / 144f, 4, 8) })
        {
            using var rig = new Rig(dt, substeps, iterations);
            rig.Ground();
            for (int i = 0; i < 4; ++i)
                rig.Static(new Box(24, 6, 1), new RigidPose(QuaternionEx.Transform(new Vector3(0, 2, 6), QuaternionEx.CreateFromAxisAngle(Y, i * MathF.PI / 2)), QuaternionEx.CreateFromAxisAngle(Y, i * MathF.PI / 2)));
            for (int i = 0; i < 12; ++i)
                rig.Static(new Box(0.3f, 0.2f, 0.4f), new RigidPose(new Vector3(random.NextSingle() * 8 - 4, 0, random.NextSingle() * 8 - 4), QuaternionEx.CreateFromAxisAngle(Y, i)));
            for (int i = 0; i < 20; ++i)
                rig.Dynamic(new Box(0.2f, 0.3f, 0.25f), new Vector3(random.NextSingle() * 8 - 4, 1, random.NextSingle() * 8 - 4), MathF.Pow(10, random.NextSingle() * 3 - 1));
            var wheels = new List<BodyHandle>();
            for (int i = 0; i < 16; ++i)
            {
                //Loose wheels that tumble, hit each other and get kicked around.
                var wheel = rig.Dynamic(new Cylinder(Radius, Width), new Vector3(i % 4 * 2 - 3, 1.5f, i / 4 * 2 - 3), WheelMass);
                rig.Tires.Add(wheel, TireDescription.Create(Radius, Width, i % 2 == 0 ? Load : 200, Deflection));
                wheels.Add(wheel);
            }
            var fastest = 0f;
            for (int kick = 0; kick < 15; ++kick)
            {
                foreach (var wheel in wheels)
                {
                    rig.Simulation.Awakener.AwakenBody(wheel);
                    rig.Simulation.Bodies[wheel].Velocity = new BodyVelocity(
                        new Vector3(random.NextSingle() - 0.5f, random.NextSingle() * 0.2f, random.NextSingle() - 0.5f) * 30, new Vector3(random.NextSingle() - 0.5f, random.NextSingle() - 0.5f, random.NextSingle() - 0.5f) * 100);
                }
                rig.Run(1, () =>
                {
                    foreach (var wheel in wheels)
                        fastest = MathF.Max(fastest, rig.Simulation.Bodies[wheel].Velocity.Linear.Length());
                });
            }
            //Nothing may gain energy once the kicks are over. Wheels are free to keep rolling.
            var energy = Energy(rig);
            var highest = 0f;
            rig.Run(6, () => highest = MathF.Max(highest, Energy(rig)));
            var below = 0;
            foreach (var wheel in wheels)
            {
                var body = rig.Simulation.Bodies[wheel];
                Assert.True(float.IsFinite(body.Pose.Position.LengthSquared() + body.Velocity.Angular.LengthSquared()));
                if (body.Pose.Position.Y < 0)
                    ++below;
            }
            output.WriteLine($"dt {dt:0.0000}, {substeps}/{iterations}: fastest {fastest:0.0}, energy {energy:0}, then at most {highest:0}, end {Energy(rig):0}, below the ground {below}");
            InRange(0, 40, fastest, "fastest wheel");
            InRange(0, energy * 1.02f, highest, "energy after the last kick");
            Assert.Equal(0, below);
        }
    }

    static Rig CreateSleepingWheel(int threads)
    {
        var rig = new Rig(threads: threads);
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        rig.Run(5);
        Assert.False(rig.W.Awake);
        return rig;
    }

    /// <summary>
    /// Regular contacts wake sleeping bodies up. The contacts of a soft tire never become regular constraints, so it has to do that on its own.
    /// </summary>
    [Theory]
    [InlineData(1, 0, 1)]
    [InlineData(1, 0, 4)]
    [InlineData(0, 1, 1)]
    [InlineData(0, 1, 4)]
    public void ImpactWakesASleepingWheel(float x, float y, int threads)
    {
        var direction = new Vector3(x, y, 0);
        var surface = x > 0 ? Width * 0.5f : Radius;
        const float halfSize = 0.1f;
        (float Deepest, Vector3 Velocity) Hit(bool asleep)
        {
            using var rig = CreateSleepingWheel(threads);
            var offset = direction * (surface + halfSize + 0.3f) + (x > 0 ? new Vector3(0, Radius * 0.75f, 0) : default);
            var box = rig.Dynamic(new Box(halfSize * 2, halfSize * 2, halfSize * 2), rig.W.Pose.Position + offset, 5);
            rig.Simulation.Bodies[box].Velocity.Linear = direction * -5;
            if (!asleep)
                rig.Simulation.Awakener.AwakenBody(rig.Wheel);
            var deepest = float.MinValue;
            rig.Run(0.2f, () => deepest = MathF.Max(deepest, surface + halfSize - Vector3.Dot(rig.Simulation.Bodies[box].Pose.Position - rig.W.Pose.Position, direction)));
            Assert.True(rig.W.Awake, "The wheel slept through the impact.");
            var velocity = rig.Simulation.Bodies[box].Velocity.Linear;
            //Everything calms down again, and stays that way.
            rig.Run(15);
            Assert.False(rig.Simulation.Bodies[box].Awake);
            rig.Run(3, () => Assert.False(rig.W.Awake));
            return (deepest, velocity);
        }
        var expected = Hit(false);
        var actual = Hit(true);
        output.WriteLine($"awake: {expected}, asleep: {actual}");
        InRange(0, 0.03f, actual.Deepest, "depth of the impact");
        InRange(expected.Deepest - 0.002f, expected.Deepest + 0.002f, actual.Deepest, "depth of the impact");
        InRange(0, 0.1f, Vector3.Distance(expected.Velocity, actual.Velocity), "difference of the velocities after the impact");
    }

    /// <summary>
    /// Something with an edge hits a sleeping wheel. The wheel must not lose the ground while the edge is measured in every substep.
    /// </summary>
    [Theory]
    [InlineData(5, 10)]
    [InlineData(50, 10)]
    [InlineData(1000, 20)]
    public void SleepingWheelKeepsTheGroundWhenAnEdgeHitsIt(float mass, float speed)
    {
        (float Lowest, float Later) Hit(bool asleep)
        {
            using var rig = CreateSleepingWheel(1);
            var box = rig.Dynamic(new Box(0.4f, 0.4f, 0.4f), new RigidPose(rig.W.Pose.Position + new Vector3(0, Radius + 0.35f, 0), QuaternionEx.CreateFromAxisAngle(X, 0.7f)), mass);
            rig.Simulation.Bodies[box].Velocity.Linear = new Vector3(0, -speed, 0);
            if (!asleep)
                rig.Simulation.Awakener.AwakenBody(rig.Wheel);
            var lowest = float.MaxValue;
            rig.Run(0.3f, () => lowest = MathF.Min(lowest, rig.W.Pose.Position.Y));
            return (lowest, rig.W.Pose.Position.Y);
        }
        var expected = Hit(false);
        var actual = Hit(true);
        output.WriteLine($"awake: {expected}, asleep: {actual}");
        InRange(expected.Lowest - 0.002f, expected.Lowest + 0.002f, actual.Lowest, "lowest point of the axle");
        InRange(0, 10, actual.Later, "height of the axle after the impact");
    }

    /// <summary>
    /// The rim holds even if a heavy load falls on it.
    /// </summary>
    [Theory]
    [InlineData(400, 10, 0.12f)]
    [InlineData(400, 20, 0.12f)]
    [InlineData(1000, 15, 0.07f)]
    [InlineData(2000, 10, 0.04f)]
    public void HeavyLandingsDontPushTheWheelThroughTheGround(float mass, float speed, float lowestAllowed)
    {
        foreach (var iterations in new[] { 1, 4 })
        {
            using var rig = new Rig(1 / 60f, 8, iterations);
            rig.Ground();
            rig.AddWheel(new Vector3(0, Radius + 0.1f, 0), mass);
            rig.W.Velocity.Linear = rig.C.Velocity.Linear = new Vector3(0, -speed, 0);
            var lowest = float.MaxValue;
            rig.Run(0.5f, () => lowest = MathF.Min(lowest, rig.W.Pose.Position.Y));
            output.WriteLine($"{iterations} iterations: lowest {lowest:0.000} m");
            InRange(lowestAllowed, Radius, lowest, "lowest point of the axle");
        }
    }

    /// <summary>
    /// Things may be removed between collision detection and the solver, and the solver may run without collision detection.
    /// </summary>
    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void ThingsCanBeRemovedBeforeTheSolverRuns(bool inHandler, bool isStatic)
    {
        using var rig = new Rig();
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        var step = new Box(4, 0.2f, 0.5f);
        var staticHandle = isStatic ? rig.Static(step, new Vector3(0, 0, 1)) : default;
        var body = isStatic ? default : rig.Dynamic(step, new Vector3(0, 0.1f, 1), 1000);
        Roll(rig, 15);
        var isRemoving = false;
        void Remove()
        {
            if (isStatic)
                rig.Simulation.Statics.Remove(staticHandle);
            else
                rig.Simulation.Bodies.Remove(body);
        }
        rig.Simulation.Timestepper.CollisionsDetected += (_, _) =>
        {
            if (isRemoving)
                Remove();
            isRemoving = false;
        };
        rig.Run(0.05f);
        if (inHandler)
            isRemoving = true;
        else
        {
            Remove();
            rig.Simulation.Solve(rig.Dt);
        }
        rig.Run(0.5f);
        InRange(Radius - 0.1f, 5, rig.W.Pose.Position.Y, "height of the axle");
    }

    /// <summary>
    /// A body can lose its shape between collision detection and the solver. The tire can't be measured against it again then.
    /// </summary>
    [Fact]
    public void ShapesCanBeRemovedBeforeTheSolverRuns()
    {
        using var rig = new Rig();
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        var body = rig.Dynamic(new Box(4, 0.2f, 0.5f), new Vector3(0, 0.1f, 1), 1000);
        Roll(rig, 15);
        var isRemoving = false;
        rig.Simulation.Timestepper.CollisionsDetected += (_, _) =>
        {
            if (isRemoving)
                rig.Simulation.Bodies.SetShape(body, default);
            isRemoving = false;
        };
        rig.Run(0.05f);
        isRemoving = true;
        rig.Run(0.5f);
        InRange(Radius - 0.1f, 5, rig.W.Pose.Position.Y, "height of the axle");
    }

    /// <summary>
    /// A wheel can be put to sleep between collision detection and the solver. Its constraints sleep then, too.
    /// </summary>
    [Fact]
    public void WheelsCanFallAsleepBeforeTheSolverRuns()
    {
        using var rig = new Rig();
        rig.Ground();
        rig.AddWheel(new Vector3(0, Radius - Deflection, 0));
        rig.Dynamic(new Box(4, 0.2f, 0.5f), new Vector3(0, 0.1f, 1), 1000);
        Roll(rig, 15);
        var isSleeping = false;
        rig.Simulation.Timestepper.CollisionsDetected += (_, _) =>
        {
            if (isSleeping)
                rig.Simulation.Sleeper.Sleep(rig.W.MemoryLocation.Index);
            isSleeping = false;
        };
        rig.Run(0.05f);
        isSleeping = true;
        rig.Run(1 / 60f);
        Assert.False(rig.W.Awake);
        var position = rig.W.Pose.Position;
        rig.Run(0.1f);
        Assert.False(rig.W.Awake);
        Assert.Equal(position, rig.W.Pose.Position);
    }

    [Fact]
    public void ThingsThatPassByDontWakeASleepingWheel()
    {
        using var rig = CreateSleepingWheel(1);
        var box = rig.Dynamic(new Box(0.2f, 0.2f, 0.2f), new Vector3(Width * 0.5f + 0.13f, 0.3f, -2), 5);
        rig.Simulation.Bodies[box].Velocity.Linear = new Vector3(0, 2, 8);
        rig.Run(0.4f, () => Assert.False(rig.W.Awake));
        Assert.True(rig.Simulation.Bodies[box].Pose.Position.Z > 1);
    }
}
