using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using DemoContentLoader;
using DemoRenderer;
using DemoRenderer.UI;
using DemoUtilities;
using Demos.Demos.Cars;
using OpenTK.Input;

namespace Demos.Demos;

/// <summary>
/// A tractor on soft <see cref="Tires"/>. It drives over kerbs, stones and a ramp, gets hit from the side, and a beam falls on one of its wheels.
/// The pressure on each tire is drawn on a dark copy above the wheel.
/// </summary>
public class SoftTireDemo : Demo
{
    struct TourStop
    {
        public float Z;
        public float Duration;
        public string Text;
        public bool Beam, Ram;
    }

    //The tractor drives toward -Z.
    static readonly TourStop[] tour =
    {
        new() { Z = 0, Duration = 2, Text = "Standing on flat ground: long, even patches." },
        new() { Z = -5.9f, Duration = 3, Text = "Front left wheel on the kerb, the others on the road." },
        new() { Z = -16, Duration = 4, Text = "A beam falls on the rear left wheel: patches at the top and at the bottom.", Beam = true },
        new() { Z = -16, Duration = 4, Text = "A block hits the sidewall of the rear left wheel.", Ram = true },
        new() { Z = -27, Duration = 5, Text = "Brakes on, on a slope: the tires hold without creeping." },
        new() { Z = -44, Duration = 1, Text = "End of the tour." },
    };

    static readonly RigidPose startPose = new(new Vector3(0, Tractor.RideHeight, 0), QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.PI));
    static readonly string[] wheelNames = { "rear left", "rear right", "front left", "front right" };

    CollidableProperty<CarBodyProperties> properties;
    Tractor tractor;
    DifferentialGears gears;
    Tires tires;
    readonly BodyHandle[] wheels = new BodyHandle[4];
    readonly TireDescription[] tireDescriptions = new TireDescription[4];
    readonly List<(BodyHandle Body, RigidPose Pose)> tractorPoses = new();
    readonly List<TirePatchForces> forces = new();
    BodyHandle beam, ram;
    float steering, stopTime;
    int stop, surface;
    bool soft, showPressure = true, followTractor = true, braking, locked;

    struct SkidMark
    {
        public Vector3 A, B, C, D;
        public Vector3 Normal;
        public float Strength;
    }
    readonly SkidMark[] skidMarks = new SkidMark[1500];
    int skidMarkCount;
    readonly Vector3?[] lastSkidPoints = new Vector3?[4];

    static readonly (string Name, float Friction)[] surfaces = { ("dry asphalt", 1), ("wet road", 0.5f), ("ice", 0.1f) };

    /// <summary>
    /// What the driver does while the tractor isn't touring. Set by the keyboard if there is one.
    /// </summary>
    public DriverControls Controls;
    public struct DriverControls
    {
        /// <summary>
        /// 1 for forward, -1 for backward.
        /// </summary>
        public float Drive;
        /// <summary>
        /// Target angle of the front wheels. Positive values steer to the left.
        /// </summary>
        public float Steering;
        public bool Brake;
        /// <summary>
        /// Three times the torque, which is more than the rear tires can hold.
        /// </summary>
        public bool FullPower;
    }

    public Tires Tires => tires;
    public Tractor Tractor => tractor;
    /// <summary>
    /// Rear left, rear right, front left, front right.
    /// </summary>
    public ReadOnlySpan<BodyHandle> Wheels => wheels;
    public BodyHandle[] TractorBodies => new[] { tractor.Body, tractor.Driveshaft, wheels[0], wheels[1], wheels[2], wheels[3] };
    /// <summary>
    /// Whether the tractor drives through the course on its own.
    /// </summary>
    public bool Touring = true;
    /// <summary>
    /// Number of times that the tour has reached its end.
    /// </summary>
    public int CompletedTours { get; private set; }
    public int TourStopIndex => stop;

    BodyHandle AddLooseBox(Vector3 position, Vector3 size, float mass)
    {
        var shape = new Box(size.X, size.Y, size.Z);
        var body = Simulation.Bodies.Add(BodyDescription.CreateDynamic(position, shape.ComputeInertia(mass), Simulation.Shapes.Add(shape), 0.01f));
        properties.Allocate(body) = new CarBodyProperties { Friction = 1, Filter = new SubgroupCollisionFilter(body.Value, 0) };
        return body;
    }

    void AddStatic<TShape>(in TShape shape, in RigidPose pose) where TShape : unmanaged, IShape =>
        Simulation.Statics.Add(new StaticDescription(pose, Simulation.Shapes.Add(shape)));

    public override void Initialize(ContentArchive content, Camera camera)
    {
        camera.Position = new Vector3(-6, 3, 6);
        camera.Yaw = MathF.PI * 0.25f;
        camera.Pitch = 0.2f;

        properties = new CollidableProperty<CarBodyProperties>();
        var tiresReference = new TiresReference();
        Simulation = Simulation.Create(BufferPool, new CarCallbacks { Properties = properties, Tires = tiresReference }, new DemoPoseIntegratorCallbacks(new Vector3(0, -10, 0)), new SolveDescription(4, 8));
        tiresReference.Value = tires = new Tires(Simulation) { RecordPressures = true };

        tractor = Tractor.Create(Simulation, BufferPool, properties, startPose);
        gears = new DifferentialGears(BufferPool);
        wheels[0] = tractor.BackLeftWheel.Wheel;
        wheels[1] = tractor.BackRightWheel.Wheel;
        wheels[2] = tractor.FrontLeftWheel.Wheel;
        wheels[3] = tractor.FrontRightWheel.Wheel;
        for (int i = 0; i < wheels.Length; ++i)
        {
            properties[wheels[i]].Friction = 1;
            var shape = Simulation.Shapes.GetShape<Cylinder>(Simulation.Bodies[wheels[i]].Collidable.Shape.Index);
            //Loads are those of the standing tractor. The soft tires of a slow vehicle are compressed by about 7% of their radius.
            tireDescriptions[i] = TireDescription.Create(shape.Radius, shape.Length, i < 2 ? 40 : 26, shape.Radius * 0.07f);
            tireDescriptions[i].DampingTime *= 2;
            //Big wheels with little load would stretch very far before they grip.
            tireDescriptions[i].RelaxationLength = 0.3f;
        }
        //Friction in the bearings. Without it, a front wheel that hangs in the air would spin for minutes and keep the tractor awake.
        var bearing = new AngularAxisMotor { LocalAxisA = Vector3.UnitY, Settings = new MotorSettings(0.02f, 1e-4f) };
        Simulation.Solver.ApplyDescription(tractor.FrontLeftWheel.Motor, bearing);
        Simulation.Solver.ApplyDescription(tractor.FrontRightWheel.Motor, bearing);
        SetSoft(true);
        foreach (var body in TractorBodies)
            tractorPoses.Add((body, Simulation.Bodies[body].Pose));

        AddStatic(new Box(2000, 1, 2000), new Vector3(0, -0.5f, 0));
        //Kerb under the left wheels.
        AddStatic(new Box(2, 0.3f, 3), new Vector3(-1.3f, 0, -8.2f));
        //Stones.
        var random = new Random(5);
        for (int i = 0; i < 14; ++i)
        {
            var radius = 0.12f + 0.1f * random.NextSingle();
            var position = new Vector3((i % 2 * 2 - 1) * (0.72f + 0.25f * random.NextSingle()), -radius * 0.4f, -11.2f - i * 0.21f);
            if (i % 3 == 0)
                AddStatic(new Box(radius * 1.6f, radius * 1.4f, radius * 1.3f), new RigidPose(position, QuaternionEx.CreateFromYawPitchRoll(random.NextSingle() * 3, random.NextSingle(), random.NextSingle())));
            else
                AddStatic(new Sphere(radius), position);
        }
        //Ramp up and down.
        const float slope = 0.25f, rampLength = 8;
        var rise = MathF.Sin(slope) * rampLength;
        var run = MathF.Cos(slope) * rampLength;
        for (int i = 0; i < 2; ++i)
        {
            var orientation = QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, i == 0 ? slope : -slope);
            var middle = new Vector3(0, rise * 0.5f, -22 - run * 0.5f - i * (run + 1));
            AddStatic(new Box(5, 0.4f, rampLength), new RigidPose(middle - QuaternionEx.Transform(new Vector3(0, 0.2f, 0), orientation), orientation));
        }
        AddStatic(new Box(5, 0.4f, 1.2f), new Vector3(0, rise - 0.2f, -22 - run - 0.5f));

        beam = AddLooseBox(new Vector3(-4, 0.1f, -16), new Vector3(1.4f, 0.16f, 0.16f), 3);
        ram = AddLooseBox(new Vector3(-5, 0.2f, -17), new Vector3(0.4f, 0.4f, 0.4f), 3);
    }

    /// <summary>
    /// Changes between soft tires and regular rigid wheels.
    /// </summary>
    public void SetSoft(bool value)
    {
        if (soft == value)
            return;
        soft = value;
        Simulation.Awakener.AwakenBody(tractor.Body);
        for (int i = 0; i < wheels.Length; ++i)
        {
            if (soft)
                tires.Add(wheels[i], tireDescriptions[i]);
            else
                tires.Remove(wheels[i]);
        }
    }

    /// <summary>
    /// Changes the friction of everything that the tires touch.
    /// </summary>
    public void SetSurfaceFriction(float friction)
    {
        foreach (var wheel in wheels)
            properties[wheel].Friction = friction;
    }

    public void SetDifferentialLock(bool value)
    {
        locked = value;
        tractor.SetLock(Simulation, value ? float.MaxValue : 0, 0);
    }

    void Launch(BodyHandle handle, in RigidPose pose, Vector3 velocity)
    {
        Simulation.Awakener.AwakenBody(handle);
        var body = Simulation.Bodies[handle];
        body.Pose = pose;
        body.Velocity = new BodyVelocity(velocity);
        body.UpdateBounds();
    }

    /// <summary>
    /// Drops a beam on the rear left wheel.
    /// </summary>
    public void DropBeam()
    {
        var wheel = Simulation.Bodies[wheels[0]].Pose.Position;
        Launch(beam, new RigidPose(wheel + new Vector3(0, 1.6f, 0), Simulation.Bodies[tractor.Body].Pose.Orientation), default);
    }

    /// <summary>
    /// Throws a block at the outer sidewall of the rear left wheel.
    /// </summary>
    public void HitSide()
    {
        var pose = Simulation.Bodies[tractor.Body].Pose;
        var left = QuaternionEx.Transform(Vector3.UnitX, pose.Orientation);
        Launch(ram, new RigidPose(Simulation.Bodies[wheels[0]].Pose.Position + left * 1.5f + new Vector3(0, 0.35f, 0), pose.Orientation), left * -5 + new Vector3(0, 1.2f, 0));
    }

    /// <summary>
    /// Puts the tractor back to the start.
    /// </summary>
    public void Restart()
    {
        Simulation.Awakener.AwakenBody(tractor.Body);
        foreach (var (handle, pose) in tractorPoses)
        {
            var body = Simulation.Bodies[handle];
            body.Pose = pose;
            body.Velocity = default;
            body.UpdateBounds();
        }
        steering = stopTime = 0;
        stop = 0;
        braking = false;
        Array.Clear(lastSkidPoints);
    }

    void Tour(float dt)
    {
        var pose = Simulation.Bodies[tractor.Body].Pose;
        var distance = pose.Position.Z - tour[stop].Z;
        var speed = -Simulation.Bodies[tractor.Body].Velocity.Linear.Z;
        //Once the brakes are on, they stay on until it is time to go.
        braking |= distance < 0.05f + speed * speed * 0.15f;
        if (braking)
        {
            if (stopTime == 0 && speed > 0.05f && Simulation.Bodies[tractor.Body].Awake)
                return;
            var before = stopTime;
            stopTime += dt;
            const float eventTime = 0.5f;
            if (before < eventTime && stopTime >= eventTime)
            {
                if (tour[stop].Beam)
                    DropBeam();
                if (tour[stop].Ram)
                    HitSide();
            }
            if (stopTime >= tour[stop].Duration)
            {
                stopTime = 0;
                braking = false;
                if (++stop == tour.Length)
                {
                    ++CompletedTours;
                    Restart();
                }
            }
            return;
        }
        //Keep to the middle of the course.
        QuaternionEx.TransformUnitZ(pose.Orientation, out var forward);
        steering = Math.Clamp(pose.Position.X * 0.4f + forward.X * 1.2f, -0.4f, 0.4f);
    }

    float accumulator;

    public override void Update(Window window, Camera camera, Input input, float dt)
    {
        if (input != null)
        {
            Controls.Drive = (input.IsDown(Key.Up) ? 1 : 0) - (input.IsDown(Key.Down) ? 1 : 0);
            Controls.Steering = ((input.IsDown(Key.Left) ? 1 : 0) - (input.IsDown(Key.Right) ? 1 : 0)) * 0.5f;
            Controls.Brake = input.IsDown(Key.Space);
            Controls.FullPower = input.IsDown(Key.ShiftLeft) || input.IsDown(Key.ShiftRight);
            if (Controls.Drive != 0 || Controls.Steering != 0)
                Touring = false;
            if (input.WasPushed(Key.T))
            {
                Touring = !Touring;
                if (Touring)
                    Restart();
            }
            if (input.WasPushed(Key.R))
                Restart();
            if (input.WasPushed(Key.Number1))
                DropBeam();
            if (input.WasPushed(Key.Number2))
                HitSide();
            if (input.WasPushed(Key.Number3))
                SetSoft(!soft);
            if (input.WasPushed(Key.Number4))
                showPressure = !showPressure;
            if (input.WasPushed(Key.Number5))
            {
                surface = (surface + 1) % surfaces.Length;
                SetSurfaceFriction(surfaces[surface].Friction);
            }
            if (input.WasPushed(Key.Number6))
                SetDifferentialLock(!locked);
            if (input.WasPushed(Key.C))
                followTractor = !followTractor;
        }
        var drive = Controls.Drive;
        if (Touring)
        {
            Tour(dt);
            //While it waits at a stop, the tractor may fall asleep.
            if (!braking)
                Simulation.Awakener.AwakenBody(tractor.Body);
            drive = 1;
        }
        else
        {
            braking = Controls.Brake;
            steering += Math.Clamp(Controls.Steering - steering, -2 * dt, 2 * dt);
            if (drive != 0 || Controls.Steering != 0 || braking)
                Simulation.Awakener.AwakenBody(tractor.Body);
        }
        if (Simulation.Bodies[tractor.Body].Awake)
        {
            //On dry ground, full power is enough to lift the front wheels. A driver would ease off before the tractor falls on its back.
            if (QuaternionEx.Transform(Vector3.UnitZ, Simulation.Bodies[tractor.Body].Pose.Orientation).Y > 0.15f && !Touring && Controls.FullPower)
                drive = 0;
            tractor.SetEngine(Simulation, braking ? 0 : drive * (Touring ? 12 : Controls.FullPower ? 100 : 60), braking ? 30 : drive == 0 ? 0.5f : !Touring && Controls.FullPower ? 30 : 10);
            tractor.Steer(Simulation, steering);
        }
        //Demo.Update takes one longer timestep per frame, no matter how long the frame took.
        accumulator += dt;
        while (accumulator >= StepDuration)
        {
            accumulator -= StepDuration;
            Simulation.Timestep(StepDuration, ThreadDispatcher);
        }
        tractor.UpdateGears(Simulation);
        UpdateSkidMarks();
        if (followTractor)
            camera.Position = Simulation.Bodies[tractor.Body].Pose.Position + new Vector3(0, 0.6f, 0) + camera.Backward * 5;
    }

    const float StepDuration = 1 / 144f;
    float SubstepDuration => StepDuration / Simulation.Solver.SubstepCount;

    static float GetSlipSpeed(in TirePatchForces force) => MathF.Sqrt(force.LongitudinalSlipSpeed * force.LongitudinalSlipSpeed + force.LateralSlipSpeed * force.LateralSlipSpeed);

    void UpdateSkidMarks()
    {
        for (int i = 0; i < wheels.Length; ++i)
        {
            forces.Clear();
            if (soft)
                tires.GetForces(wheels[i], SubstepDuration, forces);
            Vector3? point = null;
            foreach (var force in forces)
            {
                if (force.Other.Mobility != CollidableMobility.Static || force.NormalDirection.Y < 0.5f || force.GripUse < 0.9f || GetSlipSpeed(force) < 0.4f)
                    continue;
                point = Simulation.Bodies[wheels[i]].Pose.Position + force.Offset + force.NormalDirection * (0.012f + tireDescriptions[i].Radius * 0.02f);
                if (lastSkidPoints[i] is { } last)
                {
                    var step = point.Value - last;
                    if (step.LengthSquared() < 0.1f * 0.1f)
                    {
                        point = last;
                        break;
                    }
                    if (step.LengthSquared() > 1)
                        break;
                    var axle = Vector3.Normalize(Vector3.Cross(force.NormalDirection, force.LongitudinalDirection)) * (tireDescriptions[i].Width * 0.4f);
                    skidMarks[skidMarkCount++ % skidMarks.Length] = new SkidMark
                    {
                        A = last - axle, B = last + axle, C = point.Value + axle, D = point.Value - axle,
                        Normal = force.NormalDirection, Strength = MathF.Min(1, GetSlipSpeed(force) / 4)
                    };
                }
                break;
            }
            lastSkidPoints[i] = point;
        }
    }

    void DrawSkidMarks(Renderer renderer)
    {
        for (int i = 0; i < Math.Min(skidMarkCount, skidMarks.Length); ++i)
        {
            ref var mark = ref skidMarks[i];
            //See DrawBar about the offset.
            var offset = new Vector3(0.5f) - (mark.A + mark.C) * 0.5f;
            Vector3 a = mark.A + offset, b = mark.B + offset, c = mark.C + offset, d = mark.D + offset;
            if (Vector3.Dot(Vector3.Cross(b - a, c - a), mark.Normal) > 0)
                (b, d) = (d, b);
            var color = Vector3.Lerp(new Vector3(0.06f, 0.04f, 0.03f), new Vector3(0.01f), mark.Strength);
            renderer.Shapes.AddShape(new Triangle(a, b, c), Simulation.Shapes, -offset, color);
            renderer.Shapes.AddShape(new Triangle(a, c, d), Simulation.Shapes, -offset, color);
        }
    }

    static Vector3 GetPressureColor(float level)
    {
        //Blue, green, yellow, red.
        level = Math.Clamp(level, 0, 1) * 3;
        return level < 1 ? Vector3.Lerp(new(0.1f, 0.3f, 1), new(0.1f, 0.9f, 0.3f), level) :
            level < 2 ? Vector3.Lerp(new(0.1f, 0.9f, 0.3f), new(1, 0.9f, 0.1f), level - 1) :
            Vector3.Lerp(new(1, 0.9f, 0.1f), new(1, 0.1f, 0.05f), level - 2);
    }

    /// <summary>
    /// Draws a small box, given its center and the vectors from there to its sides.
    /// </summary>
    void DrawBar(Renderer renderer, Vector3 center, Vector3 x, Vector3 y, Vector3 z, Vector3 color)
    {
        //The renderer draws dark lines wherever a local coordinate is a whole number, which would cover all of a small box. Triangles can stay away from them.
        var offset = new Vector3(0.5f);
        RigidPose pose = center - offset;
        void AddSides(Vector3 normal, Vector3 u, Vector3 v)
        {
            //Triangles are one sided and wind clockwise when seen from the front.
            if (Vector3.Dot(Vector3.Cross(u, v), normal) > 0)
                (u, v) = (v, u);
            for (int i = -1; i <= 1; i += 2)
            {
                var face = offset + normal * i;
                var side = u * i;
                renderer.Shapes.AddShape(new Triangle(face - side - v, face + side - v, face + side + v), Simulation.Shapes, pose, color);
                renderer.Shapes.AddShape(new Triangle(face - side - v, face + side + v, face - side + v), Simulation.Shapes, pose, color);
            }
        }
        AddSides(x, y, z);
        AddSides(y, z, x);
        AddSides(z, x, y);
    }

    /// <summary>
    /// Draws a dark copy of the tire. Every cell that something presses on gets a bar whose length and color show the pressure.
    /// </summary>
    void DrawPressure(Renderer renderer, BodyHandle wheel, Vector3 center)
    {
        const float scale = 0.6f;
        var description = tires.GetDescription(wheel);
        var orientation = Simulation.Bodies[wheel].Pose.Orientation;
        QuaternionEx.TransformUnitY(orientation, out var axis);
        renderer.Shapes.AddShape(new Cylinder(description.Radius * scale, description.Width * scale), Simulation.Shapes, new RigidPose(center, orientation), new Vector3(0.08f));

        var pressures = tires.GetCellPressures(wheel);
        //The highest pressure of the standing tractor is a third of the scale.
        var fullPressure = description.TreadStiffness * description.Radius * 0.07f * 3;
        var stride = description.Lanes + 2 * description.Rings;
        var laneWidth = description.Width / description.Lanes;
        var ringWidth = description.Radius / description.Rings;
        var arc = MathF.Tau / description.Sectors;
        for (int sector = 0; sector < description.Sectors; ++sector)
        {
            var radial = Tires.GetSectorDirection(description, axis, sector);
            var tangent = Vector3.Cross(radial, axis);
            for (int i = 0; i < stride; ++i)
            {
                var pressure = pressures[sector * stride + i];
                if (pressure <= 0)
                    continue;
                var level = pressure / fullPressure;
                var length = (0.02f + 0.4f * MathF.Min(1.5f, level)) * description.Radius * scale;
                var color = GetPressureColor(level);
                //Half sizes leave small gaps between the cells.
                var size = scale * 0.45f;
                if (i < description.Lanes)
                {
                    var position = radial * (description.Radius * scale + length * 0.5f) + axis * (((i + 0.5f) * laneWidth - description.Width * 0.5f) * scale);
                    DrawBar(renderer, center + position, radial * (length * 0.5f), axis * (laneWidth * size), tangent * (description.Radius * arc * size), color);
                }
                else
                {
                    var ring = i - description.Lanes;
                    var sign = ring < description.Rings ? -1 : 1;
                    var radius = (ring % description.Rings + 0.5f) * ringWidth;
                    var position = radial * (radius * scale) + axis * (sign * (description.Width * 0.5f * scale + length * 0.5f));
                    DrawBar(renderer, center + position, axis * (length * 0.5f), radial * (ringWidth * size), tangent * (radius * arc * size), color);
                }
            }
        }
    }

    static float SmoothStep(float x) => x * x * (3 - 2 * x);

    void DrawArrow(Renderer renderer, Vector3 start, Vector3 vector, Vector3 color)
    {
        var length = vector.Length();
        if (length < 0.02f)
            return;
        vector *= MathF.Min(1, 0.9f / length);
        var direction = Vector3.Normalize(vector);
        var side = Vector3.Normalize(Vector3.Cross(direction, MathF.Abs(direction.Y) < 0.8f ? Vector3.UnitY : Vector3.UnitX));
        var front = Vector3.Cross(direction, side);
        DrawBar(renderer, start + vector * 0.5f, vector * 0.5f, side * 0.018f, front * 0.018f, color);
        DrawBar(renderer, start + vector, direction * 0.045f, side * 0.045f, front * 0.045f, color);
    }

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        var y = renderer.Surface.Resolution.Y - 260f;
        void Line(string line)
        {
            renderer.TextBatcher.Write(text.Clear().Append(line), new Vector2(20, y), 18, Vector3.One, font);
            y += 22;
        }
        Line(Touring ? $"Tour: {tour[stop].Text}" : "You are driving. T starts the tour again.");
        Line("Arrow keys: drive, Shift: full power for wheelspin and drifting, Space: lock the rear wheels, R: back to the start, T: tour, C: camera follows the tractor or flies freely.");
        Line($"1: drop the beam on the rear left wheel, 2: hit it from the side, 3: soft or rigid wheels (now {(soft ? "soft" : "rigid")}), 4: pressure map.");
        Line($"5: surface (now {surfaces[surface].Name}), 6: differential (now {(locked ? "locked" : "open")}).");
        Line("Bars on the dark tires: pressure, from blue (low) to red (high). Arrows at the wheels: force of each patch, green while it grips, red when it slides. Sliding tires leave dark marks.");

        var bodyPose = Simulation.Bodies[tractor.Body].Pose;
        Line($"Speed {Simulation.Bodies[tractor.Body].Velocity.Linear.Length() * 3.6f:0} km/h");
        DrawSkidMarks(renderer);
        for (int i = 0; soft && i < wheels.Length; ++i)
        {
            var wheel = Simulation.Bodies[wheels[i]].Pose;
            var description = tireDescriptions[i];
            var outward = QuaternionEx.Transform(i % 2 == 0 ? Vector3.UnitX : -Vector3.UnitX, bodyPose.Orientation);
            forces.Clear();
            tires.GetForces(wheels[i], SubstepDuration, forces);
            float normal = 0, friction = 0, load = 0;
            var slip = "no contact";
            foreach (var force in forces)
            {
                normal += force.Normal;
                friction += MathF.Sqrt(force.Longitudinal * force.Longitudinal + force.Lateral * force.Lateral);
                //Next to the wheel, where it is not hidden.
                var start = wheel.Position + force.Offset;
                start += outward * (description.Width * 0.5f + 0.08f - Vector3.Dot(force.Offset, outward));
                DrawArrow(renderer, start, force.Force * (0.5f / description.ReferenceLoad), Vector3.Lerp(new Vector3(0.2f, 0.9f, 0.2f), new Vector3(1, 0.1f, 0.05f), SmoothStep(force.GripUse)));
                if (force.Normal > load)
                {
                    load = force.Normal;
                    slip = $"grip used {force.GripUse * 100:0}%, spinning or braking slip {MathF.Abs(force.LongitudinalSlipSpeed):0.0} m/s, side slip {MathF.Abs(force.LateralSlipSpeed):0.0} m/s";
                }
            }
            Line($"{wheelNames[i]}: {forces.Count} {(forces.Count == 1 ? "patch" : "patches")}, normal force {normal:0} N, friction {friction:0} N, {slip}");
            if (showPressure)
                DrawPressure(renderer, wheels[i], wheel.Position + new Vector3(0, i < 2 ? 1.95f : 1.55f, 0) + outward * (i < 2 ? 0.3f : 0.5f));
        }
        tractor.DrawGears(Simulation, renderer, gears);
        base.Render(renderer, camera, input, text, font);
    }

    protected override void OnDispose()
    {
        tires.Dispose();
        base.OnDispose();
    }
}
