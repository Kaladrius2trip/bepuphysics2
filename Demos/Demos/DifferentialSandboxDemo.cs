using System;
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
/// Shows the <see cref="Differential"/> constraint: three driven axles on stands whose wheels can be grabbed and stopped with the mouse, and a rear wheel drive tractor with a visible differential.
/// A fourth stand uses the simpler <see cref="DifferentialMotor"/>, which has no input shaft.
/// </summary>
public class DifferentialSandboxDemo : Demo
{
    public struct Stand
    {
        public string Name;
        public BodyHandle Left;
        public BodyHandle Right;
        /// <summary>
        /// Input shaft. Not used if the stand is driven by a <see cref="DifferentialMotor"/>.
        /// </summary>
        public BodyHandle Input;
        public bool HasInputShaft;
        public ConstraintHandle Differential;
    }

    readonly Stand[] stands = new Stand[4];
    public ReadOnlySpan<Stand> Stands => stands;
    Tractor tractor;
    DifferentialGears gears;
    CollidableProperty<CarBodyProperties> properties;
    float steering;
    int lockMode;
    bool leftOnIce, rightOnIce, followTractor;

    const float StandRatio = 4;
    const float GripFriction = 1.5f;
    const float IceFriction = 0.05f;
    static readonly string[] lockNames = { "open", "limited slip", "locked" };
    static readonly string[][] lockLabels =
    {
        new[] { "OPEN", "LockPreload = 0, LockBias = 0", "Both wheels always get equal torque.", "Stop one: the other turns twice as fast." },
        new[] { "LIMITED SLIP", "LockPreload = 0.2, LockBias = 0.3", "Friction sends more torque to the slower wheel.", "Stop one: the other still turns, but drags on it." },
        new[] { "LOCKED", "LockPreload = max", "Both wheels are forced to the same speed.", "Stop one: the other stops too." },
        new[] { "MOTOR, NO INPUT SHAFT", "DifferentialMotor: 5 rad/s, torque 8", "Open: same behavior, two bodies and a motor setting.", "Stop one: the other turns twice as fast." },
    };
    static readonly (float Preload, float Bias)[] lockSettings = { (0, 0), (0.2f, 0.3f), (float.MaxValue, 0) };

    BodyHandle AddShaft(BodyHandle frame, Vector3 framePosition, Vector3 offset, Vector3 axis, float radius, float length, float mass, ref SubgroupCollisionFilter frameFilter, int filterId)
    {
        //Cylinders are aligned with their local Y axis.
        var shape = new Cylinder(radius, length);
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, axis, out var orientation);
        var shaft = Simulation.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(framePosition + offset, orientation), shape.ComputeInertia(mass), Simulation.Shapes.Add(shape), 0.01f));
        Simulation.Solver.Add(frame, shaft, new Hinge
        {
            LocalOffsetA = offset,
            LocalHingeAxisA = axis,
            LocalHingeAxisB = Vector3.UnitY,
            SpringSettings = new SpringSettings(30, 1)
        });
        ref var shaftProperties = ref properties.Allocate(shaft);
        shaftProperties = new CarBodyProperties { Friction = 1, Filter = new SubgroupCollisionFilter(frame.Value, filterId) };
        SubgroupCollisionFilter.DisableCollision(ref shaftProperties.Filter, ref frameFilter);
        return shaft;
    }

    Stand AddStand(string name, Vector3 position, bool hasInputShaft, float preload = 0, float bias = 0)
    {
        var frame = Simulation.Bodies.Add(BodyDescription.CreateKinematic(position, Simulation.Shapes.Add(new Box(0.8f, 0.8f, 0.8f)), 0.01f));
        ref var frameProperties = ref properties.Allocate(frame);
        frameProperties = new CarBodyProperties { Friction = 1, Filter = new SubgroupCollisionFilter(frame.Value, 0) };
        var frameFilter = frameProperties.Filter;
        Stand stand = default;
        stand.Name = name;
        stand.Left = AddShaft(frame, position, new Vector3(-1, 0, 0), Vector3.UnitX, 1, 0.3f, 1, ref frameFilter, 1);
        stand.Right = AddShaft(frame, position, new Vector3(1, 0, 0), Vector3.UnitX, 1, 0.3f, 1, ref frameFilter, 2);
        stand.HasInputShaft = hasInputShaft;
        if (hasInputShaft)
            stand.Input = AddShaft(frame, position, new Vector3(0, 0, 0.9f), Vector3.UnitZ, 0.2f, 0.8f, 0.5f, ref frameFilter, 3);
        properties[frame].Filter = frameFilter;
        if (!hasInputShaft)
        {
            //Same speed and torque at the wheels as the other stands get through their input shafts.
            stand.Differential = Simulation.Solver.Add(stand.Left, stand.Right, frame,
                new DifferentialMotor(Vector3.UnitY, Vector3.UnitY, 20 / StandRatio, new MotorSettings(2 * StandRatio, 1e-3f)) { LockPreload = preload, LockBias = bias });
            return stand;
        }
        stand.Differential = Simulation.Solver.Add(stand.Left, stand.Right, stand.Input, frame,
            new Differential(Vector3.UnitY, Vector3.UnitY, Vector3.UnitY, StandRatio) { LockPreload = preload, LockBias = bias });
        Simulation.Solver.Add(stand.Input, frame, new AngularAxisMotor { LocalAxisA = Vector3.UnitY, TargetVelocity = 20, Settings = new MotorSettings(2, 1e-3f) });
        return stand;
    }

    public override void Initialize(ContentArchive content, Camera camera)
    {
        camera.Position = new Vector3(0, 5, 14);
        camera.Yaw = 0;
        camera.Pitch = 0.1f;

        properties = new CollidableProperty<CarBodyProperties>();
        Simulation = Simulation.Create(BufferPool, new CarCallbacks { Properties = properties }, new DemoPoseIntegratorCallbacks(new Vector3(0, -10, 0)), new SolveDescription(4, 8));

        for (int i = 0; i < lockNames.Length; ++i)
        {
            stands[i] = AddStand(lockNames[i], new Vector3(i * 5 - 10.5f, 2.5f, 0), true, lockSettings[i].Preload, lockSettings[i].Bias);
        }
        stands[3] = AddStand("motor, no input shaft", new Vector3(4.5f, 2.5f, 0), false);
        //The tractor stands with its back to the camera, so the differential is in view.
        tractor = Tractor.Create(Simulation, BufferPool, properties, new RigidPose(new Vector3(8.5f, Tractor.RideHeight, 3), QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.PI)));
        gears = new DifferentialGears(BufferPool);
        Simulation.Statics.Add(new StaticDescription(new Vector3(0, -0.5f, 0), Simulation.Shapes.Add(new Box(2000, 1, 2000))));
    }

    public override void Update(Window window, Camera camera, Input input, float dt)
    {
        if (input != null)
        {
            var newLockMode = input.WasPushed(Key.Number1) ? 0 : input.WasPushed(Key.Number2) ? 1 : input.WasPushed(Key.Number3) ? 2 : lockMode;
            if (newLockMode != lockMode)
            {
                lockMode = newLockMode;
                tractor.SetLock(Simulation, lockSettings[lockMode].Preload, lockSettings[lockMode].Bias);
            }
            if (input.WasPushed(Key.Number4))
                leftOnIce = !leftOnIce;
            if (input.WasPushed(Key.C))
                followTractor = !followTractor;
            if (input.WasPushed(Key.Number5))
                rightOnIce = !rightOnIce;
            properties[tractor.BackLeftWheel.Wheel].Friction = leftOnIce ? IceFriction : GripFriction;
            properties[tractor.BackRightWheel.Wheel].Friction = rightOnIce ? IceFriction : GripFriction;

            var drive = (input.IsDown(Key.Up) ? 1 : 0) - (input.IsDown(Key.Down) ? 1 : 0);
            var steeringTarget = ((input.IsDown(Key.Left) ? 1 : 0) - (input.IsDown(Key.Right) ? 1 : 0)) * 0.5f;
            var steeringChange = 2 * dt;
            steering += Math.Clamp(steeringTarget - steering, -steeringChange, steeringChange);
            if (drive != 0 || steeringTarget != 0)
                Simulation.Awakener.AwakenBody(tractor.Body);
            if (Simulation.Bodies[tractor.Body].Awake)
            {
                tractor.SetEngine(Simulation, drive * 60, drive != 0 ? 10 : 0.5f);
                tractor.Steer(Simulation, steering);
            }
        }
        base.Update(window, camera, input, dt);
        tractor.UpdateGears(Simulation);
        if (followTractor)
            camera.Position = Simulation.Bodies[tractor.Body].Pose.Position + new Vector3(0, 0.5f, 0) + camera.Backward * 5;
    }

    float GetSpin(BodyHandle shaft)
    {
        var body = Simulation.Bodies[shaft];
        QuaternionEx.TransformUnitY(body.Pose.Orientation, out var axis);
        return Vector3.Dot(body.Velocity.Angular, axis);
    }

    /// <summary>
    /// Writes centered lines above a point of the scene. The text shrinks with distance like the objects around it.
    /// </summary>
    static void DrawLabel(Renderer renderer, Camera camera, TextBuilder text, Font font, Vector3 position, float lineHeight, Vector3 color, params ReadOnlySpan<string> lines)
    {
        Vector2 resolution = renderer.Surface.Resolution;
        var offset = position - camera.Position;
        var depth = Vector3.Dot(offset, camera.Forward);
        if (depth < camera.NearClip)
            return;
        var pixelsPerUnit = resolution.Y / (2 * depth * MathF.Tan(camera.FieldOfView * 0.5f));
        var location = resolution * 0.5f + pixelsPerUnit * new Vector2(Vector3.Dot(offset, camera.Right), -Vector3.Dot(offset, camera.Up));
        var height = MathF.Min(60, lineHeight * pixelsPerUnit);
        if (height < 6)
            return;
        for (int i = 0; i < lines.Length; ++i)
        {
            //The first line is the title.
            var size = i == 0 ? height * 1.5f : height;
            text.Clear().Append(lines[i]);
            var start = new Vector2(location.X - GlyphBatch.MeasureLength(lines[i], font, size) * 0.5f, location.Y - (lines.Length - 1 - i) * height * 1.2f);
            if (start.X >= 0 && start.X < resolution.X && start.Y >= size && start.Y < resolution.Y)
                renderer.TextBatcher.Write(text, start, size, i == 0 ? color : Vector3.One, font);
        }
    }

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        //Demo.Update takes timesteps of 1/144 of a second.
        var substepDuration = 1f / (144 * Simulation.Solver.SubstepCount);
        var y = renderer.Surface.Resolution.Y - 210f;
        void Line(string line)
        {
            renderer.TextBatcher.Write(text.Clear().Append(line), new Vector2(20, y), 16, Vector3.One, font);
            y += 20;
        }
        Line("Grab a wheel on a stand with the mouse to load one side of its differential.");
        Line("Tractor: arrow keys to drive, 1/2/3 for open/limited slip/locked, 4/5 to put the left/right rear wheel on ice.");
        Line(followTractor ? "Camera: locked on the tractor, mouse to look around it, C to fly freely again." : "Camera: free, C to lock it on the tractor.");
        Line("Gears of the tractor: red - driveshaft, yellow - ring gear and cage, green - spider gears, blue/white - left/right half shaft.");
        for (int i = 0; i < stands.Length; ++i)
        {
            var stand = stands[i];
            DrawLabel(renderer, camera, text, font, Simulation.Bodies[stand.Left].Pose.Position + new Vector3(1, 1.3f, 0), 0.19f, new Vector3(1, 0.8f, 0.2f), lockLabels[i]);
            var torques = stand.HasInputShaft ? DifferentialTorques.Read(Simulation, stand.Differential, substepDuration) : DifferentialTorques.ReadMotor(Simulation, stand.Differential, substepDuration);
            var inputText = stand.HasInputShaft ? $", input {GetSpin(stand.Input):0.0}" : "";
            Line($"{stand.Name}: speed left {GetSpin(stand.Left):0.0}, right {GetSpin(stand.Right):0.0}{inputText}; torque left {torques.OutputA:0.00}, right {torques.OutputB:0.00}, {(stand.HasInputShaft ? "input load" : "motor")} {torques.InputLoad:0.00}");
        }
        var leftSpin = tractor.GetWheelSpin(Simulation, tractor.BackLeftWheel.Wheel);
        var rightSpin = tractor.GetWheelSpin(Simulation, tractor.BackRightWheel.Wheel);
        DrawLabel(renderer, camera, text, font, Simulation.Bodies[tractor.Body].Pose.Position + new Vector3(0, 1.5f, 0), 0.19f, new Vector3(1, 0.8f, 0.2f),
            $"TRACTOR: {lockNames[lockMode]}", $"left {leftSpin:0.0}{(leftOnIce ? " (ice)" : "")}, right {rightSpin:0.0}{(rightOnIce ? " (ice)" : "")} rad/s");
        tractor.DrawGears(Simulation, renderer, gears);
        var tractorTorques = DifferentialTorques.Read(Simulation, tractor.Differential, substepDuration);
        Line($"tractor ({lockNames[lockMode]}): speed left {leftSpin:0.0}{(leftOnIce ? " (ice)" : "")}, right {rightSpin:0.0}{(rightOnIce ? " (ice)" : "")}; " +
            $"torque left {tractorTorques.OutputA:0.00}, right {tractorTorques.OutputB:0.00}, input load {tractorTorques.InputLoad:0.00}");
        base.Render(renderer, camera, input, text, font);
    }
}
