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
/// The upper row of stands uses the simpler <see cref="DifferentialMotor"/>, which has no input shaft, with the same lock settings.
/// </summary>
public class DifferentialSandboxDemo : Demo
{
    DifferentialStands stands;
    public ReadOnlySpan<DifferentialStands.Stand> Stands => stands.All;
    Tractor tractor;
    DifferentialGears gears;
    CollidableProperty<CarBodyProperties> properties;
    float steering;
    int lockMode;
    bool leftOnIce, rightOnIce, followTractor;

    const float GripFriction = 1.5f;
    const float IceFriction = 0.05f;
    public override void Initialize(ContentArchive content, Camera camera)
    {
        camera.Position = new Vector3(0, 5, 14);
        camera.Yaw = 0;
        camera.Pitch = 0.1f;

        properties = new CollidableProperty<CarBodyProperties>();
        Simulation = Simulation.Create(BufferPool, new CarCallbacks { Properties = properties }, new DemoPoseIntegratorCallbacks(new Vector3(0, -10, 0)), new SolveDescription(4, 8));

        stands = new DifferentialStands(Simulation, properties, new RigidPose(new Vector3(-3, 0, 0)));
        //The tractor stands with its back to the camera, so the differential is in view.
        tractor = Tractor.Create(Simulation, BufferPool, properties, new RigidPose(new Vector3(7, Tractor.RideHeight, 3), QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.PI)));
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
                tractor.SetLock(Simulation, DifferentialStands.LockSettings[lockMode].Preload, DifferentialStands.LockSettings[lockMode].Bias);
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

    /// <summary>
    /// Writes centered lines above a point of the scene. The text shrinks with distance like the objects around it.
    /// </summary>
    internal static void DrawLabel(Renderer renderer, Camera camera, TextBuilder text, Font font, Vector3 position, float lineHeight, Vector3 color, params ReadOnlySpan<string> lines)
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
        var substepDuration = TimestepDuration / Simulation.Solver.SubstepCount;
        var y = renderer.Surface.Resolution.Y - 250f;
        void Line(string line)
        {
            renderer.TextBatcher.Write(text.Clear().Append(line), new Vector2(20, y), 16, Vector3.One, font);
            y += 20;
        }
        Line("Grab a wheel on a stand with the mouse to load one side of its differential.");
        Line("Tractor: arrow keys to drive, 1/2/3 for open/limited slip/locked, 4/5 to put the left/right rear wheel on ice.");
        Line(followTractor ? "Camera: locked on the tractor, mouse to look around it, C to fly freely again." : "Camera: free, C to lock it on the tractor.");
        Line("Gears of the tractor: red - driveshaft, yellow - ring gear and cage, green - spider gears, blue/white - left/right half shaft.");
        stands.DrawLabels(renderer, camera, text, font);
        foreach (var stand in stands.All)
        {
            var torques = stands.ReadTorques(stand, substepDuration);
            var inputText = stand.HasInputShaft ? $", input {stands.GetSpin(stand.Input):0.0}" : "";
            Line($"{stand.Name}: speed left {stands.GetSpin(stand.Left):0.0}, right {stands.GetSpin(stand.Right):0.0}{inputText}; torque left {torques.OutputA:0.00}, right {torques.OutputB:0.00}, {(stand.HasInputShaft ? "input load" : "motor")} {torques.InputLoad:0.00}");
        }
        var leftSpin = tractor.GetWheelSpin(Simulation, tractor.BackLeftWheel.Wheel);
        var rightSpin = tractor.GetWheelSpin(Simulation, tractor.BackRightWheel.Wheel);
        DrawLabel(renderer, camera, text, font, Simulation.Bodies[tractor.Body].Pose.Position + new Vector3(0, 1.5f, 0), 0.19f, new Vector3(1, 0.8f, 0.2f),
            $"TRACTOR: {DifferentialStands.LockNames[lockMode]}", $"left {leftSpin:0.0}{(leftOnIce ? " (ice)" : "")}, right {rightSpin:0.0}{(rightOnIce ? " (ice)" : "")} rad/s");
        tractor.DrawGears(Simulation, renderer, gears);
        var tractorTorques = DifferentialTorques.Read(Simulation, tractor.Differential, substepDuration);
        Line($"tractor ({DifferentialStands.LockNames[lockMode]}): speed left {leftSpin:0.0}{(leftOnIce ? " (ice)" : "")}, right {rightSpin:0.0}{(rightOnIce ? " (ice)" : "")}; " +
            $"torque left {tractorTorques.OutputA:0.00}, right {tractorTorques.OutputB:0.00}, input load {tractorTorques.InputLoad:0.00}");
        base.Render(renderer, camera, input, text, font);
    }
}
