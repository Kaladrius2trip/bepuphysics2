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
using OpenTK.Input;

namespace Demos.Demos.Cars;

/// <summary>
/// Two cars whose rear axles are driven through the physics differential constraints (see <see cref="RearDifferentialCar"/>).
/// The left car has an OPEN differential, the right car a LOCKED axle; on both, the right rear wheel has very little
/// friction. Hold W to drive (S to reverse). The open car's slippery wheel spins away while the car barely moves - the classic
/// "one wheel on ice" - whereas the locked car drives off the gripping wheel. The live readout shows each car's rear wheel
/// speeds so the difference is obvious even before they pull apart.
/// </summary>
public class DifferentialCarDemo : Demo
{
    RearDifferentialCar.Handles openCar;
    RearDifferentialCar.Handles lockedCar;

    const float EngineSpeed = 60f;
    const float EngineForce = 8f;

    public override void Initialize(ContentArchive content, Camera camera)
    {
        camera.Position = new Vector3(0, 6, -16);
        camera.Yaw = 0;
        camera.Pitch = -0.2f;

        var properties = new CollidableProperty<CarBodyProperties>();
        Simulation = Simulation.Create(BufferPool, new CarCallbacks { Properties = properties }, new DemoPoseIntegratorCallbacks(new Vector3(0, -10, 0)), new SolveDescription(8, 4));

        var bodyShape = new Box(1.85f, 0.7f, 4.73f);
        var bodyInertia = bodyShape.ComputeInertia(10f);
        var bodyShapeIndex = Simulation.Shapes.Add(bodyShape);
        var wheelShape = new Cylinder(0.4f, 0.18f);
        var wheelInertia = wheelShape.ComputeInertia(0.25f);
        var wheelShapeIndex = Simulation.Shapes.Add(wheelShape);

        const float slip = 0.05f;
        //The cars face away from the camera.
        var orientation = QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.PI);
        openCar = RearDifferentialCar.Add(Simulation, properties, new RigidPose(new Vector3(-4, 1.2f, 0), orientation), false, slip, bodyShapeIndex, bodyInertia, wheelShapeIndex, wheelInertia);
        lockedCar = RearDifferentialCar.Add(Simulation, properties, new RigidPose(new Vector3(4, 1.2f, 0), orientation), true, slip, bodyShapeIndex, bodyInertia, wheelShapeIndex, wheelInertia);

        Simulation.Statics.Add(new StaticDescription(new Vector3(0, -0.5f, 0), Simulation.Shapes.Add(new Box(2000, 1, 2000))));
    }

    public override void Update(Window window, Camera camera, Input input, float dt)
    {
        var forward = input != null && input.IsDown(Key.W);
        var reverse = input != null && input.IsDown(Key.S);
        var speed = forward ? EngineSpeed : reverse ? -EngineSpeed : 0f;
        var force = forward || reverse ? EngineForce : 0.25f;
        RearDifferentialCar.Drive(Simulation, openCar.Engine, speed, force);
        RearDifferentialCar.Drive(Simulation, lockedCar.Engine, speed, force);
        base.Update(window, camera, input, dt);
    }

    float WheelSpin(in WheelHandles wheel) => RearDifferentialCar.GetWheelSpeed(Simulation, wheel);

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        var openMid = Simulation.Bodies[openCar.Car.Body].Pose.Position;
        var lockedMid = Simulation.Bodies[lockedCar.Car.Body].Pose.Position;
        var midpoint = (openMid + lockedMid) * 0.5f;
        camera.Position = midpoint + new Vector3(0, 3, 0) + camera.Backward * 16;

        var y = renderer.Surface.Resolution.Y - 84;
        void Line(string s)
        {
            renderer.TextBatcher.Write(text.Clear().Append(s), new Vector2(20, y), 16, new Vector3(1, 1, 1), font);
            y += 22;
        }
        Line("Rear-axle differential. Hold W to drive (S reverse). Right rear wheel of each car is on ice.");
        Line($"OPEN   diff  - rear wheels: left {WheelSpin(openCar.Car.BackLeftWheel):0.0}  right {WheelSpin(openCar.Car.BackRightWheel):0.0}  (power goes to the wheel on ice, so the car barely moves)");
        Line($"LOCKED axle  - rear wheels: left {WheelSpin(lockedCar.Car.BackLeftWheel):0.0}  right {WheelSpin(lockedCar.Car.BackRightWheel):0.0}  (both turn alike, so the gripping wheel drives the car)");
        base.Render(renderer, camera, input, text, font);
    }
}
