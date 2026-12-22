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
/// Shows the <see cref="Differential"/> constraint: three driven axles on stands whose wheels can be grabbed and stopped with the mouse, and a rear wheel drive car.
/// </summary>
public class DifferentialSandboxDemo : Demo
{
    public struct Stand
    {
        public string Name;
        public BodyHandle Left;
        public BodyHandle Right;
        public BodyHandle Input;
        public ConstraintHandle Differential;
    }

    readonly Stand[] stands = new Stand[3];
    public ReadOnlySpan<Stand> Stands => stands;
    RearWheelDriveCar car;
    CollidableProperty<CarBodyProperties> properties;
    float steering;
    int lockMode;
    bool leftOnIce, rightOnIce;

    const float StandRatio = 4;
    const float GripFriction = 1.5f;
    const float IceFriction = 0.05f;
    static readonly string[] lockNames = { "open", "limited slip", "locked" };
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

    Stand AddStand(string name, Vector3 position, float preload, float bias)
    {
        var frame = Simulation.Bodies.Add(BodyDescription.CreateKinematic(position, Simulation.Shapes.Add(new Box(0.8f, 0.8f, 0.8f)), 0.01f));
        ref var frameProperties = ref properties.Allocate(frame);
        frameProperties = new CarBodyProperties { Friction = 1, Filter = new SubgroupCollisionFilter(frame.Value, 0) };
        var frameFilter = frameProperties.Filter;
        Stand stand;
        stand.Name = name;
        stand.Left = AddShaft(frame, position, new Vector3(-1, 0, 0), Vector3.UnitX, 1, 0.3f, 1, ref frameFilter, 1);
        stand.Right = AddShaft(frame, position, new Vector3(1, 0, 0), Vector3.UnitX, 1, 0.3f, 1, ref frameFilter, 2);
        stand.Input = AddShaft(frame, position, new Vector3(0, 0, 0.9f), Vector3.UnitZ, 0.2f, 0.8f, 0.5f, ref frameFilter, 3);
        properties[frame].Filter = frameFilter;
        stand.Differential = Simulation.Solver.Add(stand.Left, stand.Right, stand.Input, frame,
            new Differential(Vector3.UnitY, Vector3.UnitY, Vector3.UnitY, StandRatio) { LockPreload = preload, LockBias = bias });
        Simulation.Solver.Add(stand.Input, frame, new AngularAxisMotor { LocalAxisA = Vector3.UnitY, TargetVelocity = 20, Settings = new MotorSettings(2, 1e-3f) });
        return stand;
    }

    public override void Initialize(ContentArchive content, Camera camera)
    {
        camera.Position = new Vector3(0, 5, 14);
        camera.Yaw = 0;
        camera.Pitch = -0.2f;

        properties = new CollidableProperty<CarBodyProperties>();
        Simulation = Simulation.Create(BufferPool, new CarCallbacks { Properties = properties }, new DemoPoseIntegratorCallbacks(new Vector3(0, -10, 0)), new SolveDescription(4, 8));

        for (int i = 0; i < stands.Length; ++i)
        {
            stands[i] = AddStand(lockNames[i], new Vector3((i - 1) * 5, 2.5f, 0), lockSettings[i].Preload, lockSettings[i].Bias);
        }
        car = RearWheelDriveCar.Create(Simulation, properties, new RigidPose(new Vector3(0, 1, -12), QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.PI)));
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
                car.SetLock(Simulation, lockSettings[lockMode].Preload, lockSettings[lockMode].Bias);
            }
            if (input.WasPushed(Key.Number4))
                leftOnIce = !leftOnIce;
            if (input.WasPushed(Key.Number5))
                rightOnIce = !rightOnIce;
            properties[car.Car.BackLeftWheel.Wheel].Friction = leftOnIce ? IceFriction : GripFriction;
            properties[car.Car.BackRightWheel.Wheel].Friction = rightOnIce ? IceFriction : GripFriction;

            var drive = (input.IsDown(Key.Up) ? 1 : 0) - (input.IsDown(Key.Down) ? 1 : 0);
            var steeringTarget = ((input.IsDown(Key.Right) ? 1 : 0) - (input.IsDown(Key.Left) ? 1 : 0)) * 0.5f;
            var steeringChange = 2 * dt;
            steering += Math.Clamp(steeringTarget - steering, -steeringChange, steeringChange);
            if (drive != 0 || steeringTarget != 0)
                Simulation.Awakener.AwakenBody(car.Car.Body);
            if (Simulation.Bodies[car.Car.Body].Awake)
            {
                car.SetEngine(Simulation, drive * 150, drive != 0 ? 3 : 0.1f);
                car.Car.Steer(Simulation, car.Car.FrontLeftWheel, steering);
                car.Car.Steer(Simulation, car.Car.FrontRightWheel, steering);
            }
        }
        base.Update(window, camera, input, dt);
    }

    float GetSpin(BodyHandle shaft)
    {
        var body = Simulation.Bodies[shaft];
        QuaternionEx.TransformUnitY(body.Pose.Orientation, out var axis);
        return Vector3.Dot(body.Velocity.Angular, axis);
    }

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        //Demo.Update takes timesteps of 1/144 of a second.
        var substepDuration = 1f / (144 * Simulation.Solver.SubstepCount);
        var y = renderer.Surface.Resolution.Y - 150f;
        void Line(string line)
        {
            renderer.TextBatcher.Write(text.Clear().Append(line), new Vector2(20, y), 16, Vector3.One, font);
            y += 20;
        }
        Line("Grab a wheel on a stand with the mouse to load one side of its differential.");
        Line("Car: arrow keys to drive, 1/2/3 for open/limited slip/locked, 4/5 to put the left/right rear wheel on ice.");
        foreach (var stand in stands)
        {
            var torques = DifferentialTorques.Read(Simulation, stand.Differential, substepDuration);
            Line($"{stand.Name}: speed left {GetSpin(stand.Left):0.0}, right {GetSpin(stand.Right):0.0}, input {GetSpin(stand.Input):0.0}; torque left {torques.OutputA:0.00}, right {torques.OutputB:0.00}, input load {torques.InputLoad:0.00}");
        }
        var carTorques = DifferentialTorques.Read(Simulation, car.Differential, substepDuration);
        Line($"car ({lockNames[lockMode]}): speed left {car.GetWheelSpin(Simulation, car.Car.BackLeftWheel.Wheel):0.0}{(leftOnIce ? " (ice)" : "")}, right {car.GetWheelSpin(Simulation, car.Car.BackRightWheel.Wheel):0.0}{(rightOnIce ? " (ice)" : "")}; " +
            $"torque left {carTorques.OutputA:0.00}, right {carTorques.OutputB:0.00}, input load {carTorques.InputLoad:0.00}");
        base.Render(renderer, camera, input, text, font);
    }
}
