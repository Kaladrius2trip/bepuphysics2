using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;
using DemoUtilities;
using Demos.Demos.Cars;
using OpenTK.Input;

namespace Demos.Demos.Vehicles;

public sealed class RcCarVehicle : Vehicle
{
    readonly KinematicRcCar car;
    readonly RcCarModel model;
    static readonly VehicleView[] views =
    {
        new("behind", new(0, 0.5f, 0), 8, -0.5f, 0.3f),
        new("steering", new(0.1f, 0, 1.15f), 3.1f, MathF.PI - 0.55f, 0.75f, true),
        new("rear axle", new(0, 0, -1.3f), 3.4f, 0.5f, 0.45f, true),
        new("wheel", new(1.5f, 0, 1.4f), 2.8f, MathF.PI * 0.5f + 0.45f, 0.08f, true),
    };
    static readonly float[] stiffnesses = { 0.05f, 0.07f, 0.1f, 0.15f, 0.2f, 0.3f, 0.5f, 0.7f, 1 }, dampings = { 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.7f, 1, 1.5f };

    public RcCarVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires) : base(simulation, tires, new RcCourse())
    {
        car = new KinematicRcCar(simulation, pool, properties, Course.GetPose(0, RideHeight));
        model = new RcCarModel(car, simulation, pool);
        SetSoft(true);
    }

    public override string Name => "RC CAR";
    public override BodyHandle Chassis => car.Chassis;
    public override IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Bodies => car.Parts;
    public override BodyHandle GetWheel(int index) => car.GetWheel(index);
    protected override TireDescription GetTireDescription(int index) => car.CreateTireDescription();
    public override float RideHeight => RcCar.RideHeight;
    public override float WheelBase => 2 * RcCar.HalfBase;
    public override float MaximumSteeringAngle => RcCar.MaximumServoAngle;
    public override float SteeringSpeed => 50;
    public override float ThrottleGain => 0.12f;
    public override ReadOnlySpan<VehicleView> Views => views;

    public override void Drive(float throttle, float steeringAngle, bool brake, float dt)
    {
        car.Steer(steeringAngle, dt);
        car.Drive(throttle, brake);
    }

    public override void Place(in RigidPose pose) => car.Place(pose);
    public override void RecordPoses() => car.RecordPoses();
    public override void Interpolate(PoseHistory poses) => model.Interpolate(car.Body.Awake ? poses.Weight : 1);
    public override RigidPose DrawnPose => model.GetPose(RcCarPart.Chassis);

    public override void Draw(Renderer renderer, bool showBody)
    {
        model.ShowBody = showBody;
        model.Draw(renderer, tires, Soft);
    }

    public override void HandleInput(Input input)
    {
        int stiffness = (input.WasPushed(Key.Number6) ? 1 : 0) - (input.WasPushed(Key.Number5) ? 1 : 0), damping = (input.WasPushed(Key.Number8) ? 1 : 0) - (input.WasPushed(Key.Number7) ? 1 : 0);
        if (stiffness != 0 || damping != 0)
            car.SetSuspension(StepValue(stiffnesses, car.SuspensionStiffness, stiffness), StepValue(dampings, car.SuspensionDamping, damping));
    }

    public override void GetStatus(List<string> lines) =>
        lines.Add($"5/6: springs softer/stiffer (now {car.SuspensionStiffness:0.##}), 7/8: less/more damping (now {car.SuspensionDamping:0.##}).");

    public override void GetLabels(int view, Action<Vector3, string> add)
    {
        if (view == 1)
        {
            add(RcCar.ServoAxle + new Vector3(0.05f, 0.45f, -0.1f), "servo");
            add(RcCar.CrankAxle + new Vector3(0.05f, 0.35f, 0), "crank");
            add(new Vector3(-0.75f, 0.3f, 1.35f), "tie rod");
            add(new Vector3(0, 0.12f, RcCar.HalfBase), "front differential");
        }
        else if (view == 2)
        {
            add(new Vector3(0, 0.12f, -RcCar.HalfBase), "rear differential");
            add(new Vector3(0, 0.3f, RcCar.CenterDifferential.Z), "center differential");
            add(new Vector3(-0.3f, 0.45f, -0.6f), "motor");
        }
    }
}

public sealed class TractorVehicle : Vehicle
{
    /// <summary>
    /// The scene uses 10 cm as its unit. The mass lies between that of the monster truck and that of the remote controlled car.
    /// </summary>
    const float Scale = 10, MassScale = 15;
    const float GripFriction = 1, IceFriction = 0.05f;

    Tractor tractor;
    readonly CollidableProperty<CarBodyProperties> properties;
    readonly DifferentialGears gears;
    readonly TireDescription[] tireDescriptions = new TireDescription[4];
    readonly SoftTireModel[] tireModels = new SoftTireModel[2];
    readonly PaintedMesh[] rims = new PaintedMesh[2];
    readonly List<(BodyHandle Body, RigidPose Pose)> bodies = new();
    Func<BodyHandle, RigidPose> getPose;
    float steering;
    int lockMode;
    bool leftOnIce, rightOnIce;

    static readonly Vector3 green = new(0.03f, 0.25f, 0.05f), dark = new(0.05f), yellow = new(0.85f, 0.6f, 0.02f), metal = new(0.35f, 0.36f, 0.38f);
    //In the order of the boxes in Tractor.CreateFrame.
    static readonly Vector3[] frameColors = { dark, dark, green, dark, dark, dark, dark, yellow, yellow, metal, dark };
    //The rails, the front axle and the beam under the seat stay when the body is hidden.
    static readonly bool[] isBody = { false, false, true, false, false, false, true, true, true, true, true };

    static readonly VehicleView[] views =
    {
        new("behind", new(0, 3, 0), 60, -0.5f, 0.25f),
        new("differential", new(0, -1.5f, -11), 26, 0.35f, 0.35f),
        new("wheel", new(8.5f, -1.5f, -11), 28, MathF.PI * 0.5f + 0.4f, 0.1f),
    };

    public TractorVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires) : base(simulation, tires, Arena.TractorCourse)
    {
        this.properties = properties;
        tractor = Tractor.Create(simulation, pool, properties, Course.GetPose(0, RideHeight), Scale, MassScale);
        tractor.AddBearingFriction(simulation);
        gears = new DifferentialGears(pool);
        bodies.Add((tractor.Body, simulation.Bodies[tractor.Body].Pose));
        bodies.Add((tractor.Driveshaft, simulation.Bodies[tractor.Driveshaft].Pose));
        for (int i = 0; i < 4; ++i)
        {
            var wheel = tractor.GetWheel(i);
            bodies.Add((wheel, simulation.Bodies[wheel].Pose));
            properties[wheel].Friction = GripFriction;
            tireDescriptions[i] = tractor.CreateTireDescription(i);
        }
        for (int i = 0; i < 2; ++i)
        {
            var description = tireDescriptions[i * 2];
            tireModels[i] = new SoftTireModel(description, new SoftTireModel.Tread(i == 0 ? 20 : 24, description.Radius * 0.05f, 0.8f));
            rims[i] = RcCarModel.BuildRim(description.RimRadius, description.Width * 0.5f, 8, yellow).Build(pool, 5);
        }
        SetSoft(true);
        getPose = handle => simulation.Bodies[handle].Pose;
    }

    public override string Name => "TRACTOR";
    public override BodyHandle Chassis => tractor.Body;
    public override IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Bodies => bodies;
    public override BodyHandle GetWheel(int index) => tractor.GetWheel(index);
    protected override TireDescription GetTireDescription(int index) => tireDescriptions[index];
    public override float RideHeight => Tractor.RideHeight * Scale;
    public override float WheelBase => 24;
    public override float MaximumSteeringAngle => 0.5f;
    public override float SteeringSpeed => 100;
    public override float ThrottleGain => 0.08f;
    public override ReadOnlySpan<VehicleView> Views => views;

    public override void Drive(float throttle, float steeringAngle, bool brake, float dt)
    {
        //On dry ground, full power can lift the front wheels. A driver would ease off before the tractor falls on its back.
        if (throttle > 0 && QuaternionEx.Transform(Vector3.UnitZ, Body.Pose.Orientation).Y > 0.45f)
            throttle = 0;
        tractor.SetEngine(simulation, brake ? 0 : MathF.Sign(throttle) * 60, brake ? 30 : throttle == 0 ? 0.5f : 10 * MathF.Abs(throttle));
        var next = steering + Math.Clamp(steeringAngle - steering, -2 * dt, 2 * dt);
        if (next == steering)
            return;
        steering = next;
        tractor.Steer(simulation, steering);
    }

    public override void Place(in RigidPose pose)
    {
        Move(simulation, bodies, pose);
        steering = 0;
        tractor.Steer(simulation, 0);
    }

    public override void Interpolate(PoseHistory poses)
    {
        getPose = poses.Get;
        tractor.UpdateGears(getPose);
    }

    public override RigidPose DrawnPose => getPose(tractor.Body);

    public override void Draw(Renderer renderer, bool showBody)
    {
        var shapes = simulation.Shapes;
        var pose = DrawnPose;
        ref var children = ref shapes.GetShape<Compound>(Body.Collidable.Shape.Index).Children;
        for (int i = 0; i < children.Length; ++i)
        {
            if (isBody[i] && !showBody)
                continue;
            RigidPose.MultiplyWithoutOverlap(new RigidPose(children[i].LocalPosition, children[i].LocalOrientation), pose, out var childPose);
            renderer.Shapes.AddShape(shapes, children[i].ShapeIndex, childPose, frameColors[i]);
        }
        for (int i = 0; i < 4; ++i)
        {
            var wheel = tractor.GetWheel(i);
            var wheelPose = getPose(wheel);
            rims[i / 2].Draw(renderer, shapes, wheelPose);
            tireModels[i / 2].Draw(renderer, shapes, wheelPose, tireDescriptions[i], Soft ? tires.GetCellPressures(wheel) : default);
        }
        tractor.DrawGears(simulation, renderer, gears, getPose);
    }

    public override void HandleInput(Input input)
    {
        if (input.WasPushed(Key.G))
        {
            lockMode = (lockMode + 1) % DifferentialStands.LockNames.Length;
            simulation.Awakener.AwakenBody(tractor.Body);
            var (preload, bias) = DifferentialStands.LockSettings[lockMode];
            tractor.SetLock(simulation, preload, bias);
        }
        if (input.WasPushed(Key.Number4))
            leftOnIce = !leftOnIce;
        if (input.WasPushed(Key.Number5))
            rightOnIce = !rightOnIce;
        properties[tractor.BackLeftWheel.Wheel].Friction = leftOnIce ? IceFriction : GripFriction;
        properties[tractor.BackRightWheel.Wheel].Friction = rightOnIce ? IceFriction : GripFriction;
    }

    public override void GetStatus(List<string> lines)
    {
        var torques = DifferentialTorques.Read(simulation, tractor.Differential, VehicleParkDemo.StepDuration / simulation.Solver.SubstepCount);
        lines.Add($"G: differential (now {DifferentialStands.LockNames[lockMode]}), 4/5: ice under the left/right rear wheel (now {(leftOnIce ? "ice" : "grip")}/{(rightOnIce ? "ice" : "grip")}).");
        lines.Add($"Rear wheels: left {tractor.GetWheelSpin(simulation, tractor.BackLeftWheel.Wheel):0.0} rad/s with {torques.OutputA / tractor.TorqueScale:0.0} torque, " +
            $"right {tractor.GetWheelSpin(simulation, tractor.BackRightWheel.Wheel):0.0} rad/s with {torques.OutputB / tractor.TorqueScale:0.0}. " +
            "Red: driveshaft, yellow: ring gear and cage, green: spider gears, blue/white: left/right half shaft.");
    }

    public override void GetLabels(int view, Action<Vector3, string> add)
    {
        if (view != 1)
            return;
        var center = tractor.DifferentialCenter;
        add(center + new Vector3(0, 5, 0), $"differential: {DifferentialStands.LockNames[lockMode]}");
        add(center + new Vector3(0, 1.5f, 8), "driveshaft");
        add(center + new Vector3(5.5f, 1.2f, 0), "left half shaft");
        add(center + new Vector3(-5.5f, 1.2f, 0), "right half shaft");
    }
}

public sealed class MonsterTruckVehicle : Vehicle
{
    readonly MonsterTruck truck;
    readonly MonsterTruckModel model;
    Func<BodyHandle, RigidPose> getPose;
    static readonly VehicleView[] views =
    {
        new("behind", new(0, 2, 0), 85, -0.5f, 0.22f),
        new("front axle", new(0, -4, MonsterTruck.HalfBase), 48, MathF.PI - 0.5f, 0.2f, true),
        new("rear axle", new(0, -5, -MonsterTruck.HalfBase), 45, 0.4f, 0.3f, true),
        new("wheel", new(MonsterTruck.HalfTrack, -6, MonsterTruck.HalfBase), 45, MathF.PI * 0.5f + 0.45f, 0.08f),
    };
    static readonly float[] frequencies = { 0.6f, 0.8f, 0.95f, 1.1f, 1.3f, 1.6f, 2, 2.5f }, dampings = { 0.1f, 0.2f, 0.35f, 0.5f, 0.7f, 1 };

    public MonsterTruckVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires) : base(simulation, tires, Arena.TruckCourse)
    {
        truck = new MonsterTruck(simulation, pool, properties, Course.GetPose(0, RideHeight));
        model = new MonsterTruckModel(truck, simulation, pool);
        SetSoft(true);
        getPose = handle => simulation.Bodies[handle].Pose;
    }

    public MonsterTruck Truck => truck;
    public override string Name => "MONSTER TRUCK";
    public override BodyHandle Chassis => truck.Chassis;
    public override IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Bodies => truck.Bodies;
    public override BodyHandle GetWheel(int index) => truck.GetWheel(index);
    protected override TireDescription GetTireDescription(int index) => MonsterTruck.CreateTireDescription();
    public override float RideHeight => MonsterTruck.RideHeight;
    //The rear wheels steer too, so the truck turns like a shorter one.
    public override float WheelBase => 2 * MonsterTruck.HalfBase * 0.7f;
    public override float MaximumSteeringAngle => MonsterTruck.MaximumSteeringAngle;
    public override float SteeringSpeed => 110;
    public override float ThrottleGain => 0.05f;
    public override ReadOnlySpan<VehicleView> Views => views;

    public override void Drive(float throttle, float steeringAngle, bool brake, float dt)
    {
        truck.Steer(steeringAngle, dt);
        truck.Drive(throttle, brake, dt);
    }

    public override void Place(in RigidPose pose)
    {
        Move(simulation, truck.Bodies, pose);
        truck.ResetSteering();
    }

    public override void Interpolate(PoseHistory poses)
    {
        getPose = poses.Get;
        model.Update(getPose);
    }

    public override RigidPose DrawnPose => getPose(truck.Chassis);

    public override void Draw(Renderer renderer, bool showBody)
    {
        model.ShowBody = showBody;
        model.Draw(renderer, tires, Soft, getPose);
    }

    public override void HandleInput(Input input)
    {
        if (input.WasPushed(Key.G))
            truck.SetLock(!truck.Locked);
        int frequency = (input.WasPushed(Key.Number6) ? 1 : 0) - (input.WasPushed(Key.Number5) ? 1 : 0), damping = (input.WasPushed(Key.Number8) ? 1 : 0) - (input.WasPushed(Key.Number7) ? 1 : 0);
        if (frequency != 0 || damping != 0)
            truck.SetSuspension(StepValue(frequencies, truck.SuspensionFrequency, frequency), StepValue(dampings, truck.SuspensionDamping, damping));
    }

    public override void GetStatus(List<string> lines)
    {
        lines.Add($"5/6: springs softer/stiffer (now {truck.SuspensionFrequency:0.##} Hz), 7/8: less/more damping (now {truck.SuspensionDamping:0.##}), G: differentials (now {(truck.Locked ? "locked" : "limited slip")}).");
        string GetTravel(int corner)
        {
            var travel = truck.GetTravel(corner);
            return $"{travel * 10:0}{(travel < -MonsterTruck.Droop || travel > MonsterTruck.Bump ? " (stop)" : "")}";
        }
        lines.Add($"Travel of the springs in cm: front {GetTravel(0)}, {GetTravel(1)}, rear {GetTravel(2)}, {GetTravel(3)}.");
    }

    public override void GetLabels(int view, Action<Vector3, string> add)
    {
        if (view is not (1 or 2))
            return;
        var z = view == 1 ? MonsterTruck.HalfBase : -MonsterTruck.HalfBase;
        add(new Vector3(0, MonsterTruck.AxleHeight - 4, z), view == 1 ? "front differential" : "rear differential");
        add(new Vector3(7.5f, 5.5f, z), "shocks");
        add(new Vector3(0, -0.5f, z * 0.4f), "driveshaft");
        add(new Vector3(-6, -5.5f, z * 0.6f), "links");
    }
}
