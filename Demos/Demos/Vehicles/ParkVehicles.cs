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

/// <summary>
/// What both versions of the remote controlled car have in common in the park.
/// </summary>
public abstract class RcCarVehicle : Vehicle
{
    readonly RcCarBase car;
    readonly RcCarModel model;
    //Both cars share this object, which shows the scene that they can be in each other's way.
    static readonly RcCourse course = new();
    static readonly VehicleView[] views =
    {
        new("behind", new(0, 0.5f, 0), 8, -0.5f, 0.3f),
        new("steering", new(0.1f, 0, 1.15f), 3.1f, MathF.PI - 0.55f, 0.75f, true),
        new("rear axle", new(0, 0, -1.3f), 3.4f, 0.5f, 0.45f, true),
        new("wheel", new(1.5f, 0, 1.4f), 2.8f, MathF.PI * 0.5f + 0.45f, 0.08f, true),
    };

    protected RcCarVehicle(RcCarBase car, Vector3 paint, Simulation simulation, BufferPool pool, Tires tires) : base(simulation, tires, course)
    {
        this.car = car;
        model = new RcCarModel(car, simulation, pool, paint);
        SetSoft(true);
    }

    /// <summary>
    /// Place beside the start, so that no car blocks the course for the other one.
    /// </summary>
    protected static RigidPose GetParkingPose(int side)
    {
        var pose = RcTrack.GetPose(0, 0);
        pose.Position.X += 4 * side;
        pose.Position.Y = RcTrack.GetHeight(pose.Position.X, pose.Position.Z) + RcCar.RideHeight;
        return pose;
    }

    public int JointCount => car.JointCount;
    public float JointError => car.GetJointError();
    public override float StepDuration => car.StepDuration;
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

    public override void HandleInput(Input input) { }

    public override void GetStatus(List<string> lines, float stepDuration) =>
        lines.Add($"{car.Parts.Count} bodies, {car.JointCount} joints, {simulation.Solver.SubstepCount} substeps with {simulation.Solver.VelocityIterationCount} iterations.");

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

/// <summary>
/// The optimized car: only the chassis, the wheels, the springs and the differentials are simulated.
/// </summary>
public sealed class KinematicRcCarVehicle : RcCarVehicle
{
    readonly KinematicRcCar car;
    static readonly float[] stiffnesses = { 0.05f, 0.07f, 0.1f, 0.15f, 0.2f, 0.3f, 0.5f, 0.7f, 1 }, dampings = { 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.7f, 1, 1.5f };

    public KinematicRcCarVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires)
        : this(new KinematicRcCar(simulation, pool, properties, GetParkingPose(1)), simulation, pool, tires) { }

    KinematicRcCarVehicle(KinematicRcCar car, Simulation simulation, BufferPool pool, Tires tires) : base(car, RcCarModel.Red, simulation, pool, tires) => this.car = car;

    public override string Name => "RC CAR, OPTIMIZED";

    public override void HandleInput(Input input)
    {
        int stiffness = (input.WasPushed(Key.Number7) ? 1 : 0) - (input.WasPushed(Key.Number6) ? 1 : 0), damping = (input.WasPushed(Key.Number9) ? 1 : 0) - (input.WasPushed(Key.Number8) ? 1 : 0);
        if (stiffness != 0 || damping != 0)
            car.SetSuspension(StepValue(stiffnesses, car.SuspensionStiffness, stiffness), StepValue(dampings, car.SuspensionDamping, damping));
    }

    public override void GetStatus(List<string> lines, float stepDuration)
    {
        base.GetStatus(lines, stepDuration);
        lines.Add($"6/7: springs softer/stiffer (now {car.SuspensionStiffness:0.##}), 8/9: less/more damping (now {car.SuspensionDamping:0.##}).");
    }
}

/// <summary>
/// The car whose every arm, lever and shaft is a body that constraints hold. It needs a finer simulation than the rest of the park.
/// </summary>
public sealed class ConstrainedRcCarVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires)
    : RcCarVehicle(new RcCar(simulation, pool, properties, GetParkingPose(-1)), RcCarModel.Blue, simulation, pool, tires)
{
    public override string Name => "RC CAR, ALL CONSTRAINTS";
    public override SolveDescription SolveDescription => RcCar.SolveDescription;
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
    readonly TireDescription[] tireDescriptions = new TireDescription[4];
    readonly TractorModel model;
    readonly List<(BodyHandle Body, RigidPose Pose)> bodies = new();
    Func<BodyHandle, RigidPose> getPose;
    float stepWeight = 1;
    float steering;
    int lockMode;
    bool leftOnIce, rightOnIce;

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
        model = new TractorModel(tractor, pool);
        bodies.Add((tractor.Body, simulation.Bodies[tractor.Body].Pose));
        bodies.Add((tractor.Driveshaft, simulation.Bodies[tractor.Driveshaft].Pose));
        for (int i = 0; i < 4; ++i)
        {
            var wheel = tractor.GetWheel(i);
            bodies.Add((wheel, simulation.Bodies[wheel].Pose));
            properties[wheel].Friction = GripFriction;
            tireDescriptions[i] = tractor.CreateTireDescription(i);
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
        stepWeight = poses.Weight;
        tractor.UpdateGears(getPose);
    }

    public override RigidPose DrawnPose => getPose(tractor.Body);

    public override void Draw(Renderer renderer, bool showBody)
    {
        model.ShowBody = showBody;
        model.Draw(simulation, renderer, tractor, tires, Soft, getPose, stepWeight);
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
        if (input.WasPushed(Key.Number6))
            leftOnIce = !leftOnIce;
        if (input.WasPushed(Key.Number7))
            rightOnIce = !rightOnIce;
        properties[tractor.BackLeftWheel.Wheel].Friction = leftOnIce ? IceFriction : GripFriction;
        properties[tractor.BackRightWheel.Wheel].Friction = rightOnIce ? IceFriction : GripFriction;
    }

    public override void GetStatus(List<string> lines, float stepDuration)
    {
        var torques = DifferentialTorques.Read(simulation, tractor.Differential, stepDuration / simulation.Solver.SubstepCount);
        lines.Add($"G: differential (now {DifferentialStands.LockNames[lockMode]}), 6/7: ice under the left/right rear wheel (now {(leftOnIce ? "ice" : "grip")}/{(rightOnIce ? "ice" : "grip")}).");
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

public class MonsterTruckVehicle : Vehicle
{
    readonly MonsterTruck truck;
    readonly MonsterTruckModel model;
    Func<BodyHandle, RigidPose> getPose;
    float stepWeight = 1;
    static readonly VehicleView[] views =
    {
        new("behind", new(0, 2, 0), 85, -0.5f, 0.22f),
        new("front axle", new(0, -4, MonsterTruck.HalfBase), 48, MathF.PI - 0.5f, 0.2f, true),
        new("rear axle", new(0, -5, -MonsterTruck.HalfBase), 45, 0.4f, 0.3f, true),
        new("wheel", new(MonsterTruck.HalfTrack, -6, MonsterTruck.HalfBase), 45, MathF.PI * 0.5f + 0.45f, 0.08f),
    };
    static readonly float[] frequencies = { 0.6f, 0.8f, 0.95f, 1.1f, 1.3f, 1.6f, 2, 2.5f }, dampings = { 0.1f, 0.2f, 0.35f, 0.5f, 0.7f, 1 };

    public MonsterTruckVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires) : this(simulation, pool, properties, tires, Arena.TruckCourse, MonsterTruckModel.Blue) =>
        SetSoft(true);

    /// <summary>
    /// Creates the truck with rigid tires, so that a derived class can add its own wheels before it calls <see cref="Vehicle.SetSoft"/>.
    /// </summary>
    protected MonsterTruckVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires, Course course, Vector3 paint) : base(simulation, tires, course)
    {
        truck = new MonsterTruck(simulation, pool, properties, Course.GetPose(0, RideHeight));
        model = new MonsterTruckModel(truck, simulation, pool, paint);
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
        stepWeight = poses.Weight;
        model.Update(getPose);
    }

    public override RigidPose DrawnPose => getPose(truck.Chassis);

    public override void Draw(Renderer renderer, bool showBody)
    {
        model.ShowBody = showBody;
        model.Draw(renderer, tires, Soft, getPose, stepWeight);
    }

    public override void HandleInput(Input input)
    {
        if (input.WasPushed(Key.G))
            truck.SetLock(!truck.Locked);
        int frequency = (input.WasPushed(Key.Number7) ? 1 : 0) - (input.WasPushed(Key.Number6) ? 1 : 0), damping = (input.WasPushed(Key.Number9) ? 1 : 0) - (input.WasPushed(Key.Number8) ? 1 : 0);
        if (frequency != 0 || damping != 0)
            truck.SetSuspension(StepValue(frequencies, truck.SuspensionFrequency, frequency), StepValue(dampings, truck.SuspensionDamping, damping));
    }

    public override void GetStatus(List<string> lines, float stepDuration)
    {
        lines.Add($"6/7: springs softer/stiffer (now {truck.SuspensionFrequency:0.##} Hz), 8/9: less/more damping (now {truck.SuspensionDamping:0.##}), G: differentials (now {(truck.Locked ? "locked" : "limited slip")}).");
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

/// <summary>
/// A second monster truck that pulls a <see cref="Cars.Trailer"/> full of crates.
/// </summary>
public sealed class TruckWithTrailerVehicle : MonsterTruckVehicle
{
    readonly Trailer trailer;
    readonly TrailerModel trailerModel;
    readonly List<(BodyHandle Body, RigidPose Pose)> bodies = new();
    Func<BodyHandle, RigidPose> getPose;
    float stepWeight = 1;
    const int HitchView = 1, SpringView = 2, LoadView = 3;
    static readonly VehicleView[] views =
    {
        new("behind", new(0, 2, -28), 125, -0.6f, 0.25f),
        new("hitch", new(0, -2, 30), 48, MathF.PI * 0.5f + 0.3f, 0.3f),
        new("leaf springs", new(Trailer.SpringX - 1, -4, Trailer.AxlePosition.Z), 29, -0.65f, -0.08f),
        new("load", new(0, 5, 0), 62, 0.5f, 0.65f),
    };

    public TruckWithTrailerVehicle(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties, Tires tires) : base(simulation, pool, properties, tires, Arena.TrailerCourse, MonsterTruckModel.Black)
    {
        trailer = new Trailer(simulation, pool, properties, Chassis);
        trailerModel = new TrailerModel(trailer, Chassis, simulation, pool);
        bodies.AddRange(Truck.Bodies);
        bodies.AddRange(trailer.Bodies);
        getPose = handle => simulation.Bodies[handle].Pose;
        SetSoft(true);
    }

    public Trailer Trailer => trailer;
    public override string Name => "TRUCK WITH TRAILER";
    public override IReadOnlyList<(BodyHandle Body, RigidPose Pose)> Bodies => bodies;
    public override int WheelCount => 6;
    public override BodyHandle GetWheel(int index) => index < 4 ? base.GetWheel(index) : trailer.GetWheel(index - 4);
    protected override TireDescription GetTireDescription(int index) => index < 4 ? base.GetTireDescription(index) : Trailer.CreateTireDescription();
    public override ReadOnlySpan<VehicleView> Views => views;
    public override RigidPose GetViewPose(int view) => view == 0 ? DrawnPose : getPose(trailer.Bed);

    public override void Drive(float throttle, float steeringAngle, bool brake, float dt)
    {
        base.Drive(throttle, steeringAngle, brake, dt);
        trailer.Brake(brake);
    }

    /// <summary>
    /// Also straightens the trailer and loads all crates again.
    /// </summary>
    public override void Place(in RigidPose pose)
    {
        Move(simulation, bodies, pose);
        Truck.ResetSteering();
    }

    public override void Interpolate(PoseHistory poses)
    {
        base.Interpolate(poses);
        getPose = poses.Get;
        stepWeight = poses.Weight;
    }

    public override void Draw(Renderer renderer, bool showBody)
    {
        base.Draw(renderer, showBody);
        trailerModel.Draw(renderer, tires, Soft, getPose, stepWeight);
    }

    public override void GetStatus(List<string> lines, float stepDuration)
    {
        base.GetStatus(lines, stepDuration);
        lines.Add($"Trailer: {trailer.CountLoadedCrates()} of {Trailer.CrateCount} crates (R loads them again), {trailer.GetHitchAngle(Chassis) * 180 / MathF.PI:0} degrees at the hitch, travel of the leaf springs {trailer.GetTravel(0) * 10:0}, {trailer.GetTravel(1) * 10:0} cm.");
    }

    public override void GetLabels(int view, Action<Vector3, string> add)
    {
        if (view == HitchView)
            add(Trailer.HitchOnBed + new Vector3(0, 3, 0), "ball hitch");
        else if (view == SpringView)
        {
            add(new Vector3(Trailer.SpringX, -5.5f, Trailer.AxlePosition.Z + 6), "leaf spring");
            add(new Vector3(Trailer.SpringX, -4, Trailer.AxlePosition.Z - 10), "shackle");
        }
        else if (view == LoadView)
            add(new Vector3(0, 16, 0), "crates");
    }
}
