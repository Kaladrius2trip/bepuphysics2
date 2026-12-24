using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using DemoContentLoader;
using DemoRenderer;
using DemoRenderer.UI;
using DemoUtilities;
using Demos.Demos.Cars;
using Demos.Demos.Vehicles;
using OpenTK.Input;

namespace Demos.Demos;

/// <summary>
/// One scene with all vehicles, between which the player can switch: both versions of the remote controlled car on their <see cref="RcTrack"/>, the tractor next to the stands of <see cref="DifferentialSandboxDemo"/>,
/// a monster truck with an <see cref="Arena"/> of its own, and another one that pulls a <see cref="Trailer"/> with crates. One unit is 10 cm, so the small car really is small beside the others.
/// </summary>
public class VehicleParkDemo : Demo
{
    /// <summary>
    /// Duration of the current timesteps. The remote controlled car that consists only of constraints needs shorter ones than everything else.
    /// </summary>
    public float StepDuration { get; private set; }

    //The joints would hide the vehicles.
    public override bool ShowConstraintsByDefault => false;

    CollidableProperty<CarBodyProperties> properties;
    Tires tires;
    RcTrack track;
    Arena arena;
    DifferentialStands stands;
    PoseHistory poses;
    PlaceFinder placeFinder;
    Vehicle[] vehicles;
    int active, view;
    FollowCamera follow;
    Vector3 lastCameraPosition;
    bool showBody = true, showLabels = true, followVehicle = true;
    float accumulator, courseDistance, stuckTime;

    /// <summary>
    /// Duration that passes in the simulation per real second.
    /// </summary>
    static readonly float[] speeds = { 1, 0.5f, 0.25f, 0.1f };
    int speedIndex;
    FramePacer pacer;
    float realTime, simulatedTime, displayedFrameRate, displayedTimeRatio, displayedStepTime;
    double stepTime;
    int frameCount, stepCount;

    /// <summary>
    /// The optimized remote controlled car, the tractor, the monster truck, the one with the trailer, and the remote controlled car that consists only of constraints.
    /// </summary>
    public ReadOnlySpan<Vehicle> Vehicles => vehicles;
    public Vehicle ActiveVehicle => vehicles[active];
    public Arena Arena => arena;
    public DifferentialStands Stands => stands;
    public Tires Tires => tires;
    /// <summary>
    /// Real time in seconds that a frame may spend on timesteps before it leaves out the rest.
    /// </summary>
    public double TimestepBudget { get; set; } = 0.012;
    /// <summary>
    /// Whether the active vehicle drives along its course on its own.
    /// </summary>
    public bool Touring { get; private set; }
    /// <summary>
    /// Distance that the active vehicle has covered since the start of its tour.
    /// </summary>
    public float TourDistance { get; private set; }
    /// <summary>
    /// Number of times that a vehicle had to be put back onto its wheels during a tour.
    /// </summary>
    public int RecoveryCount { get; private set; }

    public struct DriverControls
    {
        /// <summary>
        /// 1 for forward, -1 for braking and backward.
        /// </summary>
        public float Drive;
        /// <summary>
        /// 1 for left, -1 for right.
        /// </summary>
        public float Steering;
        public bool Brake;
    }
    /// <summary>
    /// What the driver does while the vehicle isn't touring. Set by the keyboard if there is one.
    /// </summary>
    public DriverControls Controls;

    public override void Initialize(ContentArchive content, Camera camera)
    {
        properties = new CollidableProperty<CarBodyProperties>();
        var tiresReference = new TiresReference();
        Simulation = Simulation.Create(BufferPool, new CarCallbacks { Properties = properties, Tires = tiresReference }, new DemoPoseIntegratorCallbacks(new Vector3(0, -RcCar.Gravity, 0)), KinematicRcCar.SolveDescription);
        StepDuration = 1 / 144f;
        tiresReference.Value = tires = new Tires(Simulation) { RecordPressures = true };
        track = new RcTrack(Simulation, BufferPool);
        arena = new Arena(Simulation, BufferPool, properties);
        stands = new DifferentialStands(Simulation, properties, new RigidPose(new Vector3(-255, RcTrack.PlainHeight, -160), QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.PI)), 10);
        poses = new PoseHistory(Simulation);
        placeFinder = new PlaceFinder(Simulation, BufferPool);
        vehicles =
        [
            new KinematicRcCarVehicle(Simulation, BufferPool, properties, tires),
            new TractorVehicle(Simulation, BufferPool, properties, tires),
            new MonsterTruckVehicle(Simulation, BufferPool, properties, tires),
            new TruckWithTrailerVehicle(Simulation, BufferPool, properties, tires),
            new ConstrainedRcCarVehicle(Simulation, BufferPool, properties, tires)
        ];
        //The first frame can be too short for a timestep.
        foreach (var vehicle in vehicles)
            vehicle.RecordPoses();
        Interpolate(1);
        SwitchTo(2, camera);
    }

    void Interpolate(float weight)
    {
        poses.Weight = weight;
        foreach (var vehicle in vehicles)
            vehicle.Interpolate(poses);
    }

    /// <summary>
    /// Uses the settings of the vehicle that needs the most precise simulation of those that move.
    /// </summary>
    void UpdateStepSettings()
    {
        var most = ActiveVehicle;
        foreach (var vehicle in vehicles)
        {
            if (vehicle.Body.Awake && vehicle.StepDuration < most.StepDuration)
                most = vehicle;
        }
        var settings = most.SolveDescription;
        var solver = Simulation.Solver;
        if (StepDuration == most.StepDuration && solver.SubstepCount == settings.SubstepCount && solver.VelocityIterationCount == settings.VelocityIterationCount)
            return;
        //Resting vehicles stand on the impulses of their last substep. A shorter substep needs smaller ones for the same forces.
        solver.ScaleAccumulatedImpulses(most.StepDuration / settings.SubstepCount / (StepDuration / solver.SubstepCount));
        StepDuration = tires.TimestepDuration = most.StepDuration;
        solver.SubstepCount = settings.SubstepCount;
        solver.VelocityIterationCount = settings.VelocityIterationCount;
    }

    /// <summary>
    /// Lets the player take over another vehicle. The last one brakes, stops and falls asleep.
    /// </summary>
    public void SwitchTo(int index, Camera camera)
    {
        active = index;
        UpdateStepSettings();
        Touring = false;
        followVehicle = true;
        SetView(camera, 0);
    }

    static float GetHeading(in RigidPose pose)
    {
        var forward = QuaternionEx.Transform(Vector3.UnitZ, pose.Orientation);
        return MathF.Atan2(forward.X, forward.Z);
    }

    void SetView(Camera camera, int index)
    {
        view = index;
        var description = ActiveVehicle.Views[view];
        follow.Heading = GetHeading(ActiveVehicle.GetViewPose(view));
        follow.Focus = GetCameraTarget();
        follow.Velocity = ActiveVehicle.Body.Velocity.Linear;
        camera.Yaw = MathF.PI - follow.Heading + description.Yaw;
        camera.Pitch = description.Pitch;
    }

    /// <summary>
    /// Point that the camera should look at. It moves and turns with the vehicle, but doesn't pitch or roll.
    /// </summary>
    Vector3 GetCameraTarget() => ActiveVehicle.GetViewPose(view).Position + QuaternionEx.Transform(ActiveVehicle.Views[view].Focus, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, follow.Heading));

    void UpdateCamera(Camera camera, float dt)
    {
        if (!followVehicle)
        {
            //The keys move the camera at a speed that is made for scenes in meters.
            camera.Position += (camera.Position - lastCameraPosition) * 5;
            return;
        }
        var vehicle = ActiveVehicle;
        follow.Turn(camera, GetHeading(vehicle.GetViewPose(view)), view == 0 ? 2.5f : 6, dt);
        follow.Follow(GetCameraTarget(), vehicle.Body.Velocity.Linear, 5, 7, 10 * vehicle.WheelBase, dt);
        var position = follow.Focus + camera.Backward * vehicle.Views[view].Distance;
        position.Y = MathF.Max(position.Y, MathF.Max(RcTrack.PlainHeight, RcTrack.GetHeight(position.X, position.Z)) + 0.3f);
        camera.Position = position;
    }

    /// <summary>
    /// Lets the active vehicle drive on its own, from where it is. Another vehicle that was left on the same course is parked beside it first.
    /// </summary>
    public void StartTour()
    {
        foreach (var vehicle in vehicles)
        {
            if (vehicle != ActiveVehicle && vehicle.Course == ActiveVehicle.Course)
                Park(vehicle);
        }
        Touring = true;
        TourDistance = stuckTime = 0;
        courseDistance = ActiveVehicle.Course.FindDistance(ActiveVehicle.Body.Pose.Position, 0, ActiveVehicle.Course.Length, 1);
    }

    public void StopTour() => Touring = false;

    /// <summary>
    /// Puts the active vehicle back onto its wheels at the closest point of its course where nothing is in the way.
    /// </summary>
    public void PutBack()
    {
        var vehicle = ActiveVehicle;
        courseDistance = vehicle.Course.FindDistance(vehicle.Body.Pose.Position, 0, vehicle.Course.Length, 1);
        PlaceOnCourse(vehicle);
    }

    void PlaceOnCourse(Vehicle vehicle)
    {
        Place(vehicle, placeFinder.Find(vehicle, vehicles, ref courseDistance));
    }

    void Place(Vehicle vehicle, in RigidPose pose)
    {
        vehicle.Place(pose);
        poses.Clear();
        vehicle.RecordPoses();
        Interpolate(1);
    }

    /// <summary>
    /// Brings a vehicle back to where it stood at the start, or to the place of the active one if that is taken. Otherwise, the active vehicle would run into it.
    /// If both places are taken, it stays where it is, and the active vehicle is put back past it when it gets stuck.
    /// </summary>
    void Park(Vehicle vehicle)
    {
        RigidPose own = vehicle.Bodies[0].Pose, active = ActiveVehicle.Bodies[0].Pose, current = vehicle.Body.Pose;
        bool IsAt(in RigidPose place)
        {
            var offset = current.Position - place.Position;
            return offset.LengthSquared() < 0.09f && Vector3.Dot(QuaternionEx.Transform(Vector3.UnitZ, current.Orientation), QuaternionEx.Transform(Vector3.UnitZ, place.Orientation)) > 0.98f;
        }
        if (IsAt(own) || IsAt(active))
            return;
        if (placeFinder.IsFree(vehicle, vehicles, own))
            Place(vehicle, own);
        else if (placeFinder.IsFree(vehicle, vehicles, active))
            Place(vehicle, active);
    }

    //Pure pursuit: steer along the circle through a point ahead on the line.
    void DriveTour(Vehicle vehicle)
    {
        Simulation.Awakener.AwakenBody(vehicle.Chassis);
        var pose = vehicle.Body.Pose;
        var course = vehicle.Course;
        var previous = courseDistance;
        courseDistance = course.FindDistance(pose.Position, courseDistance - 3 * vehicle.WheelBase, 9 * vehicle.WheelBase, vehicle.WheelBase * 0.1f);
        TourDistance += MathF.IEEERemainder(courseDistance - previous, course.Length);

        var speed = vehicle.Speed;
        var target = course.GetPoint(courseDistance + 1.5f * vehicle.WheelBase + 0.22f * MathF.Max(0, speed));
        var toTarget = QuaternionEx.Transform(target - pose.Position, QuaternionEx.Conjugate(QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, GetHeading(pose))));
        var angle = MathF.Atan(2 * vehicle.WheelBase * toTarget.X / (toTarget.X * toTarget.X + toTarget.Z * toTarget.Z));
        vehicle.Drive(Math.Clamp((course.GetSpeed(courseDistance) - speed) * vehicle.ThrottleGain, -0.6f, 1), Math.Clamp(angle * 1.15f, -vehicle.MaximumSteeringAngle, vehicle.MaximumSteeringAngle), false, StepDuration);

        var up = QuaternionEx.Transform(Vector3.UnitY, pose.Orientation).Y;
        stuckTime = up < 0.3f || MathF.Abs(speed) < 3 ? stuckTime + StepDuration : 0;
        if (stuckTime > 3)
        {
            ++RecoveryCount;
            stuckTime = 0;
            PlaceOnCourse(vehicle);
        }
    }

    void DriveManually(Vehicle vehicle)
    {
        if (Controls.Drive != 0 || Controls.Steering != 0 || Controls.Brake)
            Simulation.Awakener.AwakenBody(vehicle.Chassis);
        if (!vehicle.Body.Awake)
            return;
        var speed = vehicle.Speed;
        //At high speed, the full angle would only make the front tires slide.
        var steering = Controls.Steering * vehicle.MaximumSteeringAngle / (1 + MathF.Abs(speed) / vehicle.SteeringSpeed);
        vehicle.Drive(Controls.Drive * (Controls.Drive < 0 ? 0.5f : 1), steering, Controls.Brake || (Controls.Drive < 0 && speed > 5) || (Controls.Drive > 0 && speed < -5), StepDuration);
    }

    void Step()
    {
        foreach (var vehicle in vehicles)
        {
            if (vehicle != ActiveVehicle)
            {
                if (vehicle.Body.Awake)
                    vehicle.Drive(0, 0, true, StepDuration);
            }
            else if (Touring)
                DriveTour(vehicle);
            else
                DriveManually(vehicle);
        }
        arena.Update();
        poses.Record();
        foreach (var vehicle in vehicles)
            vehicle.RecordPoses();
        //Most of the time, a single vehicle is awake. That is too little work to share between threads.
        Simulation.Timestep(StepDuration);
    }

    void HandleInput(Camera camera, Input input)
    {
        Controls.Drive = (input.IsDown(Key.Up) ? 1 : 0) - (input.IsDown(Key.Down) ? 1 : 0);
        Controls.Steering = (input.IsDown(Key.Left) ? 1 : 0) - (input.IsDown(Key.Right) ? 1 : 0);
        Controls.Brake = input.IsDown(Key.Space);
        if (Controls.Drive != 0 || Controls.Steering != 0 || Controls.Brake)
            StopTour();
        for (int i = 0; i < vehicles.Length; ++i)
        {
            if (input.WasPushed(Key.Number1 + i))
                SwitchTo(i, camera);
        }
        if (input.WasPushed(Key.N))
            SwitchTo((active + 1) % vehicles.Length, camera);
        if (input.WasPushed(Key.T))
        {
            if (Touring)
                StopTour();
            else
                StartTour();
        }
        if (input.WasPushed(Key.R))
            PutBack();
        if (input.WasPushed(Key.X))
        {
            arena.Restore();
            poses.Clear();
        }
        if (input.WasPushed(Key.C))
        {
            followVehicle = !followVehicle;
            if (followVehicle)
                SetView(camera, view);
        }
        if (input.WasPushed(Key.V))
        {
            followVehicle = true;
            SetView(camera, (view + 1) % ActiveVehicle.Views.Length);
        }
        if (input.WasPushed(Key.B))
            showBody = !showBody;
        if (input.WasPushed(Key.F))
            ActiveVehicle.SetSoft(!ActiveVehicle.Soft);
#if OPENGL
        if (input.WasPushed(Key.M))
        {
            tireLook = (tireLook + 1) % tireLooks.Length;
            SoftTireModel.UseCpu = tireLook == 1;
            SoftTireModel.ShowDeformation = tireLook == 2 ? 1 : 0;
        }
#endif
        if (input.WasPushed(Key.H))
            showLabels = !showLabels;
        if (input.WasPushed(Key.P))
            speedIndex = (speedIndex + 1) % speeds.Length;
        ActiveVehicle.HandleInput(input);
    }

    public override void Update(Window window, Camera camera, Input input, float dt)
    {
        if (input != null)
            HandleInput(camera, input);

        realTime += dt;
        ++frameCount;
        //A slow frame may slow the vehicles down, but it must not lead to an even slower next frame.
        dt = MathF.Min(pacer.Update(dt), 0.05f) * speeds[speedIndex];
        accumulator += dt;
        var start = Stopwatch.GetTimestamp();
        while (accumulator >= StepDuration)
        {
            UpdateStepSettings();
            if (accumulator < StepDuration)
                break;
            accumulator -= StepDuration;
            var stepStart = Stopwatch.GetTimestamp();
            Step();
            simulatedTime += StepDuration;
            stepTime += Stopwatch.GetElapsedTime(stepStart).TotalMilliseconds;
            ++stepCount;
            if (Stopwatch.GetElapsedTime(start).TotalSeconds >= TimestepBudget)
            {
                //The computer is too slow or busy. Let the vehicles slow down instead of the picture.
                accumulator %= StepDuration;
                break;
            }
        }
        Interpolate(accumulator / StepDuration);
        if (realTime >= 1)
        {
            displayedFrameRate = frameCount / realTime;
            displayedTimeRatio = simulatedTime / realTime;
            displayedStepTime = (float)(stepTime / Math.Max(1, stepCount));
            realTime = simulatedTime = frameCount = stepCount = 0;
            stepTime = 0;
        }
        UpdateCamera(camera, dt);
        lastCameraPosition = camera.Position;
    }

    public override void AddShapes(Renderer renderer)
    {
        track.Draw(renderer, Simulation);
        arena.Draw(renderer, poses.Get);
        for (int i = 0; i < vehicles.Length; ++i)
            vehicles[i].Draw(renderer, showBody && !(i == active && followVehicle && vehicles[i].Views[view].ShowsMechanism));
        void DrawBody(BodyHandle handle, Vector3 color) => renderer.Shapes.AddShape(Simulation.Shapes, Simulation.Bodies[handle].Collidable.Shape, poses.Get(handle), color);
        foreach (var stand in stands.All)
        {
            DrawBody(stand.Frame, new Vector3(0.12f, 0.35f, 0.25f));
            DrawBody(stand.Left, new Vector3(0.1f, 0.45f, 1));
            DrawBody(stand.Right, new Vector3(0.8f));
            if (stand.HasInputShaft)
                DrawBody(stand.Input, new Vector3(0.9f, 0.12f, 0.08f));
        }
    }

    static readonly Vector3 titleColor = new(1, 0.85f, 0.3f);

    void DrawLabels(Renderer renderer, Camera camera, TextBuilder text, Font font)
    {
        void Label(Vector3 position, float height, params ReadOnlySpan<string> lines)
        {
            //The background can be as bright as the text.
            if (lines.Length == 1)
                DifferentialSandboxDemo.DrawLabel(renderer, camera, text, font, position + (camera.Right + camera.Down) * (height * 0.09f), height, Vector3.Zero, lines);
            DifferentialSandboxDemo.DrawLabel(renderer, camera, text, font, position, height, titleColor, lines);
        }
        for (int i = 0; i < vehicles.Length; ++i)
        {
            if (i != active)
                Label(vehicles[i].DrawnPose.Position + new Vector3(0, 0.6f * vehicles[i].WheelBase + 2, 0), 0.6f + 0.11f * vehicles[i].WheelBase, $"{i + 1}: {vehicles[i].Name}");
        }
        void Sign(Vector3 position, string label)
        {
            //Close by, the sign would only cover the vehicle, and everyone sees what it is about.
            if (Vector3.Distance(position, camera.Position) > 140)
                Label(position, 4, label);
        }
        Sign(new Vector3(30, 24, 30), "RC TRACK");
        Sign(new Vector3(-255, 95, -160), "DIFFERENTIALS: GRAB A WHEEL WITH THE RIGHT MOUSE BUTTON");
        Sign(Arena.CarsPosition + new Vector3(0, 32, 0), "CARS TO CRUSH");
        Sign(Arena.JumpPosition + new Vector3(0, 34, 0), "JUMP");
        Sign(Arena.WallPosition + new Vector3(0, 48, 0), "WALL");
        Sign(Arena.MoundsPosition + new Vector3(0, 28, 0), "MOUNDS: THE AXLES TILT");
        Sign(Arena.TrailerBumpsPosition + new Vector3(0, 28, 0), "BUMPS FOR THE LEAF SPRINGS");
        Sign(Arena.BouldersPosition + new Vector3(0, 28, 0), "BOULDERS");
        stands.DrawLabels(renderer, camera, text, font);
        if (!followVehicle)
            return;
        var vehicle = ActiveVehicle;
        var labelHeight = vehicle.Views[view].Distance * 0.0225f;
        vehicle.GetLabels(view, (local, label) =>
        {
            RigidPose.Transform(local, vehicle.GetViewPose(view), out var position);
            Label(position, labelHeight, label);
        });
    }

    readonly List<string> lines = new();
#if OPENGL
    static readonly string[] tireLooks = { "shaders", "built on the CPU", "colors of the compression" };
    int tireLook;
#endif

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        var vehicle = ActiveVehicle;
        lines.Clear();
        lines.Add($"{vehicle.Name}, {MathF.Abs(vehicle.Speed) * 0.36f:0} km/h{(Touring ? ", drives on its own" : "")}{(vehicle.Body.Awake ? "" : ", asleep")}. 1: optimized RC car, 2: tractor, 3: monster truck, 4: truck with trailer, 5: RC car of constraints, N: next.");
        lines.Add("Arrow keys: drive and steer, Space: brake, R: back onto the wheels, T: drive the course on its own, X: repair the cars and the wall.");
        lines.Add($"C: camera follows or flies freely, V: next view (now {(followVehicle ? vehicle.Views[view].Name : "free")}), B: body, F: tires (now {(vehicle.Soft ? "soft" : "rigid")}), H: labels, P: speed of time (now {(speedIndex == 0 ? "real" : $"{speeds[speedIndex]:0.##} of real")}).");
#if OPENGL
        lines.Add($"M: look of the tires (now {tireLooks[tireLook]}).");
#endif
        vehicle.GetStatus(lines, StepDuration);
        lines.Add($"{displayedFrameRate:0} frames per second, {displayedTimeRatio:0.00} s simulated per real second, {displayedStepTime:0.00} ms per timestep, {Simulation.Bodies.ActiveSet.Count} bodies awake.");
        var y = renderer.Surface.Resolution.Y - 18f - 22 * lines.Count;
        foreach (var line in lines)
        {
            renderer.TextBatcher.Write(text.Clear().Append(line), new Vector2(21.5f, y + 1.5f), 18, Vector3.Zero, font);
            renderer.TextBatcher.Write(text, new Vector2(20, y), 18, Vector3.One, font);
            y += 22;
        }
        if (showLabels)
            DrawLabels(renderer, camera, text, font);
        base.Render(renderer, camera, input, text, font);
    }

    protected override void OnDispose()
    {
#if OPENGL
        SoftTireModel.UseCpu = false;
        SoftTireModel.ShowDeformation = 0;
#endif
        tires.Dispose();
        base.OnDispose();
    }
}
