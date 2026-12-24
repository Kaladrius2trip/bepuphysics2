using System;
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
using OpenTK.Input;

namespace Demos.Demos;

/// <summary>
/// Recreates the remote controlled car of "Detailed Rigid Body Simulation with Extended Position Based Dynamics" (Müller et al. 2020): a steering mechanism simulated from the servo to the wheels,
/// suspension, drivetrain and soft tires, driving over slabs, a ramp and sand.
/// </summary>
/// <remarks>Only the subject is the same. The solver is Bepu's, the tires are <see cref="Cars.Tires"/> instead of soft bodies, and all models are made for this demo.</remarks>
public class RcCarDemo : Demo
{
    public float StepDuration => car.StepDuration;

    public enum View { Chase, Steering, Rear, Wheel }

    //The joints would hide the mechanism that they belong to.
    public override bool ShowConstraintsByDefault => false;

    CollidableProperty<CarBodyProperties> properties;
    RcCarBase car;
    RcTrack track;
    Tires tires;
    RcCarModel model;
    Vector3 cameraFocus, cameraVelocity;
    float accumulator, standingTime, stuckTime, trackDistance, cameraHeading;
    bool soft, showBody = true, showLabels = true, followCar = true, automaticCamera = true;
    View view;
    //The mechanism is easier to see from nearby without the cage.
    bool ViewHidesBody => view is not View.Chase;
    /// <summary>
    /// Duration that passes in the simulation per real second.
    /// </summary>
    static readonly float[] speeds = { 1, 0.5f, 0.25f, 0.1f };
    FramePacer pacer;
    float realTime, simulatedTime, displayedFrameRate, displayedTimeRatio, displayedStepTime;
    double stepTime;
    int frameCount, stepCount;
    int speedIndex;

    public RcCarBase Car => car;
    /// <summary>
    /// Point that the camera looks at while it follows the car.
    /// </summary>
    public Vector3 CameraFocus => cameraFocus;
    public Tires Tires => tires;
    /// <summary>
    /// Real time in seconds that a frame may spend on timesteps before it leaves out the rest.
    /// </summary>
    public double TimestepBudget { get; set; } = 0.012;
    /// <summary>
    /// Whether the car drives on its own.
    /// </summary>
    public bool Touring { get; private set; } = true;
    public int CompletedTours { get; private set; }
    /// <summary>
    /// Number of times that the car had to be put back onto its wheels during the tour.
    /// </summary>
    public int RecoveryCount { get; private set; }
    /// <summary>
    /// Distance along the loop that the car has covered during this tour.
    /// </summary>
    public float TourDistance { get; private set; }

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
    /// What the driver does while the car isn't touring. Set by the keyboard if there is one.
    /// </summary>
    public DriverControls Controls;

    /// <summary>
    /// Whether the steering linkage, the arms and the shafts only follow the simulation instead of being part of it.
    /// </summary>
    protected virtual bool MechanismIsAnimated => false;
    protected virtual SolveDescription SolveDescription => RcCar.SolveDescription;
    protected virtual RcCarBase CreateCar(CollidableProperty<CarBodyProperties> properties, in RigidPose pose) => new RcCar(Simulation, BufferPool, properties, pose);

    /// <summary>
    /// Handles keys that only this version of the car has.
    /// </summary>
    protected virtual void HandleInput(Input input) { }
    /// <summary>
    /// Additional line of text about this version of the car.
    /// </summary>
    protected virtual string Status => null;

    public override void Initialize(ContentArchive content, Camera camera)
    {
        properties = new CollidableProperty<CarBodyProperties>();
        var tiresReference = new TiresReference();
        Simulation = Simulation.Create(BufferPool, new CarCallbacks { Properties = properties, Tires = tiresReference }, new DemoPoseIntegratorCallbacks(new Vector3(0, -RcCar.Gravity, 0)), SolveDescription);
        tiresReference.Value = tires = new Tires(Simulation) { RecordPressures = true };
        track = new RcTrack(Simulation, BufferPool);
        car = CreateCar(properties, RcTrack.GetPose(0, RcCar.RideHeight));
        model = new RcCarModel(car, Simulation, BufferPool);
        SetSoft(true);
        StartTour(camera);
    }

    /// <summary>
    /// Changes between soft tires and regular rigid wheels.
    /// </summary>
    public void SetSoft(bool value)
    {
        if (soft == value)
            return;
        soft = value;
        Simulation.Awakener.AwakenBody(car.Chassis);
        for (int i = 0; i < 4; ++i)
        {
            if (soft)
                tires.Add(car.GetWheel(i), car.CreateTireDescription());
            else
                tires.Remove(car.GetWheel(i));
        }
    }

    public void StartTour(Camera camera)
    {
        Touring = automaticCamera = followCar = true;
        Place(RcTrack.GetPose(0, RcCar.RideHeight));
        trackDistance = TourDistance = standingTime = stuckTime = 0;
        SetView(camera, View.Steering);
    }

    /// <summary>
    /// Leaves the driving to <see cref="Controls"/>.
    /// </summary>
    public void StopTour(Camera camera)
    {
        if (!Touring)
            return;
        Touring = false;
        if (automaticCamera && followCar)
            SetView(camera, View.Chase);
        else if (automaticCamera)
            view = View.Chase; //For when the camera returns to the car.
        automaticCamera = false;
    }

    /// <summary>
    /// Changes between a camera that follows the car and one that flies freely.
    /// </summary>
    public void SetFollowCar(Camera camera, bool value)
    {
        followCar = value;
        if (followCar)
            SetView(camera, view);
        else if (automaticCamera)
            view = View.Chase; //The tour chose the view, not the user, so don't keep the cage hidden for it.
    }

    void Place(in RigidPose pose)
    {
        car.Place(pose);
        //Don't draw anything between the old and the new place.
        car.RecordPoses();
        model.Interpolate(1);
    }

    static float GetHeading(in RigidPose pose)
    {
        var forward = QuaternionEx.Transform(Vector3.UnitZ, pose.Orientation);
        return MathF.Atan2(forward.X, forward.Z);
    }

    void SetView(Camera camera, View newView)
    {
        view = newView;
        cameraHeading = GetHeading(model.GetPose(RcCarPart.Chassis));
        cameraFocus = GetCameraTarget();
        cameraVelocity = car.Body.Velocity.Linear;
        var (yaw, pitch) = view switch
        {
            View.Steering => (MathF.PI - 0.55f, 0.75f),
            View.Rear => (0.5f, 0.45f),
            View.Wheel => (MathF.PI * 0.5f + 0.45f, 0.08f),
            _ => (-0.5f, 0.3f)
        };
        camera.Yaw = MathF.PI - cameraHeading + yaw;
        camera.Pitch = pitch;
    }

    /// <summary>
    /// Point that the camera should look at. It moves and turns with the car, but doesn't pitch or roll.
    /// </summary>
    Vector3 GetCameraTarget()
    {
        var offset = view switch
        {
            View.Steering => new Vector3(0.1f, 0, 1.15f),
            View.Rear => new Vector3(0, 0, -1.3f),
            View.Wheel => new Vector3(1.5f, 0, 1.4f),
            _ => new Vector3(0, 0.5f, 0)
        };
        return model.GetPose(RcCarPart.Chassis).Position + QuaternionEx.Transform(offset, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, cameraHeading));
    }

    void UpdateCamera(Camera camera, float dt)
    {
        //The camera turns with the car. The mouse still turns it relative to that.
        var turn = MathF.IEEERemainder(GetHeading(model.GetPose(RcCarPart.Chassis)) - cameraHeading, MathF.Tau) * (1 - MathF.Exp((view == View.Chase ? -2.5f : -6) * dt));
        cameraHeading += turn;
        camera.Yaw -= turn;

        //The camera hangs on soft springs, so it leaves out what the wheels do to the body. Sideways, it follows the car's velocity and therefore doesn't fall behind.
        //Upward, it follows the position only, which filters bumps much better.
        const float sidewaysFrequency = 5, upwardFrequency = 7;
        var target = GetCameraTarget();
        var velocity = car.Body.Velocity.Linear;
        velocity.Y = 0;
        if (Vector3.DistanceSquared(target, cameraFocus) > 10 * 10)
        {
            cameraFocus = target;
            cameraVelocity = velocity;
        }
        var stepCount = (int)MathF.Ceiling(dt * 240);
        var step = dt / Math.Max(1, stepCount);
        var frequency = new Vector3(sidewaysFrequency, upwardFrequency, sidewaysFrequency);
        for (int i = 0; i < stepCount; ++i)
        {
            //The target moves on during the frame.
            var currentTarget = target - velocity * (dt - (i + 1) * step);
            cameraVelocity += (frequency * frequency * (currentTarget - cameraFocus) + 2 * frequency * (velocity - cameraVelocity)) * step;
            cameraFocus += cameraVelocity * step;
        }

        var distance = view switch { View.Steering => 3.1f, View.Rear => 3.4f, View.Wheel => 2.8f, _ => 8f };
        var position = cameraFocus + camera.Backward * distance;
        position.Y = MathF.Max(position.Y, RcTrack.GetHeight(position.X, position.Z) + 0.3f);
        camera.Position = position;
    }

    //Pure pursuit: steer along the circle through a point ahead on the line.
    void DriveTour()
    {
        const float standingDuration = 7;
        var pose = car.Body.Pose;
        if (standingTime < standingDuration)
        {
            //Like in the original video, the steering is shown first while the car stands.
            standingTime += StepDuration;
            var time = Math.Clamp(standingTime - 1, 0, standingDuration - 2);
            car.Steer(RcCar.MaximumServoAngle * MathF.Sin(time / (standingDuration - 2) * 3 * MathF.Tau), StepDuration);
            car.Drive(0, true);
            return;
        }
        var previous = trackDistance;
        trackDistance = RcTrack.FindDistance(pose.Position, trackDistance);
        TourDistance += MathF.IEEERemainder(trackDistance - previous, RcTrack.Length);

        var speed = car.Speed;
        var target = RcTrack.GetPoint(trackDistance + 5 + 0.22f * MathF.Max(0, speed));
        var toTarget = QuaternionEx.Transform(target - pose.Position, QuaternionEx.Conjugate(QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, GetHeading(pose))));
        var angle = MathF.Atan(2 * 2 * RcCar.HalfBase * toTarget.X / (toTarget.X * toTarget.X + toTarget.Z * toTarget.Z));
        car.Steer(angle * 1.15f, StepDuration);
        var targetSpeed = RcTrack.Sections[RcTrack.GetSection(trackDistance)].Speed;
        car.Drive(Math.Clamp((targetSpeed - speed) * 0.12f, -0.6f, 1), false);

        var up = QuaternionEx.Transform(Vector3.UnitY, pose.Orientation).Y;
        stuckTime = up < 0.3f || MathF.Abs(speed) < 3 ? stuckTime + StepDuration : 0;
        if (stuckTime > 2)
        {
            ++RecoveryCount;
            stuckTime = 0;
            Place(RcTrack.GetPose(trackDistance, RcCar.RideHeight + 0.5f));
        }
        if (TourDistance >= RcTrack.Length)
        {
            ++CompletedTours;
            TourDistance -= RcTrack.Length;
        }
    }

    void DriveManually()
    {
        var active = Controls.Drive != 0 || Controls.Steering != 0 || Controls.Brake || car.ServoTarget != 0;
        if (active)
            Simulation.Awakener.AwakenBody(car.Chassis);
        if (!car.Body.Awake)
            return;
        var speed = car.Speed;
        //At high speed, the full angle would only make the front tires slide.
        car.Steer(Controls.Steering * RcCar.MaximumServoAngle / (1 + MathF.Abs(speed) * 0.02f), StepDuration);
        car.Drive(Controls.Drive * (Controls.Drive < 0 ? 0.5f : 1), Controls.Brake || (Controls.Drive < 0 && speed > 5) || (Controls.Drive > 0 && speed < -5));
    }

    public override void Update(Window window, Camera camera, Input input, float dt)
    {
        if (input != null)
        {
            Controls.Drive = (input.IsDown(Key.Up) ? 1 : 0) - (input.IsDown(Key.Down) ? 1 : 0);
            Controls.Steering = (input.IsDown(Key.Left) ? 1 : 0) - (input.IsDown(Key.Right) ? 1 : 0);
            Controls.Brake = input.IsDown(Key.Space);
            if (Controls.Drive != 0 || Controls.Steering != 0 || Controls.Brake)
                StopTour(camera);
            if (input.WasPushed(Key.T))
            {
                if (Touring)
                    StopTour(camera);
                else
                    StartTour(camera);
            }
            if (input.WasPushed(Key.R))
                PutBack();
            if (input.WasPushed(Key.C))
                SetFollowCar(camera, !followCar);
            if (input.WasPushed(Key.V))
            {
                automaticCamera = false;
                followCar = true;
                SetView(camera, (View)(((int)view + 1) % 4));
            }
            if (input.WasPushed(Key.Number1))
                showBody = !showBody;
            if (input.WasPushed(Key.Number2))
                SetSoft(!soft);
            if (input.WasPushed(Key.Number3))
                showLabels = !showLabels;
            if (input.WasPushed(Key.Number4))
                speedIndex = (speedIndex + 1) % speeds.Length;
            HandleInput(input);
        }

        realTime += dt;
        ++frameCount;
        //A slow frame may slow the car down, but it must not lead to an even slower next frame.
        dt = MathF.Min(pacer.Update(dt), 0.05f) * speeds[speedIndex];
        accumulator += dt;
        var start = Stopwatch.GetTimestamp();
        while (accumulator >= StepDuration)
        {
            accumulator -= StepDuration;
            var stepStart = Stopwatch.GetTimestamp();
            if (Touring)
                DriveTour();
            else
                DriveManually();
            //One car is too little work to share between threads.
            car.RecordPoses();
            Simulation.Timestep(StepDuration);
            simulatedTime += StepDuration;
            stepTime += Stopwatch.GetElapsedTime(stepStart).TotalMilliseconds;
            ++stepCount;
            if (Stopwatch.GetElapsedTime(start).TotalSeconds >= TimestepBudget)
            {
                //The computer is too slow or busy. Trying to catch up would take even longer in the next frame, so let the car slow down instead of the picture.
                accumulator %= StepDuration;
                break;
            }
        }
        model.Interpolate(accumulator / StepDuration);
        if (realTime >= 1)
        {
            displayedFrameRate = frameCount / realTime;
            displayedTimeRatio = simulatedTime / realTime;
            displayedStepTime = (float)(stepTime / Math.Max(1, stepCount));
            realTime = simulatedTime = frameCount = stepCount = 0;
            stepTime = 0;
        }

        //While the camera flies freely, it belongs to the user.
        if (Touring && automaticCamera && followCar)
        {
            var wanted = standingTime < 6.5f && TourDistance == 0 ? View.Steering : trackDistance is > 32 and < 76 ? View.Wheel : View.Chase;
            if (wanted != view)
                SetView(camera, wanted);
        }
        if (followCar)
            UpdateCamera(camera, dt);
    }

    /// <summary>
    /// Puts the car back onto its wheels at the closest point of the course.
    /// </summary>
    public void PutBack()
    {
        trackDistance = RcTrack.FindDistance(car.Body.Pose.Position);
        Place(RcTrack.GetPose(trackDistance, RcCar.RideHeight + 0.5f));
    }

    public override void AddShapes(Renderer renderer)
    {
        var shapes = Simulation.Shapes;
        void DrawStatic(StaticHandle handle, Vector3 color)
        {
            var reference = Simulation.Statics[handle];
            renderer.Shapes.AddShape(shapes, reference.Shape, reference.Pose, color);
        }
        var sand = new Vector3(0.6f, 0.44f, 0.27f);
        DrawStatic(track.Sand, sand);
        DrawStatic(track.Plain, sand);
        DrawStatic(track.Ramp, new Vector3(0.32f, 0.08f, 0.05f));
        foreach (var slab in track.Slabs)
            DrawStatic(slab.Handle, slab.Color);
        model.ShowBody = showBody && !ViewHidesBody;
        model.Draw(renderer, tires, soft);
    }

    void DrawLabels(Renderer renderer, Camera camera, TextBuilder text, Font font)
    {
        void Label(int part, Vector3 local, string label, bool mechanism = false)
        {
            const float height = 0.07f;
            var position = model.ToWorld(part, local);
            DifferentialSandboxDemo.DrawLabel(renderer, camera, text, font, position + (camera.Right + camera.Down) * (height * 0.09f), height, Vector3.Zero, label);
            DifferentialSandboxDemo.DrawLabel(renderer, camera, text, font, position, height, mechanism && MechanismIsAnimated ? new Vector3(0.45f, 0.85f, 1) : new Vector3(1, 0.85f, 0.3f), label);
        }
        switch (view)
        {
            case View.Steering:
                Label(RcCarPart.Chassis, RcCar.ServoAxle + new Vector3(0.05f, 0.45f, -0.1f), "servo", true);
                Label(RcCarPart.Chassis, RcCar.CrankAxle + new Vector3(0.05f, 0.35f, 0), MechanismIsAnimated ? "crank" : "servo saver", true);
                Label(RcCarPart.SteeringLink, new Vector3(0, 0.1f, 0), "steering link", true);
                Label(RcCarPart.Chassis, new Vector3(-0.75f, 0.3f, 1.35f), "tie rod", true);
                Label(RcCarPart.Chassis, new Vector3(0, 0.12f, RcCar.HalfBase), "differential");
                Label(RcCarPart.Chassis, new Vector3(0.75f, 0.6f, RcCar.HalfBase + 0.2f), "shock");
                break;
            case View.Rear:
                Label(RcCarPart.Chassis, new Vector3(0, 0.12f, -RcCar.HalfBase), "rear differential");
                Label(RcCarPart.Chassis, new Vector3(0, 0.3f, RcCar.CenterDifferential.Z), "center differential");
                Label(RcCarPart.Chassis, new Vector3(-0.3f, 0.45f, -0.6f), "motor");
                Label(RcCarPart.Chassis, new Vector3(0.75f, 0.6f, -RcCar.HalfBase - 0.2f), "shock");
                break;
        }
    }

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        var status = Status;
        var y = renderer.Surface.Resolution.Y - (status == null ? 172f : 194f);
        void Line(string line)
        {
            //White text alone is hard to read on sand.
            renderer.TextBatcher.Write(text.Clear().Append(line), new Vector2(21.5f, y + 1.5f), 18, Vector3.Zero, font);
            renderer.TextBatcher.Write(text, new Vector2(20, y), 18, Vector3.One, font);
            y += 22;
        }
        var state = "You are driving. T starts the tour again.";
        if (Touring)
            state = "Tour: " + (TourDistance == 0 && standingTime < 7 ? "The servo moves the wheels through its arm, a rod, cranks and tie rods" : RcTrack.Sections[RcTrack.GetSection(trackDistance)].Name);
        Line(state + ".");
        Line("Arrow keys: drive and steer, Space: brake, R: back onto the wheels, T: tour, C: camera follows the car or flies freely, V: next view.");
        Line($"1: body (now {(!showBody ? "off" : ViewHidesBody ? "on, but hidden in this view" : "on")}), 2: tires (now {(soft ? "soft" : "rigid")}), 3: labels, 4: speed of time (now {(speedIndex == 0 ? "real" : $"{speeds[speedIndex]:0.##} of real")}), J: joints.");
        var solver = Simulation.Solver;
        Line($"{car.Parts.Count} bodies, {car.JointCount} joints, {solver.SubstepCount} substeps with {solver.VelocityIterationCount} iterations, {1 / StepDuration:0} timesteps per second, {displayedStepTime:0.00} ms each. " +
            (MechanismIsAnimated ? "Blue labels: animated, yellow labels: simulated. " : "Mass of the servo arm to that of a wheel is 1:760. ") + (car.Body.Awake ? "" : "Asleep."));
        Line($"Speed {MathF.Abs(car.Speed) * 0.1f:0.0} m/s, servo {car.GetServoAngle() * 180 / MathF.PI:0} degrees, front wheels {car.GetSteeringAngle(0) * 180 / MathF.PI:0} and {car.GetSteeringAngle(1) * 180 / MathF.PI:0} degrees, " +
            $"largest gap in a joint {car.GetJointError() * 100:0.0} mm");
        if (status != null)
            Line(status);
        Line($"{displayedFrameRate:0} frames per second, {displayedTimeRatio:0.00} s simulated per real second.");
        if (showLabels)
            DrawLabels(renderer, camera, text, font);
        base.Render(renderer, camera, input, text, font);
    }

    protected override void OnDispose()
    {
        tires.Dispose();
        base.OnDispose();
    }
}
