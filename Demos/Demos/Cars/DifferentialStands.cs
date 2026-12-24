using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using DemoRenderer;
using DemoRenderer.UI;
using DemoUtilities;

namespace Demos.Demos.Cars;

/// <summary>
/// Driven axles on stands whose wheels can be grabbed and stopped with the mouse. The lower row uses the <see cref="Differential"/> constraint,
/// the upper row the simpler <see cref="DifferentialMotor"/>, which has no input shaft, with the same lock settings.
/// </summary>
public sealed class DifferentialStands
{
    public struct Stand
    {
        public string Name;
        public BodyHandle Frame;
        public BodyHandle Left;
        public BodyHandle Right;
        /// <summary>
        /// Input shaft. Not used if the stand is driven by a <see cref="DifferentialMotor"/>.
        /// </summary>
        public BodyHandle Input;
        public bool HasInputShaft;
        public ConstraintHandle Differential;
    }

    const float StandRatio = 4;
    public static readonly string[] LockNames = { "open", "limited slip", "locked" };
    public static readonly (float Preload, float Bias)[] LockSettings = { (0, 0), (0.2f, 0.3f), (float.MaxValue, 0) };
    static readonly string[][] lockLabels =
    {
        new[] { "OPEN", "LockPreload = 0, LockBias = 0", "Both wheels always get equal torque.", "Stop one: the other turns twice as fast." },
        new[] { "LIMITED SLIP", "LockPreload = 0.2, LockBias = 0.3", "Friction sends more torque to the slower wheel.", "Stop one: the other still turns, but drags on it." },
        new[] { "LOCKED", "LockPreload = max", "Both wheels are forced to the same speed.", "Stop one: the other stops too." },
    };

    readonly Simulation simulation;
    readonly CollidableProperty<CarBodyProperties> properties;
    readonly RigidPose pose;
    readonly float scale;
    //The first three stands use Differential, the last three use DifferentialMotor in the same order.
    readonly Stand[] stands = new Stand[6];
    public ReadOnlySpan<Stand> All => stands;

    /// <summary>
    /// Adds the stands to a simulation.
    /// </summary>
    /// <param name="pose">Point on the ground below the middle of the stands. The input shafts point along its Z axis.</param>
    /// <param name="scale">Units per meter. The inertia of the wheels doesn't depend on it, so all torques are the same at any scale.</param>
    public DifferentialStands(Simulation simulation, CollidableProperty<CarBodyProperties> properties, in RigidPose pose, float scale = 1)
    {
        this.simulation = simulation;
        this.properties = properties;
        this.pose = pose;
        this.scale = scale;
        for (int i = 0; i < LockNames.Length; ++i)
        {
            var (preload, bias) = LockSettings[i];
            stands[i] = AddStand(LockNames[i], new Vector3(i * 5 - 5, 2.5f, 0), true, preload, bias);
            stands[i + 3] = AddStand($"motor, {LockNames[i]}", new Vector3(i * 5 - 5, 6.8f, 0), false, preload, bias);
        }
    }

    BodyHandle AddShaft(BodyHandle frame, Vector3 offset, Vector3 axis, float radius, float length, float mass, ref SubgroupCollisionFilter frameFilter, int filterId)
    {
        offset *= scale;
        //Cylinders are aligned with their local Y axis.
        var shape = new Cylinder(radius * scale, length * scale);
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, axis, out var orientation);
        RigidPose.MultiplyWithoutOverlap(new RigidPose(offset, orientation), simulation.Bodies[frame].Pose, out var shaftPose);
        var shaft = simulation.Bodies.Add(BodyDescription.CreateDynamic(shaftPose, shape.ComputeInertia(mass / (scale * scale)), simulation.Shapes.Add(shape), 0.01f));
        simulation.Solver.Add(frame, shaft, new Hinge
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

    Stand AddStand(string name, Vector3 position, bool hasInputShaft, float preload, float bias)
    {
        RigidPose.MultiplyWithoutOverlap(new RigidPose(position * scale), pose, out var framePose);
        var frame = simulation.Bodies.Add(BodyDescription.CreateKinematic(framePose, simulation.Shapes.Add(new Box(0.8f * scale, 0.8f * scale, 0.8f * scale)), 0.01f));
        ref var frameProperties = ref properties.Allocate(frame);
        frameProperties = new CarBodyProperties { Friction = 1, Filter = new SubgroupCollisionFilter(frame.Value, 0) };
        var frameFilter = frameProperties.Filter;
        Stand stand = default;
        stand.Name = name;
        stand.Frame = frame;
        stand.Left = AddShaft(frame, new Vector3(-1, 0, 0), Vector3.UnitX, 1, 0.3f, 1, ref frameFilter, 1);
        stand.Right = AddShaft(frame, new Vector3(1, 0, 0), Vector3.UnitX, 1, 0.3f, 1, ref frameFilter, 2);
        stand.HasInputShaft = hasInputShaft;
        if (hasInputShaft)
            stand.Input = AddShaft(frame, new Vector3(0, 0, 0.9f), Vector3.UnitZ, 0.2f, 0.8f, 0.5f, ref frameFilter, 3);
        properties[frame].Filter = frameFilter;
        if (!hasInputShaft)
        {
            //Same speed and torque at the wheels as the other stands get through their input shafts.
            stand.Differential = simulation.Solver.Add(stand.Left, stand.Right, frame,
                new DifferentialMotor(Vector3.UnitY, Vector3.UnitY, 20 / StandRatio, new MotorSettings(2 * StandRatio, 1e-3f)) { LockPreload = preload, LockBias = bias });
            return stand;
        }
        stand.Differential = simulation.Solver.Add(stand.Left, stand.Right, stand.Input, frame,
            new Differential(Vector3.UnitY, Vector3.UnitY, Vector3.UnitY, StandRatio) { LockPreload = preload, LockBias = bias });
        simulation.Solver.Add(stand.Input, frame, new AngularAxisMotor { LocalAxisA = Vector3.UnitY, TargetVelocity = 20, Settings = new MotorSettings(2, 1e-3f) });
        return stand;
    }

    public float GetSpin(BodyHandle shaft)
    {
        var body = simulation.Bodies[shaft];
        QuaternionEx.TransformUnitY(body.Pose.Orientation, out var axis);
        return Vector3.Dot(body.Velocity.Angular, axis);
    }

    public DifferentialTorques ReadTorques(in Stand stand, float substepDuration) => stand.HasInputShaft ?
        DifferentialTorques.Read(simulation, stand.Differential, substepDuration) :
        DifferentialTorques.ReadMotor(simulation, stand.Differential, substepDuration);

    /// <summary>
    /// Describes every stand above it.
    /// </summary>
    public void DrawLabels(Renderer renderer, Camera camera, TextBuilder text, Font font)
    {
        for (int i = 0; i < stands.Length; ++i)
        {
            var labels = lockLabels[i % 3];
            DifferentialSandboxDemo.DrawLabel(renderer, camera, text, font, simulation.Bodies[stands[i].Frame].Pose.Position + new Vector3(0, 1.3f * scale, 0), 0.19f * scale, new Vector3(1, 0.8f, 0.2f),
                stands[i].HasInputShaft ? labels : new[] { $"MOTOR, {labels[0]}", "No input shaft. " + labels[1], labels[2], labels[3] });
        }
    }
}
