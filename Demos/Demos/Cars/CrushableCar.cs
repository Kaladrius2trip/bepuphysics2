using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// A wrecked car whose roof gives way under a heavy vehicle and stays down. One unit is 10 cm.
/// </summary>
/// <remarks>The roof is a body of its own on a spring with a limited force. When something presses harder, the length of the spring at rest follows.</remarks>
public sealed class CrushableCar
{
    public const float Length = 44, Width = 18, BaseHeight = 9, Height = BaseHeight + CabinHeight;
    const float CabinHeight = 5.5f, RoofThickness = 0.8f;
    static readonly Vector3 roofSize = new(20, RoofThickness, 15);
    /// <summary>
    /// Height of the middle of the roof above that of the base, before and after it was crushed completely.
    /// </summary>
    const float RoofOffset = BaseHeight * 0.5f + CabinHeight - RoofThickness * 0.5f, CrushedOffset = BaseHeight * 0.5f + 0.9f;
    const float BaseMass = 60, RoofMass = 8;
    /// <summary>
    /// A wheel of the monster truck presses with about 9800, one of the tractor with half of that.
    /// </summary>
    const float YieldForce = 6500;

    readonly Simulation simulation;
    readonly RigidPose startPose;
    readonly BodyHandle roof;
    readonly ConstraintHandle spring;
    readonly Vector3 color;
    float restOffset = RoofOffset;

    public BodyHandle Base { get; }
    /// <summary>
    /// 0 for an intact roof, 1 for one that can't go any lower.
    /// </summary>
    public float Damage => (RoofOffset - restOffset) / (RoofOffset - CrushedOffset);

    /// <param name="pose">Point on the ground below the middle of the car. The car is long along the X axis.</param>
    public CrushableCar(Simulation simulation, CollidableProperty<CarBodyProperties> properties, in RigidPose pose, Vector3 color)
    {
        this.simulation = simulation;
        this.color = color;
        RigidPose.MultiplyWithoutOverlap(new RigidPose(new Vector3(0, BaseHeight * 0.5f, 0)), pose, out startPose);
        SubgroupCollisionFilter filter = default;
        BodyHandle Add(Vector3 size, float mass, float height)
        {
            var shape = new Box(size.X, size.Y, size.Z);
            RigidPose.MultiplyWithoutOverlap(new RigidPose(new Vector3(0, height, 0)), startPose, out var bodyPose);
            var handle = simulation.Bodies.Add(BodyDescription.CreateDynamic(bodyPose, shape.ComputeInertia(mass), new CollidableDescription(simulation.Shapes.Add(shape), 1), 0.05f));
            if (height == 0)
                filter = new SubgroupCollisionFilter(handle.Value, 0) { CollidableSubgroups = 0 };
            properties.Allocate(handle) = new CarBodyProperties { Friction = 0.8f, Filter = filter };
            return handle;
        }
        Base = Add(new Vector3(Length, BaseHeight, Width), BaseMass, 0);
        roof = Add(roofSize, RoofMass, RoofOffset);
        var joint = new SpringSettings(30, 1);
        simulation.Solver.Add(Base, roof, new PointOnLineServo { LocalDirection = Vector3.UnitY, ServoSettings = ServoSettings.Default, SpringSettings = joint });
        simulation.Solver.Add(Base, roof, new AngularServo { TargetRelativeRotationLocalA = Quaternion.Identity, ServoSettings = ServoSettings.Default, SpringSettings = joint });
        simulation.Solver.Add(Base, roof, new LinearAxisLimit { LocalAxis = Vector3.UnitY, MinimumOffset = CrushedOffset, MaximumOffset = RoofOffset + 0.5f, SpringSettings = joint });
        spring = simulation.Solver.Add(Base, roof, CreateSpring());
    }

    LinearAxisServo CreateSpring() => new()
    {
        LocalPlaneNormal = Vector3.UnitY,
        TargetOffset = restOffset,
        ServoSettings = new ServoSettings(float.MaxValue, 0, YieldForce),
        SpringSettings = new SpringSettings(20, 1)
    };

    float GetOffset(in RigidPose basePose, in RigidPose roofPose) => Vector3.Dot(roofPose.Position - basePose.Position, QuaternionEx.Transform(Vector3.UnitY, basePose.Orientation));

    /// <summary>
    /// Lets the metal keep its shape. Call it once per timestep.
    /// </summary>
    public void Update()
    {
        var body = simulation.Bodies[Base];
        if (!body.Awake)
            return;
        //Metal springs back a little.
        const float elastic = 0.4f;
        var offset = MathF.Max(CrushedOffset, GetOffset(body.Pose, simulation.Bodies[roof].Pose)) + elastic;
        if (offset >= restOffset)
            return;
        restOffset = offset;
        simulation.Solver.ApplyDescription(spring, CreateSpring());
    }

    /// <summary>
    /// Puts the repaired car back to its place.
    /// </summary>
    public void Restore()
    {
        simulation.Awakener.AwakenBody(Base);
        restOffset = RoofOffset;
        simulation.Solver.ApplyDescription(spring, CreateSpring());
        void Place(BodyHandle handle, float height)
        {
            var body = simulation.Bodies[handle];
            RigidPose.MultiplyWithoutOverlap(new RigidPose(new Vector3(0, height, 0)), startPose, out body.Pose);
            body.Velocity = default;
            body.UpdateBounds();
        }
        Place(Base, 0);
        Place(roof, RoofOffset);
    }

    /// <summary>
    /// Meshes that all cars share.
    /// </summary>
    public sealed class Model
    {
        readonly Dictionary<Vector3, PaintedMesh> bases = new();
        readonly LinkModel links;
        readonly BufferPool pool;

        public Model(BufferPool pool)
        {
            this.pool = pool;
            links = new LinkModel(pool);
        }

        PaintedMesh GetBase(Vector3 color)
        {
            if (bases.TryGetValue(color, out var mesh))
                return mesh;
            var builder = new PaintedMesh.Builder();
            Vector3 dark = new(0.02f), chrome = new(0.4f, 0.41f, 0.43f);
            const float bottom = BaseHeight * -0.5f, top = BaseHeight * 0.5f;
            builder.AddBox(color, new(0, 0.7f, 0), new(Length, BaseHeight - 3, Width));
            builder.AddBox(color, new(0, top - 0.4f, 0), new(Length - 2, 0.8f, Width - 1.6f));
            builder.AddBox(dark, new(0, bottom + 1.6f, 0), new(Length - 6, 1, Width - 2));
            for (int x = -1; x <= 1; x += 2)
            {
                builder.AddBox(chrome, new(Length * 0.5f * x, -1, 0), new(0.8f, 1.2f, Width - 1));
                for (int z = -1; z <= 1; z += 2)
                {
                    //The wheels are flat.
                    var wheel = new Vector3(13.5f * x, bottom + 2.7f, (Width * 0.5f - 1) * z);
                    builder.AddTube(dark, wheel, wheel + new Vector3(0, 0, 1.2f * z), 2.7f, 18);
                    builder.AddTube(chrome, wheel, wheel + new Vector3(0, 0, 1.3f * z), 1.5f, 10);
                    builder.AddBox(x > 0 ? new Vector3(1, 0.95f, 0.75f) : new Vector3(0.6f, 0.02f, 0.02f), new(Length * 0.5f * x, 1.8f, 6.6f * z), new(0.3f, 1.2f, 2.4f));
                }
            }
            return bases[color] = builder.Build(pool, 5);
        }

        public void Draw(Renderer renderer, CrushableCar car, Func<BodyHandle, RigidPose> getPose)
        {
            var shapes = car.simulation.Shapes;
            RigidPose basePose = getPose(car.Base), roofPose = getPose(car.roof);
            GetBase(car.color).Draw(renderer, shapes, basePose);
            renderer.Shapes.AddShape(new Box(roofSize.X, roofSize.Y, roofSize.Z), shapes, roofPose, car.color);
            var offset = car.GetOffset(basePose, roofPose);
            var gap = offset - BaseHeight * 0.5f - RoofThickness * 0.5f;
            if (gap <= 0.05f)
                return;
            //Glass between the base and the roof, and the pillars, which end up in odd places once they are bent.
            RigidPose.Transform(new Vector3(0, BaseHeight * 0.5f + gap * 0.5f, 0), basePose, out var glass);
            renderer.Shapes.AddShape(new Box(roofSize.X + 1.5f, gap, roofSize.Z - 0.6f), shapes, new RigidPose(glass, basePose.Orientation), new Vector3(0.02f, 0.03f, 0.04f));
            for (int x = -1; x <= 1; x += 2)
            {
                for (int z = -1; z <= 1; z += 2)
                {
                    RigidPose.Transform(new Vector3((roofSize.X * 0.5f + 4) * x, BaseHeight * 0.5f, (Width * 0.5f - 1) * z), basePose, out var bottom);
                    RigidPose.Transform(new Vector3((roofSize.X * 0.5f - 0.4f) * x, 0, (roofSize.Z * 0.5f - 0.4f) * z), roofPose, out var top);
                    links.DrawRod(renderer, shapes, bottom, top, 0.45f, car.color);
                }
            }
        }
    }
}
