using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;
using Demos.Demos.Cars;

namespace Demos.Demos.Vehicles;

/// <summary>
/// Obstacles for the tractor and for the monster trucks, with and without a trailer, on the plain beside the <see cref="RcTrack"/>. One unit is 10 cm.
/// </summary>
public sealed class Arena
{
    const float Ground = RcTrack.PlainHeight;
    /// <summary>
    /// The two straights of each course.
    /// </summary>
    const float TractorX = -190, TractorReturnX = -320, TruckX = 270, TruckReturnX = 420, TrailerX = 560, TrailerReturnX = 710;

    public static readonly Course TractorCourse = new StadiumCourse(TractorX, TractorReturnX, 0, 430, Ground, (_, _) => 30);
    public static readonly Course TruckCourse = new StadiumCourse(TruckX, TruckReturnX, -60, 720, Ground, (point, returning) => (returning, point.Z) switch
    {
        (true, > 390 and < 640) => 25,
        (true, > 40 and < 250) => 22,
        (true, _) => 60,
        (false, < 0) => 50,
        (false, < 170) => 55,
        (false, < 360) => 45,
        (false, < 480) => 95,
        _ => 55
    });

    /// <summary>
    /// A gentler course, on which a careful driver keeps the load.
    /// </summary>
    public static readonly Course TrailerCourse = new StadiumCourse(TrailerX, TrailerReturnX, -60, 560, Ground, (point, returning) => (returning, point.Z) switch
    {
        (false, > 0 and < 190) => 40,
        (false, > 240 and < 500) => 55,
        (true, > 60 and < 480) => 45,
        _ => 38
    });

    /// <summary>
    /// Middle of the row of cars.
    /// </summary>
    public static readonly Vector3 CarsPosition = new(TruckX, Ground, 270);
    public static readonly Vector3 JumpPosition = new(TruckX, Ground, 470);
    public static readonly Vector3 WallPosition = new(TruckReturnX, Ground, 320);
    public static readonly Vector3 MoundsPosition = new(TruckReturnX, Ground, 520);
    public static readonly Vector3 TrailerBumpsPosition = new(TrailerX, Ground, 110);
    public static readonly Vector3 BouldersPosition = new(TruckReturnX, Ground, 140);

    readonly Simulation simulation;
    readonly CollidableProperty<CarBodyProperties> properties;
    readonly List<(StaticHandle Handle, Vector3 Color)> statics = new();
    readonly List<(BodyHandle Handle, RigidPose Pose, Vector3 Color)> boxes = new();
    readonly CrushableCar.Model carModel;
    public List<CrushableCar> Cars { get; } = new();

    static readonly Vector3 dirt = new(0.24f, 0.13f, 0.06f), concrete = new(0.3f, 0.3f, 0.29f), stone = new(0.2f, 0.19f, 0.18f);

    void AddStatic<TShape>(in TShape shape, in RigidPose pose, Vector3 color) where TShape : unmanaged, IShape =>
        statics.Add((simulation.Statics.Add(new StaticDescription(pose, simulation.Shapes.Add(shape))), color));

    /// <summary>
    /// Adds a cylinder that lies across the course and looks out of the ground.
    /// </summary>
    void AddMound(float x, float z, float width, float height, float radius) =>
        AddStatic(new Cylinder(radius, width), new RigidPose(new Vector3(x, Ground + height - radius, z), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f)), dirt);

    /// <summary>
    /// Adds a slope between two heights. Its lower end lies in the ground, so there is no edge.
    /// </summary>
    void AddSlope(float x, float width, float startZ, float startHeight, float endZ, float endHeight, Vector3 color)
    {
        const float thickness = 4;
        Vector3 start = new(x, Ground + startHeight, startZ), end = new(x, Ground + endHeight, endZ);
        var orientation = QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, -MathF.Atan2(end.Y - start.Y, endZ - startZ));
        AddStatic(new Box(width, thickness, Vector3.Distance(start, end)), new RigidPose((start + end) * 0.5f - QuaternionEx.Transform(new Vector3(0, thickness * 0.5f, 0), orientation), orientation), color);
    }

    public Arena(Simulation simulation, BufferPool pool, CollidableProperty<CarBodyProperties> properties)
    {
        this.simulation = simulation;
        this.properties = properties;
        carModel = new CrushableCar.Model(pool);
        AddTractorObstacles();
        AddTruckObstacles();
        AddTrailerObstacles();
    }

    void AddTractorObstacles()
    {
        //The course of SoftTireDemo: a kerb under the left wheels, stones, and a ramp up and down.
        AddStatic(new Box(20, 3, 30), new Vector3(TractorX + 13, Ground, 82), concrete);
        var random = new Random(5);
        for (int i = 0; i < 14; ++i)
        {
            var radius = 1.2f + random.NextSingle();
            var position = new Vector3(TractorX + (i % 2 * 2 - 1) * (7.2f + 2.5f * random.NextSingle()), Ground - radius * 0.4f, 112 + i * 2.1f);
            if (i % 3 == 0)
                AddStatic(new Box(radius * 1.6f, radius * 1.4f, radius * 1.3f), new RigidPose(position, QuaternionEx.CreateFromYawPitchRoll(random.NextSingle() * 3, random.NextSingle(), random.NextSingle())), stone);
            else
                AddStatic(new Sphere(radius), position, stone);
        }
        AddSlope(TractorX, 50, 200, -0.5f, 280, 19.5f, concrete);
        AddSlope(TractorX, 50, 280, 19.5f, 292, 19.5f, concrete);
        AddSlope(TractorX, 50, 292, 19.5f, 372, -0.5f, concrete);
        //Furrows on the way back.
        for (int i = 0; i < 6; ++i)
            AddMound(TractorReturnX, 260 - i * 26, 50, 1.6f, 10);
    }

    void AddTruckObstacles()
    {
        for (int i = 0; i < 4; ++i)
            AddMound(TruckX, 20 + i * 36, 80, 4, 14);

        //Cars side by side between two ramps.
        Vector3[] colors = { new(0.55f, 0.05f, 0.03f), new(0.75f, 0.7f, 0.6f), new(0.05f, 0.25f, 0.3f), new(0.7f, 0.45f, 0.03f), new(0.12f, 0.3f, 0.08f) };
        const float spacing = CrushableCar.Width + 1.5f;
        for (int i = 0; i < colors.Length; ++i)
        {
            var position = CarsPosition + new Vector3(i % 2 * 3 - 1.5f, 0, (i - 2) * spacing);
            Cars.Add(new CrushableCar(simulation, properties, new RigidPose(position, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, i % 2 == 0 ? 0 : MathF.PI)), colors[i]));
        }
        const float carsEnd = 2.5f * spacing + 1.5f;
        AddSlope(TruckX, 50, CarsPosition.Z - carsEnd - 32, -0.5f, CarsPosition.Z - carsEnd, 8, dirt);
        AddSlope(TruckX, 50, CarsPosition.Z + carsEnd, 8, CarsPosition.Z + carsEnd + 32, -0.5f, dirt);

        //Jump: steeper and steeper on the way up, with a long slope to land on.
        const int steps = 5;
        const float angle = 0.4f, length = 55;
        const float radius = length / 0.3894f; //sin(angle)
        for (int i = 0; i < steps; ++i)
        {
            static (float Z, float Height) Get(int step)
            {
                var (sin, cos) = MathF.SinCos(angle * step / steps);
                return (radius * sin, radius * (1 - cos));
            }
            var (startZ, startHeight) = Get(i);
            var (endZ, endHeight) = Get(i + 1);
            AddSlope(TruckX, 50, JumpPosition.Z - length + startZ, startHeight - 0.05f, JumpPosition.Z - length + endZ, endHeight - 0.05f, dirt);
        }
        AddSlope(TruckX, 60, 520, 11, 545, 11, dirt);
        AddSlope(TruckX, 60, 545, 11, 625, -0.5f, dirt);

        //Mounds under the left and the right wheels in turn, so the axles tilt against each other.
        for (int i = 0; i < 6; ++i)
            AddMound(TruckReturnX + (i % 2 * 2 - 1) * MonsterTruck.HalfTrack, 610 - i * MonsterTruck.HalfBase * 2, 16, 6.5f, 14);

        //Wall of light boxes.
        const float boxSize = 9;
        var box = new Box(boxSize, boxSize, boxSize);
        var boxShape = simulation.Shapes.Add(box);
        var boxInertia = box.ComputeInertia(3);
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 7 - row; ++column)
            {
                RigidPose pose = WallPosition + new Vector3((column - (6 - row) * 0.5f) * (boxSize + 0.3f), (row + 0.5f) * boxSize, 0);
                var handle = simulation.Bodies.Add(BodyDescription.CreateDynamic(pose, boxInertia, new CollidableDescription(boxShape, 1), 0.05f));
                properties.Allocate(handle) = new CarBodyProperties { Friction = 0.7f, Filter = new SubgroupCollisionFilter(handle.Value, 0) };
                boxes.Add((handle, pose, (row + column) % 2 == 0 ? new Vector3(0.75f, 0.12f, 0.03f) : new Vector3(0.75f, 0.72f, 0.65f)));
            }
        }

        //Boulders.
        var random = new Random(4);
        for (int i = 0; i < 26; ++i)
        {
            var size = 7 + 5 * random.NextSingle();
            var position = BouldersPosition + new Vector3((random.NextSingle() - 0.5f) * 56, 0, (random.NextSingle() - 0.5f) * 150);
            position.Y = Ground + 2 + 3.5f * random.NextSingle() - size;
            AddStatic(new Sphere(size), position, stone * (0.8f + 0.5f * random.NextSingle()));
        }
    }

    void AddTrailerObstacles()
    {
        //Bumps under the left and the right wheels in turn, for the leaf springs.
        for (int i = 0; i < 6; ++i)
            AddMound(TrailerX + (i % 2 * 2 - 1) * Trailer.HalfTrack, 50 + i * 24, 18, 2.2f, 14);
        //A hill to pull the load over.
        AddSlope(TrailerX, 60, 270, -0.5f, 350, 14, dirt);
        AddSlope(TrailerX, 60, 350, 14, 390, 14, dirt);
        AddSlope(TrailerX, 60, 390, 14, 470, -0.5f, dirt);
        //Low waves across the whole way back.
        for (int i = 0; i < 9; ++i)
            AddMound(TrailerReturnX, 420 - i * 38, 60, 1.5f, 20);
    }

    /// <summary>
    /// Call this once per timestep.
    /// </summary>
    public void Update()
    {
        foreach (var car in Cars)
            car.Update();
    }

    /// <summary>
    /// Repairs the cars and builds the wall again.
    /// </summary>
    public void Restore()
    {
        foreach (var car in Cars)
            car.Restore();
        foreach (var (handle, pose, _) in boxes)
        {
            simulation.Awakener.AwakenBody(handle);
            var body = simulation.Bodies[handle];
            body.Pose = pose;
            body.Velocity = default;
            body.UpdateBounds();
        }
    }

    public void Draw(Renderer renderer, Func<BodyHandle, RigidPose> getPose)
    {
        foreach (var (handle, color) in statics)
        {
            var reference = simulation.Statics[handle];
            renderer.Shapes.AddShape(simulation.Shapes, reference.Shape, reference.Pose, color);
        }
        foreach (var (handle, _, color) in boxes)
            renderer.Shapes.AddShape(simulation.Shapes, simulation.Bodies[handle].Collidable.Shape, getPose(handle), color);
        foreach (var car in Cars)
            carModel.Draw(renderer, car, getPose);
    }
}
