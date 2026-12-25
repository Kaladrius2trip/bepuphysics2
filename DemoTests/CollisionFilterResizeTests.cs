using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Demos.Demos;
using Demos.Demos.Cars;
using Demos.Demos.Tanks;
using Xunit;

namespace DemoTests;

/// <summary>
/// The buffer with the collision filters of a vehicle or ragdoll can be resized while its parts are added. No filter may get lost then, or the parts would collide with each other.
/// </summary>
public class CollisionFilterResizeTests
{
    const int VehicleCount = 40;

    static CollidableProperty<T> CreateProperties<T>(BufferPool pool, out Simulation simulation) where T : unmanaged
    {
        simulation = Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), new SolveDescription(1, 1),
            initialAllocationSizes: new SimulationAllocationSizes(1, 1, 1, 1, 1, 1, 1));
        return new CollidableProperty<T>(simulation);
    }

    static void AssertBodyIgnoresWheels(CollidableProperty<CarBodyProperties> properties, BodyHandle body, params WheelHandles[] wheels)
    {
        foreach (var wheel in wheels)
        {
            Assert.False(SubgroupCollisionFilter.AllowCollision(properties[body].Filter, properties[wheel.Wheel].Filter), $"Body {body.Value} collides with its wheel {wheel.Wheel.Value}.");
            Assert.False(SubgroupCollisionFilter.AllowCollision(properties[wheel.Wheel].Filter, properties[body].Filter), $"Wheel {wheel.Wheel.Value} collides with its body {body.Value}.");
        }
    }

    /// <param name="previousBodyCount">Number of bodies that are there before the first tank. Determines during which part the buffer is resized.</param>
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(6)]
    [InlineData(7)]
    [InlineData(8)]
    [InlineData(9)]
    [InlineData(10)]
    [InlineData(11)]
    [InlineData(12)]
    public static void TankPartsIgnoreEachOther(int previousBodyCount)
    {
        var pool = new BufferPool();
        var properties = CreateProperties<TankDemoBodyProperties>(pool, out var simulation);
        for (int i = 0; i < previousBodyCount; ++i)
            simulation.Bodies.Add(BodyDescription.CreateKinematic(new Vector3(0, 0, i * 10 + 10), default, 0.01f));
        var wheelShape = new Cylinder(0.4f, 0.18f);
        var description = new TankDescription
        {
            Body = TankPartDescription.Create(10, new Box(4, 1, 5), RigidPose.Identity, 0.5f, simulation.Shapes),
            Turret = TankPartDescription.Create(1, new Box(1.5f, 0.7f, 2), new Vector3(0, 0.85f, 0.4f), 0.5f, simulation.Shapes),
            Barrel = TankPartDescription.Create(0.5f, new Box(0.2f, 0.2f, 3), new Vector3(0, 0.85f, -2.1f), 0.5f, simulation.Shapes),
            TurretAnchor = new Vector3(0, 0.5f, 0.4f),
            BarrelAnchor = new Vector3(0, 0.85f, -0.6f),
            TurretBasis = Quaternion.Identity,
            TurretServo = new ServoSettings(1, 0, 40),
            TurretSpring = new SpringSettings(10, 1),
            BarrelServo = new ServoSettings(1, 0, 40),
            BarrelSpring = new SpringSettings(10, 1),
            LeftTreadOffset = new Vector3(-1.9f, 0, 0),
            RightTreadOffset = new Vector3(1.9f, 0, 0),
            SuspensionLength = 1,
            SuspensionSettings = new SpringSettings(2.5f, 1.5f),
            WheelShape = simulation.Shapes.Add(wheelShape),
            WheelInertia = wheelShape.ComputeInertia(0.25f),
            WheelFriction = 1,
            TreadSpacing = 1,
            WheelCountPerTread = 5,
            WheelOrientation = QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, System.MathF.PI * -0.5f)
        };
        for (int i = 0; i < VehicleCount; ++i)
        {
            var tank = Tank.Create(simulation, properties, pool, new Vector3(i * 10, 0, 0), description);
            var pairs = new List<(BodyHandle, BodyHandle)> { (tank.Body, tank.Turret), (tank.Turret, tank.Barrel) };
            for (int j = 0; j < tank.WheelHandles.Length; ++j)
                pairs.Add((tank.Body, tank.WheelHandles[j]));
            foreach (var (a, b) in pairs)
            {
                Assert.False(SubgroupCollisionFilter.AllowCollision(properties[a].Filter, properties[b].Filter), $"Tank {i}: {a.Value} collides with {b.Value}.");
                Assert.False(SubgroupCollisionFilter.AllowCollision(properties[b].Filter, properties[a].Filter), $"Tank {i}: {b.Value} collides with {a.Value}.");
            }
        }
        simulation.Dispose();
        pool.Clear();
    }

    [Fact]
    public static void CarBodiesIgnoreTheirWheels()
    {
        var pool = new BufferPool();
        var properties = CreateProperties<CarBodyProperties>(pool, out var simulation);
        var bodyShape = new Box(1.85f, 0.7f, 4.73f);
        var wheelShape = new Cylinder(0.4f, 0.18f);
        var bodyIndex = simulation.Shapes.Add(bodyShape);
        var wheelIndex = simulation.Shapes.Add(wheelShape);
        const float x = 0.9f, y = -0.1f, z = 1.7f;
        for (int i = 0; i < VehicleCount; ++i)
        {
            var car = SimpleCar.Create(simulation, properties, new Vector3(i * 10, 0, 0), bodyIndex, bodyShape.ComputeInertia(10), 0.5f, wheelIndex, wheelShape.ComputeInertia(0.25f), 2,
                new Vector3(-x, y, z), new Vector3(x, y, z), new Vector3(-x, y, -z), new Vector3(x, y, -z), new Vector3(0, -1, 0), 0.25f,
                new SpringSettings(5, 0.7f), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, System.MathF.PI * 0.5f));
            AssertBodyIgnoresWheels(properties, car.Body, car.FrontLeftWheel, car.FrontRightWheel, car.BackLeftWheel, car.BackRightWheel);
        }
        simulation.Dispose();
        pool.Clear();
    }

    [Fact]
    public static void TractorBodiesIgnoreTheirWheels()
    {
        var pool = new BufferPool();
        var properties = CreateProperties<CarBodyProperties>(pool, out var simulation);
        for (int i = 0; i < VehicleCount; ++i)
        {
            var tractor = Tractor.Create(simulation, pool, properties, new Vector3(i * 10, 0, 0));
            AssertBodyIgnoresWheels(properties, tractor.Body, tractor.FrontLeftWheel, tractor.FrontRightWheel, tractor.BackLeftWheel, tractor.BackRightWheel);
        }
        simulation.Dispose();
        pool.Clear();
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(7)]
    [InlineData(10)]
    public static void RagdollPartsIgnoreTheirNeighbors(int previousBodyCount)
    {
        var pool = new BufferPool();
        var properties = CreateProperties<SubgroupCollisionFilter>(pool, out var simulation);
        for (int i = 0; i < previousBodyCount; ++i)
            simulation.Bodies.Add(BodyDescription.CreateKinematic(new Vector3(0, 0, i * 10 + 10), default, 0.01f));
        for (int i = 0; i < VehicleCount; ++i)
        {
            var ragdoll = RagdollDemo.AddRagdoll(new Vector3(i * 10, 0, 0), Quaternion.Identity, i, properties, simulation);
            var pairs = new (BodyHandle A, BodyHandle B)[]
            {
                (ragdoll.Hips, ragdoll.Abdomen), (ragdoll.Abdomen, ragdoll.Chest), (ragdoll.Chest, ragdoll.Head),
                (ragdoll.Chest, ragdoll.RightArm.UpperArm), (ragdoll.Chest, ragdoll.LeftArm.UpperArm), (ragdoll.Hips, ragdoll.RightLeg.UpperLeg), (ragdoll.Hips, ragdoll.LeftLeg.UpperLeg)
            };
            foreach (var (a, b) in pairs)
            {
                Assert.False(SubgroupCollisionFilter.AllowCollision(properties[a], properties[b]), $"Ragdoll {i}: {a.Value} collides with {b.Value}.");
                Assert.False(SubgroupCollisionFilter.AllowCollision(properties[b], properties[a]), $"Ragdoll {i}: {b.Value} collides with {a.Value}.");
            }
        }
        simulation.Dispose();
        pool.Clear();
    }
}
