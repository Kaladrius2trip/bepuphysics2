using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

/// <summary>
/// Regression tests for contacts between overlapping convex hulls and for sweeps against compounds and meshes.
/// </summary>
public static class HullContactAndSweepTests
{
    const float Dt = 1 / 60f;

    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    static float Range(Random random, float min, float max) => min + (max - min) * random.NextSingle();

    static Vector3[] CreatePrism(int sides, float radius, float height)
    {
        var points = new Vector3[sides * 2];
        for (int i = 0; i < sides; ++i)
        {
            var angle = i * MathF.Tau / sides;
            points[2 * i] = new Vector3(MathF.Cos(angle) * radius, height / 2, MathF.Sin(angle) * radius);
            points[2 * i + 1] = points[2 * i] - new Vector3(0, height, 0);
        }
        return points;
    }

    struct FiniteContactCallbacks : ICollisionCallbacks
    {
        public List<int> InvalidPairs;
        public bool AllowCollisionTesting(int pairId, int childA, int childB) => true;
        public void OnChildPairCompleted(int pairId, int childA, int childB, ref ConvexContactManifold manifold) { }
        public void OnPairCompleted<TManifold>(int pairId, ref TManifold manifold) where TManifold : unmanaged, IContactManifold<TManifold>
        {
            if (manifold.Count == 0)
                InvalidPairs.Add(pairId);
            for (int i = 0; i < manifold.Count; ++i)
            {
                manifold.GetContact(i, out var offset, out var normal, out var depth, out _);
                //The shapes are about 1 unit large, so a contact can't be much deeper.
                if (!float.IsFinite(offset.LengthSquared() + normal.LengthSquared()) || !(MathF.Abs(depth) < 2))
                {
                    InvalidPairs.Add(pairId);
                    return;
                }
            }
        }
    }

    /// <summary>
    /// The top faces of shapes at the same height are perpendicular to a horizontal contact normal, so contacts can't be projected along the normal onto them.
    /// </summary>
    [Theory]
    [InlineData(4)]
    [InlineData(6)]
    public static void OverlappingHullsHaveFiniteContacts(int sides)
    {
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultCollisionTaskRegistry();
        var hull = shapes.Add(new ConvexHull(CreatePrism(sides, 0.6f, 1), pool, out _));
        var random = new Random(5);
        const int count = 20000;
        var callbacks = new FiniteContactCallbacks { InvalidPairs = new List<int>() };
        var batcher = new CollisionBatcher<FiniteContactCallbacks>(pool, shapes, registry, Dt, callbacks);
        Quaternion RandomYaw() => Quaternion.CreateFromAxisAngle(Vector3.UnitY, Range(random, 0, MathF.Tau));
        for (int i = 0; i < count; ++i)
        {
            //The hulls overlap in all orientations.
            var offset = new Vector3(Range(random, -0.55f, 0.55f), 0, Range(random, -0.55f, 0.55f));
            batcher.Add(hull, hull, offset, RandomYaw(), RandomYaw(), 0.01f, new PairContinuation(i));
        }
        batcher.Flush();
        Assert.True(callbacks.InvalidPairs.Count == 0, $"{callbacks.InvalidPairs.Count} of {count} pairs have invalid contacts.");
        shapes.Dispose();
        pool.Clear();
    }

    [Fact]
    public static void OverlappingHullsSeparate()
    {
        var pool = new BufferPool();
        const int count = 200;
        var random = new Random(5);
        int broken = 0;
        for (int i = 0; i < count; ++i)
        {
            var simulation = CreateSimulation(pool, new SolveDescription(4, 1));
            var hull = new ConvexHull(CreatePrism(4, 0.6f, 1), pool, out _);
            var shape = simulation.Shapes.Add(hull);
            BodyHandle Add(Vector3 position) => simulation.Bodies.Add(BodyDescription.CreateDynamic(
                new RigidPose(position, Quaternion.CreateFromAxisAngle(Vector3.UnitY, Range(random, 0, MathF.Tau))), hull.ComputeInertia(1), shape, -1));
            var a = Add(Vector3.Zero);
            var b = Add(new Vector3(Range(random, -0.6f, 0.6f), 0, Range(random, -0.6f, 0.6f)));
            for (int j = 0; j < 60; ++j)
            {
                simulation.Timestep(Dt);
                var sum = simulation.Bodies[a].Pose.Position + simulation.Bodies[b].Pose.Position;
                if (!float.IsFinite(sum.LengthSquared()))
                {
                    ++broken;
                    break;
                }
            }
            simulation.Dispose();
        }
        Assert.True(broken == 0, $"{broken} of {count} simulations are broken.");
        pool.Clear();
    }

    static TypedIndex CreateWall(Simulation simulation, BufferPool pool, string wall)
    {
        //The front of the wall is at z = 0 and faces +Z. It is 6 units wide and high.
        const int size = 6;
        const float thickness = 0.1f;
        if (wall == "Box")
            return simulation.Shapes.Add(new Box(size, size, thickness));
        if (wall == "Mesh")
        {
            pool.Take<Triangle>(size * size * 2, out var triangles);
            for (int i = 0; i < size * size; ++i)
            {
                var corner = new Vector3(i % size - size / 2, i / size - size / 2, thickness / 2);
                triangles[2 * i] = new Triangle(corner, corner + new Vector3(1, 1, 0), corner + new Vector3(1, 0, 0));
                triangles[2 * i + 1] = new Triangle(corner, corner + new Vector3(0, 1, 0), corner + new Vector3(1, 1, 0));
            }
            return simulation.Shapes.Add(new Mesh(triangles, Vector3.One, pool));
        }
        pool.Take<CompoundChild>(size * size, out var children);
        var box = simulation.Shapes.Add(new Box(1, 1, thickness));
        for (int i = 0; i < size * size; ++i)
            children[i] = new CompoundChild(new RigidPose(new Vector3(i % size - size / 2 + 0.5f, i / size - size / 2 + 0.5f, 0)), box);
        return wall == "Compound" ? simulation.Shapes.Add(new Compound(children)) : simulation.Shapes.Add(new BigCompound(children, simulation.Shapes, pool));
    }

    /// <summary>
    /// Counts bodies that pass through a wall despite continuous collision detection.
    /// </summary>
    static int CountTunneling(string wall, bool compoundProjectile, float speed, int count)
    {
        const float radius = 0.05f;
        var pool = new BufferPool();
        var random = new Random(5);
        int passed = 0;
        for (int i = 0; i < count; ++i)
        {
            var simulation = CreateSimulation(pool, new SolveDescription(4, 1));
            simulation.Statics.Add(new StaticDescription(new Vector3(0, 0, -0.05f), CreateWall(simulation, pool, wall)));
            var sphere = new Sphere(radius);
            var shape = simulation.Shapes.Add(sphere);
            if (compoundProjectile)
            {
                pool.Take<CompoundChild>(1, out var children);
                children[0] = new CompoundChild(RigidPose.Identity, shape);
                shape = simulation.Shapes.Add(new Compound(children));
            }
            var projectile = simulation.Bodies.Add(BodyDescription.CreateDynamic(
                new Vector3(Range(random, -2, 2), Range(random, -2, 2), Range(random, 1, 3)), new Vector3(0, 0, -speed), sphere.ComputeInertia(1),
                //Limiting the speculative margin leaves the work to the sweep.
                new CollidableDescription(shape, 0.01f, ContinuousDetection.Continuous()), -1));
            for (int j = 0; j < 30; ++j)
                simulation.Timestep(Dt);
            if (simulation.Bodies[projectile].Pose.Position.Z < -0.5f)
                ++passed;
            simulation.Dispose();
        }
        pool.Clear();
        return passed;
    }

    [Theory]
    [InlineData("Box", true)]
    [InlineData("Compound", false)]
    [InlineData("Compound", true)]
    [InlineData("BigCompound", false)]
    [InlineData("BigCompound", true)]
    [InlineData("Mesh", false)]
    [InlineData("Mesh", true)]
    public static void ContinuousDetectionStopsFastBodies(string wall, bool compoundProjectile)
    {
        const int count = 300;
        var passed = CountTunneling(wall, compoundProjectile, 20, count);
        Assert.True(passed == 0, $"{passed} of {count} projectiles passed through the wall.");
    }

    struct NearestHitHandler : ISweepHitHandler
    {
        public float T;
        public bool AllowTest(CollidableReference collidable) => true;
        public bool AllowTest(CollidableReference collidable, int childIndex) => true;
        public void OnHit(ref float maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable) => T = MathF.Min(T, t);
        public void OnHitAtZeroT(ref float maximumT, CollidableReference collidable) => T = 0;
    }

    /// <summary>
    /// Only the distance matters, not how it is split into velocity and time.
    /// </summary>
    [Theory]
    [InlineData("Compound")]
    [InlineData("BigCompound")]
    [InlineData("Mesh")]
    public static void SweepsReachChildrenForAnyDuration(string wall)
    {
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1));
        simulation.Statics.Add(new StaticDescription(new Vector3(0, 0, -0.05f), CreateWall(simulation, pool, wall)));
        const float distance = 5;
        foreach (var duration in new[] { 4, 1, 0.5f, 1 / 60f })
        {
            var handler = new NearestHitHandler { T = float.MaxValue };
            simulation.Sweep(new Sphere(0.1f), new Vector3(0.3f, 0.2f, 0.9f * distance + 0.1f), new Vector3(0, 0, -distance / duration), duration, pool, ref handler);
            Assert.True(handler.T < float.MaxValue, $"The sweep over {duration} seconds missed.");
            Assert.Equal(0.9f, handler.T / duration, 2);
        }
        simulation.Dispose();
        pool.Clear();
    }
}
