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
/// Regression tests for contacts between overlapping convex hulls.
/// </summary>
public static class HullContactTests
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
    /// With a tiny tilt they are almost perpendicular, and projecting onto them would give depths far beyond the size of the shapes.
    /// </summary>
    [Theory]
    [InlineData(4, 0)]
    [InlineData(6, 0)]
    [InlineData(4, 1e-9f)]
    [InlineData(6, 1e-9f)]
    [InlineData(4, 1e-6f)]
    [InlineData(6, 1e-6f)]
    public static void OverlappingHullsHaveFiniteContacts(int sides, float tilt)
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
            batcher.Add(hull, hull, offset, Quaternion.Normalize(RandomYaw() * new Quaternion(tilt / 2, 0, 0, 1)), RandomYaw(), 0.01f, new PairContinuation(i));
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
}
