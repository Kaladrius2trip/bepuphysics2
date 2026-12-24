using System;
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
/// Regression tests for sweeps against compounds and meshes.
/// </summary>
public static class CompoundSweepTests
{
    const float Dt = 1 / 60f;

    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    static float Range(Random random, float min, float max) => min + (max - min) * random.NextSingle();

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
