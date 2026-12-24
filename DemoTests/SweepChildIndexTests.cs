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

public class SweepChildIndexTests
{
    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    struct SweepHandler : ISweepHitHandler
    {
        public List<int> Children;
        public bool AllowTest(CollidableReference collidable) => true;
        public bool AllowTest(CollidableReference collidable, int childIndex)
        {
            Children.Add(childIndex);
            return true;
        }
        public void OnHit(ref float maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable) { }
        public void OnHitAtZeroT(ref float maximumT, CollidableReference collidable) { }
    }

    [Fact]
    public static void SweepReportsTestedTriangles()
    {
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1));
        const int count = 4;
        pool.Take<Triangle>(count, out var triangles);
        for (int i = 0; i < count; ++i)
            triangles[i] = new Triangle(new Vector3(i * 10, 0, 0), new Vector3(i * 10, 0, 1), new Vector3(i * 10 + 1, 0, 0));
        simulation.Statics.Add(new StaticDescription(Vector3.Zero, simulation.Shapes.Add(new Mesh(triangles, Vector3.One, pool))));
        for (int i = 0; i < count; ++i)
        {
            var handler = new SweepHandler { Children = new List<int>() };
            simulation.Sweep(new Sphere(0.1f), new Vector3(i * 10 + 0.2f, 5, 0.2f), new Vector3(0, -1, 0), 10, pool, ref handler);
            Assert.Equal(new[] { i }, handler.Children);
        }
        simulation.Dispose();
        pool.Clear();
    }
}
