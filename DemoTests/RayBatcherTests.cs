using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuPhysics.Trees;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public class RayBatcherTests
{
    struct HitCounter : IRayHitHandler
    {
        public int[] Counts;
        public bool AllowTest(CollidableReference collidable) => true;
        public bool AllowTest(CollidableReference collidable, int childIndex) => true;
        public void OnRayHit(in RayData ray, ref float maximumT, float t, Vector3 normal, CollidableReference collidable, int childIndex) => ++Counts[ray.Id];
    }

    static void CountHits<TShape>(TShape shape, int rayCount) where TShape : unmanaged, IShape
    {
        var pool = new BufferPool();
        var simulation = Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), new SolveDescription(1, 1));
        simulation.Statics.Add(new StaticDescription(Vector3.Zero, simulation.Shapes.Add(shape)));
        var handler = new HitCounter { Counts = new int[rayCount] };
        var batcher = new SimulationRayBatcher<HitCounter>(pool, simulation, handler);
        var direction = new Vector3(0, -1, 0);
        for (int i = 0; i < rayCount; ++i)
        {
            var origin = new Vector3(i * 0.01f - 0.2f, 5, 0.1f);
            batcher.Add(ref origin, ref direction, 10, i);
        }
        batcher.Flush();
        batcher.Dispose();
        simulation.Dispose();
        pool.Clear();
        Assert.All(handler.Counts, count => Assert.Equal(1, count));
    }

    /// <summary>
    /// The number of rays decides whether the shapes are tested with one ray or with many at once.
    /// </summary>
    [Theory]
    [InlineData(1)]
    [InlineData(5)]
    [InlineData(9)]
    [InlineData(17)]
    [InlineData(40)]
    public static void EveryRayHitsAShapeOnce(int rayCount)
    {
        CountHits(new Box(1, 1, 1), rayCount);
        CountHits(new Cylinder(0.5f, 1), rayCount);
        var pool = new BufferPool();
        var points = new Vector3[8];
        for (int i = 0; i < points.Length; ++i)
            points[i] = new Vector3((i & 1) - 0.5f, (i >> 1 & 1) - 0.5f, (i >> 2) - 0.5f);
        CountHits(new ConvexHull(points, pool, out _), rayCount);
        pool.Clear();
    }
}
