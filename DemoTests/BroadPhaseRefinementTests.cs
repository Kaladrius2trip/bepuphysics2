using System;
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

public class BroadPhaseRefinementTests
{
    static Simulation CreateSimulation(BufferPool pool, SolveDescription solveDescription) =>
        Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(default, 0, 0), solveDescription);

    static float Range(Random random, float min, float max) => min + (max - min) * random.NextSingle();

    static Vector3 RandomVector(Random random, float extent) => new(Range(random, -extent, extent), Range(random, -extent, extent), Range(random, -extent, extent));

    /// <summary>
    /// Without threads, the broad phase has to pass on all choices of the refinement scheduler too.
    /// </summary>
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public static void SingleThreadedRefinementFollowsScheduler(bool usePriorityQueue)
    {
        const int refinementSize = 32, subtreeCount = 2;
        var pool = new BufferPool();
        var simulation = CreateSimulation(pool, new SolveDescription(1, 1));
        var random = new Random(5);
        var sphere = simulation.Shapes.Add(new Sphere(1));
        for (int i = 0; i < 500; ++i)
            simulation.Statics.Add(new StaticDescription(RandomVector(random, 100) * new Vector3(1, 0.1f, random.NextSingle()), sphere));
        ref var tree = ref simulation.BroadPhase.StaticTree;
        simulation.BroadPhase.StaticRefinementSchedule = (int _, in Tree _, out int rootSize, out int count, out int subtreeSize, out bool priority) =>
        {
            rootSize = refinementSize;
            count = subtreeCount;
            subtreeSize = refinementSize;
            priority = usePriorityQueue;
        };
        pool.Take<byte>(tree.GetSerializedByteCount(), out var data);
        tree.Serialize(data);
        var expected = new Tree(data, pool);
        var expectedStart = 0;
        for (int i = 0; i < 10; ++i)
        {
            expected.Refine2(refinementSize, ref expectedStart, subtreeCount, refinementSize, pool, usePriorityQueue);
            simulation.BroadPhase.Update2();
        }
        for (int i = 0; i < tree.NodeCount; ++i)
        {
            Assert.Equal(expected.Nodes[i].A.Index, tree.Nodes[i].A.Index);
            Assert.Equal(expected.Nodes[i].B.Index, tree.Nodes[i].B.Index);
        }
        simulation.Dispose();
        pool.Clear();
    }
}
