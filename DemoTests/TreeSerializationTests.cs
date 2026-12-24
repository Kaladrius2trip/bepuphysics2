using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Trees;
using BepuUtilities;
using BepuUtilities.Collections;
using BepuUtilities.Memory;
using Xunit;

namespace DemoTests;

public class TreeSerializationTests
{
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(10)]
    public static void TreesSurviveSerialization(int leafCount)
    {
        var pool = new BufferPool();
        var source = new Tree(pool, 16);
        for (int i = 0; i < leafCount; ++i)
            source.Add(new BoundingBox { Min = new Vector3(i), Max = new Vector3(i + 0.5f) }, pool);
        var data = new byte[source.GetSerializedByteCount()];
        source.Serialize(data);
        var loaded = new Tree(data, pool);
        Assert.Equal(source.LeafCount, loaded.LeafCount);
        Assert.Equal(source.NodeCount, loaded.NodeCount);
        loaded.Validate();
        //Loaded trees have to be able to grow.
        for (int i = leafCount; i < leafCount + 20; ++i)
            loaded.Add(new BoundingBox { Min = new Vector3(i), Max = new Vector3(i + 0.5f) }, pool);
        loaded.Validate();
        var found = new LeafCounter();
        loaded.GetOverlaps(new Vector3(-1), new Vector3(100), pool, ref found);
        Assert.Equal(leafCount + 20, found.Count);
        pool.Clear();
    }

    struct LeafCounter : IBreakableForEach<int>
    {
        public int Count;
        public bool LoopBody(int i)
        {
            ++Count;
            return true;
        }
    }
}
