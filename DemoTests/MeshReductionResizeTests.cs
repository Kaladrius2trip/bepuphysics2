using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuUtilities;
using BepuUtilities.Memory;
using Xunit;

namespace DemoTests;

public unsafe class MeshReductionResizeTests
{
    static void FindManyTriangles(void* mesh, Vector3 min, Vector3 max, BufferPool pool, Shapes shapes, ref MeshReduction.ChildEnumerator enumerator)
    {
        for (int i = 1; i < 2000; ++i)
            enumerator.LoopBody(i);
    }

    static void GetTestTriangle(void* mesh, int index, out Triangle triangle)
    {
        triangle = index == 1999
            ? new Triangle(Vector3.Zero, new Vector3(0, 0, 1), new Vector3(1, 0, 0))
            : new Triangle(new Vector3(100, 0, 0), new Vector3(100, 0, 1), new Vector3(101, 0, 0));
    }

    /// <summary>
    /// Far more triangles are found around the contact than were in the pair, which resizes the table of triangles.
    /// </summary>
    [Fact]
    public static void MeshReductionKeepsResultsWhenTableIsResized()
    {
        var pool = new BufferPool();
        const int count = 200;
        pool.Take<Triangle>(count, out var triangles);
        pool.Take<NonconvexReductionChild>(count, out var children);
        for (int i = 0; i < count; ++i)
        {
            triangles[i] = new Triangle(Vector3.Zero, new Vector3(-1, 0, 0), new Vector3(0, 0, 1));
            children[i] = new NonconvexReductionChild { ChildIndexA = i };
        }
        //The contact is on the edge that is shared with the last triangle, and its normal points into that triangle's face.
        children[0].Manifold.Count = 1;
        children[0].Manifold.Normal = new Vector3(-0.6f, 0.8f, 0);
        children[0].Manifold.Contact0.Offset = new Vector3(0, 0, 0.5f);
        children[0].Manifold.Contact0.Depth = 0.1f;
        MeshReduction.ReduceManifolds(ref triangles, ref children, 0, count, false, new BoundingBox(new Vector3(-1), new Vector3(1)), Matrix3x3.Identity, Matrix3x3.Identity,
            null, &FindManyTriangles, &GetTestTriangle, null, pool);
        Assert.Equal(0, children[0].Manifold.Count);
        pool.Clear();
    }
}
