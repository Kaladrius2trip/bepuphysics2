using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuUtilities;
using BepuUtilities.Memory;
using Xunit;

namespace DemoTests;

public class RejectedTriangleTests
{
    const float Dt = 1 / 60f;

    class ManifoldResult
    {
        public int Count;
        public Vector3 Normal;
        public float Depth;
    }

    struct FilteringCallbacks : ICollisionCallbacks
    {
        public ManifoldResult Result;
        public int RejectedChild;
        public bool AllowCollisionTesting(int pairId, int childA, int childB) => childB != RejectedChild;
        public void OnChildPairCompleted(int pairId, int childA, int childB, ref ConvexContactManifold manifold) { }
        public void OnPairCompleted<TManifold>(int pairId, ref TManifold manifold) where TManifold : unmanaged, IContactManifold<TManifold>
        {
            Result.Count = manifold.Count;
            if (manifold.Count > 0)
                manifold.GetContact(0, out _, out Result.Normal, out Result.Depth, out _);
        }
    }

    /// <summary>
    /// Triangles that the callbacks reject must not affect the contacts of other triangles. They used to do so through whatever a previous pair had left in memory.
    /// </summary>
    [Fact]
    public static void RejectedTrianglesDoNotAffectContacts()
    {
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultCollisionTaskRegistry();
        pool.Take<Triangle>(2, out var triangles);
        //A flat quad out of two triangles that share an edge at x = 0. The front faces +Y.
        triangles[0] = new Triangle(new Vector3(0, 0, -5), new Vector3(0, 0, 5), new Vector3(-5, 0, 0));
        triangles[1] = new Triangle(new Vector3(0, 0, 5), new Vector3(0, 0, -5), new Vector3(5, 0, 0));
        var mesh = shapes.Add(new Mesh(triangles, Vector3.One, pool));
        var sphere = shapes.Add(new Sphere(1));
        //The center of the sphere is above triangle 1, so without triangle 1 it hits the edge of triangle 0.
        var spherePosition = new Vector3(0.4f, 0.7f, 0);
        var result = new ManifoldResult();
        void Test(int rejectedChild)
        {
            result.Count = -1;
            var batcher = new CollisionBatcher<FilteringCallbacks>(pool, shapes, registry, Dt, new FilteringCallbacks { Result = result, RejectedChild = rejectedChild });
            batcher.Add(sphere, mesh, -spherePosition, Quaternion.Identity, Quaternion.Identity, 0.1f, new PairContinuation(0));
            batcher.Flush();
        }
        for (int i = 0; i < 4; ++i)
        {
            Test(-1);
            Assert.Equal(1, result.Count);
            Assert.Equal(1, MathF.Abs(result.Normal.Y), 3);
            Test(1);
            Assert.Equal(1, result.Count);
            Assert.Equal(Vector3.Normalize(spherePosition).Y, MathF.Abs(result.Normal.Y), 3);
        }
        shapes.Dispose();
        pool.Clear();
    }
}
