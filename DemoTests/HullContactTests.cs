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

    struct DeepestContactCallbacks : ICollisionCallbacks
    {
        public (float Depth, Vector3 Normal, Vector3 OffsetA)[] Deepest;
        public bool AllowCollisionTesting(int pairId, int childA, int childB) => true;
        public void OnChildPairCompleted(int pairId, int childA, int childB, ref ConvexContactManifold manifold) { }
        public void OnPairCompleted<TManifold>(int pairId, ref TManifold manifold) where TManifold : unmanaged, IContactManifold<TManifold>
        {
            Deepest[pairId].Depth = float.MinValue;
            for (int i = 0; i < manifold.Count; ++i)
            {
                manifold.GetContact(i, out var offset, out var normal, out var depth, out _);
                if (depth > Deepest[pairId].Depth)
                    Deepest[pairId] = (depth, normal, offset);
            }
        }
    }

    static float FindExtent(in ConvexHull hull, Quaternion orientation, Vector3 direction)
    {
        var extent = float.MinValue;
        for (int i = 0; i < hull.Points.Length * Vector<float>.Count; ++i)
        {
            hull.GetPoint(i, out var point);
            extent = MathF.Max(extent, Vector3.Dot(Vector3.Transform(point, orientation), direction));
        }
        return extent;
    }

    /// <summary>
    /// The planes of several faces of a thin hull pass close to the closest point, so the other shape can miss the chosen face. There must be a contact in the right place anyway.
    /// </summary>
    [Theory]
    [InlineData("Box", true)]
    [InlineData("Hull", true)]
    [InlineData("Cylinder", true)]
    [InlineData("Capsule", true)]
    [InlineData("Triangle", true)]
    [InlineData("Box", false)]
    [InlineData("Hull", false)]
    [InlineData("Cylinder", false)]
    [InlineData("Capsule", false)]
    [InlineData("Triangle", false)]
    public static void OverlappingThinHullsHaveContacts(string other, bool isPlate)
    {
        const float margin = 0.01f;
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultCollisionTaskRegistry();
        var random = new Random(5);
        var size = isPlate ? new Vector3(1, 0.001f, 1) : new Vector3(0.003f, 1, 0.003f);
        Vector3 RandomPoint(float extent) => new(Range(random, -extent, extent), Range(random, -extent, extent), Range(random, -extent, extent));
        var hulls = new List<TypedIndex>();
        while (hulls.Count < 50)
        {
            var points = new Vector3[random.Next(6, 30)];
            for (int i = 0; i < points.Length; ++i)
                points[i] = RandomPoint(1) * size;
            if (ConvexHullHelper.CreateShape(points, pool, out _, out var hull))
                hulls.Add(shapes.Add(hull));
        }
        var triangle = new Triangle(new Vector3(-1, 0, -1), new Vector3(1, 0, -1), new Vector3(0, 0, 1));
        var otherIndex = other switch
        {
            "Box" => shapes.Add(new Box(1, 1, 1)),
            "Hull" => shapes.Add(new ConvexHull(CreatePrism(6, 0.6f, 1), pool, out _)),
            "Cylinder" => shapes.Add(new Cylinder(0.5f, 1)),
            "Capsule" => shapes.Add(new Capsule(0.5f, 1)),
            _ => shapes.Add(triangle)
        };
        const int count = 50000;
        var pairs = new (int Hull, Vector3 HullToOther, Quaternion HullOrientation, Quaternion OtherOrientation)[count];
        var callbacks = new DeepestContactCallbacks { Deepest = new (float, Vector3, Vector3)[count] };
        var batcher = new CollisionBatcher<DeepestContactCallbacks>(pool, shapes, registry, Dt, callbacks);
        Quaternion RandomOrientation() => Quaternion.Normalize(new Quaternion(RandomPoint(1), Range(random, 0.1f, 1)));
        for (int i = 0; i < count; ++i)
        {
            //The center of the hull is in the other shape, so they always overlap or, for triangles, almost touch.
            //Triangles only collide on one side, so the hull lies on that side, almost parallel to the triangle and within the margin.
            var orientation = RandomOrientation();
            var hullOrientation = RandomOrientation();
            var center = RandomPoint(0.35f);
            if (other == "Triangle")
            {
                center = new Vector3(Range(random, -0.2f, 0.2f), 0.005f, Range(random, -0.5f, 0));
                var lying = isPlate ? Quaternion.CreateFromAxisAngle(Vector3.UnitY, Range(random, 0, MathF.Tau)) :
                    Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2) * Quaternion.CreateFromAxisAngle(Vector3.UnitX, Range(random, 0, MathF.Tau));
                hullOrientation = Quaternion.Normalize(orientation * new Quaternion(Range(random, -1e-3f, 1e-3f), 0, Range(random, -1e-3f, 1e-3f), 1) * lying);
            }
            pairs[i] = (random.Next(hulls.Count), Vector3.Transform(-center, orientation), hullOrientation, orientation);
            batcher.Add(hulls[pairs[i].Hull], otherIndex, pairs[i].HullToOther, pairs[i].HullOrientation, orientation, margin, new PairContinuation(i));
        }
        batcher.Flush();
        int missing = 0, wrong = 0;
        for (int i = 0; i < count; ++i)
        {
            var (depth, normal, offset) = callbacks.Deepest[i];
            if (!(depth >= -margin))
            {
                ++missing;
                continue;
            }
            //Contacts with the round side of cylinders and capsules are clamped to the side instead of the hull's face, so they can be next to a thin hull.
            if (other == "Cylinder" || other == "Capsule")
                continue;
            //The contact can be on the surface of either shape, so it's within the hull if looked at along the normal.
            ref var hull = ref shapes.GetShape<ConvexHull>(hulls[pairs[i].Hull].Index);
            var orientation = pairs[i].HullOrientation;
            Helpers.BuildOrthonormalBasis(normal, out var x, out var y);
            if (Vector3.Dot(offset, x) > FindExtent(hull, orientation, x) + 1e-2f || Vector3.Dot(offset, -x) > FindExtent(hull, orientation, -x) + 1e-2f ||
                Vector3.Dot(offset, y) > FindExtent(hull, orientation, y) + 1e-2f || Vector3.Dot(offset, -y) > FindExtent(hull, orientation, -y) + 1e-2f)
                ++wrong;
        }
        Assert.True(missing == 0 && wrong == 0, $"{missing} of {count} pairs have no contacts, {wrong} have contacts in the wrong place.");
        shapes.Dispose();
        pool.Clear();
    }

    /// <summary>
    /// The faces of a thin plate are almost perpendicular to the contact normal if a round shape stands next to its edge. Contacts must not be deeper than the shapes overlap.
    /// </summary>
    [Theory]
    [InlineData("Cylinder")]
    [InlineData("Capsule")]
    public static void ContactsAreNotDeeperThanTheOverlap(string other)
    {
        const float radius = 0.5f, halfLength = 0.5f;
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultCollisionTaskRegistry();
        var random = new Random(5);
        var hulls = new List<TypedIndex>();
        while (hulls.Count < 50)
        {
            var points = new Vector3[random.Next(6, 30)];
            for (int i = 0; i < points.Length; ++i)
                points[i] = new Vector3(Range(random, -1, 1), Range(random, -0.001f, 0.001f), Range(random, -1, 1));
            if (ConvexHullHelper.CreateShape(points, pool, out _, out var hull))
                hulls.Add(shapes.Add(hull));
        }
        var otherIndex = other == "Cylinder" ? shapes.Add(new Cylinder(radius, halfLength * 2)) : shapes.Add(new Capsule(radius, halfLength * 2));
        const int count = 50000;
        var pairs = new (int Hull, Vector3 HullToOther, Quaternion HullOrientation)[count];
        var callbacks = new DeepestContactCallbacks { Deepest = new (float, Vector3, Vector3)[count] };
        var batcher = new CollisionBatcher<DeepestContactCallbacks>(pool, shapes, registry, Dt, callbacks);
        for (int i = 0; i < count; ++i)
        {
            pairs[i] = (random.Next(hulls.Count), new Vector3(Range(random, -1, 1), Range(random, -0.35f, 0.35f), Range(random, -1, 1)), Quaternion.CreateFromAxisAngle(Vector3.UnitY, Range(random, 0, MathF.Tau)));
            batcher.Add(hulls[pairs[i].Hull], otherIndex, pairs[i].HullToOther, pairs[i].HullOrientation, Quaternion.Identity, 0.01f, new PairContinuation(i));
        }
        batcher.Flush();
        int tooDeep = 0;
        for (int i = 0; i < count; ++i)
        {
            var (depth, normal, _) = callbacks.Deepest[i];
            if (depth == float.MinValue)
                continue;
            var otherExtent = halfLength * MathF.Abs(normal.Y) + radius * (other == "Cylinder" ? MathF.Sqrt(MathF.Max(0, 1 - normal.Y * normal.Y)) : 1);
            ref var hull = ref shapes.GetShape<ConvexHull>(hulls[pairs[i].Hull].Index);
            var overlap = otherExtent + Vector3.Dot(pairs[i].HullToOther, normal) + FindExtent(hull, pairs[i].HullOrientation, -normal);
            if (!(depth <= overlap + 1e-3f))
                ++tooDeep;
        }
        Assert.True(tooDeep == 0, $"{tooDeep} of {count} pairs have contacts that are deeper than the overlap.");
        shapes.Dispose();
        pool.Clear();
    }

    /// <summary>
    /// The normal of a contact with the cap of a tilted cylinder is not parallel to the cylinder's axis, so projecting the hull onto the cap also moves it sideways. The deepest contact must match the overlap of the shapes.
    /// </summary>
    [Fact]
    public static void ContactsWithTiltedCylinderCapsMatchTheOverlap()
    {
        const float radius = 0.5f, halfLength = 0.5f;
        var pool = new BufferPool();
        var shapes = new Shapes(pool, 16);
        var registry = DefaultTypes.CreateDefaultCollisionTaskRegistry();
        var random = new Random(5);
        var hulls = new List<TypedIndex>();
        while (hulls.Count < 50)
        {
            var points = new Vector3[random.Next(6, 30)];
            for (int i = 0; i < points.Length; ++i)
                points[i] = new Vector3(Range(random, -1, 1), Range(random, -0.5f, 0.5f), Range(random, -1, 1));
            if (ConvexHullHelper.CreateShape(points, pool, out _, out var hull))
                hulls.Add(shapes.Add(hull));
        }
        var cylinderIndex = shapes.Add(new Cylinder(radius, halfLength * 2));
        const int count = 20000;
        var pairs = new (int Hull, Vector3 HullToCylinder, Quaternion HullOrientation, Quaternion CylinderOrientation)[count];
        var callbacks = new DeepestContactCallbacks { Deepest = new (float, Vector3, Vector3)[count] };
        var batcher = new CollisionBatcher<DeepestContactCallbacks>(pool, shapes, registry, Dt, callbacks);
        for (int i = 0; i < count; ++i)
        {
            //Every second cylinder is upside down, so that both caps are tested.
            var tiltDirection = Range(random, 0, MathF.Tau);
            var tiltAxis = new Vector3(MathF.Cos(tiltDirection), 0, MathF.Sin(tiltDirection));
            pairs[i] = (random.Next(hulls.Count), new Vector3(Range(random, -1, 1), Range(random, 0.7f, 1.1f), Range(random, -1, 1)),
                Quaternion.CreateFromAxisAngle(Vector3.UnitY, Range(random, 0, MathF.Tau)), Quaternion.CreateFromAxisAngle(tiltAxis, Range(random, 0.1f, 0.7f) + (i % 2 == 0 ? 0 : MathF.PI)));
            batcher.Add(hulls[pairs[i].Hull], cylinderIndex, pairs[i].HullToCylinder, pairs[i].HullOrientation, pairs[i].CylinderOrientation, 0.01f, new PairContinuation(i));
        }
        batcher.Flush();
        int tested = 0, tooDeep = 0, tooShallow = 0;
        for (int i = 0; i < count; ++i)
        {
            var (depth, normal, _) = callbacks.Deepest[i];
            if (depth == float.MinValue)
                continue;
            var normalDotAxis = Vector3.Dot(normal, Vector3.Transform(Vector3.UnitY, pairs[i].CylinderOrientation));
            //The side of the cylinder is used instead of the cap at steeper angles.
            if (MathF.Abs(normalDotAxis) < 0.71f)
                continue;
            ++tested;
            var cylinderExtent = halfLength * MathF.Abs(normalDotAxis) + radius * MathF.Sqrt(MathF.Max(0, 1 - normalDotAxis * normalDotAxis));
            ref var hull = ref shapes.GetShape<ConvexHull>(hulls[pairs[i].Hull].Index);
            var overlap = cylinderExtent + Vector3.Dot(pairs[i].HullToCylinder, normal) + FindExtent(hull, pairs[i].HullOrientation, -normal);
            if (depth > overlap + 1e-2f)
                ++tooDeep;
            else if (!(depth >= overlap - 1e-2f))
                ++tooShallow;
        }
        Assert.True(tested > count / 10, $"Only {tested} of {count} pairs have contacts with the cap.");
        Assert.True(tooDeep == 0 && tooShallow == 0, $"{tooDeep} of {tested} pairs have contacts that are deeper than the overlap, {tooShallow} have only contacts that are too shallow.");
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
