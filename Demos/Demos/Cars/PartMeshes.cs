using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics.Collidables;
using BepuUtilities.Memory;

namespace Demos.Demos.Cars;

/// <summary>
/// Builds small meshes of machine parts that are only drawn.
/// </summary>
/// <remarks>All vertices are shifted by <see cref="MeshOffset"/>. Subtract the rotated offset from the position when drawing.</remarks>
public static class PartMeshes
{
    /// <summary>
    /// The renderer draws dark lines wherever a local coordinate is a whole number. Keeping all vertices between 0 and 1 leaves small parts clean.
    /// </summary>
    public static readonly Vector3 MeshOffset = new(0.5f);

    //Parts are built around their own Y axis, with the first tooth on the X axis.
    public static void AddTriangle(List<Triangle> triangles, Vector3 a, Vector3 b, Vector3 c, Vector3 outward)
    {
        //Mesh triangles are one sided and wind clockwise when seen from the front.
        if (Vector3.Dot(Vector3.Cross(b - a, c - a), outward) > 0)
            (b, c) = (c, b);
        triangles.Add(new Triangle(a + MeshOffset, b + MeshOffset, c + MeshOffset));
    }

    public static void AddQuad(List<Triangle> triangles, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 outward)
    {
        AddTriangle(triangles, a, b, c, outward);
        AddTriangle(triangles, a, c, d, outward);
    }

    public static void AddBox(List<Triangle> triangles, Vector3 center, Vector3 x, Vector3 y, Vector3 z)
    {
        void AddSides(Vector3 normal, Vector3 u, Vector3 v)
        {
            for (int i = -1; i <= 1; i += 2)
            {
                var face = center + normal * i;
                AddQuad(triangles, face - u - v, face + u - v, face + u + v, face - u + v, normal * i);
            }
        }
        AddSides(x, y, z);
        AddSides(y, z, x);
        AddSides(z, x, y);
    }

    /// <summary>
    /// Adds a ring around the Y axis whose outer radius follows a repeating profile.
    /// </summary>
    public static void AddRing(List<Triangle> triangles, float minimumY, float maximumY, float innerRadius, int repetitions, params ReadOnlySpan<(float Phase, float Radius)> profile)
    {
        Vector3 Point(float turn, float radius)
        {
            var (sin, cos) = MathF.SinCos(turn * MathF.Tau);
            return new Vector3(cos * radius, 0, sin * radius);
        }
        Vector3 bottom = new(0, minimumY, 0), top = new(0, maximumY, 0);
        var count = repetitions * profile.Length;
        for (int i = 0; i < count; ++i)
        {
            var current = profile[i % profile.Length];
            var next = profile[(i + 1) % profile.Length];
            var start = (i / profile.Length + current.Phase) / repetitions;
            var end = ((i + 1) / profile.Length + next.Phase) / repetitions;
            Vector3 outerA = Point(start, current.Radius), outerB = Point(end, next.Radius);
            Vector3 innerA = Point(start, innerRadius), innerB = Point(end, innerRadius);
            var edge = outerB - outerA;
            AddQuad(triangles, outerA + bottom, outerB + bottom, outerB + top, outerA + top, new Vector3(edge.Z, 0, -edge.X));
            AddQuad(triangles, innerA + top, outerA + top, outerB + top, innerB + top, Vector3.UnitY);
            AddQuad(triangles, innerA + bottom, outerA + bottom, outerB + bottom, innerB + bottom, -Vector3.UnitY);
            if (innerRadius > 0)
                AddQuad(triangles, innerA + bottom, innerB + bottom, innerB + top, innerA + top, -(innerA + innerB));
        }
    }

    public static void AddGear(List<Triangle> triangles, float minimumY, float maximumY, float radius, int toothCount)
    {
        var root = radius - 0.02f;
        var tip = radius + 0.015f;
        AddRing(triangles, minimumY, maximumY, 0, toothCount, (-0.27f, root), (-0.12f, tip), (0.12f, tip), (0.27f, root));
    }

    //Six flat sides make the rotation of a shaft visible.
    public static void AddShaft(List<Triangle> triangles, float minimumY, float maximumY, float radius) => AddRing(triangles, minimumY, maximumY, 0, 6, (0, radius));

    public static Mesh CreateMesh(List<Triangle> triangles, BufferPool pool)
    {
        pool.Take<Triangle>(triangles.Count, out var buffer);
        for (int i = 0; i < triangles.Count; ++i)
            buffer[i] = triangles[i];
        return new Mesh(buffer, Vector3.One, pool);
    }
}
