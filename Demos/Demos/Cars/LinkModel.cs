using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// Rods and coil springs that are drawn between two points that move relative to each other.
/// </summary>
public sealed class LinkModel
{
    readonly Mesh rod, spring;

    public LinkModel(BufferPool pool)
    {
        var triangles = new List<Triangle>();
        PartMeshes.AddRing(triangles, -0.49f, 0.49f, 0, 8, (0, 0.45f));
        rod = PartMeshes.CreateMesh(triangles, pool);
        triangles.Clear();
        AddCoil(triangles);
        spring = PartMeshes.CreateMesh(triangles, pool);
    }

    static void AddCoil(List<Triangle> triangles)
    {
        const int turns = 7, stepsPerTurn = 14, sides = 5;
        const float wire = 0.055f, radius = 0.4f, halfLength = 0.42f;
        Vector3 Point(int step, int side, out Vector3 center)
        {
            var (sin, cos) = MathF.SinCos(step * MathF.Tau / stepsPerTurn);
            var (sinSide, cosSide) = MathF.SinCos(side * MathF.Tau / sides);
            var direction = new Vector3(cos, 0, sin);
            center = direction * radius + new Vector3(0, halfLength * (2f * step / (turns * stepsPerTurn) - 1), 0);
            //A real wire is round. It is squeezed along the axis here because springs are longer than wide.
            return center + direction * (wire * cosSide) + new Vector3(0, wire * 0.45f * sinSide, 0);
        }
        for (int i = 0; i < turns * stepsPerTurn; ++i)
        {
            for (int j = 0; j < sides; ++j)
            {
                Vector3 a = Point(i, j, out var center), b = Point(i + 1, j, out _), c = Point(i + 1, j + 1, out _), d = Point(i, j + 1, out _);
                PartMeshes.AddQuad(triangles, a, b, c, d, (a + d) * 0.5f - center);
            }
        }
    }

    static Quaternion GetOrientation(Vector3 axis, float turn)
    {
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, axis, out var orientation);
        return QuaternionEx.Concatenate(QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, turn), orientation);
    }

    /// <summary>
    /// Draws a unit mesh stretched between two points.
    /// </summary>
    static void DrawBetween(Renderer renderer, Shapes shapes, Mesh mesh, Vector3 start, Vector3 end, float radius, Vector3 color, float turn)
    {
        var length = Vector3.Distance(start, end);
        if (length < 1e-4f)
            return;
        var orientation = GetOrientation((end - start) / length, turn);
        mesh.Scale = new Vector3(radius / 0.45f, length / 0.98f, radius / 0.45f);
        renderer.Shapes.AddShape(mesh, shapes, new RigidPose((start + end) * 0.5f - QuaternionEx.Transform(PartMeshes.MeshOffset * mesh.Scale, orientation), orientation), color);
    }

    /// <param name="turn">Angle by which the rod is turned around its own axis.</param>
    public void DrawRod(Renderer renderer, Shapes shapes, Vector3 start, Vector3 end, float radius, Vector3 color, float turn = 0) => DrawBetween(renderer, shapes, rod, start, end, radius, color, turn);

    /// <param name="turn">Angle by which the spring is turned around its own axis.</param>
    public void DrawSpring(Renderer renderer, Shapes shapes, Vector3 start, Vector3 end, float radius, Vector3 color, float turn = 0) => DrawBetween(renderer, shapes, spring, start, end, radius, color, turn);
}
