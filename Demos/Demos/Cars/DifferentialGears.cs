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
/// Meshes of the gears inside of an open differential. They are only drawn and have no effect on the simulation.
/// </summary>
/// <remarks>The outputs lie on the X axis and the driveshaft on the Z axis. The driveshaft turns 4 times per turn of the cage.</remarks>
public class DifferentialGears
{
    /// <summary>
    /// Distance from the center of the differential to the end of a half shaft.
    /// </summary>
    public const float HalfShaftEnd = 0.8f;

    const float SideRadius = 0.17f, SideX = 0.11f, SpiderRadius = 0.11f;
    const int SideTeeth = 12, SpiderTeeth = 8, RingTeeth = 32, PinionTeeth = 8;
    //The renderer draws dark lines wherever a local coordinate is a whole number. Keeping all vertices between 0 and 1 leaves small parts clean.
    static readonly Vector3 meshOffset = new(0.5f);

    static readonly Vector3 driveshaftColor = new(0.9f, 0.12f, 0.08f);
    static readonly Vector3 cageColor = new(1, 0.7f, 0.05f);
    static readonly Vector3 spiderColor = new(0.15f, 0.8f, 0.25f);
    static readonly Vector3 leftColor = new(0.1f, 0.45f, 1);
    static readonly Vector3 rightColor = new(0.95f, 0.95f, 0.95f);

    readonly Mesh cage, spider, halfShaft, driveshaft;

    //Parts are built around their own Y axis, with the first tooth on the X axis.
    static void AddTriangle(List<Triangle> triangles, Vector3 a, Vector3 b, Vector3 c, Vector3 outward)
    {
        //Mesh triangles are one sided and wind clockwise when seen from the front.
        if (Vector3.Dot(Vector3.Cross(b - a, c - a), outward) > 0)
            (b, c) = (c, b);
        triangles.Add(new Triangle(a + meshOffset, b + meshOffset, c + meshOffset));
    }

    static void AddQuad(List<Triangle> triangles, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 outward)
    {
        AddTriangle(triangles, a, b, c, outward);
        AddTriangle(triangles, a, c, d, outward);
    }

    static void AddBox(List<Triangle> triangles, Vector3 center, Vector3 x, Vector3 y, Vector3 z)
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
    static void AddRing(List<Triangle> triangles, float minimumY, float maximumY, float innerRadius, int repetitions, params ReadOnlySpan<(float Phase, float Radius)> profile)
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

    static void AddGear(List<Triangle> triangles, float minimumY, float maximumY, float radius, int toothCount)
    {
        var root = radius - 0.02f;
        var tip = radius + 0.015f;
        AddRing(triangles, minimumY, maximumY, 0, toothCount, (-0.27f, root), (-0.12f, tip), (0.12f, tip), (0.27f, root));
    }

    //Six flat sides make the rotation of a shaft visible.
    static void AddShaft(List<Triangle> triangles, float minimumY, float maximumY, float radius) => AddRing(triangles, minimumY, maximumY, 0, 6, (0, radius));

    static Mesh CreateMesh(List<Triangle> triangles, BufferPool pool)
    {
        pool.Take<Triangle>(triangles.Count, out var buffer);
        for (int i = 0; i < triangles.Count; ++i)
            buffer[i] = triangles[i];
        return new Mesh(buffer, Vector3.One, pool);
    }

    public DifferentialGears(BufferPool pool)
    {
        Vector3 x = Vector3.UnitX, y = Vector3.UnitY, z = Vector3.UnitZ;
        //Ring gear with teeth on its face, the cage bolted to it, and the pin that carries the spider gears.
        var triangles = new List<Triangle>();
        AddRing(triangles, -0.2f, -0.16f, 0.21f, 48, (0, 0.42f));
        for (int i = 0; i < RingTeeth; ++i)
        {
            var (sin, cos) = MathF.SinCos(i * MathF.Tau / RingTeeth);
            var direction = new Vector3(cos, 0, sin);
            AddBox(triangles, direction * 0.365f + y * -0.145f, direction * 0.05f, y * 0.02f, new Vector3(-sin, 0, cos) * 0.018f);
        }
        for (int i = -1; i <= 1; i += 2)
            AddBox(triangles, new Vector3(0.245f * i, 0.015f, 0), x * 0.015f, y * 0.185f, z * 0.045f);
        AddBox(triangles, new Vector3(0, 0.2f, 0), x * 0.26f, y * 0.012f, z * 0.045f);
        AddBox(triangles, default, x * 0.245f, y * 0.018f, z * 0.018f);
        cage = CreateMesh(triangles, pool);

        triangles.Clear();
        AddGear(triangles, SideRadius - 0.02f, SideRadius + 0.02f, SpiderRadius, SpiderTeeth);
        spider = CreateMesh(triangles, pool);

        triangles.Clear();
        AddGear(triangles, SideX - 0.02f, SideX + 0.02f, SideRadius, SideTeeth);
        AddShaft(triangles, SideX, HalfShaftEnd, 0.045f);
        for (int i = 0; i < triangles.Count; ++i)
        {
            //Shift the whole part to stay between the lines.
            var triangle = triangles[i];
            var shift = new Vector3(0, -0.45f, 0);
            triangles[i] = new Triangle(triangle.A + shift, triangle.B + shift, triangle.C + shift);
        }
        halfShaft = CreateMesh(triangles, pool);

        triangles.Clear();
        AddGear(triangles, -0.45f, -0.33f, 0.105f, PinionTeeth);
        AddShaft(triangles, -0.33f, 0.45f, 0.04f);
        driveshaft = CreateMesh(triangles, pool);
    }

    /// <summary>
    /// Draws the gears.
    /// </summary>
    /// <param name="center">Pose of the center of the differential.</param>
    /// <param name="leftTurn">Angle of the output on the +X side around the X axis.</param>
    /// <param name="rightTurn">Angle of the output on the -X side around the X axis.</param>
    /// <param name="driveshaftTurn">Angle of the driveshaft around the Z axis.</param>
    public void Draw(Renderer renderer, Shapes shapes, RigidPose center, float leftTurn, float rightTurn, float driveshaftTurn)
    {
        void DrawPart(in Mesh mesh, Vector3 position, Vector3 firstTooth, Vector3 axis, Vector3 color)
        {
            Matrix3x3 axes;
            axes.X = firstTooth;
            axes.Y = axis;
            axes.Z = Vector3.Cross(firstTooth, axis);
            var orientation = QuaternionEx.CreateFromRotationMatrix(axes);
            RigidPose.MultiplyWithoutOverlap(new RigidPose(position - QuaternionEx.Transform(meshOffset, orientation), orientation), center, out var pose);
            renderer.Shapes.AddShape(mesh, shapes, pose, color);
        }
        //The direction must be perpendicular to the axis.
        static Vector3 Rotate(Vector3 direction, Vector3 axis, float angle)
        {
            var (sin, cos) = MathF.SinCos(angle);
            return direction * cos + Vector3.Cross(axis, direction) * sin;
        }

        Vector3 x = Vector3.UnitX, z = Vector3.UnitZ;
        var pin = Rotate(z, x, (leftTurn + rightTurn) * 0.5f);
        DrawPart(cage, default, pin, x, cageColor);

        //Spider gears only turn on their pin when the outputs turn at different speeds.
        var spiderTurn = (rightTurn - leftTurn) * 0.5f * SideTeeth / SpiderTeeth;
        for (int i = -1; i <= 1; i += 2)
            DrawPart(spider, default, Rotate(x, pin * i, spiderTurn + MathF.PI / SpiderTeeth), pin * i, spiderColor);

        DrawPart(halfShaft, x * 0.45f, Rotate(z, x, leftTurn), x, leftColor);
        DrawPart(halfShaft, x * -0.45f, Rotate(z, x, rightTurn), -x, rightColor);
        DrawPart(driveshaft, z * 0.8f, Rotate(x, z, driveshaftTurn + MathF.PI / PinionTeeth), z, driveshaftColor);
    }
}
