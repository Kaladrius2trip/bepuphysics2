#if OPENGL
using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuUtilities;
using DemoRenderer;
using DemoRenderer.ShapeDrawing;

namespace Demos.Demos.Cars;

public sealed partial class SoftTireModel
{
    readonly TireMesh mesh;
    readonly List<TirePatchForces> forces = new();
    readonly List<TirePatchInstance> patches = new();

    /// <summary>
    /// 1 to color the tires by their deformation, 0 for their own colors.
    /// </summary>
    public static float ShowDeformation;

    static float SmoothStep(float x)
    {
        x = Math.Clamp(x, 0, 1);
        return x * x * (3 - 2 * x);
    }

    /// <summary>
    /// Surface from bead to bead, without lugs. The tread and the flat part of the sidewalls lie where the columns of <see cref="Tires"/> begin, so that a pressed tire ends exactly at what presses on it.
    /// </summary>
    static Vector4[] CreateProfile(in TireDescription description)
    {
        var profile = new Vector4[TireMesh.Rows];
        var halfWidth = description.Width * 0.5f;
        for (int i = 0; i < 5; ++i)
        {
            var relative = (i + 0.5f) / 5 * 2 - 1;
            profile[6 + i] = new Vector4(description.Radius - description.Crown * relative * relative, relative * halfWidth, 1, 0);
        }
        for (int i = 0; i < 6; ++i)
        {
            var point = GetWallPoint(description, i / 5f * WallProfileHeight);
            profile[i] = point with { Y = -point.Y };
            profile[^(i + 1)] = point;
        }
        return profile;
    }

    /// <summary>
    /// Point of the sidewall at +Y, from 0 at the bead to 1 at the edge of the tread.
    /// </summary>
    static Vector4 GetWallPoint(in TireDescription description, float height)
    {
        var halfWidth = description.Width * 0.5f;
        var bulge = 4 * height * (1 - height);
        return new Vector4(float.Lerp(description.RimRadius, description.Radius - description.Crown, height),
            halfWidth - description.RimRecess * 0.5f * (1 - SmoothStep(height / 0.45f)) - halfWidth * 0.05f * SmoothStep((height - 0.7f) / 0.3f), height, bulge * bulge);
    }

    /// <summary>
    /// Height of the outermost row of the sidewall. The edge of the tread is halfway between it and the last lane.
    /// </summary>
    const float WallProfileHeight = 0.95f;

    readonly struct MeshBuilder(List<TireVertex> vertices)
    {
        /// <summary>
        /// Position of a vertex as if the angle was measured along a straight line, which is enough to tell the front of a triangle from its back.
        /// </summary>
        static Vector3 Unroll(in TireVertex vertex, in TireVertex origin) => new(vertex.Radius - origin.Radius, vertex.Lateral - origin.Lateral, (vertex.Turns - origin.Turns) * MathF.Tau * origin.Radius);

        void AddTriangle(TireVertex a, TireVertex b, TireVertex c)
        {
            //Radius, axle and tangent are a left handed basis, and OpenGL sees the front of triangles whose vertices run counterclockwise.
            var normal = Vector3.Cross(Unroll(b, a), Unroll(c, a));
            if (normal.LengthSquared() < 1e-16f)
                return;
            vertices.Add(a);
            var isBack = Vector3.Dot(normal, a.Normal + b.Normal + c.Normal) > 0;
            vertices.Add(isBack ? c : b);
            vertices.Add(isBack ? b : c);
        }

        public void AddQuad(in TireVertex a, in TireVertex b, in TireVertex c, in TireVertex d)
        {
            AddTriangle(a, b, c);
            AddTriangle(a, c, d);
        }

        public void AddFlatQuad(TireVertex a, TireVertex b, TireVertex c, TireVertex d, Vector3 outward)
        {
            var normal = Vector3.Normalize(Vector3.Cross(Unroll(c, a), Unroll(d, b)));
            if (Vector3.Dot(normal, outward) < 0)
                normal = -normal;
            a.Normal = b.Normal = c.Normal = d.Normal = normal;
            b.PackedColor = c.PackedColor = d.PackedColor = a.PackedColor;
            AddQuad(a, b, c, d);
        }
    }

    static TireMesh CreateMesh(in TireDescription tire, Tread tread)
    {
        //Steps along a lug, along the groove behind it, from the middle of the tread to its edge, and along the sidewall.
        const int lugSteps = 6, grooveSteps = 4, lateralSteps = 6, wallSteps = 9;
        const float lugLength = 0.6f;
        var vertices = new List<TireVertex>();
        var builder = new MeshBuilder(vertices);
        var description = tire;
        var halfWidth = description.Width * 0.5f;
        //The sidewall begins at the bottom of the grooves. Vertices at the same place must follow the same row, or the surface would tear.
        var wallTop = 1 - tread.GrooveDepth / (description.Radius - description.Crown - description.RimRadius);
        float GetWallRow(float height, int side) => side < 0 ? height / WallProfileHeight * 5 : 16 - height / WallProfileHeight * 5;
        uint treadPacked = DemoRenderer.Helpers.PackColor(treadColor), groovePacked = DemoRenderer.Helpers.PackColor(grooveColor), wallPacked = DemoRenderer.Helpers.PackColor(sidewallColor);
        for (int side = -1; side <= 1; side += 2)
        {
            //Lugs of both halves alternate.
            var firstPhase = side > 0 ? 0.5f : 0;
            TireVertex TreadPoint(float phase, int step, float depth, uint color)
            {
                var relative = step / (float)lateralSteps;
                var lateral = side * relative;
                var isGrooveEdge = depth > 0 && step == lateralSteps;
                return new TireVertex
                {
                    Turns = (phase - tread.Slant * relative) / tread.LugCount,
                    //The middle of the tread is row 8, and there is a row per fifth of the width.
                    Row = isGrooveEdge ? GetWallRow(wallTop, side) : 8 + lateral * 2.5f,
                    Radius = description.Radius - description.Crown * relative * relative - depth,
                    Lateral = isGrooveEdge ? side * GetWallPoint(description, wallTop).Y : lateral * halfWidth * (1 - 0.05f * SmoothStep((relative - 0.8f) / 0.2f)),
                    Normal = Vector3.Normalize(new Vector3(1, 2 * description.Crown * lateral / halfWidth, 0)),
                    PackedColor = color
                };
            }
            TireVertex WallPoint(float phase, int step)
            {
                var height = wallTop * step / wallSteps;
                const float difference = 0.01f;
                Vector4 point = GetWallPoint(description, height), next = GetWallPoint(description, height + difference), last = GetWallPoint(description, MathF.Max(0, height - difference));
                var normal = Vector3.Normalize(new Vector3(last.Y - next.Y, next.X - last.X, 0));
                return new TireVertex
                {
                    Turns = (phase - tread.Slant) / tread.LugCount,
                    Row = GetWallRow(height, side),
                    Radius = point.X,
                    Lateral = side * point.Y,
                    Normal = normal with { Y = normal.Y * side },
                    PackedColor = wallPacked
                };
            }
            for (int lug = 0; lug < tread.LugCount; ++lug)
            {
                var start = lug + firstPhase;
                for (int i = 0; i < lugSteps + grooveSteps; ++i)
                {
                    var high = i < lugSteps;
                    float GetPhase(int step) => step <= lugSteps ? lugLength * step / lugSteps : lugLength + (1 - lugLength) * (step - lugSteps) / grooveSteps;
                    float from = start + GetPhase(i), to = start + GetPhase(i + 1);
                    var depth = high ? 0 : tread.GrooveDepth;
                    var color = high ? treadPacked : groovePacked;
                    for (int j = 0; j < lateralSteps; ++j)
                        builder.AddQuad(TreadPoint(from, j, depth, color), TreadPoint(to, j, depth, color), TreadPoint(to, j + 1, depth, color), TreadPoint(from, j + 1, depth, color));
                    if (high)
                    {
                        //Ends of the lug: one in the middle of the tread, one above the sidewall.
                        builder.AddFlatQuad(TreadPoint(from, 0, 0, groovePacked), TreadPoint(to, 0, 0, groovePacked), TreadPoint(to, 0, tread.GrooveDepth, groovePacked), TreadPoint(from, 0, tread.GrooveDepth, groovePacked), new Vector3(0, -side, 0));
                        builder.AddFlatQuad(TreadPoint(from, lateralSteps, 0, treadPacked), TreadPoint(to, lateralSteps, 0, treadPacked), WallPoint(to, wallSteps), WallPoint(from, wallSteps), new Vector3(0, side, 0));
                    }
                    for (int j = 0; j < wallSteps; ++j)
                        builder.AddQuad(WallPoint(from, j), WallPoint(to, j), WallPoint(to, j + 1), WallPoint(from, j + 1));
                }
                //Front and back of the lug.
                for (int j = 0; j < lateralSteps; ++j)
                {
                    float back = start + lugLength;
                    builder.AddFlatQuad(TreadPoint(start, j, 0, groovePacked), TreadPoint(start, j + 1, 0, groovePacked), TreadPoint(start, j + 1, tread.GrooveDepth, groovePacked), TreadPoint(start, j, tread.GrooveDepth, groovePacked), new Vector3(0, 0, -1));
                    builder.AddFlatQuad(TreadPoint(back, j, 0, groovePacked), TreadPoint(back, j + 1, 0, groovePacked), TreadPoint(back, j + 1, tread.GrooveDepth, groovePacked), TreadPoint(back, j, tread.GrooveDepth, groovePacked), new Vector3(0, 0, 1));
                }
            }
        }
        return new TireMesh(vertices.ToArray(), CreateProfile(description));
    }

    /// <summary>
    /// Compression in the middle of the contact with flat ground that carries the given load.
    /// </summary>
    static float GetDeflection(in TireDescription tire, float load) =>
        //The contact is a parabola as long as the chord of the tire at this depth.
        MathF.Pow(0.75f * load / (tire.TreadStiffness * tire.Width * MathF.Sqrt(2 * tire.Radius)), 2f / 3);

    void AddPatches(ReadOnlySpan<TirePatchForces> source, in TireDescription tire, float weight)
    {
        if (weight <= 0)
            return;
        //Tires are about as stiff along the ground as they are against it. Large forces are drawn smaller than they are to keep the rubber in shape.
        var stiffness = tire.ReferenceLoad / GetDeflection(tire, tire.ReferenceLoad) * 1.5f;
        var limit = tire.Radius * 0.06f;
        foreach (ref readonly var force in source)
        {
            if (force.Normal <= 0)
                continue;
            var halfLength = MathF.Min(tire.Radius * 0.7f, MathF.Sqrt(2 * tire.Radius * GetDeflection(tire, force.Normal)));
            var shear = (force.Force - force.NormalDirection * force.Normal) / stiffness;
            shear *= limit / (limit + shear.Length());
            var twist = force.Aligning / (stiffness * (halfLength * halfLength + tire.Width * tire.Width * 0.25f));
            patches.Add(new TirePatchInstance
            {
                Center = force.Offset,
                Reach = MathF.Sqrt(halfLength * halfLength + tire.Width * tire.Width * 0.25f) + tire.Radius * 0.3f,
                Normal = force.NormalDirection,
                //Lightly loaded patches come and go.
                Weight = weight * MathF.Min(1, force.Normal / (0.1f * tire.ReferenceLoad)),
                Shear = shear,
                Twist = twist * (0.15f / (0.15f + MathF.Abs(twist)))
            });
        }
    }

    void DrawWithShaders(Renderer renderer, in RigidPose pose, in TireDescription description, Tires tires, BodyHandle wheel, float weight)
    {
        QuaternionEx.TransformUnitX(pose.Orientation, out var x);
        QuaternionEx.TransformUnitY(pose.Orientation, out var axle);
        var up = tires == null ? Tires.GetGridStart(axle) : tires.GetGridStart(wheel, axle);
        var instance = new TireInstance
        {
            Position = pose.Position,
            Axle = axle,
            Up = up,
            Spin = MathF.Atan2(Vector3.Dot(x, Vector3.Cross(axle, up)), Vector3.Dot(x, up)) / MathF.Tau,
            Weight = weight,
            Radius = description.Radius,
            HalfWidth = description.Width * 0.5f,
            RimRadius = description.RimRadius,
            Crown = description.Crown,
            Sectors = description.Sectors,
            Lanes = description.Lanes,
            Rings = description.Rings,
            BulgeGain = 0.6f,
            MaximumBulge = description.Radius * 0.1f,
            ContactFade = description.Radius * 0.02f,
            MaximumChange = description.Radius * 0.03f,
            TensionRange = description.Radius * 0.7f,
            TensionCompression = description.Radius * 0.2f,
            ShowDeformation = ShowDeformation
        };
        patches.Clear();
        if (tires == null)
        {
            renderer.Tires.Add(mesh, instance, flat, flat, default);
            return;
        }
        forces.Clear();
        tires.GetForces(wheel, tires.SubstepDuration, forces);
        AddPatches(tires.GetPreviousForces(wheel), description, 1 - weight);
        AddPatches(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(forces), description, weight);
        renderer.Tires.Add(mesh, instance, tires.GetCellCompressions(wheel, true), tires.GetCellCompressions(wheel), System.Runtime.InteropServices.CollectionsMarshal.AsSpan(patches));
    }
}
#endif
