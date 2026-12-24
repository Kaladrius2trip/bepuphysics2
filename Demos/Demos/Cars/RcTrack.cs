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
/// Sand course for the <see cref="RcCar"/>: a loop with a field of stone slabs, a curved ramp and a row of bumps between dunes. One unit is 10 cm.
/// </summary>
/// <remarks>The loop consists of two straights along the Z axis, connected by half circles. It starts at the origin and leads toward +Z.</remarks>
public sealed class RcTrack
{
    const float Radius = 30, FarX = 2 * Radius, MinimumZ = -30, MaximumZ = 90;
    const float Straight = MaximumZ - MinimumZ, Arc = MathF.PI * Radius;
    public const float Length = 2 * (Straight + Arc);

    const float RampStart = 72, RampLength = 10, RampAngle = 0.49f, RampWidth = 9;
    const float BumpsStart = 14, BumpsEnd = -28;

    public struct Section
    {
        /// <summary>
        /// Distance from the start of the loop at which the section begins.
        /// </summary>
        public float Start;
        /// <summary>
        /// Speed at which the section should be driven.
        /// </summary>
        public float Speed;
        public string Name;
    }

    //The far straight leads toward -Z.
    static float GetFarDistance(float z) => MaximumZ + Arc + MaximumZ - z;

    public static readonly Section[] Sections =
    {
        new() { Start = 0, Speed = 20, Name = "Slabs: every wheel climbs on its own, the tires wrap around the edges" },
        new() { Start = 78, Speed = 28, Name = "Turn: the outer wheels turn faster, the differentials let them" },
        new() { Start = MaximumZ + Arc * 0.75f, Speed = 40, Name = "Ramp" },
        new() { Start = GetFarDistance(RampStart - RampLength), Speed = 34, Name = "Jump: the shocks and the tires take the landing" },
        new() { Start = GetFarDistance(BumpsStart + 14), Speed = 22, Name = "Bumps: the shocks work at their full travel" },
        new() { Start = GetFarDistance(MinimumZ), Speed = 28, Name = "Turn: the outer wheels turn faster, the differentials let them" },
    };

    public struct Slab
    {
        public StaticHandle Handle;
        public Vector3 Color;
    }

    public List<Slab> Slabs { get; } = new();
    public StaticHandle Ramp { get; }
    public StaticHandle Sand { get; }
    /// <summary>
    /// Flat ground around the dunes.
    /// </summary>
    public StaticHandle Plain { get; }
    public const float PlainHeight = -0.6f;

    static float SmoothStep(float x)
    {
        x = Math.Clamp(x, 0, 1);
        return x * x * (3 - 2 * x);
    }

    public static float Wrap(float distance) => distance - MathF.Floor(distance / Length) * Length;

    /// <summary>
    /// Gets a point on the ideal line. Heights are not included.
    /// </summary>
    public static Vector3 GetPoint(float distance)
    {
        distance = Wrap(distance);
        if (distance < MaximumZ)
            return new Vector3(0, 0, distance);
        distance -= MaximumZ;
        if (distance < Arc)
        {
            var (sin, cos) = MathF.SinCos(distance / Radius);
            return new Vector3(Radius - Radius * cos, 0, MaximumZ + Radius * sin);
        }
        distance -= Arc;
        if (distance < Straight)
        {
            var z = MaximumZ - distance;
            //Weave through the bumps, so the steering has something to do there.
            var weave = SmoothStep((BumpsStart - z) / 6) * SmoothStep((z - BumpsEnd) / 6) * 2.5f * MathF.Sin((BumpsStart - z) * MathF.Tau / 21);
            return new Vector3(FarX + weave, 0, z);
        }
        distance -= Straight;
        if (distance < Arc)
        {
            var (sin, cos) = MathF.SinCos(distance / Radius);
            return new Vector3(Radius + Radius * cos, 0, MinimumZ - Radius * sin);
        }
        return new Vector3(0, 0, MinimumZ + distance - Arc);
    }

    public static Vector3 GetDirection(float distance) => Vector3.Normalize(GetPoint(distance + 0.1f) - GetPoint(distance - 0.1f));

    /// <summary>
    /// Finds the point on the ideal line that is closest to a position.
    /// </summary>
    /// <param name="near">Where to start looking. The search only covers a short part of the loop around it.</param>
    public static float FindDistance(Vector3 position, float near)
    {
        var best = near;
        var bestDistance = float.MaxValue;
        for (var offset = -10f; offset <= 20; offset += 0.25f)
        {
            var toPoint = GetPoint(near + offset) - position;
            toPoint.Y = 0;
            if (toPoint.LengthSquared() < bestDistance)
            {
                bestDistance = toPoint.LengthSquared();
                best = near + offset;
            }
        }
        return Wrap(best);
    }

    /// <summary>
    /// Finds the closest point on the whole loop.
    /// </summary>
    public static float FindDistance(Vector3 position)
    {
        var best = 0f;
        var bestDistance = float.MaxValue;
        for (var distance = 0f; distance < Length; distance += 1)
        {
            var toPoint = GetPoint(distance) - position;
            toPoint.Y = 0;
            if (toPoint.LengthSquared() < bestDistance)
            {
                bestDistance = toPoint.LengthSquared();
                best = distance;
            }
        }
        return best;
    }

    public static int GetSection(float distance)
    {
        distance = Wrap(distance);
        var index = Sections.Length - 1;
        while (index > 0 && Sections[index].Start > distance)
            --index;
        return index;
    }

    static float GetDistanceFromLine(float x, float z)
    {
        var toLine = new Vector2(x - Radius, z - Math.Clamp(z, MinimumZ, MaximumZ));
        return MathF.Abs(toLine.Length() - Radius);
    }

    /// <summary>
    /// Height of the sand.
    /// </summary>
    public static float GetHeight(float x, float z)
    {
        var fromLine = GetDistanceFromLine(x, z);
        //Ripples are everywhere, dunes only beside the course.
        var height = 0.05f * MathF.Sin(x * 0.9f + 1.3f * MathF.Sin(z * 0.31f)) * MathF.Sin(z * 0.7f + MathF.Sin(x * 0.4f));
        //Straight ground around the start and the ramp.
        height *= SmoothStep((MathF.Abs(z) + MathF.Abs(x)) / 10 - 0.5f);
        var inside = new Vector2(x - Radius, z - Math.Clamp(z, MinimumZ, MaximumZ)).Length() < Radius;
        var dune = 0.5f + 0.28f * MathF.Sin(x * 0.083f + 1.1f * MathF.Sin(z * 0.041f)) + 0.22f * MathF.Sin(z * 0.097f - x * 0.045f + 1.7f);
        height += dune * (inside ? 3 : 9) * SmoothStep((fromLine - 9) / (inside ? 14 : 30));
        if (z < BumpsStart && z > BumpsEnd && x > Radius)
            height += 0.24f * (1 - MathF.Cos((BumpsStart - z) * MathF.Tau / 7)) * SmoothStep((9 - fromLine) / 3);
        //The edge of the dunes sinks into the plain.
        var edge = MathF.Min(MathF.Min(x - SandMinimum.X, SandMaximum.X - x), MathF.Min(z - SandMinimum.Y, SandMaximum.Y - z));
        return PlainHeight - 0.4f + (height - PlainHeight + 0.4f) * SmoothStep(edge / 25);
    }

    const float CellSize = 1.25f;
    const int CellsX = 176, CellsZ = 256;
    static readonly Vector2 SandMinimum = new(Radius - CellsX * CellSize * 0.5f, 30 - CellsZ * CellSize * 0.5f);
    static readonly Vector2 SandMaximum = SandMinimum + new Vector2(CellsX, CellsZ) * CellSize;

    /// <summary>
    /// Puts something that is a given distance above the ground onto the line, facing along it.
    /// </summary>
    public static RigidPose GetPose(float distance, float height)
    {
        var point = GetPoint(distance);
        var direction = GetDirection(distance);
        return new RigidPose(new Vector3(point.X, GetHeight(point.X, point.Z) + height, point.Z), QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, MathF.Atan2(direction.X, direction.Z)));
    }

    public RcTrack(Simulation simulation, BufferPool pool)
    {
        var sand = DemoMeshHelper.CreateDeformedPlane(CellsX + 1, CellsZ + 1, (i, j) =>
        {
            var position = SandMinimum + new Vector2(i, j) * CellSize;
            return new Vector3(position.X, GetHeight(position.X, position.Y), position.Y);
        }, Vector3.One, pool);
        Sand = simulation.Statics.Add(new StaticDescription(Vector3.Zero, simulation.Shapes.Add(sand)));
        Plain = simulation.Statics.Add(new StaticDescription(new Vector3(Radius, PlainHeight - 5, 30), simulation.Shapes.Add(new Box(4000, 10, 4000))));

        var random = new Random(3);
        float Next(float minimum, float maximum) => minimum + (maximum - minimum) * random.NextSingle();
        void AddSlab(float x, float z, float yaw, float top)
        {
            const float thickness = 0.7f;
            var shape = simulation.Shapes.Add(new Box(Next(3.2f, 4.6f), thickness, Next(2.6f, 3.6f)));
            var orientation = QuaternionEx.CreateFromYawPitchRoll(yaw, Next(-0.05f, 0.05f), Next(-0.05f, 0.05f));
            var handle = simulation.Statics.Add(new StaticDescription(new Vector3(x, GetHeight(x, z) + top - thickness * 0.5f, z), orientation, shape));
            Slabs.Add(new Slab { Handle = handle, Color = new Vector3(0.3f, 0.075f, 0.045f) * Next(0.75f, 1.25f) });
        }
        //Two staggered columns, so the left and the right wheels climb at different times.
        for (int i = 0; i < 13; ++i)
        {
            AddSlab(2.1f + Next(-0.3f, 0.3f), 22 + i * 4.2f + Next(-0.3f, 0.3f), Next(-0.25f, 0.25f), Next(0.12f, 0.36f));
            AddSlab(-2.1f + Next(-0.3f, 0.3f), 24.1f + i * 4.2f + Next(-0.3f, 0.3f), Next(-0.25f, 0.25f), Next(0.12f, 0.36f));
        }
        //Loose slabs around the course.
        for (int i = 0; i < 70; ++i)
        {
            float x = Next(-45, 105), z = Next(-85, 145);
            if (GetDistanceFromLine(x, z) > 9)
                AddSlab(x, z, Next(-3, 3), Next(0.1f, 0.5f));
        }

        var triangles = new List<Triangle>();
        const int steps = 14;
        const float curveRadius = RampLength / 0.4706f; //sin(RampAngle)
        for (int i = 0; i < steps; ++i)
        {
            Vector3 GetProfile(int step)
            {
                var (sin, cos) = MathF.SinCos(RampAngle * step / steps);
                return new Vector3(0, curveRadius * (1 - cos), -curveRadius * sin);
            }
            Vector3 start = GetProfile(i), end = GetProfile(i + 1), side = new(RampWidth * 0.5f, 0, 0);
            Vector3 bottom = new(0, -1, 0);
            Vector3 startBottom = new Vector3(0, 0, start.Z) + bottom, endBottom = new Vector3(0, 0, end.Z) + bottom;
            PartMeshes.AddQuad(triangles, start - side, start + side, end + side, end - side, Vector3.UnitY);
            PartMeshes.AddQuad(triangles, start + side, end + side, endBottom + side, startBottom + side, Vector3.UnitX);
            PartMeshes.AddQuad(triangles, start - side, end - side, endBottom - side, startBottom - side, -Vector3.UnitX);
            if (i == steps - 1)
                PartMeshes.AddQuad(triangles, end - side, end + side, endBottom + side, endBottom - side, -Vector3.UnitZ);
        }
        RampPosition = new Vector3(FarX, GetHeight(FarX, RampStart) + 0.02f, RampStart);
        Ramp = simulation.Statics.Add(new StaticDescription(RampPosition - PartMeshes.MeshOffset, simulation.Shapes.Add(PartMeshes.CreateMesh(triangles, pool))));
    }

    public Vector3 RampPosition { get; }

    public void Draw(Renderer renderer, Simulation simulation)
    {
        void DrawStatic(StaticHandle handle, Vector3 color)
        {
            var reference = simulation.Statics[handle];
            renderer.Shapes.AddShape(simulation.Shapes, reference.Shape, reference.Pose, color);
        }
        var sand = new Vector3(0.6f, 0.44f, 0.27f);
        DrawStatic(Sand, sand);
        DrawStatic(Plain, sand);
        DrawStatic(Ramp, new Vector3(0.32f, 0.08f, 0.05f));
        foreach (var slab in Slabs)
            DrawStatic(slab.Handle, slab.Color);
    }
}
