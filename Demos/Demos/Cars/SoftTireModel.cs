using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// Draws a tire with lugs that is pressed in wherever <see cref="Tires"/> measured pressure.
/// </summary>
/// <remarks>The shape comes from the same cells as the forces: the pressure of a cell is proportional to its compression.
/// With OpenGL, shaders deform a detailed mesh. DirectX has no such shaders, so a coarse tire is built on the CPU there.</remarks>
public sealed partial class SoftTireModel
{
    /// <summary>
    /// Shape of the lugs.
    /// </summary>
    /// <param name="LugCount">Number of lugs around each half of the tread.</param>
    /// <param name="Slant">How far the ends of a lug lie behind its start in the middle of the tread, relative to the distance between lugs.</param>
    public readonly record struct Tread(int LugCount, float GrooveDepth, float Slant = 0);

    const int LanePoints = 3;
    readonly Tread tread;
    //One lug and the groove behind it. Points at the same place form a wall.
    static readonly (float Phase, bool High)[] profile = { (0, false), (0, true), (0.3f, true), (0.6f, true), (0.6f, false), (0.8f, false) };
    static readonly Vector3 treadColor = new(0.022f), grooveColor = new(0.008f), sidewallColor = new(0.014f);

    readonly float[] flat;

    public SoftTireModel(in TireDescription description) : this(description, new Tread(24, 0.055f)) { }

    public SoftTireModel(in TireDescription description, Tread tread)
    {
        this.tread = tread;
#if OPENGL
        mesh = CreateMesh(description, tread);
#endif
        flat = new float[description.Sectors * (description.Lanes + 2 * description.Rings)];
    }

    static void DrawTriangle(Renderer renderer, Shapes shapes, Vector3 center, Vector3 a, Vector3 b, Vector3 c, Vector3 outward, Vector3 color)
    {
        //See PartMeshes about the offset.
        var offset = PartMeshes.MeshOffset - a;
        b += offset;
        c += offset;
        a = PartMeshes.MeshOffset;
        if (Vector3.Dot(Vector3.Cross(b - a, c - a), outward) > 0)
            (b, c) = (c, b);
        renderer.Shapes.AddShape(new Triangle(a, b, c), shapes, center - offset, color);
    }

    static void DrawQuad(Renderer renderer, Shapes shapes, Vector3 center, Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 outward, Vector3 color)
    {
        DrawTriangle(renderer, shapes, center, a, b, c, outward, color);
        DrawTriangle(renderer, shapes, center, a, c, d, outward, color);
    }

    /// <summary>
    /// Whether to build the tires on the CPU even if there are shaders for them.
    /// </summary>
    public static bool UseCpu;

    /// <summary>
    /// Draws a soft tire between the last two timesteps.
    /// </summary>
    /// <param name="wheelPose">Interpolated pose of the wheel.</param>
    /// <param name="weight">Weight of the interpolation: 0 for the state before the last timestep, 1 for the state after it.</param>
    public void Draw(Renderer renderer, Shapes shapes, in RigidPose wheelPose, Tires tires, BodyHandle wheel, float weight)
    {
        var description = tires.GetDescription(wheel);
#if OPENGL
        if (!UseCpu)
        {
            DrawWithShaders(renderer, wheelPose, description, tires, wheel, weight);
            return;
        }
#endif
        DrawOnCpu(renderer, shapes, wheelPose, description, tires.GetCellPressures(wheel), tires.GetSectorDirection(wheel, QuaternionEx.Transform(Vector3.UnitY, wheelPose.Orientation), 0));
    }

    /// <summary>
    /// Draws a tire that nothing touches.
    /// </summary>
    public void Draw(Renderer renderer, Shapes shapes, in RigidPose wheelPose, in TireDescription description)
    {
#if OPENGL
        if (!UseCpu)
        {
            DrawWithShaders(renderer, wheelPose, description, null, default, 1);
            return;
        }
#endif
        DrawOnCpu(renderer, shapes, wheelPose, description, default, Tires.GetSectorDirection(description, QuaternionEx.Transform(Vector3.UnitY, wheelPose.Orientation), 0));
    }

    /// <summary>
    /// Builds the triangles of a tire on the CPU.
    /// </summary>
    /// <param name="pressures">Result of <see cref="Tires.GetCellPressures"/>, or an empty span for an undeformed tire.</param>
    /// <param name="firstSector">Direction from the center of the wheel to the first sector of the pressures.</param>
    void DrawOnCpu(Renderer renderer, Shapes shapes, in RigidPose wheel, in TireDescription description, ReadOnlySpan<float> pressures, Vector3 firstSector)
    {
        if (pressures.Length != flat.Length)
            pressures = flat;
        QuaternionEx.TransformUnitX(wheel.Orientation, out var x);
        QuaternionEx.TransformUnitY(wheel.Orientation, out var axis);
        var y = Vector3.Cross(axis, x);
        //The cells don't spin with the wheel, but the lugs do.
        var spin = MathF.Atan2(Vector3.Dot(x, Vector3.Cross(axis, firstSector)), Vector3.Dot(x, firstSector));
        var stride = description.Lanes + 2 * description.Rings;
        var sectors = description.Sectors;
        var inverseStiffness = 1 / description.TreadStiffness;
        var maximumCompression = (description.Radius - description.RimRadius) * 0.9f;
        var halfWidth = description.Width * 0.5f;
        var wheelPosition = wheel.Position;

        float GetCompression(ReadOnlySpan<float> pressures, in TireDescription description, float angle, float lateral)
        {
            var sector = (angle + spin) / MathF.Tau;
            sector = (sector - MathF.Floor(sector)) * sectors;
            var previous = (int)sector % sectors;
            var weight = sector - MathF.Floor(sector);
            var lane = Math.Clamp((int)((lateral / description.Width + 0.5f) * description.Lanes), 0, description.Lanes - 1);
            var pressure = pressures[previous * stride + lane] * (1 - weight) + pressures[(previous + 1) % sectors * stride + lane] * weight;
            return MathF.Min(maximumCompression, pressure * inverseStiffness);
        }

        var (lugCount, grooveDepth, slant) = tread;
        var pointCount = lugCount * profile.Length;
        Span<Vector3> previousTread = stackalloc Vector3[LanePoints], currentTread = stackalloc Vector3[LanePoints];
        Span<Vector3> previousWall = stackalloc Vector3[3], currentWall = stackalloc Vector3[3];
        for (int side = -1; side <= 1; side += 2)
        {
            for (int i = 0; i <= pointCount; ++i)
            {
                var (phase, high) = profile[i % profile.Length];
                //Lugs of both halves alternate.
                var startAngle = (i / profile.Length + phase + (side > 0 ? 0.5f : 0)) * (MathF.Tau / lugCount);
                Vector3 radial = default;
                float edgeRadius = 0, edgeCompression = 0;
                for (int lane = 0; lane < LanePoints; ++lane)
                {
                    var lateral = side * halfWidth * lane / (LanePoints - 1);
                    var angle = startAngle - slant * lane / (LanePoints - 1) * (MathF.Tau / lugCount);
                    var (sin, cos) = MathF.SinCos(angle);
                    radial = x * cos + y * sin;
                    var compression = GetCompression(pressures, description, angle, lateral);
                    var relative = lateral / halfWidth;
                    var top = description.Radius - description.Crown * relative * relative;
                    //Pressed lugs sink into the tire. The groove only moves once the lug is flush with it.
                    var bottom = MathF.Min(top - grooveDepth, top - compression - grooveDepth * 0.07f);
                    var radius = high ? top - compression : bottom;
                    currentTread[lane] = radial * radius + axis * lateral;
                    edgeRadius = bottom;
                    edgeCompression = compression;
                }
                //The sidewall bulges where the tread above it is pressed in.
                currentWall[0] = radial * edgeRadius + axis * (side * halfWidth);
                currentWall[1] = radial * float.Lerp(description.RimRadius, edgeRadius, 0.55f) + axis * (side * (halfWidth + grooveDepth * 0.45f + edgeCompression * 0.6f));
                currentWall[2] = radial * description.RimRadius + axis * (side * (halfWidth - description.RimRecess * 0.5f));
                if (i > 0)
                {
                    var previousHigh = profile[(i - 1) % profile.Length].High;
                    var step = i % profile.Length == 0 ? 1 - profile[^1].Phase : phase - profile[i % profile.Length - 1].Phase;
                    var tangent = Vector3.Cross(axis, radial);
                    //Walls face away from the lug.
                    var outward = step == 0 ? (high ? -tangent : tangent) : radial;
                    var color = high && previousHigh ? treadColor : grooveColor;
                    for (int lane = 1; lane < LanePoints; ++lane)
                        DrawQuad(renderer, shapes, wheelPosition, previousTread[lane - 1], currentTread[lane - 1], currentTread[lane], previousTread[lane], outward, color);
                    if (step > 0)
                    {
                        if (high && previousHigh)
                        {
                            //Ends of the lug: one in the middle of the tread, one above the sidewall.
                            var depth = radial * -grooveDepth;
                            DrawQuad(renderer, shapes, wheelPosition, previousTread[0], currentTread[0], currentTread[0] + depth, previousTread[0] + depth, axis * -side, grooveColor);
                            DrawQuad(renderer, shapes, wheelPosition, previousTread[^1], currentTread[^1], currentWall[0], previousWall[0], axis * side, treadColor);
                        }
                        DrawQuad(renderer, shapes, wheelPosition, previousWall[0], currentWall[0], currentWall[1], previousWall[1], axis * side + radial * 0.3f, sidewallColor);
                        DrawQuad(renderer, shapes, wheelPosition, previousWall[1], currentWall[1], currentWall[2], previousWall[2], axis * side - radial * 0.3f, sidewallColor);
                    }
                }
                currentTread.CopyTo(previousTread);
                currentWall.CopyTo(previousWall);
            }
        }
    }
}
