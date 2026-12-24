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
/// A part of any size and with any number of colors that is only drawn.
/// </summary>
/// <remarks>
/// The renderer draws dark lines wherever a local coordinate is a whole number. To keep them away, the part is cut into blocks that fit between the lines.
/// </remarks>
public sealed class PaintedMesh
{
    /// <summary>
    /// Collects the shapes that a part consists of.
    /// </summary>
    public sealed class Builder
    {
        internal readonly List<(Triangle Triangle, Vector3 Color)> Painted = new();
        readonly List<Triangle> triangles = new();

        /// <summary>
        /// Adds triangles made by the functions of <see cref="PartMeshes"/>.
        /// </summary>
        /// <param name="pose">Where to put the triangles.</param>
        public Builder Add(Vector3 color, in RigidPose pose, Action<List<Triangle>> build)
        {
            triangles.Clear();
            build(triangles);
            foreach (var triangle in triangles)
            {
                RigidPose.Transform(triangle.A - PartMeshes.MeshOffset, pose, out var a);
                RigidPose.Transform(triangle.B - PartMeshes.MeshOffset, pose, out var b);
                RigidPose.Transform(triangle.C - PartMeshes.MeshOffset, pose, out var c);
                Painted.Add((new Triangle(a, b, c), color));
            }
            return this;
        }

        public Builder AddBox(Vector3 color, Vector3 center, Vector3 size, Quaternion? orientation = null) =>
            Add(color, new RigidPose(center, orientation ?? Quaternion.Identity), list => PartMeshes.AddBox(list, default, new Vector3(size.X * 0.5f, 0, 0), new Vector3(0, size.Y * 0.5f, 0), new Vector3(0, 0, size.Z * 0.5f)));

        /// <summary>
        /// Adds a cylinder between two points.
        /// </summary>
        public Builder AddTube(Vector3 color, Vector3 start, Vector3 end, float radius, int sides = 10)
        {
            var length = Vector3.Distance(start, end);
            QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, (end - start) / length, out var orientation);
            return Add(color, new RigidPose(start, orientation), list => PartMeshes.AddRing(list, 0, length, 0, sides, (0, radius)));
        }

        /// <summary>
        /// Adds a ball, such as the end of a rod.
        /// </summary>
        public Builder AddBall(Vector3 color, Vector3 center, float radius) => Add(color, new RigidPose(center), list =>
        {
            const int rows = 6, columns = 10;
            Vector3 Point(int row, int column)
            {
                var (sin, cos) = MathF.SinCos(MathF.PI * row / rows);
                var (sinColumn, cosColumn) = MathF.SinCos(MathF.Tau * column / columns);
                return new Vector3(sin * cosColumn, cos, sin * sinColumn) * radius;
            }
            for (int i = 0; i < rows; ++i)
            {
                for (int j = 0; j < columns; ++j)
                {
                    Vector3 a = Point(i, j), b = Point(i, j + 1), c = Point(i + 1, j + 1), d = Point(i + 1, j);
                    if (i > 0)
                        PartMeshes.AddTriangle(list, a, b, c, a + b + c);
                    if (i < rows - 1)
                        PartMeshes.AddTriangle(list, a, c, d, a + c + d);
                }
            }
        });

        /// <param name="lineSpacing">Lines to stay away from: 1 for all of them, 5 for only the wide ones. Large parts consist of far fewer blocks with 5, and the narrow lines are hardly visible on them.</param>
        public PaintedMesh Build(BufferPool pool, int lineSpacing = 1) => new(Painted, pool, lineSpacing);
    }

    readonly List<(Mesh Mesh, Vector3 Origin, Vector3 Color)> blocks = new();

    PaintedMesh(List<(Triangle Triangle, Vector3 Color)> painted, BufferPool pool, int lineSpacing)
    {
        //A triangle no larger than this that starts in a cell can't leave the space between two lines.
        var cellSize = 0.44f * lineSpacing;
        //The line at zero is the widest.
        var margin = 0.06f * lineSpacing;
        var cells = new Dictionary<(int, int, int, Vector3), List<Triangle>>();
        var pending = new Stack<(Triangle Triangle, Vector3 Color)>(painted);
        while (pending.TryPop(out var item))
        {
            var (a, b, c) = (item.Triangle.A, item.Triangle.B, item.Triangle.C);
            var minimum = Vector3.Min(a, Vector3.Min(b, c));
            var size = Vector3.Max(a, Vector3.Max(b, c)) - minimum;
            if (MathF.Max(size.X, MathF.Max(size.Y, size.Z)) > cellSize)
            {
                //Halve the longest edge.
                float ab = Vector3.DistanceSquared(a, b), bc = Vector3.DistanceSquared(b, c), ca = Vector3.DistanceSquared(c, a);
                if (bc >= ab && bc >= ca)
                    (a, b, c) = (b, c, a);
                else if (ca >= ab)
                    (a, b, c) = (c, a, b);
                var middle = (a + b) * 0.5f;
                pending.Push((new Triangle(a, middle, c), item.Color));
                pending.Push((new Triangle(middle, b, c), item.Color));
                continue;
            }
            var cell = ((int)MathF.Floor(minimum.X / cellSize), (int)MathF.Floor(minimum.Y / cellSize), (int)MathF.Floor(minimum.Z / cellSize), item.Color);
            if (!cells.TryGetValue(cell, out var list))
                cells.Add(cell, list = new List<Triangle>());
            list.Add(item.Triangle);
        }
        foreach (var (cell, list) in cells)
        {
            var origin = new Vector3(cell.Item1, cell.Item2, cell.Item3) * cellSize - new Vector3(margin);
            for (int i = 0; i < list.Count; ++i)
                list[i] = new Triangle(list[i].A - origin, list[i].B - origin, list[i].C - origin);
            blocks.Add((PartMeshes.CreateMesh(list, pool), origin, cell.Item4));
        }
    }

    public void Draw(Renderer renderer, Shapes shapes, in RigidPose pose)
    {
        foreach (var (mesh, origin, color) in blocks)
        {
            RigidPose.Transform(origin, pose, out var position);
            renderer.Shapes.AddShape(mesh, shapes, new RigidPose(position, pose.Orientation), color);
        }
    }
}
