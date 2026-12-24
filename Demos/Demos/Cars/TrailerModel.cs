using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// Draws the <see cref="Trailer"/>, its load and the hitch on the truck. The leaf springs bend between the bed and the axle.
/// </summary>
public sealed class TrailerModel
{
    static readonly Vector3 paint = new(0.75f, 0.2f, 0.02f), black = new(0.02f), darkGray = new(0.07f), chrome = new(0.6f, 0.62f, 0.65f), axleColor = new(0.3f, 0.32f, 0.35f), leafColor = new(0.16f, 0.17f, 0.2f);
    static readonly Vector3 plank = new(0.3f, 0.17f, 0.07f), crateColor = new(0.5f, 0.3f, 0.12f), battenColor = new(0.36f, 0.19f, 0.07f);

    const int LeafCount = 5;
    const float LeafThickness = 0.3f, SpringHalfLength = 9, HangerY = -2, AxleRadius = 1.2f;

    readonly Trailer trailer;
    readonly BodyHandle truck;
    readonly Simulation simulation;
    readonly PaintedMesh bed, axle, hitch, rim;
    readonly LinkModel links;
    readonly SoftTireModel tire;

    public TrailerModel(Trailer trailer, BodyHandle truck, Simulation simulation, BufferPool pool)
    {
        this.trailer = trailer;
        this.truck = truck;
        this.simulation = simulation;
        links = new LinkModel(pool);
        var description = Trailer.CreateTireDescription();
        tire = new SoftTireModel(description, new SoftTireModel.Tread(20, 0.5f, 0.4f));
        rim = RcCarModel.BuildRim(description.RimRadius, Trailer.WheelWidth * 0.5f, 6, chrome).Build(pool, 5);
        bed = BuildBed().Build(pool, 5);
        axle = BuildAxle().Build(pool, 5);
        hitch = BuildHitch().Build(pool, 5);
    }

    static PaintedMesh.Builder BuildBed()
    {
        var builder = new PaintedMesh.Builder();
        const float halfWidth = Trailer.InnerWidth * 0.5f, halfLength = Trailer.InnerLength * 0.5f, thickness = Trailer.WallThickness, floorTop = Trailer.FloorThickness * 0.5f, height = Trailer.WallHeight;
        const float outerWidth = 2 * (halfWidth + thickness), outerLength = 2 * (halfLength + thickness);
        builder.AddBox(plank, default, new(outerWidth, Trailer.FloorThickness, outerLength));
        foreach (var z in new[] { -14f, -5, 5, 14 })
            builder.AddBox(darkGray, new(0, -0.8f, z), new(2 * Trailer.SpringX, 0.8f, 1));
        for (int side = -1; side <= 1; side += 2)
        {
            //Boards with gaps between them, held by posts.
            for (int i = 0; i < 3; ++i)
            {
                var y = floorTop + (i + 0.5f) * height / 3;
                builder.AddBox(paint, new((halfWidth + thickness * 0.5f) * side, y, 0), new(thickness * 0.7f, height / 3 - 0.4f, outerLength));
                builder.AddBox(paint, new(0, y, (halfLength + thickness * 0.5f) * side), new(outerWidth, height / 3 - 0.4f, thickness * 0.7f));
            }
            foreach (var z in new[] { -16.4f, -8.2f, 0, 8.2f, 16.4f })
                builder.AddBox(darkGray, new((halfWidth + thickness) * side, floorTop + height * 0.5f, z), new(0.5f, height, 1));
            foreach (var x in new[] { -5f, 5 })
                builder.AddBox(darkGray, new(x, floorTop + height * 0.5f, (halfLength + thickness) * side), new(1, height, 0.5f));
            //Rails with the brackets of the springs, and the drawbar.
            builder.AddBox(darkGray, new(Trailer.SpringX * side, -1, 0), new(1.4f, 1.2f, outerLength));
            foreach (var end in new[] { -1, 1 })
                builder.AddBox(darkGray, new(Trailer.SpringX * side, HangerY + 0.3f, Trailer.AxlePosition.Z + SpringHalfLength * end + (end < 0 ? -0.8f : 0)), new(1.8f, 1.4f, 1));
            builder.AddTube(darkGray, new(Trailer.SpringX * side, -1, halfLength), Trailer.HitchOnBed + new Vector3(0.6f * side, 0, -2.5f), 0.6f);
            //Fenders and lights.
            builder.AddBox(paint, new(14.3f * side, 3.8f, Trailer.AxlePosition.Z), new(8, 0.5f, 11));
            for (int end = -1; end <= 1; end += 2)
                builder.AddBox(paint, new(14.3f * side, 2.9f, Trailer.AxlePosition.Z + 6.9f * end), new(8, 0.5f, 3.6f), QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, 0.55f * end));
            builder.AddBox(new(0.8f, 0.02f, 0.02f), new(8.6f * side, -0.9f, -halfLength - 1), new(2.4f, 1.2f, 0.4f));
        }
        //Coupler and a folded support leg.
        builder.AddTube(darkGray, Trailer.HitchOnBed + new Vector3(0, 0, -3), Trailer.HitchOnBed, 0.75f);
        builder.AddBall(darkGray, Trailer.HitchOnBed + new Vector3(0, 0.2f, 0), 1.05f);
        builder.AddTube(chrome, Trailer.HitchOnBed + new Vector3(0, -1, -6), Trailer.HitchOnBed + new Vector3(0, 3.6f, -6), 0.45f);
        builder.AddBox(new(0.9f, 0.9f, 0.8f), new(0, -0.9f, -halfLength - 1), new(5, 1.2f, 0.3f));
        return builder;
    }

    static PaintedMesh.Builder BuildAxle()
    {
        var builder = new PaintedMesh.Builder();
        builder.AddTube(axleColor, new(-Trailer.HalfTrack, 0, 0), new(Trailer.HalfTrack, 0, 0), AxleRadius, 14);
        for (int side = -1; side <= 1; side += 2)
        {
            //U-bolts around the leaves.
            foreach (var z in new[] { -0.9f, 0.9f })
            {
                foreach (var x in new[] { -1.1f, 1.1f })
                    builder.AddTube(chrome, new(Trailer.SpringX * side + x, -AxleRadius, z), new(Trailer.SpringX * side + x, AxleRadius + LeafCount * LeafThickness + 0.3f, z), 0.16f, 6);
            }
            builder.AddBox(axleColor, new(Trailer.SpringX * side, AxleRadius + LeafCount * LeafThickness + 0.15f, 0), new(2.6f, 0.3f, 2.4f));
            builder.AddTube(black, new(11.2f * side, 0, 0), new(12 * side, 0, 0), 2.6f, 16);
        }
        return builder;
    }

    /// <summary>
    /// Builds the part of the hitch that is bolted to the truck.
    /// </summary>
    static PaintedMesh.Builder BuildHitch()
    {
        var builder = new PaintedMesh.Builder();
        var ball = Trailer.HitchOnTruck;
        for (int side = -1; side <= 1; side += 2)
        {
            builder.AddTube(axleColor, new(4.5f * side, 0.8f, -22.5f), ball + new Vector3(0.8f * side, -1.1f, 1.2f), 0.5f);
            builder.AddTube(axleColor, new(4.5f * side, 0.8f, -14), new(2.8f * side, -1.8f, -25.5f), 0.4f);
        }
        builder.AddBox(axleColor, ball + new Vector3(0, -1.2f, 0.4f), new(2.4f, 0.6f, 2.8f));
        builder.AddTube(chrome, ball + new Vector3(0, -1.2f, 0), ball, 0.35f);
        builder.AddBall(chrome, ball, 0.75f);
        return builder;
    }

    /// <summary>
    /// Draws a stack of leaves in the space of the bed. The ends hang on the bed, the middle rests on the axle.
    /// </summary>
    void DrawLeafSpring(Renderer renderer, Shapes shapes, in RigidPose bedPose, in RigidPose axlePose, float x)
    {
        RigidPose.Transform(new Vector3(x, AxleRadius + (LeafCount - 0.5f) * LeafThickness, 0), axlePose, out var world);
        RigidPose.TransformByInverse(world, bedPose, out var middle);
        const int segments = 7;
        const float shackleLength = 0.9f;
        for (int end = -1; end <= 1; end += 2)
        {
            //The rear end hangs on a shackle, because the spring gets longer when it is pressed flat.
            var tip = new Vector3(x, HangerY - (end < 0 ? shackleLength : 0), Trailer.AxlePosition.Z + SpringHalfLength * end);
            Vector3 Get(float t) => new(float.Lerp(middle.X, tip.X, t), float.Lerp(middle.Y, tip.Y, t * t), float.Lerp(middle.Z, tip.Z, t));
            for (int leaf = 0; leaf < LeafCount; ++leaf)
            {
                //Every leaf is shorter than the one above it.
                var reach = 1 - leaf * 0.18f;
                var count = Math.Max(2, (int)MathF.Ceiling(segments * reach));
                for (int i = 0; i < count; ++i)
                {
                    Vector3 a = Get(reach * i / count), b = Get(reach * (i + 1) / count), direction = b - a;
                    var orientation = QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, -MathF.Atan2(direction.Y * end, direction.Z * end));
                    var center = (a + b) * 0.5f - QuaternionEx.Transform(new Vector3(0, leaf * LeafThickness, 0), orientation);
                    RigidPose.MultiplyWithoutOverlap(new RigidPose(center, orientation), bedPose, out var pose);
                    renderer.Shapes.AddShape(new Box(1.7f, LeafThickness * 0.85f, direction.Length() * 1.03f), shapes, pose, leafColor * (leaf % 2 == 0 ? 1 : 1.5f));
                }
            }
            if (end < 0)
            {
                RigidPose.Transform(tip, bedPose, out var eye);
                RigidPose.Transform(tip + new Vector3(0, shackleLength, -0.8f), bedPose, out var hanger);
                links.DrawRod(renderer, shapes, eye, hanger, 0.4f, chrome);
            }
        }
    }

    static void DrawCrate(Renderer renderer, Shapes shapes, in RigidPose pose, float shade)
    {
        const float size = Trailer.CrateSize, batten = 0.8f, inset = 0.25f;
        renderer.Shapes.AddShape(new Box(size - 2 * inset, size - 2 * inset, size - 2 * inset), shapes, pose, crateColor * shade);
        void AddBatten(Vector3 position, Vector3 dimensions, in RigidPose pose)
        {
            RigidPose.Transform(position, pose, out var world);
            renderer.Shapes.AddShape(new Box(dimensions.X, dimensions.Y, dimensions.Z), shapes, new RigidPose(world, pose.Orientation), battenColor * shade);
        }
        const float edge = (size - batten) * 0.5f;
        for (int a = -1; a <= 1; a += 2)
        {
            for (int b = -1; b <= 1; b += 2)
            {
                AddBatten(new Vector3(0, a, b) * edge, new Vector3(size - 2 * batten, batten, batten), pose);
                AddBatten(new Vector3(a, 0, b) * edge, new Vector3(batten, size, batten), pose);
                AddBatten(new Vector3(a, b, 0) * edge, new Vector3(batten, batten, size - 2 * batten), pose);
            }
        }
    }

    public void Draw(Renderer renderer, Tires tires, bool soft, Func<BodyHandle, RigidPose> getPose, float stepWeight)
    {
        var shapes = simulation.Shapes;
        RigidPose bedPose = getPose(trailer.Bed), axlePose = getPose(trailer.Axle);
        hitch.Draw(renderer, shapes, getPose(truck));
        bed.Draw(renderer, shapes, bedPose);
        axle.Draw(renderer, shapes, axlePose);
        for (int i = 0; i < 2; ++i)
        {
            DrawLeafSpring(renderer, shapes, bedPose, axlePose, i == 0 ? Trailer.SpringX : -Trailer.SpringX);
            var handle = trailer.GetWheel(i);
            var wheel = getPose(handle);
            rim.Draw(renderer, shapes, wheel);
            if (soft)
                tire.Draw(renderer, shapes, wheel, tires, handle, stepWeight);
            else
                tire.Draw(renderer, shapes, wheel, Trailer.CreateTireDescription());
        }
        var crates = trailer.Crates;
        for (int i = 0; i < crates.Length; ++i)
            DrawCrate(renderer, shapes, getPose(crates[i]), 0.8f + 0.12f * (i * 7 % 5));
    }
}
