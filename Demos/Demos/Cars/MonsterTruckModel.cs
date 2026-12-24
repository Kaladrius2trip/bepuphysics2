using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// Draws the <see cref="MonsterTruck"/>. The links, shocks and shafts are stretched between the bodies that they connect.
/// </summary>
public sealed class MonsterTruckModel
{
    public static readonly Vector3 Blue = new(0.05f, 0.1f, 0.5f), Black = new(0.025f, 0.025f, 0.03f);
    static readonly Vector3 flame = new(1, 0.35f, 0.02f), flameCore = new(1, 0.75f, 0.05f), frameColor = new(0.35f, 0.75f, 0.05f);
    static readonly Vector3 glass = new(0.015f, 0.02f, 0.03f), black = new(0.02f), darkGray = new(0.07f), chrome = new(0.6f, 0.62f, 0.65f), axleColor = new(0.3f, 0.32f, 0.35f);

    /// <summary>
    /// Size of the gears relative to those of the tractor.
    /// </summary>
    const float GearScale = 6;
    static readonly Vector3 transferCase = new(0, -2.5f, 0);

    readonly MonsterTruck truck;
    readonly Simulation simulation;
    readonly PaintedMesh frame, body, axle, rim;
    readonly LinkModel links;
    readonly DifferentialGears gears;
    readonly SoftTireModel tire;
    readonly float[] turns = new float[4];

    /// <summary>
    /// Whether to draw the body. Without it, the mechanism is easier to see.
    /// </summary>
    public bool ShowBody = true;

    /// <param name="paint">Color of the body.</param>
    public MonsterTruckModel(MonsterTruck truck, Simulation simulation, BufferPool pool, Vector3 paint)
    {
        this.truck = truck;
        this.simulation = simulation;
        links = new LinkModel(pool);
        gears = new DifferentialGears(pool);
        var description = MonsterTruck.CreateTireDescription();
        tire = new SoftTireModel(description, new SoftTireModel.Tread(18, 0.8f, 0.7f));
        rim = RcCarModel.BuildRim(description.RimRadius, MonsterTruck.WheelWidth * 0.5f, 8, chrome).Build(pool, 5);
        frame = BuildFrame().Build(pool, 5);
        body = BuildBody(paint).Build(pool, 5);
        axle = BuildAxle().Build(pool, 5);
    }

    /// <summary>
    /// Adds a convex outline in the YZ plane that is stretched along X.
    /// </summary>
    /// <param name="points">Z and Y of the corners, and half of the width there.</param>
    static void AddPrism(PaintedMesh.Builder builder, Vector3 color, params (float Z, float Y, float X)[] points) => builder.Add(color, RigidPose.Identity, list =>
    {
        Vector3 middle = default;
        foreach (var (z, y, _) in points)
            middle += new Vector3(0, y, z) / points.Length;
        Vector3 Get(int index, int side)
        {
            var (z, y, x) = points[index % points.Length];
            return new Vector3(x * side, y, z);
        }
        for (int i = 0; i < points.Length; ++i)
        {
            Vector3 a = Get(i, -1), b = Get(i + 1, -1), c = Get(i + 1, 1), d = Get(i, 1);
            PartMeshes.AddQuad(list, a, b, c, d, ((a + b + c + d) * 0.25f - middle) with { X = 0 });
            for (int side = -1; side <= 1 && i > 0 && i < points.Length - 1; side += 2)
                PartMeshes.AddTriangle(list, Get(0, side), Get(i, side), Get(i + 1, side), Vector3.UnitX * side);
        }
    });

    /// <summary>
    /// Adds a flat, convex picture to both sides of the truck.
    /// </summary>
    static void AddDecal(PaintedMesh.Builder builder, Vector3 color, params (float Z, float Y, float X)[] points) => builder.Add(color, RigidPose.Identity, list =>
    {
        for (int side = -1; side <= 1; side += 2)
        {
            Vector3 Get(int index) => new(points[index].X * side, points[index].Y, points[index].Z);
            for (int i = 1; i < points.Length - 1; ++i)
                PartMeshes.AddTriangle(list, Get(0), Get(i), Get(i + 1), Vector3.UnitX * side);
        }
    });

    static PaintedMesh.Builder BuildFrame()
    {
        var builder = new PaintedMesh.Builder();
        for (int side = -1; side <= 1; side += 2)
        {
            Vector3 At(float x, float y, float z) => new(x * side, y, z);
            builder.AddTube(frameColor, At(4.5f, 0.8f, -23), At(4.5f, 0.8f, 23), 0.5f);
            builder.AddTube(frameColor, At(4.5f, -2.5f, -9), At(4.5f, -2.5f, 9), 0.5f);
            for (int end = -1; end <= 1; end += 2)
            {
                builder.AddTube(frameColor, At(4.5f, -2.5f, 9 * end), At(4.5f, 0.8f, 14 * end), 0.4f);
                builder.AddTube(frameColor, At(4.5f, -2.5f, 9 * end), At(4.5f, 0.8f, 4 * end), 0.4f);
                builder.AddTube(frameColor, At(4.5f, 0.8f, 4 * end), At(4.5f, -2.5f, 0), 0.4f);
                //Towers of the shocks.
                builder.AddTube(frameColor, At(4.5f, 0.8f, 13 * end), At(6.2f, 4.5f, 16.5f * end), 0.4f);
                builder.AddTube(frameColor, At(4.5f, 0.8f, 22 * end), At(6.2f, 4.5f, 18.5f * end), 0.4f);
                builder.AddTube(frameColor, At(6.2f, 4.5f, 15 * end), At(6.2f, 4.5f, 20 * end), 0.4f);
            }
        }
        foreach (var z in new[] { -23f, -14, -4, 4, 14, 23 })
            builder.AddTube(frameColor, new(-4.5f, 0.8f, z), new(4.5f, 0.8f, z), 0.4f);
        foreach (var z in new[] { -17.5f, 17.5f })
            builder.AddTube(frameColor, new(-6.2f, 4.5f, z), new(6.2f, 4.5f, z), 0.4f);
        foreach (var z in new[] { -9f, 9 })
            builder.AddTube(frameColor, new(-4.5f, -2.5f, z), new(4.5f, -2.5f, z), 0.4f);
        //Engine behind the front axle, gearbox and transfer case.
        builder.AddBox(darkGray, new(0, 1.8f, 8.5f), new(5, 4, 7));
        builder.AddBox(axleColor, new(0, -0.5f, 3), new(3, 2.6f, 4.5f));
        builder.AddBox(axleColor, transferCase, new(3.2f, 2, 2.4f));
        for (int i = -1; i <= 1; i += 2)
        {
            builder.AddBox(chrome, new(2.4f * i, 4, 8.5f), new(1.6f, 0.9f, 6.6f), QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, -0.7f * i));
            //Exhaust pipes.
            for (int j = 0; j < 4; ++j)
                builder.AddTube(chrome, new(2.6f * i, 2.4f, 6 + j * 1.6f), new(5.4f * i, 0.2f, 5 + j * 1.2f), 0.28f, 8);
        }
        return builder;
    }

    static PaintedMesh.Builder BuildBody(Vector3 paint)
    {
        var builder = new PaintedMesh.Builder();
        //Sills and doors, hood, bed.
        AddPrism(builder, paint, (-8.5f, 2.2f, 9), (8, 2.2f, 9), (8.5f, 8.4f, 9.4f), (-8.5f, 8.6f, 9.4f));
        AddPrism(builder, paint, (8, 5, 9.2f), (11, 6, 9.4f), (23, 6, 9.4f), (26, 4, 9), (26.3f, 7.4f, 9), (8.5f, 8.4f, 9.4f));
        AddPrism(builder, paint, (-8, 5, 9.2f), (-11, 6, 9.4f), (-23, 6, 9.4f), (-26, 4.5f, 9.2f), (-26, 8.6f, 9.4f), (-8.5f, 8.6f, 9.4f));
        //Flared fenders.
        foreach (var z in new[] { MonsterTruck.HalfBase, -MonsterTruck.HalfBase })
            AddPrism(builder, paint, (z - 7.5f, 5, 9.6f), (z - 5, 7, 10.2f), (z + 5, 7, 10.2f), (z + 7.5f, 5, 9.6f), (z + 7.5f, 5.6f, 9.6f), (z + 5, 7.8f, 9.6f), (z - 5, 7.8f, 9.6f), (z - 7.5f, 5.6f, 9.6f));
        //Cab with its windows.
        AddPrism(builder, paint, (-7.5f, 8.5f, 8.8f), (8, 8.4f, 8.8f), (3, 13.6f, 7.4f), (-6, 13.6f, 7.4f));
        AddPrism(builder, paint, (-6.4f, 13.6f, 7.6f), (3.2f, 13.6f, 7.6f), (2.4f, 14.3f, 7), (-5.8f, 14.3f, 7));
        AddDecal(builder, glass, (-0.4f, 9, 8.75f), (6.4f, 9, 8.75f), (2.9f, 13, 7.65f), (-0.4f, 13, 7.65f));
        AddDecal(builder, glass, (-6.8f, 9, 8.75f), (-1.2f, 9, 8.75f), (-1.2f, 13, 7.65f), (-5.9f, 13, 7.65f));
        void AddWindow(float bottomZ, float topZ, Vector3 outward) => builder.Add(glass, RigidPose.Identity, list => PartMeshes.AddQuad(list,
            new Vector3(-8.1f, 9, bottomZ), new Vector3(8.1f, 9, bottomZ), new Vector3(7, 13.1f, topZ), new Vector3(-7, 13.1f, topZ), outward));
        AddWindow(7.55f, 3.6f, Vector3.UnitZ);
        AddWindow(-7.5f, -6.2f, -Vector3.UnitZ);
        //Bed: a dark floor with rails around it, and a roll bar with lamps.
        builder.AddBox(darkGray, new(0, 8.62f, -17), new(16, 0.1f, 15.5f));
        for (int side = -1; side <= 1; side += 2)
        {
            builder.AddBox(paint, new(8.8f * side, 9, -17), new(1.2f, 1, 17.5f));
            builder.AddTube(chrome, new(6.6f * side, 8.6f, -9.5f), new(6.6f * side, 15.2f, -9.5f), 0.4f);
            builder.AddTube(chrome, new(6.6f * side, 15, -9.5f), new(6.6f * side, 8.6f, -18), 0.4f);
            //Head and tail lights.
            builder.AddBox(new(1, 0.95f, 0.7f), new(6.6f * side, 6.2f, 26.15f), new(2.6f, 1.3f, 0.4f));
            builder.AddBox(new(0.8f, 0.02f, 0.02f), new(8 * side, 6.8f, -26), new(1.4f, 2.2f, 0.4f));
        }
        builder.AddBox(paint, new(0, 9, -25.4f), new(17, 1, 1.2f));
        builder.AddTube(chrome, new(-6.6f, 15, -9.5f), new(6.6f, 15, -9.5f), 0.4f);
        for (int i = -2; i <= 2; ++i)
            builder.AddTube(new(1, 0.95f, 0.7f), new(i * 2.6f, 16.2f, -9.6f), new(i * 2.6f, 16.2f, -8.8f), 0.9f, 14);
        //Grille and bumpers.
        builder.AddBox(black, new(0, 6, 26.2f), new(10, 2.2f, 0.4f));
        for (int i = -4; i <= 4; ++i)
            builder.AddBox(chrome, new(i * 1.15f, 6, 26.4f), new(0.22f, 2.2f, 0.2f));
        builder.AddBox(chrome, new(0, 3.6f, 26.4f), new(17.6f, 1.2f, 1));
        builder.AddBox(chrome, new(0, 4, -26.3f), new(17.6f, 1.2f, 0.8f));
        //Supercharger that looks out of the hood.
        builder.AddBox(chrome, new(0, 9.2f, 14.5f), new(4, 2, 5));
        builder.AddBox(black, new(0, 10.9f, 15), new(5, 1.5f, 4.4f));
        builder.AddBox(flame, new(0, 10.9f, 17.25f), new(4.4f, 1, 0.1f));
        //Flames along the sides.
        const float skin = 9.46f;
        for (int i = 0; i < 5; ++i)
        {
            var bottom = 6.15f + i * 0.45f;
            var tip = 7 - (i % 2 == 0 ? 6 : 11) - i;
            AddDecal(builder, flame, (25.5f, bottom, skin), (25.5f, bottom + 0.45f, skin), (9, bottom + 0.4f, skin), (tip, bottom + 0.6f, skin), (9, bottom, skin));
            AddDecal(builder, flameCore, (25, bottom + 0.1f, skin + 0.03f), (25, bottom + 0.33f, skin + 0.03f), (13, bottom + 0.3f, skin + 0.03f), (tip + 6, bottom + 0.35f, skin + 0.03f), (13, bottom + 0.12f, skin + 0.03f));
        }
        return builder;
    }

    static PaintedMesh.Builder BuildAxle()
    {
        var builder = new PaintedMesh.Builder();
        const float gearsEnd = DifferentialGears.HalfShaftEnd * GearScale;
        for (int side = -1; side <= 1; side += 2)
        {
            Vector3 At(float x, float y, float z) => new(x * side, y, z);
            //The middle is open to show the gears.
            builder.AddTube(axleColor, At(gearsEnd - 0.6f, 0, 0), At(8.4f, 0, 0), 1.3f, 16);
            builder.AddTube(axleColor, At(8.4f, 0, 0), At(9.4f, 0, 0), 2.1f, 16);
            foreach (var (y, z) in new[] { (3f, 0f), (-3f, 0f) })
            {
                builder.AddTube(axleColor, At(0, y, z), At(3, y, z), 0.45f);
                builder.AddTube(axleColor, At(3, y, z), At(6.5f, y * 0.35f, z), 0.45f);
            }
            //Brackets of the links.
            builder.AddTube(axleColor, At(7, 0, 0), At(7, 2, 0), 0.5f);
            builder.AddTube(axleColor, At(7, 0, 0), At(7, -1.6f, 0), 0.5f);
        }
        return builder;
    }

    /// <summary>
    /// Follows the rotation of the wheels. The drawn cages turn by the average of two wheels, so full turns have to be counted.
    /// </summary>
    public void Update(Func<BodyHandle, RigidPose> getPose)
    {
        for (int i = 0; i < 4; ++i)
        {
            var toAxle = QuaternionEx.Conjugate(getPose(truck.GetAxle(i / 2)).Orientation);
            var wheel = QuaternionEx.Concatenate(getPose(truck.GetWheel(i)).Orientation, toAxle);
            var hub = QuaternionEx.Transform(-Vector3.UnitY, wheel);
            var direction = QuaternionEx.Transform(Vector3.UnitZ, wheel);
            var z = Vector3.Normalize(Vector3.Cross(hub, Vector3.UnitY));
            var turn = MathF.Atan2(-Vector3.Dot(direction, Vector3.Cross(z, hub)), Vector3.Dot(direction, z));
            turns[i] += MathF.IEEERemainder(turn - turns[i], MathF.Tau);
        }
    }

    public void Draw(Renderer renderer, Tires tires, bool soft, Func<BodyHandle, RigidPose> getPose, float stepWeight)
    {
        var shapes = simulation.Shapes;
        var chassis = getPose(truck.Chassis);
        static Vector3 ToWorld(in RigidPose pose, Vector3 local)
        {
            RigidPose.Transform(local, pose, out var world);
            return world;
        }
        frame.Draw(renderer, shapes, chassis);
        if (ShowBody)
            body.Draw(renderer, shapes, chassis);
        for (int i = 0; i < 2; ++i)
        {
            var end = i == 0 ? 1 : -1;
            var axlePose = getPose(truck.GetAxle(i));
            axle.Draw(renderer, shapes, axlePose);
            float left = turns[i * 2], right = turns[i * 2 + 1], shaftTurn = (left + right) * 0.5f * Tractor.FinalDriveRatio;
            //The driveshaft of the front axle comes from behind, so its gears are mounted the other way around.
            RigidPose.MultiplyWithoutOverlap(new RigidPose(default, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, i == 0 ? MathF.PI : 0)), axlePose, out var center);
            if (i == 0)
                gears.Draw(renderer, shapes, center, -right, -left, -shaftTurn, GearScale);
            else
                gears.Draw(renderer, shapes, center, left, right, shaftTurn, GearScale);
            Vector3 shaftStart = ToWorld(chassis, transferCase + new Vector3(0, 0, 1.2f * end)), shaftEnd = ToWorld(axlePose, new Vector3(0, 0, -1.25f * GearScale * end));
            links.DrawRod(renderer, shapes, shaftStart, shaftEnd, 0.45f, new Vector3(0.9f, 0.12f, 0.08f), shaftTurn * end);
            for (int side = -1; side <= 1; side += 2)
            {
                //Four links hold each axle.
                links.DrawRod(renderer, shapes, ToWorld(axlePose, new Vector3(7 * side, -1.6f, 0)), ToWorld(chassis, new Vector3(4.5f * side, -2.5f, 3 * end)), 0.4f, chrome);
                links.DrawRod(renderer, shapes, ToWorld(axlePose, new Vector3(7 * side, 2, 0)), ToWorld(chassis, new Vector3(4.5f * side, 0.8f, 4 * end)), 0.35f, chrome);
                for (int j = -1; j <= 1; j += 2)
                {
                    Vector3 top = ToWorld(chassis, new Vector3(6.2f * side, 4.5f, 17.5f * end + 1.6f * j)), bottom = ToWorld(axlePose, new Vector3(7.7f * side, 0.8f, 1.9f * j));
                    var direction = Vector3.Normalize(bottom - top);
                    links.DrawRod(renderer, shapes, top, top + direction * 4.6f, 0.62f, new Vector3(0.9f, 0.75f, 0.05f));
                    links.DrawRod(renderer, shapes, top + direction * 4, bottom, 0.28f, chrome);
                    links.DrawSpring(renderer, shapes, top + direction * 0.6f, bottom - direction * 0.5f, 1.05f, new Vector3(0.75f, 0.03f, 0.03f));
                }
            }
        }
        for (int i = 0; i < 4; ++i)
        {
            var side = RcCarBase.GetSide(i);
            var handle = truck.GetWheel(i);
            var wheel = getPose(handle);
            rim.Draw(renderer, shapes, wheel);
            if (soft)
                tire.Draw(renderer, shapes, wheel, tires, handle, stepWeight);
            else
                tire.Draw(renderer, shapes, wheel, MonsterTruck.CreateTireDescription());
            var axlePose = getPose(truck.GetAxle(i / 2));
            //Half shaft to the wheel, in the color that DifferentialGears gives to this side.
            links.DrawRod(renderer, shapes, ToWorld(axlePose, new Vector3((DifferentialGears.HalfShaftEnd * GearScale - 0.1f) * side.X, 0, 0)), wheel.Position, 0.3f, side.X * side.Z < 0 ? new Vector3(0.1f, 0.45f, 1) : new Vector3(0.95f), turns[i] * side.X);
        }
        //Tie rods between the wheels of each axle.
        for (int i = 0; i < 2; ++i)
        {
            Vector3 GetLever(int corner)
            {
                var wheel = getPose(truck.GetWheel(corner));
                var hub = QuaternionEx.Transform(-Vector3.UnitY, wheel.Orientation);
                var up = QuaternionEx.Transform(Vector3.UnitY, getPose(truck.GetAxle(i)).Orientation);
                var back = Vector3.Normalize(Vector3.Cross(hub, up)) * (i == 0 ? 1 : -1);
                var inner = wheel.Position - hub * (4.2f * RcCarBase.GetSide(corner).X);
                links.DrawRod(renderer, shapes, inner, inner + back * -2.6f, 0.35f, axleColor);
                return inner + back * -2.6f;
            }
            links.DrawRod(renderer, shapes, GetLever(i * 2), GetLever(i * 2 + 1), 0.35f, chrome);
        }
    }
}
