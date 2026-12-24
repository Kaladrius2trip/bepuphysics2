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
/// Draws the remote controlled car. Every moving part is drawn at its own pose or between the joints that it stands for, so errors of the simulation would be visible as gaps.
/// </summary>
public sealed class RcCarModel
{
    static readonly Vector3 red = new(0.62f, 0.02f, 0.015f), aluminium = new(0.42f, 0.44f, 0.47f), steel = new(0.6f, 0.62f, 0.65f), black = new(0.02f), darkGray = new(0.07f);
    static readonly Vector3 battery = new(0.03f, 0.06f, 0.3f), heatsink = new(0.04f, 0.2f, 0.7f), yellow = new(0.95f, 0.55f, 0.02f), orange = new(0.9f, 0.2f, 0.02f), green = new(0.08f, 0.5f, 0.12f);

    const float GearScale = 0.35f;
    /// <summary>
    /// Radius of the spur gear on the center differential, and of the pinion on the motor that drives it.
    /// </summary>
    const float SpurRadius = 0.24f, PinionRadius = 0.08f;
    const int SpurTeeth = 48, PinionTeeth = 16;
    static readonly Vector3 motorAxle = RcCar.CenterDifferential + Vector3.Normalize(new Vector3(-0.25f, 0.2f, 0)) * (SpurRadius + PinionRadius) + new Vector3(0, 0, -0.1f);

    readonly RcCarBase car;
    readonly Simulation simulation;
    readonly PaintedMesh chassis, cage, rim, servoArm, inputCrank, outputCrank, idlerCrank, steeringLink, spur, pinion;
    readonly PaintedMesh[] lowerArms = new PaintedMesh[4], upperArms = new PaintedMesh[4], knuckles = new PaintedMesh[4];
    readonly Mesh rod, spring;
    readonly DifferentialGears gears;
    readonly SoftTireModel tire;

    readonly RigidPose[] poses = new RigidPose[RcCarPart.Count];

    /// <summary>
    /// Sets the poses to draw between the last two timesteps. The number of timesteps per frame varies, so without this, the car would move by uneven amounts from frame to frame.
    /// </summary>
    /// <param name="weight">0 for the state before the last timestep, 1 for the state after it.</param>
    public void Interpolate(float weight) => car.GetPartPoses(weight, poses);

    /// <summary>
    /// Pose at which a part is drawn. See <see cref="RcCarPart"/>.
    /// </summary>
    public RigidPose GetPose(int part) => poses[part];

    public Vector3 ToWorld(int part, Vector3 local)
    {
        RigidPose.Transform(local, poses[part], out var world);
        return world;
    }

    /// <summary>
    /// Transforms a point on the standing car into the space of a part.
    /// </summary>
    static Vector3 ToLocal(int part, Vector3 position)
    {
        RigidPose.TransformByInverse(position, RcCarBase.GetStandingPose(part), out var local);
        return local;
    }

    /// <summary>
    /// Whether to draw the roll cage, the nose and the wing.
    /// </summary>
    public bool ShowBody = true;

    static PaintedMesh BuildPart(BufferPool pool, int part, Action<PaintedMesh.Builder, Func<Vector3, Vector3>> build)
    {
        //Parts are described by points on the standing car and stored in their own space.
        var builder = new PaintedMesh.Builder();
        build(builder, position => ToLocal(part, position));
        return builder.Build(pool);
    }

    public RcCarModel(RcCarBase car, Simulation simulation, BufferPool pool)
    {
        this.car = car;
        this.simulation = simulation;
        Interpolate(1);
        gears = new DifferentialGears(pool);
        tire = new SoftTireModel(car.CreateTireDescription());

        chassis = BuildChassis().Build(pool);
        cage = BuildCage().Build(pool);
        rim = BuildRim().Build(pool);

        for (int i = 0; i < 4; ++i)
        {
            var side = RcCarBase.GetSide(i);
            lowerArms[i] = BuildPart(pool, RcCarPart.LowerArm(i), (builder, local) =>
            {
                Vector3 inner = RcCar.LowerInner * side, outer = RcCar.LowerOuter * side, forward = new(0, 0, 0.2f);
                builder.AddTube(darkGray, local(inner - forward), local(inner + forward), 0.035f);
                builder.AddTube(darkGray, local(inner - forward), local(outer), 0.03f);
                builder.AddTube(darkGray, local(inner + forward), local(outer), 0.03f);
                //The bracket that carries the shock.
                var bracket = RcCar.ShockBottom * side;
                builder.AddTube(darkGray, local(Vector3.Lerp(inner + forward * side.Z, outer, 0.6f)), local(bracket), 0.03f);
                builder.AddBall(steel, local(bracket), 0.04f);
                builder.AddBall(steel, local(outer), 0.05f);
            });
            upperArms[i] = BuildPart(pool, RcCarPart.UpperArm(i), (builder, local) =>
            {
                Vector3 inner = RcCar.UpperInner * side, outer = RcCar.UpperOuter * side, forward = new(0, 0, 0.13f);
                builder.AddTube(darkGray, local(inner - forward), local(inner + forward), 0.03f);
                builder.AddTube(darkGray, local(inner - forward), local(outer), 0.024f);
                builder.AddTube(darkGray, local(inner + forward), local(outer), 0.024f);
                builder.AddBall(steel, local(outer), 0.045f);
            });
            knuckles[i] = BuildPart(pool, RcCarPart.Knuckle(i), (builder, local) =>
            {
                Vector3 lower = RcCar.LowerOuter * side, upper = RcCar.UpperOuter * side, center = RcCar.KnuckleCenter * side, tie = RcCar.TieOuter * side;
                builder.AddTube(aluminium, local(lower), local(center), 0.055f);
                builder.AddTube(aluminium, local(center), local(upper), 0.05f);
                builder.AddTube(aluminium, local(center - new Vector3(0.06f, 0, 0) * side), local(center + new Vector3(0.1f, 0, 0) * side), 0.13f, 16);
                builder.AddTube(steel, local(center), local(RcCar.WheelCenter * side), 0.05f);
                //Steering lever.
                builder.AddTube(aluminium, local(center + new Vector3(0, 0.08f, 0)), local(tie), 0.03f);
                builder.AddBall(steel, local(tie), 0.045f);
            });
        }

        servoArm = BuildPart(pool, RcCarPart.ServoArm, (builder, local) =>
        {
            builder.AddTube(Vector3.One * 0.8f, local(RcCar.ServoAxle - new Vector3(0.05f, 0, 0)), local(RcCar.ServoAxle + new Vector3(0.03f, 0, 0)), 0.06f, 12);
            builder.AddTube(Vector3.One * 0.8f, local(RcCar.ServoAxle), local(RcCar.ServoArmTip), 0.03f, 6);
            builder.AddBall(steel, local(RcCar.ServoArmTip), 0.045f);
        });
        inputCrank = BuildPart(pool, RcCarPart.InputCrank, (builder, local) =>
        {
            var down = new Vector3(0, 0.02f, 0);
            builder.AddTube(yellow, local(RcCar.CrankAxle - down), local(RcCar.CrankAxle + down), 0.09f, 16);
            builder.AddTube(yellow, local(RcCar.CrankAxle), local(RcCar.CrankInput), 0.03f, 6);
            builder.AddBall(steel, local(RcCar.CrankInput), 0.045f);
        });
        outputCrank = BuildPart(pool, RcCarPart.OutputCrank, (builder, local) =>
        {
            var up = new Vector3(0, 0.02f, 0);
            builder.AddTube(orange, local(RcCar.CrankAxle - up * 3.2f), local(RcCar.CrankAxle - up * 1.2f), 0.08f, 16);
            builder.AddTube(orange, local(RcCar.CrankAxle - up * 2), local(RcCar.CrankOutput - up), 0.03f, 6);
        });
        var mirror = new Vector3(-1, 1, 1);
        idlerCrank = BuildPart(pool, RcCarPart.IdlerCrank, (builder, local) =>
        {
            var up = new Vector3(0, 0.02f, 0);
            builder.AddTube(orange, local(RcCar.CrankAxle * mirror - up * 3.2f), local(RcCar.CrankAxle * mirror - up * 1.2f), 0.08f, 16);
            builder.AddTube(orange, local(RcCar.CrankAxle * mirror - up * 2), local(RcCar.CrankOutput * mirror - up), 0.03f, 6);
        });
        steeringLink = BuildPart(pool, RcCarPart.SteeringLink, (builder, local) =>
        {
            builder.AddTube(steel, local(RcCar.CrankOutput * mirror), local(RcCar.CrankOutput), 0.03f, 8);
            for (int i = -1; i <= 1; i += 2)
            {
                builder.AddBall(steel, local(RcCar.CrankOutput * new Vector3(i, 1, 1)), 0.045f);
                builder.AddBall(steel, local(RcCar.TieInner * new Vector3(i, 1, 1)), 0.045f);
            }
        });
        var alongZ = QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, MathF.PI * 0.5f);
        spur = new PaintedMesh.Builder().Add(green, new RigidPose(default, alongZ), list => PartMeshes.AddGear(list, -0.13f, -0.07f, SpurRadius, SpurTeeth)).Build(pool);
        pinion = new PaintedMesh.Builder().Add(yellow, new RigidPose(default, alongZ), list => PartMeshes.AddGear(list, -0.04f, 0.04f, PinionRadius, PinionTeeth)).Build(pool);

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

    static PaintedMesh.Builder BuildChassis()
    {
        var builder = new PaintedMesh.Builder();
        builder.AddBox(aluminium, new(0, -0.32f, 0), new(1.5f, 0.05f, 1.9f));
        for (int i = -1; i <= 1; i += 2)
        {
            builder.AddBox(aluminium, new(0, -0.32f, 1.42f * i), new(0.8f, 0.05f, 0.94f));
            //Shock towers, open in the middle.
            for (int j = -1; j <= 1; j += 2)
                builder.AddTube(darkGray, new(0.2f * j, -0.3f, 1.82f * i), new(0.46f * j, 0.66f, 1.82f * i), 0.05f, 4);
            builder.AddBox(darkGray, new(0, 0.62f, 1.82f * i), new(0.98f, 0.1f, 0.06f));
            builder.AddBox(darkGray, new(0, 0.18f, 1.82f * i), new(0.62f, 0.07f, 0.05f));
            //Housing of the differential, cut open to show the gears.
            builder.AddBox(darkGray, new(0, -0.26f, 1.65f * i), new(0.4f, 0.08f, 0.46f));
            //Posts of the arms.
            for (int j = -1; j <= 1; j += 2)
            {
                builder.AddBox(darkGray, new(0.3f * j, -0.27f, (1.65f - 0.25f) * i), new(0.1f, 0.12f, 0.05f));
                builder.AddBox(darkGray, new(0.36f * j, -0.1f, (1.65f - 0.17f) * i), new(0.05f, 0.5f, 0.04f));
            }
        }
        //Battery with its strap.
        builder.AddBox(battery, new(-0.53f, -0.16f, 0.05f), new(0.34f, 0.27f, 1.3f));
        builder.AddBox(yellow, new(-0.53f, -0.155f, 0.05f), new(0.35f, 0.29f, 0.12f));
        //Servo.
        builder.AddBox(black, new(0.51f, -0.13f, 0.27f), new(0.2f, 0.34f, 0.42f));
        builder.AddBox(red, new(0.51f, -0.05f, 0.27f), new(0.21f, 0.05f, 0.43f));
        //Speed controller.
        builder.AddBox(black, new(0.45f, -0.22f, -0.5f), new(0.42f, 0.16f, 0.5f));
        for (int i = 0; i < 7; ++i)
            builder.AddBox(heatsink, new(0.3f + i * 0.05f, -0.09f, -0.5f), new(0.02f, 0.12f, 0.44f));
        //Motor.
        var motorStart = motorAxle - new Vector3(0, 0, 0.1f);
        builder.AddTube(steel, motorStart, motorStart - new Vector3(0, 0, 0.55f), 0.18f, 20);
        builder.AddTube(red, motorStart - new Vector3(0, 0, 0.12f), motorStart - new Vector3(0, 0, 0.42f), 0.186f, 20);
        builder.AddBox(darkGray, new(motorAxle.X, -0.11f, motorAxle.Z - 0.12f), new(0.3f, 0.4f, 0.04f));
        //Axles of the cranks.
        for (int i = -1; i <= 1; i += 2)
            builder.AddTube(steel, new(RcCar.CrankAxle.X * i, -0.3f, RcCar.CrankAxle.Z), new(RcCar.CrankAxle.X * i, 0.34f, RcCar.CrankAxle.Z), 0.03f);
        return builder;
    }

    static PaintedMesh.Builder BuildCage()
    {
        var builder = new PaintedMesh.Builder();
        foreach (var (a, b) in RcCar.CageTubes)
        {
            builder.AddTube(red, a, b, RcCar.CageRadius);
            builder.AddBall(red, a, RcCar.CageRadius);
            builder.AddBall(red, b, RcCar.CageRadius);
        }
        //Nose and bumper.
        builder.AddBox(red, new(0, 0.08f, 2.15f), new(0.62f, 0.05f, 0.36f), QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, 0.5f));
        builder.AddBox(red, new(0, -0.14f, 2.22f), new(0.7f, 0.24f, 0.06f));
        for (int i = -1; i <= 1; i += 2)
        {
            builder.AddTube(black, new(0.25f * i, -0.3f, 1.85f), new(0.25f * i, -0.2f, 2.2f), 0.03f);
            //Wing with its end plates and struts.
            builder.AddBox(red, new(0.8f * i, 1.1f, -2.15f), new(0.03f, 0.26f, 0.56f));
            builder.AddTube(black, new(0.3f * i, 0.62f, -1.82f), new(0.3f * i, 1.1f, -2.1f), 0.025f);
        }
        builder.AddBox(red, new(0, 1.12f, -2.15f), new(1.6f, 0.035f, 0.5f), QuaternionEx.CreateFromAxisAngle(Vector3.UnitX, -0.12f));
        return builder;
    }

    static PaintedMesh.Builder BuildRim()
    {
        //In the space of the wheel, whose axle is the Y axis.
        const float radius = RcCar.WheelRadius * 0.65f, halfWidth = RcCar.WheelWidth * 0.5f;
        var builder = new PaintedMesh.Builder();
        builder.Add(steel, RigidPose.Identity, list =>
        {
            PartMeshes.AddRing(list, -halfWidth * 0.95f, halfWidth * 0.95f, radius * 0.88f, 40, (0, radius * 0.99f));
            PartMeshes.AddRing(list, -halfWidth * 0.75f, halfWidth * 0.75f, 0, 6, (0, 0.1f));
            const int spokes = 10;
            for (int side = -1; side <= 1; side += 2)
            {
                for (int i = 0; i < spokes; ++i)
                {
                    var (sin, cos) = MathF.SinCos(i * MathF.Tau / spokes);
                    Vector3 direction = new(cos, 0, sin), tangent = new(-sin, 0, cos);
                    PartMeshes.AddBox(list, direction * (radius * 0.52f) + new Vector3(0, side * halfWidth * 0.66f, 0), direction * (radius * 0.4f), new Vector3(0, 0.02f, 0), tangent * 0.022f);
                }
            }
        });
        return builder;
    }

    static Quaternion GetOrientation(Vector3 axis, float turn = 0)
    {
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, axis, out var orientation);
        return QuaternionEx.Concatenate(QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, turn), orientation);
    }

    /// <summary>
    /// Draws a unit mesh stretched between two points.
    /// </summary>
    void DrawBetween(Renderer renderer, Mesh mesh, Vector3 start, Vector3 end, float radius, Vector3 color, float turn = 0)
    {
        var length = Vector3.Distance(start, end);
        if (length < 1e-4f)
            return;
        var orientation = GetOrientation((end - start) / length, turn);
        mesh.Scale = new Vector3(radius / 0.45f, length / 0.98f, radius / 0.45f);
        renderer.Shapes.AddShape(mesh, simulation.Shapes, new RigidPose((start + end) * 0.5f - QuaternionEx.Transform(PartMeshes.MeshOffset * mesh.Scale, orientation), orientation), color);
    }

    float GetTurn(int reference, int part, Vector3 direction, Vector3 referenceX, Vector3 referenceY)
    {
        var world = QuaternionEx.Transform(direction, GetPose(part).Orientation);
        var local = QuaternionEx.Transform(world, QuaternionEx.Conjugate(GetPose(reference).Orientation));
        return MathF.Atan2(Vector3.Dot(local, referenceY), Vector3.Dot(local, referenceX));
    }

    public void Draw(Renderer renderer, Tires tires, bool soft)
    {
        var shapes = simulation.Shapes;
        var body = GetPose(RcCarPart.Chassis);
        chassis.Draw(renderer, shapes, body);
        if (ShowBody)
            cage.Draw(renderer, shapes, body);

        Span<float> turns = stackalloc float[4];
        for (int i = 0; i < 4; ++i)
        {
            var side = RcCarBase.GetSide(i);
            var wheelBody = car.GetWheel(i);
            lowerArms[i].Draw(renderer, shapes, GetPose(RcCarPart.LowerArm(i)));
            upperArms[i].Draw(renderer, shapes, GetPose(RcCarPart.UpperArm(i)));
            knuckles[i].Draw(renderer, shapes, GetPose(RcCarPart.Knuckle(i)));
            var wheel = GetPose(RcCarPart.Wheel(i));
            rim.Draw(renderer, shapes, wheel);
            if (soft)
                tire.Draw(renderer, shapes, wheel, tires.GetDescription(wheelBody), tires.GetCellPressures(wheelBody));
            else
                tire.Draw(renderer, shapes, wheel, car.CreateTireDescription(), default);
            //The wheel's local Z axis lies on the Z axis of the knuckle when the turn is zero.
            turns[i] = GetTurn(RcCarPart.Knuckle(i), RcCarPart.Wheel(i), Vector3.UnitZ, Vector3.UnitZ, -Vector3.UnitY);

            Vector3 top = ToWorld(RcCarPart.Chassis, RcCar.ShockTop * side), bottom = ToWorld(RcCarPart.LowerArm(i), ToLocal(RcCarPart.LowerArm(i), RcCar.ShockBottom * side));
            var direction = Vector3.Normalize(bottom - top);
            DrawBetween(renderer, rod, top, top + direction * 0.46f, 0.055f, aluminium);
            DrawBetween(renderer, rod, top + direction * 0.4f, bottom, 0.022f, steel);
            DrawBetween(renderer, rod, bottom - direction * 0.09f, bottom - direction * 0.06f, 0.1f, black);
            DrawBetween(renderer, rod, top + direction * 0.05f, top + direction * 0.08f, 0.1f, black);
            DrawBetween(renderer, spring, top + direction * 0.08f, bottom - direction * 0.09f, 0.1f, yellow);

            //Tie rods. The rear ones hang on the chassis and only keep the wheels straight.
            var tieInner = ToWorld(RcCarPart.Chassis, RcCar.TieInner * side);
            if (side.Z > 0)
                tieInner = ToWorld(RcCarPart.SteeringLink, new Vector3(RcCar.TieInner.X * side.X, 0, 0));
            DrawBetween(renderer, rod, tieInner, ToWorld(RcCarPart.Knuckle(i), ToLocal(RcCarPart.Knuckle(i), RcCar.TieOuter * side)), 0.026f, steel);

            //Half shaft from the differential to the wheel, in the color that DifferentialGears gives to this side.
            var differential = side.Z > 0 ? RcCar.FrontDifferential : RcCar.RearDifferential;
            var output = ToWorld(RcCarPart.Chassis, differential + new Vector3((DifferentialGears.HalfShaftEnd * GearScale - 0.02f) * side.X, 0, 0));
            var hub = ToWorld(RcCarPart.Knuckle(i), new Vector3(0, 0.02f, 0));
            var color = side.X * side.Z > 0 ? new Vector3(0.95f) : new Vector3(0.1f, 0.45f, 1);
            DrawBetween(renderer, rod, output, hub, 0.028f, color, turns[i] * side.X);
        }

        servoArm.Draw(renderer, shapes, GetPose(RcCarPart.ServoArm));
        inputCrank.Draw(renderer, shapes, GetPose(RcCarPart.InputCrank));
        outputCrank.Draw(renderer, shapes, GetPose(RcCarPart.OutputCrank));
        idlerCrank.Draw(renderer, shapes, GetPose(RcCarPart.IdlerCrank));
        steeringLink.Draw(renderer, shapes, GetPose(RcCarPart.SteeringLink));
        DrawBetween(renderer, rod, ToWorld(RcCarPart.ServoArm, new Vector3(0, 0.15f, 0)), ToWorld(RcCarPart.InputCrank, (RcCar.CrankInput - RcCar.CrankAxle) * 0.5f), 0.026f, steel);
        //Spring of the servo saver.
        DrawBetween(renderer, spring, ToWorld(RcCarPart.Chassis, RcCar.CrankAxle + new Vector3(0, 0.03f, 0)), ToWorld(RcCarPart.Chassis, RcCar.CrankAxle + new Vector3(0, 0.22f, 0)), 0.07f, steel,
            -GetTurn(RcCarPart.Chassis, RcCarPart.InputCrank, Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitX));

        float GetShaftTurn(int shaft) => GetTurn(RcCarPart.Chassis, shaft, Vector3.UnitX, Vector3.UnitX, Vector3.UnitY);
        float front = GetShaftTurn(RcCarPart.FrontShaft), rear = GetShaftTurn(RcCarPart.RearShaft), motor = GetShaftTurn(RcCarPart.MotorShaft);
        void DrawDifferential(Vector3 position, float yaw, float left, float right, float? driveshaft)
        {
            RigidPose.MultiplyWithoutOverlap(new RigidPose(position, QuaternionEx.CreateFromAxisAngle(Vector3.UnitY, yaw)), body, out var center);
            gears.Draw(renderer, shapes, center, left, right, driveshaft, GearScale);
        }
        //The driveshaft of the front differential comes from behind, so it is mounted the other way around.
        DrawDifferential(RcCar.FrontDifferential, MathF.PI, -turns[1], -turns[0], -front);
        DrawDifferential(RcCar.RearDifferential, 0, turns[2], turns[3], rear);
        DrawDifferential(RcCar.CenterDifferential, MathF.PI * -0.5f, front, rear, null);
        void DrawShaft(float start, float end, float turn, Vector3 color)
        {
            var y = RcCar.CenterDifferential.Y;
            DrawBetween(renderer, rod, ToWorld(RcCarPart.Chassis, new Vector3(0, y, start)), ToWorld(RcCarPart.Chassis, new Vector3(0, y, end)), 0.032f, color, turn);
        }
        const float gearsEnd = DifferentialGears.HalfShaftEnd * GearScale;
        DrawShaft(RcCar.CenterDifferential.Z + gearsEnd, RcCar.HalfBase - 0.42f, front, new Vector3(0.1f, 0.45f, 1));
        DrawShaft(RcCar.CenterDifferential.Z - gearsEnd, -RcCar.HalfBase + 0.42f, -rear, new Vector3(0.95f));

        spur.Draw(renderer, shapes, GetPose(RcCarPart.MotorShaft));
        //The motor turns the other way, faster by the ratio of the teeth.
        var pinionTurn = -motor * SpurTeeth / PinionTeeth + MathF.PI / PinionTeeth;
        RigidPose.MultiplyWithoutOverlap(new RigidPose(motorAxle, QuaternionEx.CreateFromAxisAngle(Vector3.UnitZ, pinionTurn)), body, out var pinionPose);
        pinion.Draw(renderer, shapes, pinionPose);
    }
}
