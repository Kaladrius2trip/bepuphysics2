using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using DemoContentLoader;
using DemoRenderer;
using DemoRenderer.UI;
using DemoUtilities;

namespace Demos.Demos;

/// <summary>
/// Equally heavy crates that hang from one, two and four parts of rope. All ropes are pulled equally far, so the crates rise by the whole, half and a quarter of that distance,
/// while the pull decreases in the same way. The last crate is balanced by a counterweight with a quarter of its mass; drag either of them with the mouse.
/// Every rope is a single <see cref="ThreeBodyRope"/>.
/// </summary>
public class PulleyDemo : Demo
{
    const float CrateMass = 60;
    const float Gravity = 10;
    const float BeamHeight = 12;
    const float HookDepth = 8;
    const float EndDepth = 3;
    const float Pull = 4;
    const float PullSpeed = 1;
    const float PullAcceleration = 1;
    /// <summary>Height of the ring above the center of a crate.</summary>
    const float RingHeight = 1.3f;

    struct Tackle
    {
        public string Name;
        public BodyHandle Crate;
        public BodyHandle End;
        public ConstraintHandle Rope;
    }

    Tackle[] tackles;
    BodyHandle beam;
    float pullVelocity;
    bool isPulling = true;

    Tackle AddTackle(string name, int parts, float x, Box crate, TypedIndex crateShape, bool hasCounterweight)
    {
        var crateBody = Simulation.Bodies.Add(BodyDescription.CreateDynamic(new Vector3(x, BeamHeight - HookDepth - RingHeight, 0), crate.ComputeInertia(CrateMass), crateShape, -1));

        //The rope starts at the beam or the crate, goes back and forth between them, and leaves over two rings on the beam. The rings are placed so that the crate hangs below their middle.
        Span<RopePoint> points = stackalloc RopePoint[RopePoints.Capacity];
        var count = 0;
        var length = EndDepth;
        var ringX = 0f;
        for (int i = 0; i <= parts; ++i)
        {
            if ((parts - i) % 2 == 1)
                points[count++] = new RopePoint(0, new Vector3(0, RingHeight, 0));
            else
            {
                ringX = parts > 1 ? 0.4f * (i - parts / 2) : 0;
                points[count++] = new RopePoint(2, new Vector3(x + ringX, 0, 0));
            }
        }
        //Weight that the rope holds per unit of tension. The parts are not quite vertical, so it is a bit less than their number.
        var leverage = 0f;
        for (int i = 0; i < parts; ++i)
        {
            var point = points[i].Body == 2 ? points[i] : points[i + 1];
            var partLength = new Vector2(point.LocalOffset.X - x, HookDepth).Length();
            length += partLength;
            leverage += HookDepth / partLength;
        }
        const float endX = 2.5f;
        points[count++] = new RopePoint(2, new Vector3(x + endX, 0, 0));
        points[count++] = new RopePoint(1, default);
        length += endX - ringX;

        var endPosition = new Vector3(x + endX, BeamHeight - EndDepth, 0);
        BodyHandle end;
        if (hasCounterweight)
        {
            var weight = new Sphere(0.6f);
            end = Simulation.Bodies.Add(BodyDescription.CreateDynamic(endPosition, weight.ComputeInertia(CrateMass / leverage), Simulation.Shapes.Add(weight), -1));
        }
        else
            end = Simulation.Bodies.Add(BodyDescription.CreateKinematic(endPosition, Simulation.Shapes.Add(new Sphere(0.3f)), -1));
        var rope = Simulation.Solver.Add(crateBody, end, beam, new ThreeBodyRope(new Rope(length, new SpringSettings(60, 1), points[..count])));
        return new Tackle { Name = name, Crate = crateBody, End = end, Rope = rope };
    }

    public override void Initialize(ContentArchive content, Camera camera)
    {
        camera.Position = new Vector3(1, 7, 24);
        camera.Yaw = 0;
        camera.Pitch = 0;
        Simulation = Simulation.Create(BufferPool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(new Vector3(0, -Gravity, 0)), new SolveDescription(1, 8));

        //Constraints need bodies, so the rings belong to a kinematic one below the static beam.
        beam = Simulation.Bodies.Add(BodyDescription.CreateKinematic(new Vector3(0, BeamHeight, 0), default, -1));
        Simulation.Statics.Add(new StaticDescription(new Vector3(1, BeamHeight + 0.5f, 0), Simulation.Shapes.Add(new Box(32, 1, 1))));
        Simulation.Statics.Add(new StaticDescription(new Vector3(0, -0.5f, 0), Simulation.Shapes.Add(new Box(200, 1, 200))));

        var crate = new Box(2, 2, 2);
        var crateShape = Simulation.Shapes.Add(crate);
        tackles =
        [
            AddTackle("1 part", 1, -12, crate, crateShape, false),
            AddTackle("2 parts", 2, -4, crate, crateShape, false),
            AddTackle("4 parts", 4, 4, crate, crateShape, false),
            AddTackle("4 parts, counterweight", 4, 12, crate, crateShape, true)
        ];
    }

    float Tension(in Tackle tackle) => Simulation.Solver.GetAccumulatedImpulseMagnitude(tackle.Rope) * Simulation.Solver.SubstepCount / TimestepDuration;

    public override void Update(Window window, Camera camera, Input input, float dt)
    {
        //Pull the ropes down and let them up again, without jerks.
        var height = Simulation.Bodies[tackles[0].End].Pose.Position.Y;
        var stoppingDistance = pullVelocity * pullVelocity / (2 * PullAcceleration);
        if (height - stoppingDistance <= BeamHeight - EndDepth - Pull)
            isPulling = false;
        else if (height + stoppingDistance >= BeamHeight - EndDepth)
            isPulling = true;
        var change = PullAcceleration * TimestepDuration;
        pullVelocity = Math.Clamp(isPulling ? -PullSpeed : PullSpeed, pullVelocity - change, pullVelocity + change);
        foreach (var tackle in tackles)
        {
            var end = Simulation.Bodies[tackle.End];
            if (end.Kinematic)
                end.Velocity.Linear = new Vector3(0, pullVelocity, 0);
        }
        base.Update(window, camera, input, dt);
    }

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        var y = renderer.Surface.Resolution.Y - 128;
        void Line(string line)
        {
            renderer.TextBatcher.Write(text.Clear().Append(line), new Vector2(20, y), 16, new Vector3(1, 1, 1), font);
            y += 22;
        }
        Line($"Every crate weighs {CrateMass * Gravity:0} N. More parts of rope: less force, but a longer way.");
        foreach (var tackle in tackles)
        {
            var lift = Simulation.Bodies[tackle.Crate].Pose.Position.Y - (BeamHeight - HookDepth - RingHeight);
            var pull = BeamHeight - EndDepth - Simulation.Bodies[tackle.End].Pose.Position.Y;
            Line($"{tackle.Name}: force {Tension(tackle):0} N, pulled {pull:0.00} m, crate lifted {lift:0.00} m");
        }
        base.Render(renderer, camera, input, text, font);
    }
}
