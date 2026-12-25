using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using DemoRenderer;
using Demos;
using Demos.Demos;
using Xunit;
using static DemoTests.ShaftRig;

namespace DemoTests;

/// <summary>
/// Checks <see cref="Rope"/> against closed form solutions and in the situations that ropes get into.
/// </summary>
public class RopeTests
{
    const float Gravity = 10;
    static readonly SpringSettings Stiff = new(120, 1);

    sealed class Rig : IDisposable
    {
        public readonly BufferPool Pool = new();
        public readonly Simulation Simulation;
        public readonly int Substeps;

        public Rig(int substeps = 8, float gravity = Gravity, int iterations = 1)
        {
            Substeps = substeps;
            Simulation = Simulation.Create(Pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(new Vector3(0, -gravity, 0), 0, 0), new SolveDescription(iterations, substeps));
        }

        public BodyHandle Body(Vector3 position, float mass) => Simulation.Bodies.Add(BodyDescription.CreateDynamic(position, ShaftRig.Inertia(0.1f * mass, mass), default, -1));
        public BodyHandle Fixed(Vector3 position) => Simulation.Bodies.Add(BodyDescription.CreateKinematic(position, default, -1));
        public BodyReference this[BodyHandle handle] => Simulation.Bodies[handle];
        public Vector3 Position(BodyHandle handle) => Simulation.Bodies[handle].Pose.Position;

        public void Run(float duration, Action afterStep = null)
        {
            for (int i = (int)MathF.Round(duration / Dt); i > 0; --i)
            {
                Simulation.Timestep(Dt);
                afterStep?.Invoke();
            }
        }

        struct Collector : IForEach<float>
        {
            public float Rope, StartJam, EndJam, BothJam;
            int index;
            public void LoopBody(float impulse)
            {
                switch (index++)
                {
                    case 0: Rope = impulse; break;
                    case 1: StartJam = impulse; break;
                    case 2: EndJam = impulse; break;
                    default: BothJam = impulse; break;
                }
            }
        }

        public (float Start, float End) Tension(ConstraintHandle rope)
        {
            var collector = new Collector();
            Simulation.Solver.EnumerateAccumulatedImpulses(rope, ref collector);
            return ((collector.Rope + collector.EndJam) * Substeps / Dt, (collector.Rope + collector.StartJam) * Substeps / Dt);
        }

        public float Energy(params BodyHandle[] bodies)
        {
            var energy = 0f;
            foreach (var handle in bodies)
                energy += (this[handle].Velocity.Linear.LengthSquared() / 2 + Gravity * Position(handle).Y) / this[handle].LocalInertia.InverseMass;
            return energy;
        }

        public void Dispose()
        {
            Simulation.Dispose();
            Pool.Clear();
        }
    }

    /// <summary>A rope from body 0 over the two sides of body 2 to body 1. The length does not include the 2 units between those sides.</summary>
    static Rope OverBlock(float length) => new(length + 2, Stiff, new RopePoint(0, default), new RopePoint(2, new(-1, 0, 0)), new RopePoint(2, new(1, 0, 0)), new RopePoint(1, default));

    [Theory]
    [InlineData(1f, 1f)]
    [InlineData(3f, 1f)]
    [InlineData(1f, 100f)]
    public void AtwoodMachine(float massA, float massB)
    {
        using var rig = new Rig();
        const float depth = 10;
        BodyHandle a = rig.Body(new(-1, -depth, 0), massA), b = rig.Body(new(1, -depth, 0), massB), block = rig.Fixed(default);
        var rope = rig.Simulation.Solver.Add(a, b, block, new ThreeBodyRope(OverBlock(2 * depth)));
        const float time = 0.5f;
        rig.Run(time);
        var velocity = Gravity * (massB - massA) / (massA + massB) * time;
        var expectedTension = 2 * Gravity * massA * massB / (massA + massB);
        Close(velocity, rig[a].Velocity.Linear.Y, 0.01f, "velocity A");
        Close(-velocity, rig[b].Velocity.Linear.Y, 0.01f, "velocity B");
        var tension = rig.Tension(rope);
        Close(expectedTension, tension.Start, 0.02f, "tension at A");
        Close(expectedTension, tension.End, 0.02f, "tension at B");
    }

    /// <summary>Horizontal position of a ring on the beam. The rings are placed so that the hook hangs below the middle of the beam.</summary>
    static float RingX(int parts, int index) => parts % 2 == 0 ? 0.1f * (index - parts / 2) : 0;

    /// <summary>Block and tackle: from the hook or the beam, back and forth, and over the last ring on the beam to the free end.</summary>
    static ThreeBodyRope Tackle(int parts, float hookDepth, float endDepth)
    {
        //Bodies: hook, free end, beam. With an odd number of parts, the rope starts at the hook.
        var points = new List<RopePoint>();
        var length = endDepth;
        for (int i = 0; i <= parts; ++i)
        {
            var isOnHook = (parts - i) % 2 == 1;
            points.Add(isOnHook ? new RopePoint(0, default) : new RopePoint(2, new(RingX(parts, i), 0, 0)));
            if (i > 0)
                length += new Vector2(hookDepth, RingX(parts, isOnHook ? i - 1 : i)).Length();
        }
        points.Add(new RopePoint(1, default));
        return new ThreeBodyRope(new Rope(length, Stiff, points.ToArray()));
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(2, 1)]
    [InlineData(3, 1)]
    [InlineData(4, 1)]
    [InlineData(5, 1)]
    [InlineData(6, 1)]
    [InlineData(4, 4)]
    public void TackleDividesTheLoad(int parts, int iterations)
    {
        using var rig = new Rig(iterations: iterations);
        const float hookDepth = 10, endDepth = 2, mass = 60;
        BodyHandle hook = rig.Body(new(0, -hookDepth, 0), mass), beam = rig.Fixed(default), end = rig.Fixed(new(RingX(parts, parts), -endDepth, 0));
        var rope = rig.Simulation.Solver.Add(hook, end, beam, Tackle(parts, hookDepth, endDepth));
        rig.Run(2);

        //One rope has one tension: every part takes the same share, and it does not tremble.
        float weakest = float.MaxValue, strongest = 0, fastest = 0;
        rig.Run(1, () =>
        {
            weakest = MathF.Min(weakest, rig.Tension(rope).End);
            strongest = MathF.Max(strongest, rig.Tension(rope).End);
            fastest = MathF.Max(fastest, rig[hook].Velocity.Linear.Length());
        });
        Close(mass * Gravity / parts, weakest, 0.015f, "weakest force at the free end");
        Close(mass * Gravity / parts, strongest, 0.015f, "strongest force at the free end");
        Assert.True(fastest < 1e-3f, $"the hook moves at {fastest}");

        var hookStart = rig.Position(hook).Y;
        rig[end].Velocity.Linear = new Vector3(0, -2, 0);
        rig.Run(3);
        Close(6f / parts, rig.Position(hook).Y - hookStart, 0.01f, "height that the hook was lifted by");
        Close(mass * Gravity / parts, rig.Tension(rope).End, 0.02f, "force while lifting");
    }

    [Theory]
    [InlineData(2)]
    [InlineData(4)]
    public void LightCounterweightBalancesTheHook(int parts)
    {
        using var rig = new Rig();
        const float hookDepth = 6, endDepth = 6, mass = 40;
        BodyHandle hook = rig.Body(new(0, -hookDepth, 0), mass), beam = rig.Fixed(default), end = rig.Body(new(RingX(parts, parts), -endDepth, 0), mass / parts);
        rig.Simulation.Solver.Add(hook, end, beam, Tackle(parts, hookDepth, endDepth));
        rig.Run(5);
        Assert.True(MathF.Abs(rig.Position(hook).Y + hookDepth) < 0.05f, $"the hook moved to {rig.Position(hook).Y}");
        rig.Run(1, () => rig[end].ApplyLinearImpulse(new Vector3(0, -20 * Dt, 0)));
        //Accelerating mass seen from the free end: its own and that of the hook, reduced by the square of the number of parts.
        var speed = 20 / (mass / parts + mass / (parts * parts));
        Close(-speed, rig[end].Velocity.Linear.Y, 0.03f, "speed of the free end");
        Close(speed / parts, rig[hook].Velocity.Linear.Y, 0.03f, "speed of the hook");
    }

    [Fact]
    public void TackleWithRingsOnTwoBeams()
    {
        //Four bodies. Each ring hangs on its own dynamic body, which is held by a servo that measures its load.
        using var rig = new Rig(iterations: 4);
        BodyHandle hook = rig.Body(new(0, -5, 0), 30), first = rig.Body(new(-1, 0, 0), 10), second = rig.Body(new(1, 0, 0), 10), end = rig.Fixed(new(1, -3, 0));
        var part = MathF.Sqrt(26);
        rig.Simulation.Solver.Add(first, hook, second, end, new FourBodyRope(new Rope(2 * part + 3, Stiff, new RopePoint(0, default), new RopePoint(1, default), new RopePoint(2, default), new RopePoint(3, default))));
        ConstraintHandle Hold(BodyHandle body, Vector3 target) => rig.Simulation.Solver.Add(body, new OneBodyLinearServo { Target = target, ServoSettings = ServoSettings.Default, SpringSettings = Stiff });
        ConstraintHandle holdFirst = Hold(first, new(-1, 0, 0)), holdSecond = Hold(second, new(1, 0, 0));
        rig.Run(4);
        float Load(ConstraintHandle hold) => rig.Simulation.Solver.GetAccumulatedImpulseMagnitude(hold) * rig.Substeps / Dt;
        var tension = 30 * Gravity / 2 * part / 5;
        var along = new Vector3(1, -5, 0) / part;
        Close((tension * along + new Vector3(0, -10 * Gravity, 0)).Length(), Load(holdFirst), 0.01f, "load on the first ring");
        Close((tension * new Vector3(-along.X, along.Y - 1, 0) + new Vector3(0, -10 * Gravity, 0)).Length(), Load(holdSecond), 0.01f, "load on the second ring");
    }

    [Fact]
    public void WinchOnTheBeamNeedsTwoBodies()
    {
        using var rig = new Rig();
        BodyHandle hook = rig.Body(new(0, -8, 0), 50), beam = rig.Fixed(default);
        var part = MathF.Sqrt(65);
        var rope = new Rope(2 * part, Stiff, new RopePoint(0, new(-1, 0, 0)), new RopePoint(1, default), new RopePoint(0, new(1, 0, 0)));
        var handle = rig.Simulation.Solver.Add(beam, hook, new TwoBodyRope(rope));
        rig.Run(1);
        rope.WindingSpeed = 1.5f;
        rig.Simulation.Solver.ApplyDescription(handle, new TwoBodyRope(rope));
        rig.Run(1);
        float weakest = float.MaxValue, strongest = 0;
        rig.Run(3, () =>
        {
            //Half of the weight hangs on each part, which get less steep as the hook rises.
            var height = -rig.Position(hook).Y;
            var expected = 50 * Gravity / 2 * MathF.Sqrt(height * height + 1) / height;
            weakest = MathF.Min(weakest, rig.Tension(handle).End / expected);
            strongest = MathF.Max(strongest, rig.Tension(handle).End / expected);
        });
        Close(1, weakest, 0.03f, "weakest tension");
        Close(1, strongest, 0.03f, "strongest tension");
        rig.Simulation.Solver.GetDescription(handle, out TwoBodyRope description);
        Close(2 * part - 6, description.Rope.MaximumLength, 1e-3f, "length of the rope");
        var finalPart = part - 3;
        Close(-MathF.Sqrt(finalPart * finalPart - 1), rig.Position(hook).Y, 0.005f, "height of the hook");
    }

    [Fact]
    public void WinchStopsAtTheShortestLength()
    {
        using var rig = new Rig(iterations: 3);
        BodyHandle load = rig.Body(new(0, -3, 0), 5), beam = rig.Fixed(default);
        var rope = new Rope(3, Stiff, new RopePoint(0, default), new RopePoint(1, default)) { WindingSpeed = 2, MinimumStartLength = 0.25f, MinimumEndLength = 0.5f };
        var handle = rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(rope));
        rig.Run(1);
        rig.Simulation.Solver.GetDescription(handle, out TwoBodyRope description);
        Close(1, description.Rope.MaximumLength, 1e-3f, "length after one second");
        rig.Run(2);
        rig.Simulation.Solver.GetDescription(handle, out description);
        Close(0.75f, description.Rope.MaximumLength, 1e-5f, "shortest length");
        Close(-0.75f, rig.Position(load).Y, 0.01f, "height of the load");
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(0.5f)]
    public void WinchStopsAtTheBlock(float minimumLength)
    {
        //The 2 units across the block cannot be wound up.
        using var rig = new Rig(iterations: 3);
        BodyHandle a = rig.Body(new(-1, -2, 0), 5), b = rig.Body(new(1, -2, 0), 5), block = rig.Fixed(default);
        var rope = OverBlock(4);
        rope.WindingSpeed = 1;
        rope.MinimumStartLength = rope.MinimumEndLength = minimumLength;
        var handle = rig.Simulation.Solver.Add(a, b, block, new ThreeBodyRope(rope));
        var fastest = 0f;
        rig.Run(8, () => fastest = MathF.Max(fastest, MathF.Max(rig[a].Velocity.Linear.Length(), rig[b].Velocity.Linear.Length())));
        rig.Simulation.Solver.GetDescription(handle, out ThreeBodyRope description);
        Close(2 + 2 * minimumLength, description.Rope.MaximumLength, 1e-5f, "shortest length");
        Assert.True(fastest < 0.6f, $"a load reached {fastest} m/s");
        Close(-minimumLength, rig.Position(a).Y, 0.01f, "height of A");
        Close(-minimumLength, rig.Position(b).Y, 0.01f, "height of B");
    }

    [Fact]
    public void WinchWithLimitedForceDoesNotWindUpWhileTheLoadIsStuck()
    {
        using var rig = new Rig();
        BodyHandle load = rig.Body(new(0, -5, 0), 5), beam = rig.Fixed(default);
        var hold = rig.Simulation.Solver.Add(load, new OneBodyLinearServo { Target = new(0, -5, 0), ServoSettings = ServoSettings.Default, SpringSettings = Stiff });
        var rope = rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(new Rope(5, Stiff, new RopePoint(0, default), new RopePoint(1, default)) { WindingSpeed = 1, MaximumWindingForce = 200 }));
        rig.Run(2);
        var tension = rig.Tension(rope).End;
        Close(200, tension, 0.02f, "pull of the winch");
        rig.Simulation.Solver.Remove(hold);
        var fastest = 0f;
        rig.Run(2, () => fastest = MathF.Max(fastest, rig[load].Velocity.Linear.Length()));
        Close(1, fastest, 0.1f, "highest speed after the release");
        //The winch needs a moment to get the load up to speed.
        Close(-3, rig.Position(load).Y, 0.03f, "height of the load");
    }

    [Fact]
    public void WinchCannotLiftWhatIsTooHeavy()
    {
        using var rig = new Rig();
        BodyHandle load = rig.Body(new(0, -5, 0), 50), beam = rig.Fixed(default);
        rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(new Rope(5, Stiff, new RopePoint(0, default), new RopePoint(1, default)) { WindingSpeed = 1, MaximumWindingForce = 400 }));
        rig.Run(3);
        Close(-5, rig.Position(load).Y, 0.01f, "height of the load");
    }

    [Theory]
    [InlineData(1, 8, 30f)]
    [InlineData(8, 1, 120f)]
    [InlineData(4, 2, 5f)]
    public void WinchUsesAllOfItsForce(int substeps, int iterations, float frequency)
    {
        //5 N are left for accelerating 5 kg.
        using var rig = new Rig(substeps, iterations: iterations);
        BodyHandle load = rig.Body(new(0, -8, 0), 5), beam = rig.Fixed(default);
        rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(new Rope(8, new SpringSettings(frequency, 1), new RopePoint(0, default), new RopePoint(1, default)) { WindingSpeed = 5, MaximumWindingForce = 55 }));
        rig.Run(3);
        //The spring is so stiff that rounding errors of the length are worth about 1 N.
        Close(3, rig[load].Velocity.Linear.Y, 0.15f, "speed after three seconds");
    }

    [Theory]
    [InlineData(1, 8, 30f, 100f)]
    [InlineData(1, 8, 30f, 1000f)]
    [InlineData(4, 8, 120f, 300f)]
    [InlineData(8, 1, 120f, 1000f)]
    public void WinchHoistsThroughALightGuidedRing(int substeps, int iterations, float frequency, float loadMass)
    {
        using var rig = new Rig(substeps, iterations: iterations);
        BodyHandle beam = rig.Fixed(default), ring = rig.Body(new(0.3f, -3, 0), 1), load = rig.Body(new(0.3f, -10, 0), loadMass);
        var springs = new SpringSettings(frequency, 1);
        rig.Simulation.Solver.Add(beam, ring, new BallSocket { LocalOffsetA = new(0.3f, -3, 0), SpringSettings = springs });
        var length = MathF.Sqrt(9.09f) + 7;
        rig.Simulation.Solver.Add(beam, ring, load, new ThreeBodyRope(new Rope(length, springs, new RopePoint(0, default), new RopePoint(1, default), new RopePoint(2, default)) { WindingSpeed = 1 }));
        rig.Run(3);
        Close(-7, rig.Position(load).Y, 0.02f, "height of the load");
    }

    [Theory]
    [InlineData(1, 1, 30f)]
    [InlineData(4, 1, 120f)]
    public void ShortRopeFollowsAFastBody(int substeps, int iterations, float frequency)
    {
        using var rig = new Rig(substeps, 0, iterations);
        BodyHandle tractor = rig.Fixed(default), load = rig.Body(new(-0.05f, 0, 0), 5);
        rig[tractor].Velocity.Linear = new Vector3(10, 0, 0);
        rig.Simulation.Solver.Add(tractor, load, new TwoBodyRope(new Rope(0.05f, new SpringSettings(frequency, 1), new RopePoint(0, default), new RopePoint(1, default))));
        rig.Run(3);
        var length = (rig.Position(tractor) - rig.Position(load)).Length();
        Assert.True(length < 0.052f, $"the rope is {length} long");
    }

    [Theory]
    [InlineData(1, 8, 30f, 10f, 0.02f)]
    [InlineData(1, 8, 30f, 30f, 0.1f)]
    [InlineData(4, 2, 60f, 30f, 0.1f)]
    public void LoadUnderARingWithAnOffsetIsHeld(int substeps, int iterations, float frequency, float loadMass, float inertia)
    {
        using var rig = new Rig(substeps, iterations: iterations);
        BodyHandle beam = rig.Fixed(default), load = rig.Body(new(0, -2, 0), loadMass);
        var ring = rig.Simulation.Bodies.Add(BodyDescription.CreateDynamic(new Vector3(0.2f, -1, 0), ShaftRig.Inertia(inertia, 1), default, -1));
        rig.Simulation.Solver.Add(beam, ring, load, new ThreeBodyRope(new Rope(2, new SpringSettings(frequency, 1), new RopePoint(0, default), new RopePoint(1, new(-0.2f, 0, 0)), new RopePoint(2, default))));
        rig.Run(5);
        float sum = 0, count = 0;
        rig.Run(5, () => { sum += rig.Position(load).Y; ++count; });
        Close(-2, sum / count, 0.02f, "average height of the load");
    }

    [Fact]
    public void RopeOfAnyLengthIsHarmless()
    {
        using var rig = new Rig();
        BodyHandle load = rig.Body(new(0, -1, 0), 5), beam = rig.Fixed(default);
        var rope = rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(new Rope(float.MaxValue, Stiff, new RopePoint(0, default), new RopePoint(1, default))));
        rig.Run(0.5f);
        Close(-Gravity * 0.5f, rig[load].Velocity.Linear.Y, 1e-3f, "free fall");
        rig.Simulation.Solver.GetDescription(rope, out TwoBodyRope description);
        Assert.Equal(float.MaxValue, description.Rope.MaximumLength);
    }

    [Theory]
    [InlineData(1, 8, 30f)]
    [InlineData(8, 1, 30f)]
    [InlineData(8, 1, 120f)]
    public void WinchDoesNotExceedItsForceWhenTheLoadHitsAStop(int substeps, int iterations, float frequency)
    {
        using var rig = new Rig(substeps, iterations: iterations);
        var springs = new SpringSettings(frequency, 1);
        BodyHandle load = rig.Body(new(0, -5, 0), 5), beam = rig.Fixed(default), floor = rig.Fixed(new(0, -10, 0));
        rig.Simulation.Solver.Add(floor, load, new DistanceLimit(default, default, 0, 6, springs));
        var rope = rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(new Rope(5, springs, new RopePoint(0, default), new RopePoint(1, default)) { WindingSpeed = 1, MaximumWindingForce = 200 }));
        rig.Run(0.9f);
        Close(-4.1f, rig.Position(load).Y, 0.02f, "height before the stop");
        rig.Run(3);
        var tension = rig.Tension(rope).End;
        Assert.True(tension is > 180 and < 230, $"the winch pulls with {tension} N");
    }

    [Theory]
    [InlineData(1f)]
    [InlineData(0.05f)]
    public void WinchWithAJammedEndDoesNotExceedItsForce(float lightMass)
    {
        foreach (var isStuck in new[] { false, true })
        {
            using var rig = new Rig();
            BodyHandle load = rig.Body(new(-1, -5, 0), isStuck ? 5 : 50), light = rig.Body(new(1, -0.5f, 0), lightMass), block = rig.Fixed(default);
            if (isStuck)
                rig.Simulation.Solver.Add(load, new OneBodyLinearServo { Target = new(-1, -5, 0), ServoSettings = ServoSettings.Default, SpringSettings = Stiff });
            var rope = OverBlock(5.5f);
            rope.MinimumEndLength = 0.5f;
            rope.WindingSpeed = 1;
            rope.MaximumWindingForce = 200;
            var handle = rig.Simulation.Solver.Add(load, light, block, new ThreeBodyRope(rope));
            rig.Run(4);
            Close(-5, rig.Position(load).Y, 0.01f, "height of the load");
            Close(isStuck ? 200 : 500, rig.Tension(handle).Start, 0.1f, "tension");
        }
    }

    [Theory]
    [InlineData(1, 8, 30f)]
    [InlineData(4, 1, 60f)]
    [InlineData(8, 1, 120f)]
    public void WinchLiftsTwoHooksThatMeet(int substeps, int iterations, float frequency)
    {
        using var rig = new Rig(substeps, iterations: iterations);
        BodyHandle a = rig.Body(new(-0.5f, -2, 0), 5), b = rig.Body(new(0.5f, -2, 0), 5), beam = rig.Fixed(default);
        var length = 1 + 2 * MathF.Sqrt(4.25f);
        var handle = rig.Simulation.Solver.Add(a, b, beam, new ThreeBodyRope(new Rope(length, new SpringSettings(frequency, 1),
            new RopePoint(2, new(-1, 0, 0)), new RopePoint(0, default), new RopePoint(1, default), new RopePoint(2, new(1, 0, 0))) { WindingSpeed = 0.3f }));
        rig.Run(9);
        rig.Simulation.Solver.GetDescription(handle, out ThreeBodyRope description);
        Close(length - 2.7f, description.Rope.MaximumLength, 0.01f, "length of the rope");
        Close(-MathF.Sqrt(MathF.Pow((length - 2.7f) / 2, 2) - 1), rig.Position(a).Y, 0.05f, "height of the hooks");
    }

    [Theory]
    [InlineData(1, 1, 30f)]
    [InlineData(4, 1, 60f)]
    public void ShortLoopFollowsAFastBeam(int substeps, int iterations, float frequency)
    {
        using var rig = new Rig(substeps, iterations: iterations);
        var depth = MathF.Sqrt(1.01f * 1.01f - 1);
        BodyHandle hook = rig.Body(new(0, -depth, 0), 5), beam = rig.Fixed(default);
        rig[hook].Velocity.Linear = rig[beam].Velocity.Linear = new Vector3(0, 30, 0);
        rig.Simulation.Solver.Add(beam, hook, new TwoBodyRope(new Rope(2.02f, new SpringSettings(frequency, 1), new RopePoint(0, new(-1, 0, 0)), new RopePoint(1, default), new RopePoint(0, new(1, 0, 0)))));
        rig.Run(2);
        Close(-depth, rig.Position(hook).Y - rig.Position(beam).Y, 0.01f, "height of the hook");
    }

    [Theory]
    [InlineData(1, 8, 30f, 1f)]
    [InlineData(1, 8, 30f, 0.1f)]
    [InlineData(4, 1, 120f, 1f)]
    [InlineData(8, 1, 120f, 0.1f)]
    public void RopeWithTwoJammedEndsHoldsTheHook(int substeps, int iterations, float frequency, float endMass)
    {
        using var rig = new Rig(substeps, iterations: iterations);
        var depth = MathF.Sqrt(9 - 1);
        BodyHandle a = rig.Body(new(-1, -2, 0), endMass), hook = rig.Body(new(0, -depth, 0), 20), b = rig.Body(new(1, -2, 0), endMass), beam = rig.Fixed(default);
        var rope = new Rope(10, new SpringSettings(frequency, 1), new RopePoint(0, default), new RopePoint(3, new(-1, 0, 0)), new RopePoint(1, default), new RopePoint(3, new(1, 0, 0)), new RopePoint(2, default));
        rope.MinimumStartLength = 0.5f;
        rope.MinimumEndLength = 1;
        var handle = rig.Simulation.Solver.Add(a, hook, b, beam, new FourBodyRope(rope));
        rig.Run(10);
        //8.5 of 10 units are left between the two guides.
        Close(-MathF.Sqrt(4.25f * 4.25f - 1), rig.Position(hook).Y, 0.01f, "height of the hook");
        Assert.True(MathF.Abs(rig.Position(a).Length()) < 1.2f + 0.5f && rig.Position(b).Length() < 1.2f + 1, "an end is too far from its guide");
        Assert.True(rig[hook].Velocity.Linear.Length() < 0.02f, $"the hook moves with {rig[hook].Velocity.Linear}");
        //The guides hold the load, and the rope behind them only the ends.
        var (start, end) = rig.Tension(handle);
        Close(endMass * Gravity, start, 0.05f, "tension at the start");
        Close(endMass * Gravity, end, 0.05f, "tension at the end");
        //A weak winch holds the hook, and a strong one lifts it although both ends are jammed.
        var height = rig.Position(hook).Y;
        foreach (var force in new[] { 60, 300 })
        {
            rig.Simulation.Solver.GetDescription(handle, out FourBodyRope description);
            description.Rope.WindingSpeed = 1;
            description.Rope.MaximumWindingForce = force;
            rig.Simulation.Solver.ApplyDescription(handle, description);
            rig.Run(2);
            var expected = force == 60 ? height : -MathF.Sqrt(3.25f * 3.25f - 1);
            Close(expected, rig.Position(hook).Y, 0.03f, $"height of the hook with {force} N");
        }
    }

    [Theory]
    [InlineData(1, 8, 30f)]
    [InlineData(8, 1, 120f)]
    public void LongFixedPartDoesNotWeakenTheRope(int substeps, int iterations, float frequency)
    {
        using var rig = new Rig(substeps, iterations: iterations);
        BodyHandle load = rig.Body(new(0, -0.005f, 0), 5), beam = rig.Fixed(default);
        rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(new Rope(1000.005f, new SpringSettings(frequency, 1), new RopePoint(0, new(1000, 0, 0)), new RopePoint(0, default), new RopePoint(1, default))));
        rig.Run(5);
        Assert.InRange(rig.Position(load).Y, -0.007f, -0.004f);
    }

    [Fact]
    public void SoftRopeStretches()
    {
        using var rig = new Rig();
        BodyHandle load = rig.Body(new(0, -1, 0), 5), beam = rig.Fixed(default);
        rig.Simulation.Solver.Add(beam, load, new TwoBodyRope(new Rope(1, new SpringSettings(2, 1), new RopePoint(0, default), new RopePoint(1, default))));
        rig.Run(5);
        var angularFrequency = 2 * MathF.PI * 2;
        Close(-1 - Gravity / (angularFrequency * angularFrequency), rig.Position(load).Y, 0.002f, "height of the load");
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void WinchPullsTheHookStraight(int iterations)
    {
        //The rope gets shorter than the distance between the points on the beam.
        foreach (var substeps in new[] { 1, 2, 8 })
        {
            using var rig = new Rig(substeps, iterations: iterations);
            BodyHandle hook = rig.Body(new(0, -3, 0), 50), beam = rig.Fixed(default);
            var rope = new Rope(2 * MathF.Sqrt(10), Stiff, new RopePoint(0, new(-1, 0, 0)), new RopePoint(1, default), new RopePoint(0, new(1, 0, 0))) { WindingSpeed = 1.5f };
            rig.Simulation.Solver.Add(beam, hook, new TwoBodyRope(rope));
            var fastest = 0f;
            rig.Run(6, () => fastest = MathF.Max(fastest, rig[hook].Velocity.Linear.Length()));
            //At a constant winding speed, the hook gets faster and faster while the rope gets straight.
            Assert.True(fastest < 15, $"the hook reached {fastest} m/s with {substeps} substeps");
            Assert.True(rig.Position(hook).Length() < 0.1f, $"the hook is at {rig.Position(hook)} with {substeps} substeps");
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(8)]
    public void RingBetweenSeparatingAnchorsStaysCalm(int substeps)
    {
        using var rig = new Rig(substeps);
        BodyHandle ring = rig.Body(new(0, -1, 0), 5), left = rig.Fixed(new(-1, 0, 0)), right = rig.Fixed(new(1, 0, 0));
        rig[left].Velocity.Linear = new Vector3(-0.25f, 0, 0);
        rig[right].Velocity.Linear = new Vector3(0.25f, 0, 0);
        rig.Simulation.Solver.Add(left, ring, right, new ThreeBodyRope(new Rope(2 * MathF.Sqrt(2), Stiff, new RopePoint(0, default), new RopePoint(1, default), new RopePoint(2, default))));
        var fastest = 0f;
        rig.Run(5, () => fastest = MathF.Max(fastest, rig[ring].Velocity.Linear.Length()));
        Assert.True(fastest < 10, $"the ring reached {fastest} m/s");
        Assert.True(rig.Position(ring).Length() < 0.1f, $"the ring is at {rig.Position(ring)}");
    }

    [Theory]
    [InlineData(2f)]
    [InlineData(1.999f)]
    [InlineData(1.9f)]
    [InlineData(1f)]
    public void RopeThatIsTooShortDoesNotThrowTheRing(float length)
    {
        using var rig = new Rig();
        BodyHandle ring = rig.Body(new(0.3f, -0.05f, 0.02f), 5), beam = rig.Fixed(default);
        rig.Simulation.Solver.Add(beam, ring, new TwoBodyRope(new Rope(length, Stiff, new RopePoint(0, new(-1, 0, 0)), new RopePoint(1, new(0, 0.2f, 0.1f)), new RopePoint(0, new(1, 0, 0)))));
        var fastest = 0f;
        rig.Run(5, () => fastest = MathF.Max(fastest, rig[ring].Velocity.Linear.Length()));
        Assert.True(fastest < 25, $"the ring reached {fastest} m/s");
    }

    [Fact]
    public void SlackRopeDoesNothing()
    {
        using var rig = new Rig();
        BodyHandle a = rig.Body(new(-1, -2, 0), 1), b = rig.Body(new(1, -2, 0), 5), block = rig.Fixed(default);
        var rope = rig.Simulation.Solver.Add(a, b, block, new ThreeBodyRope(OverBlock(20)));
        rig.Run(0.5f);
        Close(-Gravity * 0.5f, rig[a].Velocity.Linear.Y, 1e-3f, "A falls freely");
        Close(-Gravity * 0.5f, rig[b].Velocity.Linear.Y, 1e-3f, "B falls freely");
        Assert.Equal((0f, 0f), rig.Tension(rope));
    }

    [Fact]
    public void MomentumIsConserved()
    {
        //Four free bodies in space with attachment points away from their centers. The rope visits one of them twice.
        using var rig = new Rig(gravity: 0);
        var all = new[] { rig.Body(new(-3, -4, 1), 1), rig.Body(default, 2), rig.Body(new(3, 1, 0), 1.5f), rig.Body(new(2, -5, -2), 3) };
        rig[all[0]].Velocity.Linear = new Vector3(-3, -2, 1);
        rig[all[3]].Velocity.Linear = new Vector3(1, -4, 2);
        rig[all[3]].Velocity.Angular = new Vector3(2, 1, -3);
        (Vector3 Linear, Vector3 Angular) Momentum()
        {
            Vector3 linear = default, angular = default;
            foreach (var handle in all)
            {
                var body = rig[handle];
                var momentum = body.Velocity.Linear / body.LocalInertia.InverseMass;
                linear += momentum;
                angular += Vector3.Cross(body.Pose.Position, momentum) + body.Velocity.Angular / body.LocalInertia.InverseInertiaTensor.XX;
            }
            return (linear, angular);
        }
        var before = Momentum();
        rig.Simulation.Solver.Add(all[0], all[1], all[2], all[3], new FourBodyRope(new Rope(16, Stiff,
            new RopePoint(0, new(0.3f, 0.5f, 0)), new RopePoint(1, new(-0.5f, 0, 0.1f)), new RopePoint(2, new(0, 0.3f, 0)), new RopePoint(1, new(0.5f, 0.2f, 0)), new RopePoint(3, new(0, 0.4f, -0.2f)))));
        rig.Run(3);
        var after = Momentum();
        Assert.True(rig[all[1]].Velocity.Linear.Length() > 0.3f && rig[all[2]].Velocity.Linear.Length() > 0.3f, "the rope should have pulled everything along");
        Assert.True((before.Linear - after.Linear).Length() < 2e-3f, $"linear {before.Linear} {after.Linear}");
        Assert.True((before.Angular - after.Angular).Length() < 0.02f * before.Angular.Length(), $"angular {before.Angular} {after.Angular}");
    }

    [Theory]
    [InlineData(1f, 0f, false)]
    [InlineData(1f, 0.5f, false)]
    [InlineData(0.01f, 0.5f, false)]
    [InlineData(0.01f, 0f, false)]
    [InlineData(1f, 0.5f, true)]
    [InlineData(0.01f, 0f, true)]
    public void HeavyLoadIsHeldWhenTheLightEndReachesTheBlock(float lightMass, float minimumLength, bool lightStart)
    {
        using var rig = new Rig();
        const float length = 6;
        BodyHandle heavy = rig.Body(new(-1, -1, 0), 100), light = rig.Body(new(1, -5, 0), lightMass), block = rig.Fixed(default);
        var rope = OverBlock(length);
        if (lightStart)
        {
            (rope.Points[0], rope.Points[1], rope.Points[2], rope.Points[3]) = (rope.Points[3], rope.Points[2], rope.Points[1], rope.Points[0]);
            rope.MinimumStartLength = minimumLength;
        }
        else
            rope.MinimumEndLength = minimumLength;
        var handle = rig.Simulation.Solver.Add(heavy, light, block, new ThreeBodyRope(rope));
        var lowest = 0f;
        rig.Run(20, () =>
        {
            lowest = MathF.Max(lowest, (rig.Position(heavy) - new Vector3(-1, 0, 0)).Length());
            Assert.True(rig.Position(light).Length() < 100, "the light end was thrown away");
        });
        Assert.True(lowest < length - minimumLength + 0.05f, $"the load fell to {lowest}");
        Close(-(length - minimumLength), rig.Position(heavy).Y, 0.01f, "height of the load");
        var tension = rig.Tension(handle);
        Close(100 * Gravity, lightStart ? tension.End : tension.Start, 0.05f, "force on the load");
        var lightDistance = (rig.Position(light) - new Vector3(1, 0, 0)).Length();
        Assert.True(lightDistance <= minimumLength + 0.05f, $"the light end hangs at {lightDistance}");
    }

    [Fact]
    public void AllPointsInOnePlaceAreHarmless()
    {
        using var rig = new Rig();
        BodyHandle a = rig.Body(default, 1), b = rig.Body(default, 1), block = rig.Fixed(default);
        rig.Simulation.Solver.Add(a, b, block, new ThreeBodyRope(new Rope(0, Stiff, new RopePoint(0, default), new RopePoint(2, default), new RopePoint(1, default))));
        rig.Run(2);
        Assert.True(rig.Position(a).Length() < 0.02f && rig.Position(b).Length() < 0.02f, $"{rig.Position(a)} {rig.Position(b)}");
    }

    [Fact]
    public void RopeWithMovingBendsAroundACylinder()
    {
        //A rope over a thick cylinder. The points where it touches the cylinder and the length of the arc change while a load swings, but no energy may appear.
        using var rig = new Rig();
        const float radius = 1, length = 12;
        BodyHandle a = rig.Body(new(-4, -3, 0), 1), b = rig.Body(new(1, -4, 0), 1.3f), block = rig.Fixed(default);

        //Angle of the point where a tangent from the given point touches the circle, measured from the top.
        static float TangentAngle(Vector3 point, float side)
        {
            var angle = MathF.Atan2(side * point.X, point.Y);
            if (angle < 0)
                angle += MathF.Tau;
            return angle - MathF.Acos(radius / MathF.Sqrt(point.X * point.X + point.Y * point.Y));
        }
        (ThreeBodyRope Description, float Path) Wrap()
        {
            float angleA = TangentAngle(rig.Position(a), -1), angleB = TangentAngle(rig.Position(b), 1);
            var touchA = new Vector3(-MathF.Sin(angleA), MathF.Cos(angleA), 0) * radius;
            var touchB = new Vector3(MathF.Sin(angleB), MathF.Cos(angleB), 0) * radius;
            var arc = (angleA + angleB) * radius;
            var path = (rig.Position(a) - touchA).Length() + (rig.Position(b) - touchB).Length() + arc;
            return (new ThreeBodyRope(new Rope(length - arc + (touchA - touchB).Length(), Stiff, new RopePoint(0, default), new RopePoint(2, touchA), new RopePoint(2, touchB), new RopePoint(1, default))), path);
        }
        var rope = rig.Simulation.Solver.Add(a, b, block, Wrap().Description);
        float start = rig.Energy(a, b), highest = start, longest = 0;
        rig.Run(1.5f, () =>
        {
            var (description, path) = Wrap();
            longest = MathF.Max(longest, path);
            highest = MathF.Max(highest, rig.Energy(a, b));
            rig.Simulation.Solver.ApplyDescription(rope, description);
        });
        Assert.True(longest > length - 0.05f, "the rope should have become taut");
        Assert.True(longest < length + 0.02f, $"the rope got stretched to {longest}");
        Assert.True(highest < start + 0.1f, $"energy rose from {start} to {highest}");
    }

    [Fact]
    public void DifferentRopesInOneBundle()
    {
        //Ropes with different numbers of points are solved together, but must not influence each other.
        Vector3 PositionOfHook(int parts, bool alone)
        {
            using var rig = new Rig();
            var result = default(BodyHandle);
            for (int i = 1; i <= 6; ++i)
            {
                if (alone && i != parts)
                    continue;
                BodyHandle hook = rig.Body(new(0, -5, 0), 10), beam = rig.Fixed(default), end = rig.Body(new(RingX(i, i), -5, 0), 3);
                rig.Simulation.Solver.Add(hook, end, beam, Tackle(i, 5, 5));
                if (i == parts)
                    result = hook;
            }
            rig.Run(0.5f);
            return rig.Position(result);
        }
        for (int parts = 1; parts <= 6; ++parts)
            Assert.Equal(PositionOfHook(parts, true), PositionOfHook(parts, false));
    }

    [Fact]
    public void DemoRuns()
    {
        var demo = new PulleyDemo();
        demo.Initialize(null, new Camera(1, 1, 0.1f, 100));
        var bodies = demo.Simulation.Bodies;
        var start = new float[9];
        for (int i = 0; i < start.Length; ++i)
            start[i] = bodies[new BodyHandle(i)].Pose.Position.Y;
        //Body 0 is the beam, followed by a crate and an end for every rope.
        float[] parts = { 1, 2, 4 };
        for (int frame = 0; frame < 1200; ++frame)
        {
            demo.Update(null, null, null, Dt);
            for (int i = 0; i < parts.Length; ++i)
            {
                float Moved(int index) => bodies[new BodyHandle(index)].Pose.Position.Y - start[index];
                Assert.True(Moved(2 + 2 * i) > -4.1f && Moved(2 + 2 * i) < 0.1f, "the ropes should be pulled by 4 units");
                Assert.True(MathF.Abs(Moved(1 + 2 * i) + Moved(2 + 2 * i) / parts[i]) < 0.03f, $"frame {frame}, {parts[i]} parts: pulled by {-Moved(2 + 2 * i)}, lifted by {Moved(1 + 2 * i)}");
            }
            Assert.True(MathF.Abs(bodies[new BodyHandle(7)].Pose.Position.Y - start[7]) < 0.1f, "the counterweight should balance the crate");
        }
        demo.Dispose();
    }
}
