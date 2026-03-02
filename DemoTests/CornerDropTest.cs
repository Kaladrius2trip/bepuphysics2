using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;
using Xunit.Abstractions;

namespace DemoTests;

/// <summary>
/// Reference test: replicates the BEPU++ CornerDrop scenario in BepuPhysics2 C#.
/// Box A sits upside-down on a static floor. Box B is tilted and dropped from height
/// to hit Box A. We check whether Box A settles or rolls perpetually.
/// </summary>
public class CornerDropTest
{
    private readonly ITestOutputHelper _output;

    public CornerDropTest(ITestOutputHelper output)
    {
        _output = output;
    }

    [Fact]
    public void CornerDrop_BoxASettlesAfterCollision()
    {
        var bufferPool = new BufferPool();

        // Match our C++ solver settings exactly:
        //   springFrequency = 30 Hz, dampingRatio = 2.0
        //   maximumRecoveryVelocity = 2.0
        //   frictionCoefficient = 0.5
        //   velocityIterations = 8, substepCount = 4
        //   linearDamping = 0.03, angularDamping = 0.03
        var narrowPhase = new DemoNarrowPhaseCallbacks(
            new SpringSettings(30, 2),
            maximumRecoveryVelocity: 2f,
            frictionCoefficient: 0.5f);
        var poseIntegrator = new DemoPoseIntegratorCallbacks(
            new Vector3(0, -9.81f, 0),
            linearDamping: 0.03f,
            angularDamping: 0.03f);
        var solveDescription = new SolveDescription(8, 4);

        var simulation = Simulation.Create(bufferPool, narrowPhase, poseIntegrator, solveDescription);

        // Static floor: center at (0, -0.5, 0), full size (50, 1, 50)
        // Top surface at y = 0
        var floorShape = new Box(50, 1, 50);
        simulation.Statics.Add(new StaticDescription(
            new Vector3(0, -0.5f, 0),
            Quaternion.Identity,
            simulation.Shapes.Add(floorShape)));

        // Box shape: 1×1×1 (full extents), half = 0.5
        var boxShape = new Box(1, 1, 1);
        var boxShapeIndex = simulation.Shapes.Add(boxShape);
        var boxInertia = boxShape.ComputeInertia(1f);

        // Box A (bottom): upside-down on floor at y=0.5
        // Orientation: 180° around Z → quaternion (0, 0, 1, 0)
        var boxAHandle = simulation.Bodies.Add(BodyDescription.CreateDynamic(
            new RigidPose(new Vector3(0, 0.5f, 0), new Quaternion(0, 0, 1, 0)),
            boxInertia,
            new CollidableDescription(boxShapeIndex),
            new BodyActivityDescription(-1f))); // -1 = never sleep

        // Box B (upper): tilted on corner, dropped from y=6, offset to hit box A
        // Orientation: ~35° Z + 35° X → quaternion (0.2868, -0.0904, 0.2868, 0.9096)
        var boxBHandle = simulation.Bodies.Add(BodyDescription.CreateDynamic(
            new RigidPose(new Vector3(0.6f, 6.0f, 0.3f), new Quaternion(0.2868f, -0.0904f, 0.2868f, 0.9096f)),
            boxInertia,
            new CollidableDescription(boxShapeIndex),
            new BodyActivityDescription(-1f))); // -1 = never sleep

        const float dt = 1.0f / 60.0f;
        const int totalFrames = 600; // 10 seconds

        _output.WriteLine("=== BepuPhysics2 C# CornerDrop Reference Test ===");
        _output.WriteLine($"  BoxA: upside-down at (0, 0.5, 0), orient=(0,0,1,0)");
        _output.WriteLine($"  BoxB: corner-tilted at (0.6, 6.0, 0.3), orient=(0.2868,-0.0904,0.2868,0.9096)");
        _output.WriteLine($"  Settings: spring(30Hz, dr=2), maxRecovery=2, friction=0.5, iter=8, substeps=4");
        _output.WriteLine($"  Damping: linear=0.03, angular=0.03");
        _output.WriteLine($"  dt={dt}, frames={totalFrames}");
        _output.WriteLine("");

        bool collisionStarted = false;
        int collisionFrame = -1;

        for (int i = 0; i < totalFrames; i++)
        {
            simulation.Timestep(dt);

            var bodyA = simulation.Bodies[boxAHandle];
            var bodyB = simulation.Bodies[boxBHandle];

            var posA = bodyA.Pose.Position;
            var orientA = bodyA.Pose.Orientation;
            var linVelA = bodyA.Velocity.Linear;
            var angVelA = bodyA.Velocity.Angular;
            float lvMagA = linVelA.Length();
            float avMagA = angVelA.Length();

            var posB = bodyB.Pose.Position;
            var linVelB = bodyB.Velocity.Linear;
            var angVelB = bodyB.Velocity.Angular;
            float lvMagB = linVelB.Length();
            float avMagB = angVelB.Length();

            // Detect collision start
            if (!collisionStarted && (avMagA > 0.01f || lvMagA > 0.01f))
            {
                collisionStarted = true;
                collisionFrame = i;
                _output.WriteLine($"--- COLLISION DETECTED at frame {i} ---");
            }

            // Log key phases
            bool shouldLog = false;
            if (i < 3) shouldLog = true;
            if (collisionFrame >= 0 && i >= collisionFrame - 1 && i <= collisionFrame + 30) shouldLog = true;
            if (collisionFrame >= 0 && i > collisionFrame + 30 && (i - collisionFrame) % 60 == 0) shouldLog = true;
            if (i == totalFrames - 1) shouldLog = true;

            if (shouldLog)
            {
                _output.WriteLine($"  f{i,3} A: pos=({posA.X:+0.0000;-0.0000},{posA.Y:+0.0000;-0.0000},{posA.Z:+0.0000;-0.0000})" +
                    $" orient=({orientA.X:+0.0000;-0.0000},{orientA.Y:+0.0000;-0.0000},{orientA.Z:+0.0000;-0.0000},{orientA.W:+0.0000;-0.0000})" +
                    $" linVel|{lvMagA:0.0000} angVel|{avMagA:0.0000}");
                _output.WriteLine($"  f{i,3} B: pos=({posB.X:+0.0000;-0.0000},{posB.Y:+0.0000;-0.0000},{posB.Z:+0.0000;-0.0000})" +
                    $" linVel|{lvMagB:0.0000} angVel|{avMagB:0.0000}");
            }
        }

        // Final state
        var finalA = simulation.Bodies[boxAHandle];
        var finalPosA = finalA.Pose.Position;
        var finalLinVelA = finalA.Velocity.Linear;
        var finalAngVelA = finalA.Velocity.Angular;
        float finalLvA = finalLinVelA.Length();
        float finalAvA = finalAngVelA.Length();

        _output.WriteLine("");
        _output.WriteLine($"=== FINAL STATE (frame {totalFrames - 1}) ===");
        _output.WriteLine($"  A: pos=({finalPosA.X:F4},{finalPosA.Y:F4},{finalPosA.Z:F4}) linVel={finalLvA:F4} angVel={finalAvA:F4}");

        // Assertions matching our C++ test
        Assert.True(finalPosA.Y > 0.3f, $"Box A fell through floor: y={finalPosA.Y}");
        Assert.True(finalAvA < 0.5f, $"Box A still rolling after 10s: angVel={finalAvA}");
        Assert.True(finalLvA < 0.5f, $"Box A still moving after 10s: linVel={finalLvA}");

        simulation.Dispose();
        bufferPool.Clear();
    }

    [Fact]
    public void CornerDrop_Relaxed_BoxADoesNotFallThrough()
    {
        // Relaxed version: just checks that box A doesn't fall through floor
        // even if it's still moving. This separates "physics works at all" from
        // "physics settles correctly".
        var bufferPool = new BufferPool();
        var narrowPhase = new DemoNarrowPhaseCallbacks(
            new SpringSettings(30, 2),
            maximumRecoveryVelocity: 2f,
            frictionCoefficient: 0.5f);
        var poseIntegrator = new DemoPoseIntegratorCallbacks(
            new Vector3(0, -9.81f, 0), 0.03f, 0.03f);
        var simulation = Simulation.Create(bufferPool, narrowPhase, poseIntegrator, new SolveDescription(8, 4));

        var floorShape = new Box(50, 1, 50);
        simulation.Statics.Add(new StaticDescription(
            new Vector3(0, -0.5f, 0), Quaternion.Identity,
            simulation.Shapes.Add(floorShape)));

        var boxShape = new Box(1, 1, 1);
        var boxShapeIndex = simulation.Shapes.Add(boxShape);
        var boxInertia = boxShape.ComputeInertia(1f);

        var boxAHandle = simulation.Bodies.Add(BodyDescription.CreateDynamic(
            new RigidPose(new Vector3(0, 0.5f, 0), new Quaternion(0, 0, 1, 0)),
            boxInertia, new CollidableDescription(boxShapeIndex),
            new BodyActivityDescription(-1f)));

        var boxBHandle = simulation.Bodies.Add(BodyDescription.CreateDynamic(
            new RigidPose(new Vector3(0.6f, 6.0f, 0.3f), new Quaternion(0.2868f, -0.0904f, 0.2868f, 0.9096f)),
            boxInertia, new CollidableDescription(boxShapeIndex),
            new BodyActivityDescription(-1f)));

        const float dt = 1.0f / 60.0f;
        float minYA = 0.5f;

        for (int i = 0; i < 600; i++)
        {
            simulation.Timestep(dt);
            var posA = simulation.Bodies[boxAHandle].Pose.Position;
            minYA = MathF.Min(minYA, posA.Y);
        }

        var finalPosA = simulation.Bodies[boxAHandle].Pose.Position;
        _output.WriteLine($"Box A: final y={finalPosA.Y:F4}, min y={minYA:F4}");

        Assert.True(finalPosA.Y > -1.0f, $"Box A fell through floor: y={finalPosA.Y}");
        Assert.True(minYA > -1.0f, $"Box A went below floor at some point: minY={minYA}");

        simulation.Dispose();
        bufferPool.Clear();
    }
}
