using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities;
using DemoContentLoader;
using DemoRenderer;
using DemoRenderer.UI;
using DemoUtilities;
using System.Numerics;

namespace Demos.Demos;

/// <summary>
/// Physically-simulated differentials built from <see cref="PlanetaryGearConstraint"/> and <see cref="GearConstraint"/>.
/// Three driven axles run side by side - OPEN, LIMITED-SLIP, and LOCKED - all fed the same input speed through their
/// carriers. Hold B to apply a finite external brake (a viscous resisting torque, not a hard velocity clamp) to each
/// axle's right wheel, as if it met grippy ground. The open diff lets the braked wheel stall while the other spins up
/// to ~2x input (torque stolen by the free side); the locked axle keeps both wheels together; the limited-slip axle
/// sits between, coupling the wheels up to a torque limit and slipping past it. Gravity is off so the shafts spin in place.
/// </summary>
public class DifferentialDemo : Demo
{
    BodyHandle openCarrier, openLeft, openRight;
    BodyHandle lsdCarrier, lsdLeft, lsdRight;
    BodyHandle lockedCarrier, lockedLeft, lockedRight;

    const float DriveSpeed = 4f;
    const float BrakeDrag = 5f;
    const float LimitedSlipClamp = 2.7f;
    static readonly Vector3 AxisX = new(1, 0, 0);

    BodyHandle AddSpinner(Vector3 position, TypedIndex shape, BodyInertia inertia, float spinX)
    {
        var handle = Simulation.Bodies.Add(BodyDescription.CreateDynamic(position, inertia, shape, -1f));
        Simulation.Bodies[handle].Velocity.Angular = new Vector3(spinX, 0, 0);
        return handle;
    }

    void AddAxle(float z, TypedIndex wheel, BodyInertia wheelInertia, TypedIndex carrierShape, BodyInertia carrierInertia,
        out BodyHandle carrier, out BodyHandle left, out BodyHandle right)
    {
        carrier = AddSpinner(new Vector3(0, 4, z), carrierShape, carrierInertia, DriveSpeed);
        left = AddSpinner(new Vector3(-3, 4, z), wheel, wheelInertia, 0);
        right = AddSpinner(new Vector3(3, 4, z), wheel, wheelInertia, 0);
        Simulation.Solver.Add(left, right, carrier, new PlanetaryGearConstraint
        {
            LocalAxisA = AxisX, LocalAxisB = AxisX, LocalAxisC = AxisX, TeethA = 1, TeethB = 1, SpringSettings = new SpringSettings(60, 1)
        });
    }

    public override void Initialize(ContentArchive content, Camera camera)
    {
        camera.Position = new Vector3(0, 8, 22);
        camera.Yaw = 0;
        camera.Pitch = -0.25f;
        Simulation = Simulation.Create(BufferPool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new DemoPoseIntegratorCallbacks(new Vector3(0, 0, 0)), new SolveDescription(8, 4));

        var wheelShape = new Box(0.4f, 2f, 2f);
        var wheelInertia = wheelShape.ComputeInertia(1f);
        var wheel = Simulation.Shapes.Add(wheelShape);
        var carrierShape = new Box(0.6f, 1f, 1f);
        var carrierInertia = carrierShape.ComputeInertia(1f);
        var carrier = Simulation.Shapes.Add(carrierShape);

        AddAxle(-6, wheel, wheelInertia, carrier, carrierInertia, out openCarrier, out openLeft, out openRight);

        AddAxle(0, wheel, wheelInertia, carrier, carrierInertia, out lsdCarrier, out lsdLeft, out lsdRight);
        Simulation.Solver.Add(lsdLeft, lsdRight, new AngularAxisGearMotor
        {
            LocalAxisA = AxisX, VelocityScale = 1f, Settings = new MotorSettings(LimitedSlipClamp, 0f)
        });

        AddAxle(6, wheel, wheelInertia, carrier, carrierInertia, out lockedCarrier, out lockedLeft, out lockedRight);
        Simulation.Solver.Add(lockedLeft, lockedRight, new GearConstraint
        {
            LocalAxisA = AxisX, LocalAxisB = AxisX, Ratio = 1f, SpringSettings = new SpringSettings(60, 1)
        });
    }

    void Drive(BodyHandle h) => Simulation.Bodies[h].Velocity.Angular = new Vector3(DriveSpeed, 0, 0);
    void Brake(BodyHandle h, float dt)
    {
        var w = Simulation.Bodies[h].Velocity.Angular.X;
        Simulation.Bodies[h].ApplyAngularImpulse(new Vector3(-BrakeDrag * w * dt, 0, 0));
    }
    float Spin(BodyHandle h) => Simulation.Bodies[h].Velocity.Angular.X;

    public override void Update(Window window, Camera camera, Input input, float dt)
    {
        Drive(openCarrier);
        Drive(lsdCarrier);
        Drive(lockedCarrier);
        if (input != null && input.IsDown(OpenTK.Input.Key.B))
        {
            Brake(openRight, TimestepDuration);
            Brake(lsdRight, TimestepDuration);
            Brake(lockedRight, TimestepDuration);
        }
        base.Update(window, camera, input, dt);
    }

    public override void Render(Renderer renderer, Camera camera, Input input, TextBuilder text, Font font)
    {
        var y = renderer.Surface.Resolution.Y - 106;
        void Line(string s)
        {
            renderer.TextBatcher.Write(text.Clear().Append(s), new Vector2(20, y), 16, new Vector3(1, 1, 1), font);
            y += 22;
        }
        Line("Differential demo: hold B to brake (finite resisting torque) each axle's right wheel.");
        Line($"OPEN          left {Spin(openLeft):0.0}  right {Spin(openRight):0.0}  carrier {Spin(openCarrier):0.0}");
        Line($"LIMITED-SLIP  left {Spin(lsdLeft):0.0}  right {Spin(lsdRight):0.0}  carrier {Spin(lsdCarrier):0.0}");
        Line($"LOCKED        left {Spin(lockedLeft):0.0}  right {Spin(lockedRight):0.0}  carrier {Spin(lockedCarrier):0.0}");
        base.Render(renderer, camera, input, text, font);
    }
}
