using System;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities.Memory;
using DemoRenderer;

namespace Demos.Demos.Cars;

/// <summary>
/// Draws a <see cref="Tractor"/>: painted frame, rims, soft tires and the gears of the differential.
/// </summary>
public sealed class TractorModel
{
    readonly TireDescription[] tireDescriptions = new TireDescription[4];
    readonly SoftTireModel[] tireModels = new SoftTireModel[2];
    readonly PaintedMesh[] rims = new PaintedMesh[2];
    readonly DifferentialGears gears;

    static readonly Vector3 green = new(0.03f, 0.25f, 0.05f), dark = new(0.05f), yellow = new(0.85f, 0.6f, 0.02f), metal = new(0.35f, 0.36f, 0.38f);
    //In the order of the boxes in Tractor.CreateFrame.
    static readonly Vector3[] frameColors = { dark, dark, green, dark, dark, dark, dark, yellow, yellow, metal, dark };
    //The rails, the front axle and the beam under the seat stay when the body is hidden.
    static readonly bool[] isBody = { false, false, true, false, false, false, true, true, true, true, true };

    /// <summary>
    /// Whether to draw the body. Without it, the mechanism is easier to see.
    /// </summary>
    public bool ShowBody = true;

    public TractorModel(in Tractor tractor, BufferPool pool)
    {
        gears = new DifferentialGears(pool);
        for (int i = 0; i < 4; ++i)
            tireDescriptions[i] = tractor.CreateTireDescription(i);
        for (int i = 0; i < 2; ++i)
        {
            var description = tireDescriptions[i * 2];
            tireModels[i] = new SoftTireModel(description, new SoftTireModel.Tread(i == 0 ? 20 : 24, description.Radius * 0.05f, 0.8f));
            rims[i] = RcCarModel.BuildRim(description.RimRadius, description.Width * 0.5f, 8, yellow).Build(pool, 5);
        }
    }

    /// <param name="soft">Whether the wheels are registered in <paramref name="tires"/>.</param>
    /// <param name="getPose">Gets the poses at which the bodies are drawn.</param>
    /// <param name="stepWeight">Weight of the interpolation between the last two timesteps that led to the poses.</param>
    public void Draw(Simulation simulation, Renderer renderer, in Tractor tractor, Tires tires, bool soft, Func<BodyHandle, RigidPose> getPose, float stepWeight)
    {
        var shapes = simulation.Shapes;
        var pose = getPose(tractor.Body);
        ref var children = ref shapes.GetShape<Compound>(simulation.Bodies[tractor.Body].Collidable.Shape.Index).Children;
        for (int i = 0; i < children.Length; ++i)
        {
            if (isBody[i] && !ShowBody)
                continue;
            RigidPose.MultiplyWithoutOverlap(new RigidPose(children[i].LocalPosition, children[i].LocalOrientation), pose, out var childPose);
            renderer.Shapes.AddShape(shapes, children[i].ShapeIndex, childPose, frameColors[i]);
        }
        for (int i = 0; i < 4; ++i)
        {
            var wheel = tractor.GetWheel(i);
            var wheelPose = getPose(wheel);
            rims[i / 2].Draw(renderer, shapes, wheelPose);
            if (soft)
                tireModels[i / 2].Draw(renderer, shapes, wheelPose, tires, wheel, stepWeight);
            else
                tireModels[i / 2].Draw(renderer, shapes, wheelPose, tireDescriptions[i]);
        }
        tractor.DrawGears(simulation, renderer, gears, getPose);
    }
}
