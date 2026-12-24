using System;
using BepuPhysics;
using BepuPhysics.Collidables;
using DemoUtilities;
using Demos.Demos.Cars;
using OpenTK.Input;

namespace Demos.Demos;

/// <summary>
/// The course of <see cref="RcCarDemo"/> with a car that simulates only the chassis, the wheels, their springs and the differentials. The steering linkage, the arms, the shocks and the shafts are animated.
/// </summary>
public class KinematicRcCarDemo : RcCarDemo
{
    protected override bool MechanismIsAnimated => true;
    protected override SolveDescription SolveDescription => KinematicRcCar.SolveDescription;
    protected override RcCarBase CreateCar(CollidableProperty<CarBodyProperties> properties, in RigidPose pose) => new KinematicRcCar(Simulation, BufferPool, properties, pose);

    static readonly float[] stiffnesses = { 0.05f, 0.07f, 0.1f, 0.15f, 0.2f, 0.3f, 0.5f, 0.7f, 1 }, dampings = { 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.7f, 1, 1.5f };

    static float Step(float[] values, float current, int direction)
    {
        var index = Array.IndexOf(values, current) + direction;
        return values[Math.Clamp(index, 0, values.Length - 1)];
    }

    protected override void HandleInput(Input input)
    {
        int stiffness = (input.WasPushed(Key.Number6) ? 1 : 0) - (input.WasPushed(Key.Number5) ? 1 : 0), damping = (input.WasPushed(Key.Number8) ? 1 : 0) - (input.WasPushed(Key.Number7) ? 1 : 0);
        if (stiffness == 0 && damping == 0)
            return;
        var car = (KinematicRcCar)Car;
        car.SetSuspension(Step(stiffnesses, car.SuspensionStiffness, stiffness), Step(dampings, car.SuspensionDamping, damping));
    }

    protected override string Status
    {
        get
        {
            var car = (KinematicRcCar)Car;
            string GetTravel(int corner)
            {
                var travel = car.GetTravel(corner);
                return $"{travel * 100:0}{(travel < -KinematicRcCar.Droop || travel > KinematicRcCar.Bump ? " (stop)" : "")}";
            }
            return $"5, 6: springs softer, stiffer (now {car.SuspensionStiffness:0.##} of the full car), 7, 8: less, more damping (now {car.SuspensionDamping:0.##}). " +
                $"Travel of the wheels in mm: {GetTravel(0)}, {GetTravel(1)}, {GetTravel(2)}, {GetTravel(3)}.";
        }
    }
}
