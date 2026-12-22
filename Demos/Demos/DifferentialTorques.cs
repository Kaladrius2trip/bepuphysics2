using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;

namespace Demos.Demos;

/// <summary>
/// Torques that a <see cref="Differential"/> or a <see cref="DifferentialMotor"/> applied during the last substep.
/// </summary>
public struct DifferentialTorques
{
    /// <summary>
    /// Torque delivered to output A.
    /// </summary>
    public float OutputA;
    /// <summary>
    /// Torque delivered to output B.
    /// </summary>
    public float OutputB;
    /// <summary>
    /// Load on the input shaft: the torque its engine has to overcome. For a <see cref="DifferentialMotor"/>, the torque of the motor.
    /// </summary>
    public float InputLoad;

    struct ImpulseCollector : IForEach<float>
    {
        public float Gear;
        public float Lock;
        int index;
        public void LoopBody(float impulse)
        {
            if (index++ == 0)
                Gear = impulse;
            else
                Lock = impulse;
        }
    }

    public static DifferentialTorques Read(Simulation simulation, ConstraintHandle differential, float substepDuration)
    {
        simulation.Solver.GetDescription(differential, out Differential description);
        var collector = new ImpulseCollector();
        simulation.Solver.EnumerateAccumulatedImpulses(differential, ref collector);
        var ring = collector.Gear / substepDuration;
        var locking = collector.Lock / substepDuration;
        return new DifferentialTorques
        {
            OutputA = ring * description.TorqueShareA + locking,
            OutputB = ring * (1 - description.TorqueShareA) - locking,
            InputLoad = ring / description.InputRatio
        };
    }

    public static DifferentialTorques ReadMotor(Simulation simulation, ConstraintHandle differential, float substepDuration)
    {
        simulation.Solver.GetDescription(differential, out DifferentialMotor description);
        var collector = new ImpulseCollector();
        simulation.Solver.EnumerateAccumulatedImpulses(differential, ref collector);
        var motor = collector.Gear / substepDuration;
        var locking = collector.Lock / substepDuration;
        return new DifferentialTorques
        {
            OutputA = motor * description.TorqueShareA + locking,
            OutputB = motor * (1 - description.TorqueShareA) - locking,
            InputLoad = motor
        };
    }
}
