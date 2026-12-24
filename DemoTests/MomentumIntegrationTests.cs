using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using Demos;
using Xunit;

namespace DemoTests;

public class MomentumIntegrationTests
{
    const float Dt = 1 / 60f;

    static BodyInertia Inertia(float x, float y, float z) => new() { InverseMass = 1, InverseInertiaTensor = new Symmetric3x3 { XX = 1 / x, YY = 1 / y, ZZ = 1 / z } };

    struct MomentumCallbacks(AngularIntegrationMode mode) : IPoseIntegratorCallbacks
    {
        public readonly AngularIntegrationMode AngularIntegrationMode => mode;
        public readonly bool AllowSubstepsForUnconstrainedBodies => true;
        public readonly bool IntegrateVelocityForKinematics => false;
        public void Initialize(Simulation simulation) { }
        public void PrepareForIntegration(float dt) { }
        public void IntegrateVelocity(Vector<int> bodyIndices, Vector3Wide position, QuaternionWide orientation, BodyInertiaWide localInertia, Vector<int> integrationMask, int workerIndex, Vector<float> dt, ref BodyVelocityWide velocity) { }
    }

    /// <summary>
    /// The constraints in this test never apply impulses, so the motion of a body must not depend on which other bodies share a bundle with it.
    /// </summary>
    [Theory]
    [InlineData(AngularIntegrationMode.ConserveMomentum)]
    [InlineData(AngularIntegrationMode.ConserveMomentumWithGyroscopicTorque)]
    public static void MomentumIsIntegratedOnce(AngularIntegrationMode mode)
    {
        Vector3 Run(bool addNeighbor)
        {
            var pool = new BufferPool();
            var simulation = Simulation.Create(pool, new DemoNarrowPhaseCallbacks(new SpringSettings(30, 1)), new MomentumCallbacks(mode), new SolveDescription(1, 1));
            BodyHandle Add(float x) => simulation.Bodies.Add(BodyDescription.CreateDynamic(new Vector3(x, 0, 0), new BodyVelocity(default, new Vector3(1, 10, 1)), Inertia(1, 2, 3), default, -1));
            var limit = new DistanceLimit(default, default, 0, 1000, new SpringSettings(30, 1));
            var body = Add(0);
            var other = Add(5);
            simulation.Solver.Add(body, Add(1), limit);
            simulation.Solver.Add(other, Add(2), limit);
            //These two end up in the second batch, in the same bundle. The first body of the second constraint has not been integrated yet, but the first one of the first constraint has.
            simulation.Solver.Add(body, Add(3), limit);
            if (addNeighbor)
                simulation.Solver.Add(Add(4), other, limit);
            Assert.Equal(2, simulation.Solver.ActiveSet.Batches.Count);
            simulation.Timestep(Dt);
            var velocity = simulation.Bodies[body].Velocity.Angular;
            simulation.Dispose();
            pool.Clear();
            return velocity;
        }
        //The body at (3, 0, 0) already is new in the second batch, but it is the second one of its constraint, so it does not affect the first.
        Assert.Equal(Run(false), Run(true));
    }
}
