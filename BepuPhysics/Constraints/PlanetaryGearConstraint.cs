using BepuUtilities;
using BepuUtilities.Memory;
using System;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using static BepuUtilities.GatherScatter;

namespace BepuPhysics.Constraints
{
    /// <summary>
    /// Couples the spin rates of three bodies about their own body-local axes with a single epicyclic (planetary) relation:
    /// TeethA * dot(wA, axisA) + TeethB * dot(wB, axisB) = (TeethA + TeethB) * dot(wC, axisC).
    /// <para>This one constraint expresses a planetary gear set, a torque splitter, and an open differential.
    /// For an open differential, A and B are the two output shafts and C is the input carrier; set TeethA == TeethB
    /// so the relation reduces to wA + wB = 2 * wC (the average of the outputs tracks the input), and the single shared
    /// impulse delivers equal-and-opposite torque to both outputs - including the realistic failure where an unloaded
    /// output simply spins and starves the other of torque.</para>
    /// </summary>
    public struct PlanetaryGearConstraint : IThreeBodyConstraintDescription<PlanetaryGearConstraint>
    {
        /// <summary>
        /// Spin axis on body A (first coupled shaft / planetary sun), in body A's local space. Must be unit length.
        /// </summary>
        public Vector3 LocalAxisA;
        /// <summary>
        /// Spin axis on body B (second coupled shaft / planetary ring), in body B's local space. Must be unit length.
        /// </summary>
        public Vector3 LocalAxisB;
        /// <summary>
        /// Spin axis on body C (combined shaft / planetary carrier), in body C's local space. Must be unit length.
        /// </summary>
        public Vector3 LocalAxisC;
        /// <summary>
        /// Relative tooth count (weight) of body A. For an open differential, set equal to <see cref="TeethB"/>.
        /// </summary>
        public float TeethA;
        /// <summary>
        /// Relative tooth count (weight) of body B. For an open differential, set equal to <see cref="TeethA"/>.
        /// </summary>
        public float TeethB;
        /// <summary>
        /// Current angular error of the gears in radians: the weighted error of the shafts divided by the sum of the tooth counts. 0 for a new constraint.
        /// To change other properties without disturbing the gears, get the current description, modify it and apply it.
        /// </summary>
        public float PhaseError;
        /// <summary>
        /// Where the shafts were when their motion was last measured. The default value for a new constraint.
        /// Like <see cref="PhaseError"/>, it has to be kept when an existing constraint is changed.
        /// </summary>
        public PlanetaryGearShaftHistory ShaftHistory;
        /// <summary>
        /// Spring frequency and damping. Use a high frequency (e.g. 60+) for a stiff coupling.
        /// </summary>
        public SpringSettings SpringSettings;

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                return PlanetaryGearConstraintTypeProcessor.BatchTypeId;
            }
        }

        public static Type TypeProcessorType => typeof(PlanetaryGearConstraintTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new PlanetaryGearConstraintTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            ConstraintChecker.AssertUnitLength(LocalAxisA, nameof(PlanetaryGearConstraint), nameof(LocalAxisA));
            ConstraintChecker.AssertUnitLength(LocalAxisB, nameof(PlanetaryGearConstraint), nameof(LocalAxisB));
            ConstraintChecker.AssertUnitLength(LocalAxisC, nameof(PlanetaryGearConstraint), nameof(LocalAxisC));
            ConstraintChecker.AssertValid(SpringSettings, nameof(PlanetaryGearConstraint));
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var target = ref GetOffsetInstance(ref Buffer<PlanetaryGearConstraintPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.WriteFirst(LocalAxisA, ref target.LocalAxisA);
            Vector3Wide.WriteFirst(LocalAxisB, ref target.LocalAxisB);
            Vector3Wide.WriteFirst(LocalAxisC, ref target.LocalAxisC);
            GetFirst(ref target.TeethA) = TeethA;
            GetFirst(ref target.TeethB) = TeethB;
            GetFirst(ref target.PhaseError) = PhaseError;
            GetFirst(ref target.PreviousDt) = ShaftHistory.SubstepDuration;
            GetFirst(ref target.ExpectedTurnA) = ShaftHistory.ExpectedTurnA;
            GetFirst(ref target.ExpectedTurnB) = ShaftHistory.ExpectedTurnB;
            GetFirst(ref target.ExpectedTurnC) = ShaftHistory.ExpectedTurnC;
            QuaternionWide.WriteFirst(ShaftHistory.OrientationA, ref target.PreviousA);
            QuaternionWide.WriteFirst(ShaftHistory.OrientationB, ref target.PreviousB);
            QuaternionWide.WriteFirst(ShaftHistory.OrientationC, ref target.PreviousC);
            SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out PlanetaryGearConstraint description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var source = ref GetOffsetInstance(ref Buffer<PlanetaryGearConstraintPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.ReadFirst(source.LocalAxisA, out description.LocalAxisA);
            Vector3Wide.ReadFirst(source.LocalAxisB, out description.LocalAxisB);
            Vector3Wide.ReadFirst(source.LocalAxisC, out description.LocalAxisC);
            description.TeethA = GetFirst(ref source.TeethA);
            description.TeethB = GetFirst(ref source.TeethB);
            description.PhaseError = GetFirst(ref source.PhaseError);
            description.ShaftHistory.SubstepDuration = GetFirst(ref source.PreviousDt);
            description.ShaftHistory.ExpectedTurnA = GetFirst(ref source.ExpectedTurnA);
            description.ShaftHistory.ExpectedTurnB = GetFirst(ref source.ExpectedTurnB);
            description.ShaftHistory.ExpectedTurnC = GetFirst(ref source.ExpectedTurnC);
            QuaternionWide.ReadFirst(source.PreviousA, out description.ShaftHistory.OrientationA);
            QuaternionWide.ReadFirst(source.PreviousB, out description.ShaftHistory.OrientationB);
            QuaternionWide.ReadFirst(source.PreviousC, out description.ShaftHistory.OrientationC);
            SpringSettingsWide.ReadFirst(source.SpringSettings, out description.SpringSettings);
        }
    }

    /// <summary>
    /// Last measured state of the three shafts of a <see cref="PlanetaryGearConstraint"/>. All zeroes if nothing has been measured yet.
    /// </summary>
    public struct PlanetaryGearShaftHistory
    {
        public Quaternion OrientationA;
        public Quaternion OrientationB;
        public Quaternion OrientationC;
        public float SubstepDuration;
        //Turns that the shafts were expected to make in the substep after the last solve, in radians.
        public float ExpectedTurnA;
        public float ExpectedTurnB;
        public float ExpectedTurnC;
    }

    public struct PlanetaryGearConstraintPrestepData
    {
        public Vector3Wide LocalAxisA;
        public Vector3Wide LocalAxisB;
        public Vector3Wide LocalAxisC;
        public Vector<float> TeethA;
        public Vector<float> TeethB;
        public SpringSettingsWide SpringSettings;
        //State carried between substeps.
        public Vector<float> PhaseError;
        public Vector<float> PreviousDt;
        public Vector<float> ExpectedTurnA;
        public Vector<float> ExpectedTurnB;
        public Vector<float> ExpectedTurnC;
        public QuaternionWide PreviousA;
        public QuaternionWide PreviousB;
        public QuaternionWide PreviousC;
    }

    public struct PlanetaryGearConstraintFunctions : IThreeBodyConstraintFunctions<PlanetaryGearConstraintPrestepData, Vector<float>>
    {
        //Constraint: TeethA * dot(wA, axisA) + TeethB * dot(wB, axisB) - (TeethA + TeethB) * dot(wC, axisC) = 0.
        //Angular jacobian rows: jA = TeethA * axisA, jB = TeethB * axisB, jC = -(TeethA + TeethB) * axisC.
        //A single scalar impulse therefore distributes torque between the three shafts in proportion to the tooth counts,
        //which is exactly the kinematic torque split of a planetary set / open differential.
        //The phase error is measured from the bodies' orientations, like in GearConstraint. Without it, any sustained torque would make the gears slip.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeJacobians(
            in QuaternionWide orientationA, in QuaternionWide orientationB, in QuaternionWide orientationC,
            in PlanetaryGearConstraintPrestepData prestep,
            out Vector3Wide jA, out Vector3Wide jB, out Vector3Wide jC)
        {
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisA, orientationA, out var worldAxisA);
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisB, orientationB, out var worldAxisB);
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisC, orientationC, out var worldAxisC);
            Vector3Wide.Scale(worldAxisA, prestep.TeethA, out jA);
            Vector3Wide.Scale(worldAxisB, prestep.TeethB, out jB);
            Vector3Wide.Scale(worldAxisC, -(prestep.TeethA + prestep.TeethB), out jC);
        }

        /// <summary>
        /// Converts the error of the constraint into radians, so that the limit of the phase error does not depend on the number of teeth.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> GetPhaseScale(in PlanetaryGearConstraintPrestepData prestep) =>
            Vector.Max(new Vector<float>(1e-14f), Vector.Abs(prestep.TeethA) + Vector.Abs(prestep.TeethB));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> GetExpectedTurn(in QuaternionWide orientation, in Vector3Wide localAxis, in BodyVelocityWide wsv, in Vector<float> dt)
        {
            QuaternionWide.TransformWithoutOverlap(localAxis, orientation, out var axis);
            Vector3Wide.Dot(wsv.Angular, axis, out var spin);
            return spin * dt;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> MeasureTurn(in QuaternionWide orientation, in Vector3Wide localAxis, in BodyVelocityWide wsv, in Vector<float> expectedTurn, in Vector<float> previousDt, ref QuaternionWide previousOrientation)
        {
            QuaternionWide.TransformWithoutOverlap(localAxis, orientation, out var axis);
            Vector3Wide.Dot(wsv.Angular, axis, out var spin);
            return ShaftRotation.MeasureTurn(orientation, axis, expectedTurn, spin * previousDt, ref previousOrientation);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyImpulse(
            in Symmetric3x3Wide inverseInertiaA, in Symmetric3x3Wide inverseInertiaB, in Symmetric3x3Wide inverseInertiaC,
            in Vector3Wide jA, in Vector3Wide jB, in Vector3Wide jC, in Vector<float> csi,
            ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC)
        {
            Symmetric3x3Wide.TransformWithoutOverlap(jA, inverseInertiaA, out var changeA);
            Symmetric3x3Wide.TransformWithoutOverlap(jB, inverseInertiaB, out var changeB);
            Symmetric3x3Wide.TransformWithoutOverlap(jC, inverseInertiaC, out var changeC);
            Vector3Wide.Scale(changeA, csi, out changeA);
            Vector3Wide.Scale(changeB, csi, out changeB);
            Vector3Wide.Scale(changeC, csi, out changeC);
            Vector3Wide.Add(wsvA.Angular, changeA, out wsvA.Angular);
            Vector3Wide.Add(wsvB.Angular, changeB, out wsvB.Angular);
            Vector3Wide.Add(wsvC.Angular, changeC, out wsvC.Angular);
        }

        public static void WarmStart(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            ref PlanetaryGearConstraintPrestepData prestep, ref Vector<float> accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC)
        {
            ComputeJacobians(orientationA, orientationB, orientationC, prestep, out var jA, out var jB, out var jC);
            //The warm start runs exactly once per substep with up to date poses, so this is where the shafts' actual motion is measured.
            var turnA = MeasureTurn(orientationA, prestep.LocalAxisA, wsvA, prestep.ExpectedTurnA, prestep.PreviousDt, ref prestep.PreviousA);
            var turnB = MeasureTurn(orientationB, prestep.LocalAxisB, wsvB, prestep.ExpectedTurnB, prestep.PreviousDt, ref prestep.PreviousB);
            var turnC = MeasureTurn(orientationC, prestep.LocalAxisC, wsvC, prestep.ExpectedTurnC, prestep.PreviousDt, ref prestep.PreviousC);
            var change = prestep.TeethA * turnA + prestep.TeethB * turnB - (prestep.TeethA + prestep.TeethB) * turnC;
            prestep.PhaseError = ShaftRotation.ClampPhase(prestep.PhaseError + change / GetPhaseScale(prestep));
            ApplyImpulse(inertiaA.InverseInertiaTensor, inertiaB.InverseInertiaTensor, inertiaC.InverseInertiaTensor, jA, jB, jC, accumulatedImpulses, ref wsvA, ref wsvB, ref wsvC);
        }

        public static void Solve(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            float dt, float inverseDt, ref PlanetaryGearConstraintPrestepData prestep, ref Vector<float> accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC)
        {
            ComputeJacobians(orientationA, orientationB, orientationC, prestep, out var jA, out var jB, out var jC);
            prestep.PreviousDt = new Vector<float>(dt);
            //Effective mass: 1 / (jA * Ia^-1 * jA + jB * Ib^-1 * jB + jC * Ic^-1 * jC).
            Symmetric3x3Wide.TransformWithoutOverlap(jA, inertiaA.InverseInertiaTensor, out var ivA);
            Symmetric3x3Wide.TransformWithoutOverlap(jB, inertiaB.InverseInertiaTensor, out var ivB);
            Symmetric3x3Wide.TransformWithoutOverlap(jC, inertiaC.InverseInertiaTensor, out var ivC);
            Vector3Wide.Dot(jA, ivA, out var contributionA);
            Vector3Wide.Dot(jB, ivB, out var contributionB);
            Vector3Wide.Dot(jC, ivC, out var contributionC);
            var inverseEffectiveMass = Vector.Max(new Vector<float>(1e-14f), contributionA + contributionB + contributionC);
            SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out var positionErrorToVelocity, out var effectiveMassCFMScale, out var softnessImpulseScale);
            var effectiveMass = effectiveMassCFMScale / inverseEffectiveMass;

            //Velocity error csv = dot(wA, jA) + dot(wB, jB) + dot(wC, jC).
            Vector3Wide.Dot(wsvA.Angular, jA, out var csvA);
            Vector3Wide.Dot(wsvB.Angular, jB, out var csvB);
            Vector3Wide.Dot(wsvC.Angular, jC, out var csvC);
            var csv = csvA + csvB + csvC;
            var csi = (csv + prestep.PhaseError * GetPhaseScale(prestep) * positionErrorToVelocity) * -effectiveMass - accumulatedImpulses * softnessImpulseScale;
            accumulatedImpulses += csi;
            ApplyImpulse(inertiaA.InverseInertiaTensor, inertiaB.InverseInertiaTensor, inertiaC.InverseInertiaTensor, jA, jB, jC, csi, ref wsvA, ref wsvB, ref wsvC);

            //Until the next substep, the shafts turn with these velocities.
            prestep.ExpectedTurnA = GetExpectedTurn(orientationA, prestep.LocalAxisA, wsvA, prestep.PreviousDt);
            prestep.ExpectedTurnB = GetExpectedTurn(orientationB, prestep.LocalAxisB, wsvB, prestep.PreviousDt);
            prestep.ExpectedTurnC = GetExpectedTurn(orientationC, prestep.LocalAxisC, wsvC, prestep.PreviousDt);
        }

        public static bool RequiresIncrementalSubstepUpdates => false;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, in BodyVelocityWide wsvC, ref PlanetaryGearConstraintPrestepData prestepData) { }
    }

    public class PlanetaryGearConstraintTypeProcessor : ThreeBodyTypeProcessor<PlanetaryGearConstraintPrestepData, Vector<float>, PlanetaryGearConstraintFunctions,
        AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular>
    {
        public const int BatchTypeId = 57;
    }
}
