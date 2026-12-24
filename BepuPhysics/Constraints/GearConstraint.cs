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
    /// Constrains the spin rates of two bodies about their own body-local axes to a fixed gear ratio:
    /// dot(angularVelocityB, axisB) = Ratio * dot(angularVelocityA, axisA).
    /// Unlike <see cref="AngularAxisGearMotor"/> (a force-limited motor sharing a single axis), this is a hard
    /// bilateral constraint that transmits arbitrary torque and lets each body use its own spin axis.
    /// </summary>
    public struct GearConstraint : ITwoBodyConstraintDescription<GearConstraint>
    {
        /// <summary>
        /// Spin axis on body A, in body A's local space. Must be unit length.
        /// </summary>
        public Vector3 LocalAxisA;
        /// <summary>
        /// Spin axis on body B, in body B's local space. Must be unit length.
        /// </summary>
        public Vector3 LocalAxisB;
        /// <summary>
        /// Gear ratio. Body B's spin equals Ratio times body A's spin about their respective axes.
        /// Magnitude is teethA / teethB; use a negative value for meshing external gears (which spin in opposite directions),
        /// positive for a belt/chain or internal mesh (same direction).
        /// </summary>
        public float Ratio;
        /// <summary>
        /// Current angular error of the gears in radians, measured at body B. 0 for a new constraint.
        /// To change other properties without disturbing the gears, get the current description, modify it and apply it.
        /// </summary>
        public float PhaseError;
        /// <summary>
        /// Where the shafts were when their motion was last measured. The default value for a new constraint.
        /// Like <see cref="PhaseError"/>, it has to be kept when an existing constraint is changed.
        /// </summary>
        public GearShaftHistory ShaftHistory;
        /// <summary>
        /// Spring frequency and damping. Use a high frequency (e.g. 60+) for a stiff, low-slip gear.
        /// </summary>
        public SpringSettings SpringSettings;

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                return GearConstraintTypeProcessor.BatchTypeId;
            }
        }

        public static Type TypeProcessorType => typeof(GearConstraintTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new GearConstraintTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            ConstraintChecker.AssertUnitLength(LocalAxisA, nameof(GearConstraint), nameof(LocalAxisA));
            ConstraintChecker.AssertUnitLength(LocalAxisB, nameof(GearConstraint), nameof(LocalAxisB));
            ConstraintChecker.AssertValid(SpringSettings, nameof(GearConstraint));
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var target = ref GetOffsetInstance(ref Buffer<GearConstraintPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.WriteFirst(LocalAxisA, ref target.LocalAxisA);
            Vector3Wide.WriteFirst(LocalAxisB, ref target.LocalAxisB);
            GetFirst(ref target.Ratio) = Ratio;
            GetFirst(ref target.PhaseError) = PhaseError;
            SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
            GetFirst(ref target.PreviousDt) = ShaftHistory.SubstepDuration;
            GetFirst(ref target.ExpectedTurnA) = ShaftHistory.ExpectedTurnA;
            GetFirst(ref target.ExpectedTurnB) = ShaftHistory.ExpectedTurnB;
            QuaternionWide.WriteFirst(ShaftHistory.OrientationA, ref target.PreviousA);
            QuaternionWide.WriteFirst(ShaftHistory.OrientationB, ref target.PreviousB);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out GearConstraint description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var source = ref GetOffsetInstance(ref Buffer<GearConstraintPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.ReadFirst(source.LocalAxisA, out description.LocalAxisA);
            Vector3Wide.ReadFirst(source.LocalAxisB, out description.LocalAxisB);
            description.Ratio = GetFirst(ref source.Ratio);
            description.PhaseError = GetFirst(ref source.PhaseError);
            description.ShaftHistory.SubstepDuration = GetFirst(ref source.PreviousDt);
            description.ShaftHistory.ExpectedTurnA = GetFirst(ref source.ExpectedTurnA);
            description.ShaftHistory.ExpectedTurnB = GetFirst(ref source.ExpectedTurnB);
            QuaternionWide.ReadFirst(source.PreviousA, out description.ShaftHistory.OrientationA);
            QuaternionWide.ReadFirst(source.PreviousB, out description.ShaftHistory.OrientationB);
            SpringSettingsWide.ReadFirst(source.SpringSettings, out description.SpringSettings);
        }
    }

    /// <summary>
    /// Last measured state of the two shafts of a <see cref="GearConstraint"/>. All zeroes if nothing has been measured yet.
    /// </summary>
    public struct GearShaftHistory
    {
        public Quaternion OrientationA;
        public Quaternion OrientationB;
        public float SubstepDuration;
        //Turns that the shafts were expected to make in the substep after the last solve, in radians.
        public float ExpectedTurnA;
        public float ExpectedTurnB;
    }

    public struct GearConstraintPrestepData
    {
        public Vector3Wide LocalAxisA;
        public Vector3Wide LocalAxisB;
        public Vector<float> Ratio;
        public SpringSettingsWide SpringSettings;
        //State carried between substeps.
        public Vector<float> PhaseError;
        public Vector<float> PreviousDt;
        public Vector<float> ExpectedTurnA;
        public Vector<float> ExpectedTurnB;
        public QuaternionWide PreviousA;
        public QuaternionWide PreviousB;
    }

    public struct GearConstraintFunctions : ITwoBodyConstraintFunctions<GearConstraintPrestepData, Vector<float>>
    {
        //Constraint: Ratio * dot(wA, axisA) - dot(wB, axisB) = 0.
        //Angular jacobian rows are jA = Ratio * axisA and jB = -axisB; a single scalar impulse splits torque between the bodies
        //in proportion to those rows (so a 1:1 gear applies equal and opposite torque, a 2:1 gear applies twice the torque to the slower shaft).
        //The phase error is measured from the bodies' orientations. Without it the spring would only see velocities, and any sustained torque would make the gears slip.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeJacobians(in QuaternionWide orientationA, in QuaternionWide orientationB, in Vector3Wide localAxisA, in Vector3Wide localAxisB, in Vector<float> ratio,
            out Vector3Wide jA, out Vector3Wide jB)
        {
            QuaternionWide.TransformWithoutOverlap(localAxisA, orientationA, out var worldAxisA);
            QuaternionWide.TransformWithoutOverlap(localAxisB, orientationB, out var worldAxisB);
            Vector3Wide.Scale(worldAxisA, ratio, out jA);
            Vector3Wide.Scale(worldAxisB, new Vector<float>(-1f), out jB);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyImpulse(in Symmetric3x3Wide inverseInertiaA, in Symmetric3x3Wide inverseInertiaB, in Vector3Wide jA, in Vector3Wide jB, in Vector<float> csi,
            ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            Symmetric3x3Wide.TransformWithoutOverlap(jA, inverseInertiaA, out var changeA);
            Symmetric3x3Wide.TransformWithoutOverlap(jB, inverseInertiaB, out var changeB);
            Vector3Wide.Scale(changeA, csi, out changeA);
            Vector3Wide.Scale(changeB, csi, out changeB);
            Vector3Wide.Add(wsvA.Angular, changeA, out wsvA.Angular);
            Vector3Wide.Add(wsvB.Angular, changeB, out wsvB.Angular);
        }

        public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            ref GearConstraintPrestepData prestep, ref Vector<float> accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            ComputeJacobians(orientationA, orientationB, prestep.LocalAxisA, prestep.LocalAxisB, prestep.Ratio, out var jA, out var jB);
            //The warm start runs exactly once per substep with up to date poses, so this is where the shafts' actual motion is measured.
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisA, orientationA, out var axisA);
            Vector3Wide.Negate(jB, out var axisB);
            Vector3Wide.Dot(wsvA.Angular, axisA, out var spinA);
            Vector3Wide.Dot(wsvB.Angular, axisB, out var spinB);
            var turnA = ShaftRotation.MeasureTurn(orientationA, axisA, prestep.ExpectedTurnA, spinA * prestep.PreviousDt, ref prestep.PreviousA);
            var turnB = ShaftRotation.MeasureTurn(orientationB, axisB, prestep.ExpectedTurnB, spinB * prestep.PreviousDt, ref prestep.PreviousB);
            prestep.PhaseError = ShaftRotation.ClampPhase(prestep.PhaseError + prestep.Ratio * turnA - turnB);
            ApplyImpulse(inertiaA.InverseInertiaTensor, inertiaB.InverseInertiaTensor, jA, jB, accumulatedImpulses, ref wsvA, ref wsvB);
        }

        public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            float dt, float inverseDt, ref GearConstraintPrestepData prestep, ref Vector<float> accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            ComputeJacobians(orientationA, orientationB, prestep.LocalAxisA, prestep.LocalAxisB, prestep.Ratio, out var jA, out var jB);
            prestep.PreviousDt = new Vector<float>(dt);
            //Effective mass: 1 / (jA * Ia^-1 * jA + jB * Ib^-1 * jB).
            Symmetric3x3Wide.TransformWithoutOverlap(jA, inertiaA.InverseInertiaTensor, out var ivA);
            Symmetric3x3Wide.TransformWithoutOverlap(jB, inertiaB.InverseInertiaTensor, out var ivB);
            Vector3Wide.Dot(jA, ivA, out var contributionA);
            Vector3Wide.Dot(jB, ivB, out var contributionB);
            //Guard against a fully unconstrained configuration (e.g. both bodies kinematic about the axis), which would divide by zero.
            var inverseEffectiveMass = Vector.Max(new Vector<float>(1e-14f), contributionA + contributionB);
            SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out var positionErrorToVelocity, out var effectiveMassCFMScale, out var softnessImpulseScale);
            var effectiveMass = effectiveMassCFMScale / inverseEffectiveMass;

            //Velocity error csv = Ratio * dot(wA, axisA) - dot(wB, axisB) = dot(wA, jA) + dot(wB, jB).
            Vector3Wide.Dot(wsvA.Angular, jA, out var csvA);
            Vector3Wide.Dot(wsvB.Angular, jB, out var csvB);
            var csv = csvA + csvB;
            var csi = (csv + prestep.PhaseError * positionErrorToVelocity) * -effectiveMass - accumulatedImpulses * softnessImpulseScale;
            accumulatedImpulses += csi;
            ApplyImpulse(inertiaA.InverseInertiaTensor, inertiaB.InverseInertiaTensor, jA, jB, csi, ref wsvA, ref wsvB);

            //Until the next substep, the shafts turn with these velocities.
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisA, orientationA, out var axisA);
            Vector3Wide.Dot(wsvA.Angular, axisA, out var spinA);
            Vector3Wide.Dot(wsvB.Angular, jB, out var negatedSpinB);
            prestep.ExpectedTurnA = spinA * prestep.PreviousDt;
            prestep.ExpectedTurnB = -negatedSpinB * prestep.PreviousDt;
        }

        public static bool RequiresIncrementalSubstepUpdates => false;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, ref GearConstraintPrestepData prestepData) { }
    }

    public class GearConstraintTypeProcessor : TwoBodyTypeProcessor<GearConstraintPrestepData, Vector<float>, GearConstraintFunctions, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular>
    {
        public const int BatchTypeId = 56;
    }
}
