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
    /// A complete differential: an input shaft drives two output shafts inside a housing.
    /// Expects the bodies in the order output A, output B, input shaft, housing.
    /// </summary>
    /// <remarks>
    /// <para>All spins are measured relative to the housing. The gears enforce TorqueShareA * spinA + (1 - TorqueShareA) * spinB = spinInput / InputRatio,
    /// and optional friction between the outputs resists any difference between spinA and spinB.</para>
    /// <para>Both parts are solved together as one block and all four bodies are updated by the same impulse. A load on either output is therefore felt by the other output,
    /// by the input shaft and by the housing within the same solver iteration, and neither output is favored by solving order.</para>
    /// <para>The constraint only couples rotation. The shafts must be attached to the housing separately, for example with a <see cref="Hinge"/> or a wheel suspension.
    /// At least 4 substeps are recommended; with a single substep, chains of several differentials can be unstable.</para>
    /// </remarks>
    public struct Differential : IFourBodyConstraintDescription<Differential>
    {
        /// <summary>
        /// Spin axis of output A in its own local space. Must be unit length.
        /// </summary>
        public Vector3 LocalAxisA;
        /// <summary>
        /// Spin axis of output B in its own local space. Must be unit length. Should point the same way as output A's axis in world space for both outputs to turn in the same direction.
        /// </summary>
        public Vector3 LocalAxisB;
        /// <summary>
        /// Spin axis of the input shaft in its own local space. Must be unit length. It does not need to be parallel to the output axes.
        /// </summary>
        public Vector3 LocalAxisInput;
        /// <summary>
        /// Fraction of the ring gear torque delivered to output A; output B receives the rest. From 0 to 1, with 0.5 for the usual symmetric differential.
        /// </summary>
        public float TorqueShareA;
        /// <summary>
        /// Number of input shaft turns per turn of the ring gear. Must not be 0. Negative values reverse the direction.
        /// </summary>
        public float InputRatio;
        /// <summary>
        /// Friction torque between the outputs that is always available. 0 for an open differential, float.MaxValue for a locked one.
        /// </summary>
        public float LockPreload;
        /// <summary>
        /// Additional friction torque between the outputs per unit of ring gear torque. 0 for an open differential; 0.25 lets the slower output of a symmetric differential
        /// receive up to three times the torque of the faster one.
        /// </summary>
        public float LockBias;
        /// <summary>
        /// Current angular error of the gears in radians, measured at the ring gear. 0 for a new constraint.
        /// To change other properties without disturbing the gears, get the current description, modify it and apply it.
        /// </summary>
        public float PhaseError;
        /// <summary>
        /// Stiffness and damping of the gears.
        /// </summary>
        public SpringSettings SpringSettings;

        /// <summary>
        /// Creates an open symmetric differential.
        /// </summary>
        /// <param name="localAxisA">Spin axis of output A in its own local space.</param>
        /// <param name="localAxisB">Spin axis of output B in its own local space.</param>
        /// <param name="localAxisInput">Spin axis of the input shaft in its own local space.</param>
        /// <param name="inputRatio">Number of input shaft turns per turn of the ring gear.</param>
        public Differential(Vector3 localAxisA, Vector3 localAxisB, Vector3 localAxisInput, float inputRatio = 1)
        {
            LocalAxisA = localAxisA;
            LocalAxisB = localAxisB;
            LocalAxisInput = localAxisInput;
            TorqueShareA = 0.5f;
            InputRatio = inputRatio;
            LockPreload = 0;
            LockBias = 0;
            PhaseError = 0;
            SpringSettings = new SpringSettings(60, 1);
        }

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                return DifferentialTypeProcessor.BatchTypeId;
            }
        }

        public static Type TypeProcessorType => typeof(DifferentialTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new DifferentialTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            ConstraintChecker.AssertUnitLength(LocalAxisA, nameof(Differential), nameof(LocalAxisA));
            ConstraintChecker.AssertUnitLength(LocalAxisB, nameof(Differential), nameof(LocalAxisB));
            ConstraintChecker.AssertUnitLength(LocalAxisInput, nameof(Differential), nameof(LocalAxisInput));
            ConstraintChecker.AssertValid(SpringSettings, nameof(Differential));
            Debug.Assert(TorqueShareA >= 0 && TorqueShareA <= 1, "Differential.TorqueShareA must be from 0 to 1.");
            Debug.Assert(ConstraintChecker.IsFiniteNumber(InputRatio) && InputRatio != 0, "Differential.InputRatio must be finite and nonzero.");
            Debug.Assert(ConstraintChecker.IsNonnegativeNumber(LockPreload) && ConstraintChecker.IsNonnegativeNumber(LockBias), "Differential lock settings must be nonnegative.");
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var target = ref GetOffsetInstance(ref Buffer<DifferentialPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.WriteFirst(LocalAxisA, ref target.LocalAxisA);
            Vector3Wide.WriteFirst(LocalAxisB, ref target.LocalAxisB);
            Vector3Wide.WriteFirst(LocalAxisInput, ref target.LocalAxisInput);
            GetFirst(ref target.TorqueShareA) = TorqueShareA;
            GetFirst(ref target.InputRatio) = InputRatio;
            GetFirst(ref target.LockPreload) = LockPreload;
            GetFirst(ref target.LockBias) = LockBias;
            GetFirst(ref target.PhaseError) = PhaseError;
            SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
            //The remaining values are not part of the description. Zeroes mark them as not yet measured.
            GetFirst(ref target.PreviousDt) = 0;
            QuaternionWide.WriteFirst(default, ref target.PreviousA);
            QuaternionWide.WriteFirst(default, ref target.PreviousB);
            QuaternionWide.WriteFirst(default, ref target.PreviousInput);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out Differential description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var source = ref GetOffsetInstance(ref Buffer<DifferentialPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.ReadFirst(source.LocalAxisA, out description.LocalAxisA);
            Vector3Wide.ReadFirst(source.LocalAxisB, out description.LocalAxisB);
            Vector3Wide.ReadFirst(source.LocalAxisInput, out description.LocalAxisInput);
            description.TorqueShareA = GetFirst(ref source.TorqueShareA);
            description.InputRatio = GetFirst(ref source.InputRatio);
            description.LockPreload = GetFirst(ref source.LockPreload);
            description.LockBias = GetFirst(ref source.LockBias);
            description.PhaseError = GetFirst(ref source.PhaseError);
            SpringSettingsWide.ReadFirst(source.SpringSettings, out description.SpringSettings);
        }
    }

    public struct DifferentialPrestepData
    {
        public Vector3Wide LocalAxisA;
        public Vector3Wide LocalAxisB;
        public Vector3Wide LocalAxisInput;
        public Vector<float> TorqueShareA;
        public Vector<float> InputRatio;
        public Vector<float> LockPreload;
        public Vector<float> LockBias;
        public SpringSettingsWide SpringSettings;
        //State carried between substeps.
        public Vector<float> PhaseError;
        public Vector<float> PreviousDt;
        public QuaternionWide PreviousA;
        public QuaternionWide PreviousB;
        public QuaternionWide PreviousInput;
    }

    public struct DifferentialAccumulatedImpulses
    {
        /// <summary>
        /// Impulse on the ring gear. Divided by the substep duration, this is the ring gear torque.
        /// Output A receives TorqueShareA of it, output B receives the rest, and the input shaft is loaded by its opposite divided by InputRatio.
        /// </summary>
        public Vector<float> Gear;
        /// <summary>
        /// Friction impulse between the outputs. Added to output A and subtracted from output B.
        /// </summary>
        public Vector<float> Lock;
    }

    public struct DifferentialFunctions : IFourBodyConstraintFunctions<DifferentialPrestepData, DifferentialAccumulatedImpulses>
    {
        //Gear row:
        //shareA * dot(wA - wHousing, axisA) + shareB * dot(wB - wHousing, axisB) - dot(wInput - wHousing, axisInput) / inputRatio = 0
        //Lock row:
        //dot(wA - wHousing, axisA) - dot(wB - wHousing, axisB) = 0, with |impulse| <= dt * preload + bias * |gear impulse|
        //In both rows the housing's jacobian is the negated sum of the others, so no layout of the axes can create angular momentum out of nothing.
        struct Jacobians
        {
            public Vector3Wide GearA;
            public Vector3Wide GearB;
            public Vector3Wide GearInput;
            public Vector3Wide GearHousing;
            public Vector3Wide LockA;
            public Vector3Wide LockB;
            public Vector3Wide LockHousing;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeJacobians(in QuaternionWide orientationA, in QuaternionWide orientationB, in QuaternionWide orientationInput, in DifferentialPrestepData prestep,
            out Vector3Wide axisInput, out Jacobians jacobians)
        {
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisA, orientationA, out jacobians.LockA);
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisB, orientationB, out var axisB);
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisInput, orientationInput, out axisInput);
            Vector3Wide.Negate(axisB, out jacobians.LockB);
            Vector3Wide.Subtract(axisB, jacobians.LockA, out jacobians.LockHousing);
            Vector3Wide.Scale(jacobians.LockA, prestep.TorqueShareA, out jacobians.GearA);
            Vector3Wide.Scale(axisB, Vector<float>.One - prestep.TorqueShareA, out jacobians.GearB);
            Vector3Wide.Scale(axisInput, new Vector<float>(-1f) / prestep.InputRatio, out jacobians.GearInput);
            Vector3Wide.Add(jacobians.GearA, jacobians.GearB, out var sum);
            Vector3Wide.Add(sum, jacobians.GearInput, out sum);
            Vector3Wide.Negate(sum, out jacobians.GearHousing);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyImpulse(in Symmetric3x3Wide inverseInertia, in Vector3Wide angularImpulse, ref Vector3Wide angularVelocity)
        {
            Symmetric3x3Wide.TransformWithoutOverlap(angularImpulse, inverseInertia, out var change);
            Vector3Wide.Add(angularVelocity, change, out angularVelocity);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyImpulses(in Jacobians jacobians, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, in BodyInertiaWide inertiaInput, in BodyInertiaWide inertiaHousing,
            in Vector<float> gear, in Vector<float> locking, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvInput, ref BodyVelocityWide wsvHousing)
        {
            ApplyImpulse(inertiaA.InverseInertiaTensor, jacobians.GearA * gear + jacobians.LockA * locking, ref wsvA.Angular);
            ApplyImpulse(inertiaB.InverseInertiaTensor, jacobians.GearB * gear + jacobians.LockB * locking, ref wsvB.Angular);
            ApplyImpulse(inertiaInput.InverseInertiaTensor, jacobians.GearInput * gear, ref wsvInput.Angular);
            ApplyImpulse(inertiaHousing.InverseInertiaTensor, jacobians.GearHousing * gear + jacobians.LockHousing * locking, ref wsvHousing.Angular);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> MeasureTurn(in QuaternionWide orientation, in QuaternionWide inverseHousing, in Vector3Wide worldAxis, in BodyVelocityWide wsv, in BodyVelocityWide wsvHousing,
            in Vector<float> previousDt, ref QuaternionWide previousOrientation)
        {
            QuaternionWide.ConcatenateWithoutOverlap(orientation, inverseHousing, out var relativeOrientation);
            QuaternionWide.TransformWithoutOverlap(worldAxis, inverseHousing, out var axis);
            Vector3Wide.Subtract(wsv.Angular, wsvHousing.Angular, out var relativeVelocity);
            Vector3Wide.Dot(relativeVelocity, worldAxis, out var spin);
            return ShaftRotation.MeasureTurn(relativeOrientation, axis, spin * previousDt, ref previousOrientation);
        }

        public static void WarmStart(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            in Vector3Wide positionD, in QuaternionWide orientationD, in BodyInertiaWide inertiaD,
            ref DifferentialPrestepData prestep, ref DifferentialAccumulatedImpulses accumulatedImpulses,
            ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC, ref BodyVelocityWide wsvD)
        {
            ComputeJacobians(orientationA, orientationB, orientationC, prestep, out var axisInput, out var jacobians);

            //The warm start runs exactly once per substep with up to date poses, so this is where the shafts' actual motion is measured.
            QuaternionWide.Conjugate(orientationD, out var inverseHousing);
            Vector3Wide.Negate(jacobians.LockB, out var axisB);
            var turnA = MeasureTurn(orientationA, inverseHousing, jacobians.LockA, wsvA, wsvD, prestep.PreviousDt, ref prestep.PreviousA);
            var turnB = MeasureTurn(orientationB, inverseHousing, axisB, wsvB, wsvD, prestep.PreviousDt, ref prestep.PreviousB);
            var turnInput = MeasureTurn(orientationC, inverseHousing, axisInput, wsvC, wsvD, prestep.PreviousDt, ref prestep.PreviousInput);
            prestep.PhaseError = ShaftRotation.ClampPhase(
                prestep.PhaseError + prestep.TorqueShareA * turnA + (Vector<float>.One - prestep.TorqueShareA) * turnB - turnInput / prestep.InputRatio);

            ApplyImpulses(jacobians, inertiaA, inertiaB, inertiaC, inertiaD, accumulatedImpulses.Gear, accumulatedImpulses.Lock, ref wsvA, ref wsvB, ref wsvC, ref wsvD);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void AccumulateRows(in Symmetric3x3Wide inverseInertia, in Vector3Wide gear, in Vector3Wide locking, in Vector3Wide angularVelocity,
            ref Vector<float> gearGear, ref Vector<float> gearLock, ref Vector<float> lockLock, ref Vector<float> gearVelocity, ref Vector<float> lockVelocity)
        {
            Symmetric3x3Wide.TransformWithoutOverlap(gear, inverseInertia, out var gearInverseInertia);
            Symmetric3x3Wide.TransformWithoutOverlap(locking, inverseInertia, out var lockInverseInertia);
            Vector3Wide.Dot(gearInverseInertia, gear, out var gg);
            Vector3Wide.Dot(gearInverseInertia, locking, out var gl);
            Vector3Wide.Dot(lockInverseInertia, locking, out var ll);
            Vector3Wide.Dot(gear, angularVelocity, out var gv);
            Vector3Wide.Dot(locking, angularVelocity, out var lv);
            gearGear += gg;
            gearLock += gl;
            lockLock += ll;
            gearVelocity += gv;
            lockVelocity += lv;
        }

        public static void Solve(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            in Vector3Wide positionD, in QuaternionWide orientationD, in BodyInertiaWide inertiaD, float dt, float inverseDt,
            ref DifferentialPrestepData prestep, ref DifferentialAccumulatedImpulses accumulatedImpulses,
            ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC, ref BodyVelocityWide wsvD)
        {
            prestep.PreviousDt = new Vector<float>(dt);
            ComputeJacobians(orientationA, orientationB, orientationC, prestep, out _, out var jacobians);

            //Build the 2x2 system J * M^-1 * JT along with the current velocity error of both rows.
            Vector<float> gearGear = default, gearLock = default, lockLock = default, gearVelocity = default, lockVelocity = default;
            Vector3Wide noLock = default;
            AccumulateRows(inertiaA.InverseInertiaTensor, jacobians.GearA, jacobians.LockA, wsvA.Angular, ref gearGear, ref gearLock, ref lockLock, ref gearVelocity, ref lockVelocity);
            AccumulateRows(inertiaB.InverseInertiaTensor, jacobians.GearB, jacobians.LockB, wsvB.Angular, ref gearGear, ref gearLock, ref lockLock, ref gearVelocity, ref lockVelocity);
            AccumulateRows(inertiaC.InverseInertiaTensor, jacobians.GearInput, noLock, wsvC.Angular, ref gearGear, ref gearLock, ref lockLock, ref gearVelocity, ref lockVelocity);
            AccumulateRows(inertiaD.InverseInertiaTensor, jacobians.GearHousing, jacobians.LockHousing, wsvD.Angular, ref gearGear, ref gearLock, ref lockLock, ref gearVelocity, ref lockVelocity);

            //Solve for the total impulses rather than for a correction: the friction limit applies to the totals.
            //Only the gear row is a spring. Its softness increases the diagonal: effectiveMass * effectiveMassCFMScale = effectiveMassCFMScale / gearGear.
            SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out var positionErrorToVelocity, out var effectiveMassCFMScale, out _);
            var gearTarget = gearGear * accumulatedImpulses.Gear + gearLock * accumulatedImpulses.Lock - gearVelocity - prestep.PhaseError * positionErrorToVelocity;
            var lockTarget = gearLock * accumulatedImpulses.Gear + lockLock * accumulatedImpulses.Lock - lockVelocity;
            //If every body on a row is immovable, no impulse can do anything about it.
            var minimum = new Vector<float>(1e-18f);
            var gearMass = Vector.ConditionalSelect(Vector.GreaterThan(gearGear, minimum), effectiveMassCFMScale / gearGear, Vector<float>.Zero);
            //Eliminate the gear row to get the lock impulse that would hold both rows at once.
            var lockComplement = lockLock - gearLock * gearLock * gearMass;
            var stickingLock = Vector.ConditionalSelect(
                Vector.GreaterThan(lockComplement, Vector.Max(minimum, lockLock * new Vector<float>(1e-6f))),
                (lockTarget - gearLock * gearMass * gearTarget) / lockComplement, Vector<float>.Zero);

            var stickingGear = (gearTarget - gearLock * stickingLock) * gearMass;

            //If friction can't supply that much, the outputs slide and the lock impulse sits exactly at its limit, |locking| = preload + bias * |gear|.
            //The gear impulse in turn depends on the lock impulse, so solve both equations together. The signs are known: friction still opposes the same sliding direction.
            var preload = prestep.LockPreload * new Vector<float>(dt);
            var direction = Vector.ConditionalSelect(Vector.LessThan(stickingLock, Vector<float>.Zero), new Vector<float>(-1f), Vector<float>.One);
            var gearPerLock = -gearLock * gearMass * direction;
            var gearWithPreload = gearTarget * gearMass + gearPerLock * preload;
            var gearDirection = Vector.ConditionalSelect(Vector.LessThan(gearWithPreload, Vector<float>.Zero), new Vector<float>(-1f), Vector<float>.One);
            //The lower bound only matters for extremely strong bias on very uneven inertias, where friction would lock up by itself.
            var slidingGear = gearWithPreload / Vector.Max(new Vector<float>(0.1f), Vector<float>.One - gearPerLock * prestep.LockBias * gearDirection);
            var slidingLock = direction * (preload + prestep.LockBias * Vector.Abs(slidingGear));

            var isSticking = Vector.LessThanOrEqual(Vector.Abs(stickingLock), preload + prestep.LockBias * Vector.Abs(stickingGear));
            var gear = Vector.ConditionalSelect(isSticking, stickingGear, slidingGear);
            var locking = Vector.ConditionalSelect(isSticking, stickingLock, slidingLock);

            var gearChange = gear - accumulatedImpulses.Gear;
            var lockChange = locking - accumulatedImpulses.Lock;
            accumulatedImpulses.Gear = gear;
            accumulatedImpulses.Lock = locking;
            ApplyImpulses(jacobians, inertiaA, inertiaB, inertiaC, inertiaD, gearChange, lockChange, ref wsvA, ref wsvB, ref wsvC, ref wsvD);
        }

        public static bool RequiresIncrementalSubstepUpdates => false;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, in BodyVelocityWide wsvC, in BodyVelocityWide wsvD, ref DifferentialPrestepData prestepData) { }
    }

    /// <summary>
    /// Handles the solve iterations of a bunch of differentials.
    /// </summary>
    public class DifferentialTypeProcessor : FourBodyTypeProcessor<DifferentialPrestepData, DifferentialAccumulatedImpulses, DifferentialFunctions,
        AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular>
    {
        public const int BatchTypeId = 58;
    }
}
