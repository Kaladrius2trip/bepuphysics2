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
    /// A differential driven by a motor instead of an input shaft: the motor's torque is split between two output shafts, and the housing takes the reaction.
    /// Expects the bodies in the order output A, output B, housing.
    /// </summary>
    /// <remarks>
    /// <para>Use it when nothing needs to touch the input shaft. If the input has to be a body with its own inertia and loads, use <see cref="Differential"/>.</para>
    /// <para>All spins are measured relative to the housing. The motor drives TorqueShareA * spinA + (1 - TorqueShareA) * spinB toward the target velocity.
    /// For a symmetric differential, that is the average speed of the outputs. Optional friction between the outputs resists any difference between spinA and spinB.</para>
    /// <para>The motor and the friction are solved together as one block, so neither output is favored by solving order.</para>
    /// <para>The constraint only affects rotation. The outputs must be attached to the housing separately, for example with a <see cref="Hinge"/> or a wheel suspension.</para>
    /// </remarks>
    public struct DifferentialMotor : IThreeBodyConstraintDescription<DifferentialMotor>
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
        /// Fraction of the motor's torque delivered to output A; output B receives the rest. From 0 to 1, with 0.5 for the usual symmetric differential.
        /// </summary>
        public float TorqueShareA;
        /// <summary>
        /// Speed that the motor tries to reach, in radians per second. For a symmetric differential, this is the average speed of the outputs.
        /// </summary>
        public float TargetVelocity;
        /// <summary>
        /// Friction torque between the outputs that is always available. 0 for an open differential, float.MaxValue for a locked one.
        /// </summary>
        public float LockPreload;
        /// <summary>
        /// Additional friction torque between the outputs per unit of motor torque. 0 for an open differential; 0.25 lets the slower output of a symmetric differential
        /// receive up to three times the torque of the faster one.
        /// </summary>
        public float LockBias;
        /// <summary>
        /// Strength of the motor. The maximum force is the total torque delivered to both outputs together, after any gearing between the motor and the outputs.
        /// </summary>
        public MotorSettings Settings;

        /// <summary>
        /// Creates an open symmetric differential with a motor.
        /// </summary>
        /// <param name="localAxisA">Spin axis of output A in its own local space.</param>
        /// <param name="localAxisB">Spin axis of output B in its own local space.</param>
        /// <param name="targetVelocity">Speed that the motor tries to reach, in radians per second.</param>
        /// <param name="settings">Strength of the motor. The maximum force is the total torque delivered to both outputs together.</param>
        public DifferentialMotor(Vector3 localAxisA, Vector3 localAxisB, float targetVelocity, MotorSettings settings)
        {
            LocalAxisA = localAxisA;
            LocalAxisB = localAxisB;
            TorqueShareA = 0.5f;
            TargetVelocity = targetVelocity;
            LockPreload = 0;
            LockBias = 0;
            Settings = settings;
        }

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                return DifferentialMotorTypeProcessor.BatchTypeId;
            }
        }

        public static Type TypeProcessorType => typeof(DifferentialMotorTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new DifferentialMotorTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            ConstraintChecker.AssertUnitLength(LocalAxisA, nameof(DifferentialMotor), nameof(LocalAxisA));
            ConstraintChecker.AssertUnitLength(LocalAxisB, nameof(DifferentialMotor), nameof(LocalAxisB));
            ConstraintChecker.AssertValid(Settings, nameof(DifferentialMotor));
            Debug.Assert(TorqueShareA >= 0 && TorqueShareA <= 1, "DifferentialMotor.TorqueShareA must be from 0 to 1.");
            Debug.Assert(ConstraintChecker.IsFiniteNumber(TargetVelocity), "DifferentialMotor.TargetVelocity must be finite.");
            Debug.Assert(ConstraintChecker.IsNonnegativeNumber(LockPreload) && ConstraintChecker.IsNonnegativeNumber(LockBias), "DifferentialMotor lock settings must be nonnegative.");
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var target = ref GetOffsetInstance(ref Buffer<DifferentialMotorPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.WriteFirst(LocalAxisA, ref target.LocalAxisA);
            Vector3Wide.WriteFirst(LocalAxisB, ref target.LocalAxisB);
            GetFirst(ref target.TorqueShareA) = TorqueShareA;
            GetFirst(ref target.TargetVelocity) = TargetVelocity;
            GetFirst(ref target.LockPreload) = LockPreload;
            GetFirst(ref target.LockBias) = LockBias;
            MotorSettingsWide.WriteFirst(Settings, ref target.Settings);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out DifferentialMotor description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var source = ref GetOffsetInstance(ref Buffer<DifferentialMotorPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.ReadFirst(source.LocalAxisA, out description.LocalAxisA);
            Vector3Wide.ReadFirst(source.LocalAxisB, out description.LocalAxisB);
            description.TorqueShareA = GetFirst(ref source.TorqueShareA);
            description.TargetVelocity = GetFirst(ref source.TargetVelocity);
            description.LockPreload = GetFirst(ref source.LockPreload);
            description.LockBias = GetFirst(ref source.LockBias);
            MotorSettingsWide.ReadFirst(source.Settings, out description.Settings);
        }
    }

    public struct DifferentialMotorPrestepData
    {
        public Vector3Wide LocalAxisA;
        public Vector3Wide LocalAxisB;
        public Vector<float> TorqueShareA;
        public Vector<float> TargetVelocity;
        public Vector<float> LockPreload;
        public Vector<float> LockBias;
        public MotorSettingsWide Settings;
    }

    public struct DifferentialMotorAccumulatedImpulses
    {
        /// <summary>
        /// Impulse of the motor. Divided by the substep duration, this is the motor's torque. Output A receives TorqueShareA of it and output B receives the rest.
        /// </summary>
        public Vector<float> Motor;
        /// <summary>
        /// Friction impulse between the outputs. Added to output A and subtracted from output B.
        /// </summary>
        public Vector<float> Lock;
    }

    public struct DifferentialMotorFunctions : IThreeBodyConstraintFunctions<DifferentialMotorPrestepData, DifferentialMotorAccumulatedImpulses>
    {
        //Motor row:
        //shareA * dot(wA - wHousing, axisA) + shareB * dot(wB - wHousing, axisB) = targetVelocity, with |impulse| <= dt * maximumForce
        //Lock row:
        //dot(wA - wHousing, axisA) - dot(wB - wHousing, axisB) = 0, with |impulse| <= dt * preload + bias * |motor impulse|
        //In both rows the housing's jacobian is the negated sum of the others, so angular momentum is conserved.
        struct Jacobians
        {
            public Vector3Wide MotorA;
            public Vector3Wide MotorB;
            public Vector3Wide MotorHousing;
            public Vector3Wide LockA;
            public Vector3Wide LockB;
            public Vector3Wide LockHousing;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeJacobians(in QuaternionWide orientationA, in QuaternionWide orientationB, in DifferentialMotorPrestepData prestep, out Jacobians jacobians)
        {
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisA, orientationA, out jacobians.LockA);
            QuaternionWide.TransformWithoutOverlap(prestep.LocalAxisB, orientationB, out var axisB);
            Vector3Wide.Negate(axisB, out jacobians.LockB);
            Vector3Wide.Subtract(axisB, jacobians.LockA, out jacobians.LockHousing);
            Vector3Wide.Scale(jacobians.LockA, prestep.TorqueShareA, out jacobians.MotorA);
            Vector3Wide.Scale(axisB, Vector<float>.One - prestep.TorqueShareA, out jacobians.MotorB);
            Vector3Wide.Add(jacobians.MotorA, jacobians.MotorB, out var sum);
            Vector3Wide.Negate(sum, out jacobians.MotorHousing);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyImpulses(in Jacobians jacobians, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, in BodyInertiaWide inertiaHousing,
            in Vector<float> motor, in Vector<float> locking, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvHousing)
        {
            DifferentialRows.ApplyImpulse(inertiaA.InverseInertiaTensor, jacobians.MotorA * motor + jacobians.LockA * locking, ref wsvA.Angular);
            DifferentialRows.ApplyImpulse(inertiaB.InverseInertiaTensor, jacobians.MotorB * motor + jacobians.LockB * locking, ref wsvB.Angular);
            DifferentialRows.ApplyImpulse(inertiaHousing.InverseInertiaTensor, jacobians.MotorHousing * motor + jacobians.LockHousing * locking, ref wsvHousing.Angular);
        }

        public static void WarmStart(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            ref DifferentialMotorPrestepData prestep, ref DifferentialMotorAccumulatedImpulses accumulatedImpulses,
            ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC)
        {
            ComputeJacobians(orientationA, orientationB, prestep, out var jacobians);
            ApplyImpulses(jacobians, inertiaA, inertiaB, inertiaC, accumulatedImpulses.Motor, accumulatedImpulses.Lock, ref wsvA, ref wsvB, ref wsvC);
        }

        public static void Solve(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC, float dt, float inverseDt,
            ref DifferentialMotorPrestepData prestep, ref DifferentialMotorAccumulatedImpulses accumulatedImpulses,
            ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC)
        {
            ComputeJacobians(orientationA, orientationB, prestep, out var jacobians);
            Vector<float> motorMotor = default, motorLock = default, lockLock = default, motorVelocity = default, lockVelocity = default;
            DifferentialRows.Accumulate(inertiaA.InverseInertiaTensor, jacobians.MotorA, jacobians.LockA, wsvA.Angular, ref motorMotor, ref motorLock, ref lockLock, ref motorVelocity, ref lockVelocity);
            DifferentialRows.Accumulate(inertiaB.InverseInertiaTensor, jacobians.MotorB, jacobians.LockB, wsvB.Angular, ref motorMotor, ref motorLock, ref lockLock, ref motorVelocity, ref lockVelocity);
            DifferentialRows.Accumulate(inertiaC.InverseInertiaTensor, jacobians.MotorHousing, jacobians.LockHousing, wsvC.Angular, ref motorMotor, ref motorLock, ref lockLock, ref motorVelocity, ref lockVelocity);

            //Solve for the total impulses rather than for a correction: the limits apply to the totals.
            MotorSettingsWide.ComputeSoftness(prestep.Settings, dt, out var effectiveMassCFMScale, out _, out var maximumMotor);
            var motorTarget = motorMotor * accumulatedImpulses.Motor + motorLock * accumulatedImpulses.Lock - motorVelocity + prestep.TargetVelocity;
            var lockTarget = motorLock * accumulatedImpulses.Motor + lockLock * accumulatedImpulses.Lock - lockVelocity;
            var preload = prestep.LockPreload * new Vector<float>(dt);
            DifferentialRows.Solve(motorMotor, motorLock, lockLock, motorTarget, lockTarget, effectiveMassCFMScale, preload, prestep.LockBias, out var motor, out var locking);

            //If the motor isn't strong enough, it runs exactly at its limit. That also changes what the lock has to do and how much friction it has available.
            var limitedMotor = Vector.Min(maximumMotor, Vector.Max(-maximumMotor, motor));
            var maximumLock = preload + prestep.LockBias * Vector.Abs(limitedMotor);
            var limitedLock = Vector.ConditionalSelect(Vector.GreaterThan(lockLock, new Vector<float>(1e-18f)), (lockTarget - motorLock * limitedMotor) / lockLock, Vector<float>.Zero);
            limitedLock = Vector.Min(maximumLock, Vector.Max(-maximumLock, limitedLock));
            var isLimited = Vector.GreaterThan(Vector.Abs(motor), maximumMotor);
            motor = Vector.ConditionalSelect(isLimited, limitedMotor, motor);
            locking = Vector.ConditionalSelect(isLimited, limitedLock, locking);

            var motorChange = motor - accumulatedImpulses.Motor;
            var lockChange = locking - accumulatedImpulses.Lock;
            accumulatedImpulses.Motor = motor;
            accumulatedImpulses.Lock = locking;
            ApplyImpulses(jacobians, inertiaA, inertiaB, inertiaC, motorChange, lockChange, ref wsvA, ref wsvB, ref wsvC);
        }

        public static bool RequiresIncrementalSubstepUpdates => false;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, in BodyVelocityWide wsvC, ref DifferentialMotorPrestepData prestepData) { }
    }

    /// <summary>
    /// Handles the solve iterations of a bunch of motorized differentials.
    /// </summary>
    public class DifferentialMotorTypeProcessor : ThreeBodyTypeProcessor<DifferentialMotorPrestepData, DifferentialMotorAccumulatedImpulses, DifferentialMotorFunctions,
        AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular, AccessOnlyAngular>
    {
        public const int BatchTypeId = 59;
    }
}
