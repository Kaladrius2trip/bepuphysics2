using BepuUtilities;
using BepuUtilities.Memory;
using System;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using static BepuUtilities.GatherScatter;

namespace BepuPhysics.Constraints
{
    /// <summary>
    /// One contact patch of a soft tire: a part of the tire that is compressed by a surface with roughly one normal.
    /// Shared by <see cref="TireContact"/> and <see cref="TireContactOneBody"/>.
    /// </summary>
    /// <remarks>
    /// <para>All vectors are in world space, like in the engine's own contact constraints. The patch is expected to be measured again every timestep, or every substep where the surface is uneven.</para>
    /// <para>The normal force is a convex curve over the compression, given as the maximum of up to three lines and zero, and the rim stops the wheel where the rubber ends. It is solved implicitly, so its stiffness can't make it unstable.</para>
    /// <para>Friction works like a bristle brush. Sliding deflects the bristles, rolling replaces deflected bristles by fresh ones, and grip limits how far they can bend.
    /// The same three rules hold a parked vehicle in place, build up side force over a short rolling distance, and give the usual slip curves at speed.</para>
    /// </remarks>
    [StructLayout(LayoutKind.Sequential, Pack = 4)]
    public struct TirePatch
    {
        /// <summary>
        /// Offset from the center of the wheel to the center of pressure of the patch.
        /// </summary>
        public Vector3 Offset;
        /// <summary>
        /// Direction in which the patch pushes the wheel. Unit length.
        /// </summary>
        public Vector3 Normal;
        /// <summary>
        /// Spin axis of the wheel. Unit length.
        /// </summary>
        public Vector3 Axis;
        /// <summary>
        /// Rolling direction within the plane of the patch. Unit length and perpendicular to the normal.
        /// </summary>
        public Vector3 Longitudinal;
        /// <summary>
        /// Normal forces of the rubber at the measured pose according to each line of the force curve.
        /// </summary>
        public Vector3 Forces;
        /// <summary>
        /// Slopes of the lines of the force curve in units of force per unit of compression. Must be nonnegative.
        /// </summary>
        public Vector3 Stiffnesses;
        /// <summary>
        /// Compression at which the rim touches the surface. Unlike the rubber, the rim does not spring back: it only stops the wheel.
        /// </summary>
        public float RimCompression;
        /// <summary>
        /// Compression at which the rim is bent as far as it goes. Should be more than <see cref="RimCompression"/>.
        /// </summary>
        public float SolidCompression;
        /// <summary>
        /// Stiffness of the rim in units of force per unit of compression. Must be nonnegative.
        /// </summary>
        public float RimStiffness;
        /// <summary>
        /// 1 if the patch was measured where the bodies will be after their poses are integrated for the next substep, so that the motion until then must not be added to the compression again. 0 otherwise.
        /// </summary>
        public float MeasuredAhead;
        /// <summary>
        /// Compression along the normal since the forces were measured. 0 for a newly measured patch.
        /// </summary>
        public float Compression;
        /// <summary>
        /// Mean squared distances of the pressure from the center of the patch: along the rolling direction and across it. A wide patch resists tilting.
        /// </summary>
        public Vector2 Spread;
        /// <summary>
        /// Angles by which the wheel has tilted on the patch since the forces were measured: forward or backward, and about the rolling direction. 0 for a newly measured patch.
        /// </summary>
        public Vector2 Tilt;
        /// <summary>
        /// Damping of the rubber and the rim relative to their stiffness.
        /// </summary>
        public float DampingTime;
        /// <summary>
        /// Speed at which the surface of the tire passes through the patch per unit of spin. 0 for a patch on the sidewall, which can only slide.
        /// </summary>
        public float RollingRadius;
        /// <summary>
        /// Half of the length of the patch along the rolling direction. Side force acts behind the center of a rolling patch by up to a third of it.
        /// </summary>
        public float HalfLength;
        /// <summary>
        /// Effective lever arm of friction that resists turning the patch about its normal.
        /// </summary>
        public float TwistRadius;
        /// <summary>
        /// Rolling resistance torque per unit of normal force.
        /// </summary>
        public float RollingResistance;
        /// <summary>
        /// Coefficient of friction along the rolling direction, as it would be without any load. See <see cref="LoadSensitivity"/>.
        /// </summary>
        public float LongitudinalFriction;
        /// <summary>
        /// Coefficient of friction across the rolling direction, as it would be without any load.
        /// </summary>
        public float LateralFriction;
        /// <summary>
        /// Fraction of the friction that is left when the whole patch slides quickly.
        /// </summary>
        public float SlidingFriction;
        /// <summary>
        /// Sliding speed at which half of the difference between full friction and <see cref="SlidingFriction"/> is lost. At 0, all of it is lost as soon as the patch slides.
        /// </summary>
        public float SlidingSpeed;
        /// <summary>
        /// Loss of grip with load: friction coefficients are divided by 1 + LoadSensitivity * normal force.
        /// </summary>
        public float LoadSensitivity;
        /// <summary>
        /// Longitudinal force per unit of normal force and unit of slip ratio, for small slip.
        /// </summary>
        public float LongitudinalStiffness;
        /// <summary>
        /// Lateral force per unit of normal force and radian of slip angle, for small angles.
        /// </summary>
        public float LateralStiffness;
        /// <summary>
        /// Rolling distance over which the tire's force follows a change of slip.
        /// </summary>
        public float RelaxationLength;
        /// <summary>
        /// Speed along the normal at which the wheel moves without compressing the patch, because it rolls past the surface instead of into it. Positive while they approach.
        /// </summary>
        public float PassingSpeed;
        /// <summary>
        /// Current deflection of the tire: along the rolling direction, across it (along Normal x Longitudinal), and as an angle about the normal.
        /// Carry it over when the patch is measured again.
        /// </summary>
        public Vector3 Deflection;

        internal static readonly int FloatCount = Unsafe.SizeOf<TirePatch>() / sizeof(float);

        internal readonly void Write(ref TirePatchWide target)
        {
            ConstraintChecker.AssertUnitLength(Normal, nameof(TirePatch), nameof(Normal));
            ConstraintChecker.AssertUnitLength(Axis, nameof(TirePatch), nameof(Axis));
            ConstraintChecker.AssertUnitLength(Longitudinal, nameof(TirePatch), nameof(Longitudinal));
            Debug.Assert(RelaxationLength > 0, "TirePatch.RelaxationLength must be positive.");
            Debug.Assert(LongitudinalFriction >= 0 && LateralFriction >= 0, "TirePatch friction coefficients must be nonnegative.");
            //The wide version begins with the same values in the same order.
            ref var source = ref Unsafe.As<TirePatch, float>(ref Unsafe.AsRef(in this));
            ref var lanes = ref Unsafe.As<TirePatchWide, Vector<float>>(ref target);
            for (int i = 0; i < FloatCount; ++i)
                GetFirst(ref Unsafe.Add(ref lanes, i)) = Unsafe.Add(ref source, i);
            Vector3Wide.WriteFirst(Deflection, ref target.NextDeflection);
            GetFirst(ref target.Trail) = 0;
        }

        internal static void Read(ref TirePatchWide source, out TirePatch patch)
        {
            Unsafe.SkipInit(out patch);
            ref var target = ref Unsafe.As<TirePatch, float>(ref patch);
            ref var lanes = ref Unsafe.As<TirePatchWide, Vector<float>>(ref source);
            for (int i = 0; i < FloatCount; ++i)
                Unsafe.Add(ref target, i) = GetFirst(ref Unsafe.Add(ref lanes, i));
            //The deflection at the end of the last substep has not been committed yet.
            Vector3Wide.ReadFirst(source.NextDeflection, out patch.Deflection);
        }
    }

    //The fields up to and including Deflection must match TirePatch.
    public struct TirePatchWide
    {
        public Vector3Wide Offset;
        public Vector3Wide Normal;
        public Vector3Wide Axis;
        public Vector3Wide Longitudinal;
        public Vector3Wide Forces;
        public Vector3Wide Stiffnesses;
        public Vector<float> RimCompression;
        public Vector<float> SolidCompression;
        public Vector<float> RimStiffness;
        public Vector<float> MeasuredAhead;
        public Vector<float> Compression;
        public Vector2Wide Spread;
        public Vector2Wide Tilt;
        public Vector<float> DampingTime;
        public Vector<float> RollingRadius;
        public Vector<float> HalfLength;
        public Vector<float> TwistRadius;
        public Vector<float> RollingResistance;
        public Vector<float> LongitudinalFriction;
        public Vector<float> LateralFriction;
        public Vector<float> SlidingFriction;
        public Vector<float> SlidingSpeed;
        public Vector<float> LoadSensitivity;
        public Vector<float> LongitudinalStiffness;
        public Vector<float> LateralStiffness;
        public Vector<float> RelaxationLength;
        public Vector<float> PassingSpeed;
        public Vector3Wide Deflection;
        //State carried between substeps.
        /// <summary>
        /// Deflection at the end of the current substep according to the latest velocity iteration.
        /// </summary>
        public Vector3Wide NextDeflection;
        /// <summary>
        /// Offset of the side force from the center of the patch along the rolling direction.
        /// </summary>
        public Vector<float> Trail;
    }

    public struct TireContactAccumulatedImpulses
    {
        public Vector<float> Normal;
        public Vector<float> Longitudinal;
        public Vector<float> Lateral;
        public Vector<float> Twist;
        public Vector<float> Rolling;
        public Vector2Wide Tilt;
    }

    /// <summary>
    /// Presses a soft tire against another body. Expects the wheel as the first body.
    /// </summary>
    public struct TireContact : ITwoBodyConstraintDescription<TireContact>
    {
        /// <summary>
        /// Offset from the center of the wheel to the center of the other body in world space.
        /// </summary>
        public Vector3 OffsetB;
        /// <summary>
        /// Contact patch between the bodies.
        /// </summary>
        public TirePatch Patch;

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => TireContactTypeProcessor.BatchTypeId;
        }
        public static Type TypeProcessorType => typeof(TireContactTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new TireContactTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var target = ref GetOffsetInstance(ref Buffer<TireContactPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.WriteFirst(OffsetB, ref target.OffsetB);
            Patch.Write(ref target.Patch);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out TireContact description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            ref var source = ref GetOffsetInstance(ref Buffer<TireContactPrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            Vector3Wide.ReadFirst(source.OffsetB, out description.OffsetB);
            TirePatch.Read(ref source.Patch, out description.Patch);
        }
    }

    /// <summary>
    /// Presses a soft tire against something that can't move.
    /// </summary>
    public struct TireContactOneBody : IOneBodyConstraintDescription<TireContactOneBody>
    {
        /// <summary>
        /// Contact patch between the wheel and the immovable surface.
        /// </summary>
        public TirePatch Patch;

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => TireContactOneBodyTypeProcessor.BatchTypeId;
        }
        public static Type TypeProcessorType => typeof(TireContactOneBodyTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new TireContactOneBodyTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            Patch.Write(ref GetOffsetInstance(ref Buffer<TirePatchWide>.Get(ref batch.PrestepData, bundleIndex), innerIndex));
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out TireContactOneBody description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            TirePatch.Read(ref GetOffsetInstance(ref Buffer<TirePatchWide>.Get(ref batch.PrestepData, bundleIndex), innerIndex), out description.Patch);
        }
    }

    public struct TireContactPrestepData
    {
        public TirePatchWide Patch;
        public Vector3Wide OffsetB;
    }

    /// <summary>
    /// Math shared by both kinds of tire contact. An immovable surface is a body B with zero inverse inertia and velocity.
    /// </summary>
    static class TirePatchSolver
    {
        //Jacobian of a row that acts along a direction at a point. The linear part of B is the negated linear part of A.
        struct Row
        {
            public Vector3Wide Linear;
            public Vector3Wide AngularA;
            public Vector3Wide AngularB;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Row(in Vector3Wide direction, in Vector3Wide offsetA, in Vector3Wide offsetB)
            {
                Linear = direction;
                Vector3Wide.CrossWithoutOverlap(offsetA, direction, out AngularA);
                Vector3Wide.CrossWithoutOverlap(direction, offsetB, out AngularB);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public readonly Vector<float> Velocity(in BodyVelocityWide a, in BodyVelocityWide b)
            {
                Vector3Wide.Dot(Linear, a.Linear - b.Linear, out var linear);
                Vector3Wide.Dot(AngularA, a.Angular, out var angularA);
                Vector3Wide.Dot(AngularB, b.Angular, out var angularB);
                return linear + angularA + angularB;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public readonly void Apply(in Vector<float> impulse, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, ref BodyVelocityWide a, ref BodyVelocityWide b)
            {
                a.Linear += Linear * (impulse * inertiaA.InverseMass);
                b.Linear -= Linear * (impulse * inertiaB.InverseMass);
                a.Angular += AngularA * impulse * inertiaA.InverseInertiaTensor;
                b.Angular += AngularB * impulse * inertiaB.InverseInertiaTensor;
            }

            /// <summary>
            /// Computes the change of this row's velocity per unit of impulse on another row.
            /// </summary>
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public readonly Vector<float> Response(in Row other, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB)
            {
                Vector3Wide.Dot(Linear, other.Linear, out var linear);
                Vector3Wide.Dot(AngularA * inertiaA.InverseInertiaTensor, other.AngularA, out var angularA);
                Vector3Wide.Dot(AngularB * inertiaB.InverseInertiaTensor, other.AngularB, out var angularB);
                return linear * (inertiaA.InverseMass + inertiaB.InverseMass) + angularA + angularB;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyAngular(in Vector3Wide axis, in Vector<float> impulse, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, ref BodyVelocityWide a, ref BodyVelocityWide b)
        {
            a.Angular += axis * impulse * inertiaA.InverseInertiaTensor;
            b.Angular -= axis * impulse * inertiaB.InverseInertiaTensor;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> AngularResponse(in Vector3Wide axis, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB)
        {
            Symmetric3x3Wide.VectorSandwich(axis, inertiaA.InverseInertiaTensor, out var a);
            Symmetric3x3Wide.VectorSandwich(axis, inertiaB.InverseInertiaTensor, out var b);
            return a + b;
        }

        /// <summary>
        /// Duration in which a rim that is inside of a surface is pushed out, in units of <see cref="TirePatch.DampingTime"/>.
        /// </summary>
        const float RimRecovery = 10;
        /// <summary>
        /// Stiffness of the rim once it can't bend any further, relative to its stiffness before. A much stiffer rim would throw heavy vehicles back if the solver has only one iteration.
        /// </summary>
        const float SolidRimStiffness = 2;

        /// <summary>
        /// Computes the row of the normal force. A round tire looks the same after any turn about its axle, so spin can't compress it, and pressure can't change the spin.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Row ComputeNormalRow(in TirePatchWide patch, in Vector3Wide offsetFromB)
        {
            var normal = new Row(patch.Normal, patch.Offset, offsetFromB);
            Vector3Wide.Dot(normal.AngularA, patch.Axis, out var spinArm);
            //Take the same torque from both bodies, so that angular momentum is conserved.
            var spinTorque = patch.Axis * spinArm;
            normal.AngularA -= spinTorque;
            normal.AngularB += spinTorque;
            return normal;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeRows(in TirePatchWide patch, in Vector3Wide offsetB, out Row normal, out Row longitudinal, out Row lateral)
        {
            var offsetFromB = patch.Offset - offsetB;
            normal = ComputeNormalRow(patch, offsetFromB);
            longitudinal = new Row(patch.Longitudinal, patch.Offset, offsetFromB);
            Vector3Wide.CrossWithoutOverlap(patch.Normal, patch.Longitudinal, out var side);
            //Moving the point of the side force for both bodies alike creates the self aligning torque without breaking conservation of momentum.
            var trail = patch.Longitudinal * patch.Trail;
            lateral = new Row(side, patch.Offset + trail, offsetFromB + trail);
        }

        /// <summary>
        /// Computes how far the bristles are bent relative to what grip allows: they begin to slide right away at the rear of the patch, and all of them slide at 3.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> ComputeSaturation(in TirePatchWide patch, in Vector3Wide deflection, in Vector<float> longitudinalFriction, in Vector<float> lateralFriction)
        {
            var x = patch.LongitudinalStiffness * deflection.X / (longitudinalFriction * patch.RelaxationLength);
            var y = patch.LateralStiffness * deflection.Y / (lateralFriction * patch.RelaxationLength);
            return Vector.SquareRoot(x * x + y * y);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeFriction(in TirePatchWide patch, in Vector<float> normalForce, out Vector<float> longitudinal, out Vector<float> lateral)
        {
            var loss = Vector<float>.One / (Vector<float>.One + patch.LoadSensitivity * normalForce);
            //Perfectly slippery surfaces are kept just above zero, so that there is no division by zero.
            var minimum = new Vector<float>(1e-5f);
            longitudinal = Vector.Max(minimum, patch.LongitudinalFriction * loss);
            lateral = Vector.Max(minimum, patch.LateralFriction * loss);
        }

        /// <summary>
        /// Computes the axes about which tilting compresses one half of the patch and relieves the other. Turning about the axle or the normal does not compress a round tire, so those parts are left out.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeTiltAxes(in TirePatchWide patch, out Vector3Wide forward, out Vector3Wide sideways)
        {
            Vector3Wide.CrossWithoutOverlap(patch.Normal, patch.Longitudinal, out var side);
            Vector3Wide.Dot(side, patch.Axis, out var sideAlongAxis);
            //Unless the wheel lies flat, rolling onto the front or rear of the patch is nothing but spin and yaw.
            var flatness = Vector.Max(Vector<float>.Zero, Vector<float>.One - new Vector<float>(25f) * sideAlongAxis * sideAlongAxis);
            forward = (side - patch.Axis * sideAlongAxis) * flatness;
            Vector3Wide.Dot(patch.Longitudinal, patch.Axis, out var longitudinalAlongAxis);
            sideways = patch.Longitudinal - patch.Axis * longitudinalAlongAxis;
        }

        /// <summary>
        /// Solves the torque that a wide patch puts up against tilting. The measured center of pressure holds for the measured pose only: without this,
        /// a wheel that lies on its side would rock on it like on a spring that always acts one timestep too late.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void SolveTilt(in Vector3Wide axis, in Vector<float> tilt, in Vector<float> spread, in Vector<float> stiffness, in Vector<float> normalImpulse, in Vector<float> lookahead, in Vector<float> dt,
            in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, ref Vector<float> accumulatedImpulse, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            var response = AngularResponse(axis, inertiaA, inertiaB);
            Vector3Wide.Dot(axis, wsvA.Angular - wsvB.Angular, out var velocity);
            var gain = dt * stiffness * spread;
            var impulse = -gain * (tilt + lookahead * (velocity - response * accumulatedImpulse)) / (Vector<float>.One + gain * lookahead * response);
            //The center of pressure can't leave the patch. An even pressure reaches sqrt(3) times as far as its root mean square.
            var maximumImpulse = normalImpulse * Vector.SquareRoot(new Vector<float>(3f) * spread);
            impulse = Vector.Min(maximumImpulse, Vector.Max(-maximumImpulse, impulse));
            ApplyAngular(axis, impulse - accumulatedImpulse, inertiaA, inertiaB, ref wsvA, ref wsvB);
            accumulatedImpulse = impulse;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void UpdateCompression(Vector<float> dt, in Vector3Wide offsetB, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, ref TirePatchWide patch)
        {
            dt *= Vector<float>.One - patch.MeasuredAhead;
            patch.MeasuredAhead = Vector<float>.Zero;
            var normal = ComputeNormalRow(patch, patch.Offset - offsetB);
            patch.Compression -= (normal.Velocity(wsvA, wsvB) + patch.PassingSpeed) * dt;
            ComputeTiltAxes(patch, out var forward, out var sideways);
            var angularVelocity = wsvA.Angular - wsvB.Angular;
            Vector3Wide.Dot(forward, angularVelocity, out var forwardVelocity);
            Vector3Wide.Dot(sideways, angularVelocity, out var sidewaysVelocity);
            patch.Tilt.X += forwardVelocity * dt;
            patch.Tilt.Y += sidewaysVelocity * dt;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void WarmStart(in Vector3Wide offsetB, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB,
            ref TirePatchWide patch, ref TireContactAccumulatedImpulses impulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            //The warm start runs exactly once per substep, so this is where the results of the previous substep become its starting point.
            patch.Deflection = patch.NextDeflection;

            Vector3Wide.Dot(patch.Axis, wsvA.Angular - wsvB.Angular, out var spin);
            var materialVelocity = -spin * patch.RollingRadius;
            //The trail vanishes as the patch starts to slide. At walking speed and below there is no clear rear end of the patch, so fade it out.
            ComputeFriction(patch, Vector<float>.Zero, out var longitudinalFriction, out var lateralFriction);
            var third = new Vector<float>(1 / 3f);
            var grip = Vector.Max(Vector<float>.Zero, Vector<float>.One - third * ComputeSaturation(patch, patch.Deflection, longitudinalFriction, lateralFriction));
            patch.Trail = patch.HalfLength * third * grip * materialVelocity / (Vector.Abs(materialVelocity) + new Vector<float>(0.2f));

            ComputeRows(patch, offsetB, out var normal, out var longitudinal, out var lateral);
            normal.Apply(impulses.Normal, inertiaA, inertiaB, ref wsvA, ref wsvB);
            longitudinal.Apply(impulses.Longitudinal, inertiaA, inertiaB, ref wsvA, ref wsvB);
            lateral.Apply(impulses.Lateral, inertiaA, inertiaB, ref wsvA, ref wsvB);
            ApplyAngular(patch.Normal, impulses.Twist, inertiaA, inertiaB, ref wsvA, ref wsvB);
            ApplyAngular(patch.Axis, impulses.Rolling, inertiaA, inertiaB, ref wsvA, ref wsvB);
            ComputeTiltAxes(patch, out var forward, out var sideways);
            ApplyAngular(forward, impulses.Tilt.X, inertiaA, inertiaB, ref wsvA, ref wsvB);
            ApplyAngular(sideways, impulses.Tilt.Y, inertiaA, inertiaB, ref wsvA, ref wsvB);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> EvaluateLine(in Vector<float> force, in Vector<float> stiffness, in Vector<float> damping, in Vector<float> velocity, in Vector<float> response, in Vector<float> dt)
        {
            var gain = stiffness * dt + damping;
            return dt * (force - gain * velocity) / (Vector<float>.One + dt * gain * response);
        }

        /// <summary>
        /// Computes the impulse that stops the wheel at a hard limit: impulse = gain * (leavingVelocity - endVelocity)
        /// Whatever is beyond the limit already leaves slowly, because pushing it out quickly would return the energy of the impact and throw the wheel up.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> Stop(in Vector<float> inside, in Vector<float> gain, in Vector<float> recoveryTime, in Vector<float> velocity, in Vector<float> response, in Vector<float> dt)
        {
            var leavingVelocity = inside / Vector.ConditionalSelect(Vector.GreaterThan(inside, Vector<float>.Zero), recoveryTime, dt);
            return gain * (leavingVelocity - velocity) / (Vector<float>.One + gain * response);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Solve(in Vector3Wide offsetB, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, float dtScalar, float inverseDt,
            ref TirePatchWide patch, ref TireContactAccumulatedImpulses impulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            var dt = new Vector<float>(dtScalar);
            var zero = Vector<float>.Zero;
            var one = Vector<float>.One;
            ComputeRows(patch, offsetB, out var normal, out var longitudinal, out var lateral);

            //Normal force. For each line of the force curve, find the impulse that is consistent with the velocity that it leads to:
            //impulse = dt * (force - (dt * stiffness + damping) * endVelocity), endVelocity = velocityWithoutImpulse + response * impulse
            //Every right hand side decreases with the impulse, so the solution for the maximum of all lines is the maximum of their solutions.
            var response = normal.Response(normal, inertiaA, inertiaB);
            var velocityWithoutImpulse = normal.Velocity(wsvA, wsvB) + patch.PassingSpeed - response * impulses.Normal;
            var lookahead = dt + patch.DampingTime;
            var force0 = patch.Forces.X + patch.Stiffnesses.X * patch.Compression;
            var force1 = patch.Forces.Y + patch.Stiffnesses.Y * patch.Compression;
            var force2 = patch.Forces.Z + patch.Stiffnesses.Z * patch.Compression;
            var stiffness = Vector.ConditionalSelect(Vector.GreaterThan(force1, force0), patch.Stiffnesses.Y, patch.Stiffnesses.X);
            stiffness = Vector.ConditionalSelect(Vector.GreaterThan(force2, Vector.Max(force0, force1)), patch.Stiffnesses.Z, stiffness);
            //Rubber that doesn't touch anything yet damps nothing. Otherwise a fast wheel would be hit by surfaces that it is only about to reach.
            var damping = Vector.ConditionalSelect(Vector.GreaterThan(Vector.Max(force0, Vector.Max(force1, force2)), zero), stiffness * patch.DampingTime, zero);
            var normalImpulse = Vector.Max(
                Vector.Max(
                    EvaluateLine(force0, patch.Stiffnesses.X, damping, velocityWithoutImpulse, response, dt),
                    EvaluateLine(force1, patch.Stiffnesses.Y, damping, velocityWithoutImpulse, response, dt)),
                EvaluateLine(force2, patch.Stiffnesses.Z, damping, velocityWithoutImpulse, response, dt));
            //The rim stops the wheel, first where it touches and bends, and at the latest where it can't bend any further.
            var rimGain = dt * patch.RimStiffness * lookahead;
            var recoveryTime = dt + new Vector<float>(RimRecovery) * patch.DampingTime;
            normalImpulse = Vector.Max(normalImpulse, Stop(patch.Compression - patch.RimCompression, rimGain, recoveryTime, velocityWithoutImpulse, response, dt));
            //Behind that, the rim is a damped spring, because a pure stop would slowly sink in under a heavy load. It must not throw the wheel back either.
            var insideSolid = patch.Compression - patch.SolidCompression;
            var solidImpulse = Stop(insideSolid, rimGain * new Vector<float>(SolidRimStiffness), lookahead, velocityWithoutImpulse, response, dt);
            var impulseOfSlowExit = (insideSolid / recoveryTime - velocityWithoutImpulse) / response;
            solidImpulse = Vector.ConditionalSelect(Vector.GreaterThan(insideSolid, zero), Vector.Min(solidImpulse, impulseOfSlowExit), solidImpulse);
            normalImpulse = Vector.Max(normalImpulse, solidImpulse);
            normalImpulse = Vector.Max(zero, normalImpulse);
            normal.Apply(normalImpulse - impulses.Normal, inertiaA, inertiaB, ref wsvA, ref wsvB);
            impulses.Normal = normalImpulse;

            //The rubber pushes back against tilting as stiffly as it does against compression.
            ComputeTiltAxes(patch, out var forward, out var sideways);
            SolveTilt(forward, patch.Tilt.X, patch.Spread.X, stiffness, normalImpulse, lookahead, dt, inertiaA, inertiaB, ref impulses.Tilt.X, ref wsvA, ref wsvB);
            SolveTilt(sideways, patch.Tilt.Y, patch.Spread.Y, stiffness, normalImpulse, lookahead, dt, inertiaA, inertiaB, ref impulses.Tilt.Y, ref wsvA, ref wsvB);

            //Friction. The deflection follows slip and is carried out of the patch by rolling: d(deflection)/dt = slip - deflection * rollingSpeed / relaxationLength
            Vector3Wide.Dot(patch.Axis, wsvA.Angular - wsvB.Angular, out var spin);
            var normalForce = normalImpulse * new Vector<float>(inverseDt);
            var rollingSpeed = Vector.Abs(spin) * patch.RollingRadius;
            var renewal = rollingSpeed / patch.RelaxationLength;
            var retained = one / (one + dt * renewal);
            ComputeFriction(patch, normalForce, out var longitudinalFriction, out var lateralFriction);
            var saturation = ComputeSaturation(patch, patch.NextDeflection, longitudinalFriction, lateralFriction);

            //Friction drops when the patch slides as a whole. Slip that rolling can carry away is not sliding yet.
            var velocityX = longitudinal.Velocity(wsvA, wsvB);
            var velocityY = lateral.Velocity(wsvA, wsvB);
            var three = new Vector<float>(3f);
            var gripSpeed = three * patch.RelaxationLength * renewal * Vector.Min(longitudinalFriction / patch.LongitudinalStiffness, lateralFriction / patch.LateralStiffness);
            var slidingSpeed = Vector.Max(zero, Vector.SquareRoot(velocityX * velocityX + velocityY * velocityY) - gripSpeed);
            var slidingFraction = Vector.Min(one, saturation / three);
            slidingFraction *= slidingFraction;
            var halfFadedSpeed = Vector.Max(new Vector<float>(1e-10f), patch.SlidingSpeed);
            var fade = patch.SlidingFriction + (one - patch.SlidingFriction) * halfFadedSpeed / (halfFadedSpeed + slidingSpeed * slidingFraction);

            //Force of a brush: friction * normalForce * (s - s^2 / 3 + s^3 / 27) up to full sliding at s = 3. Use its secant as the stiffness of this iteration.
            var secant = Vector.ConditionalSelect(Vector.LessThan(saturation, three),
                one - saturation * new Vector<float>(1 / 3f) + saturation * saturation * new Vector<float>(1 / 27f), one / saturation) * fade * normalForce / patch.RelaxationLength;
            //A little damping keeps a standing vehicle from swaying. Rolling damps by itself, and extra damping would distort the slip curve.
            var dampingTime = patch.DampingTime / (one + new Vector<float>(10f) * patch.DampingTime * renewal);
            var stiffnessX = patch.LongitudinalStiffness * secant;
            var stiffnessY = patch.LateralStiffness * secant;
            //impulse = -(base + gain * endVelocity) for both rows, endVelocity = velocityWithoutImpulse + response * impulse
            var velocityToDeflection = dt * retained + dampingTime;
            var gainX = dt * stiffnessX * velocityToDeflection;
            var gainY = dt * stiffnessY * velocityToDeflection;
            var responseXX = longitudinal.Response(longitudinal, inertiaA, inertiaB);
            var responseXY = longitudinal.Response(lateral, inertiaA, inertiaB);
            var responseYY = lateral.Response(lateral, inertiaA, inertiaB);
            var freeX = velocityX - responseXX * impulses.Longitudinal - responseXY * impulses.Lateral;
            var freeY = velocityY - responseXY * impulses.Longitudinal - responseYY * impulses.Lateral;
            var rightX = -(dt * stiffnessX * retained * patch.Deflection.X + gainX * freeX);
            var rightY = -(dt * stiffnessY * retained * patch.Deflection.Y + gainY * freeY);
            var m00 = one + gainX * responseXX;
            var m01 = gainX * responseXY;
            var m10 = gainY * responseXY;
            var m11 = one + gainY * responseYY;
            var inverseDeterminant = one / (m00 * m11 - m01 * m10);
            var impulseX = (rightX * m11 - rightY * m01) * inverseDeterminant;
            var impulseY = (rightY * m00 - rightX * m10) * inverseDeterminant;

            //Longitudinal and lateral grip share one limit.
            var usedX = impulseX / longitudinalFriction;
            var usedY = impulseY / lateralFriction;
            var used = Vector.SquareRoot(usedX * usedX + usedY * usedY);
            var available = normalImpulse * fade;
            var scale = Vector.ConditionalSelect(Vector.GreaterThan(used, available), available / used, one);
            impulseX *= scale;
            impulseY *= scale;
            longitudinal.Apply(impulseX - impulses.Longitudinal, inertiaA, inertiaB, ref wsvA, ref wsvB);
            lateral.Apply(impulseY - impulses.Lateral, inertiaA, inertiaB, ref wsvA, ref wsvB);
            impulses.Longitudinal = impulseX;
            impulses.Lateral = impulseY;

            patch.NextDeflection.X = (patch.Deflection.X + dt * longitudinal.Velocity(wsvA, wsvB)) * retained;
            patch.NextDeflection.Y = (patch.Deflection.Y + dt * lateral.Velocity(wsvA, wsvB)) * retained;
            //Bristles that slide don't bend any further.
            var nextSaturation = ComputeSaturation(patch, patch.NextDeflection, longitudinalFriction, lateralFriction);
            var deflectionScale = Vector.ConditionalSelect(Vector.GreaterThan(nextSaturation, three), three / nextSaturation, one);
            patch.NextDeflection.X *= deflectionScale;
            patch.NextDeflection.Y *= deflectionScale;

            //Twist about the normal follows the same rules with the size of the patch as the lever arm.
            Vector3Wide.Dot(patch.Normal, wsvA.Angular - wsvB.Angular, out var twistVelocity);
            var twistStiffness = patch.LateralStiffness * normalForce * patch.TwistRadius * patch.TwistRadius / patch.RelaxationLength;
            var twistResponse = AngularResponse(patch.Normal, inertiaA, inertiaB);
            var twistGain = dt * twistStiffness * velocityToDeflection;
            var twistImpulse = -(dt * twistStiffness * retained * patch.Deflection.Z + twistGain * (twistVelocity - twistResponse * impulses.Twist)) / (one + twistGain * twistResponse);
            var maximumTwistImpulse = lateralFriction * patch.TwistRadius * normalImpulse * fade;
            twistImpulse = Vector.Min(maximumTwistImpulse, Vector.Max(-maximumTwistImpulse, twistImpulse));
            var twistChange = twistImpulse - impulses.Twist;
            ApplyAngular(patch.Normal, twistChange, inertiaA, inertiaB, ref wsvA, ref wsvB);
            impulses.Twist = twistImpulse;
            var maximumTwist = lateralFriction * patch.RelaxationLength / (patch.LateralStiffness * Vector.Max(new Vector<float>(1e-6f), patch.TwistRadius));
            var twist = (patch.Deflection.Z + dt * (twistVelocity + twistResponse * twistChange)) * retained;
            patch.NextDeflection.Z = Vector.Min(maximumTwist, Vector.Max(-maximumTwist, twist));

            //Rolling resistance.
            Vector3Wide.Dot(patch.Axis, wsvA.Angular - wsvB.Angular, out spin);
            var spinResponse = AngularResponse(patch.Axis, inertiaA, inertiaB);
            var maximumRollingImpulse = patch.RollingResistance * normalImpulse;
            var rollingImpulse = impulses.Rolling - spin / Vector.Max(new Vector<float>(1e-18f), spinResponse);
            rollingImpulse = Vector.Min(maximumRollingImpulse, Vector.Max(-maximumRollingImpulse, rollingImpulse));
            ApplyAngular(patch.Axis, rollingImpulse - impulses.Rolling, inertiaA, inertiaB, ref wsvA, ref wsvB);
            impulses.Rolling = rollingImpulse;
        }
    }

    public struct TireContactFunctions : ITwoBodyConstraintFunctions<TireContactPrestepData, TireContactAccumulatedImpulses>
    {
        public static bool RequiresIncrementalSubstepUpdates => true;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, ref TireContactPrestepData prestep)
        {
            TirePatchSolver.UpdateCompression(dt, prestep.OffsetB, wsvA, wsvB, ref prestep.Patch);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            ref TireContactPrestepData prestep, ref TireContactAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            TirePatchSolver.WarmStart(prestep.OffsetB, inertiaA, inertiaB, ref prestep.Patch, ref accumulatedImpulses, ref wsvA, ref wsvB);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, float dt, float inverseDt,
            ref TireContactPrestepData prestep, ref TireContactAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            TirePatchSolver.Solve(prestep.OffsetB, inertiaA, inertiaB, dt, inverseDt, ref prestep.Patch, ref accumulatedImpulses, ref wsvA, ref wsvB);
        }
    }

    public struct TireContactOneBodyFunctions : IOneBodyConstraintFunctions<TirePatchWide, TireContactAccumulatedImpulses>
    {
        public static bool RequiresIncrementalSubstepUpdates => true;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, ref TirePatchWide prestep)
        {
            TirePatchSolver.UpdateCompression(dt, default, wsvA, default, ref prestep);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            ref TirePatchWide prestep, ref TireContactAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA)
        {
            BodyVelocityWide wsvB = default;
            TirePatchSolver.WarmStart(default, inertiaA, default, ref prestep, ref accumulatedImpulses, ref wsvA, ref wsvB);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, float dt, float inverseDt,
            ref TirePatchWide prestep, ref TireContactAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA)
        {
            BodyVelocityWide wsvB = default;
            TirePatchSolver.Solve(default, inertiaA, default, dt, inverseDt, ref prestep, ref accumulatedImpulses, ref wsvA, ref wsvB);
        }
    }

    /// <summary>
    /// Handles the solve iterations of a bunch of tire contacts between two bodies.
    /// </summary>
    public class TireContactTypeProcessor : TwoBodyTypeProcessor<TireContactPrestepData, TireContactAccumulatedImpulses, TireContactFunctions, AccessNoPose, AccessNoPose, AccessNoPose, AccessNoPose>
    {
        public const int BatchTypeId = 60;
    }

    /// <summary>
    /// Handles the solve iterations of a bunch of tire contacts with immovable surfaces.
    /// </summary>
    public class TireContactOneBodyTypeProcessor : OneBodyTypeProcessor<TirePatchWide, TireContactAccumulatedImpulses, TireContactOneBodyFunctions, AccessNoPose, AccessNoPose>
    {
        public const int BatchTypeId = 61;
    }
}
