using BepuUtilities;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace BepuPhysics.Constraints
{
    /// <summary>
    /// The 2x2 block shared by the differential constraints: a gear row that drives both outputs, and a lock row with friction between them.
    /// </summary>
    internal static class DifferentialRows
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void ApplyImpulse(in Symmetric3x3Wide inverseInertia, in Vector3Wide angularImpulse, ref Vector3Wide angularVelocity)
        {
            Symmetric3x3Wide.TransformWithoutOverlap(angularImpulse, inverseInertia, out var change);
            Vector3Wide.Add(angularVelocity, change, out angularVelocity);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Accumulate(in Symmetric3x3Wide inverseInertia, in Vector3Wide gear, in Vector3Wide locking, in Vector3Wide angularVelocity,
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

        /// <summary>
        /// Finds the total impulses of both rows at once.
        /// </summary>
        /// <param name="gearTarget">Right hand side of the gear row, including the contribution of the current impulses.</param>
        /// <param name="lockTarget">Right hand side of the lock row, including the contribution of the current impulses.</param>
        /// <param name="effectiveMassCFMScale">Softness scale of the gear row.</param>
        /// <param name="maximumGear">Largest magnitude of the gear impulse.</param>
        /// <param name="preload">Lock impulse that is always available.</param>
        /// <param name="lockBias">Additional lock impulse per unit of gear impulse.</param>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Solve(in Vector<float> gearGear, in Vector<float> gearLock, in Vector<float> lockLock, in Vector<float> gearTarget, in Vector<float> lockTarget,
            in Vector<float> effectiveMassCFMScale, in Vector<float> maximumGear, in Vector<float> preload, in Vector<float> lockBias, out Vector<float> gear, out Vector<float> locking)
        {
            //If every body on a row is immovable, no impulse can do anything about it.
            var minimum = new Vector<float>(1e-18f);
            var gearMass = Vector.ConditionalSelect(Vector.GreaterThan(gearGear, minimum), effectiveMassCFMScale / gearGear, Vector<float>.Zero);
            //Eliminate the gear row to get the lock impulse that would hold both rows at once.
            var lockComplement = lockLock - gearLock * gearLock * gearMass;
            //When only one output can move, both rows act on the same body and the complement vanishes. The lower bound keeps the direction of sliding in that case,
            //so friction still works against a perfectly stiff gear row instead of disappearing.
            //It must not be larger than the bound that isSingular uses below: a lock impulse that was divided by it is too small, and would let the outputs slip even though friction could hold them.
            var singularity = lockLock * new Vector<float>(1e-6f);
            var stickingLock = Vector.ConditionalSelect(
                Vector.GreaterThan(lockLock, minimum),
                (lockTarget - gearLock * gearMass * gearTarget) / Vector.Max(lockComplement, singularity), Vector<float>.Zero);

            var stickingGear = (gearTarget - gearLock * stickingLock) * gearMass;

            //If friction can't supply that much, the outputs slide and the lock impulse sits exactly at its limit, |locking| = preload + bias * |gear|.
            //The gear impulse in turn depends on the lock impulse, so solve both equations together. The signs are known: friction still opposes the same sliding direction.
            var direction = Vector.ConditionalSelect(Vector.LessThan(stickingLock, Vector<float>.Zero), new Vector<float>(-1f), Vector<float>.One);
            var gearPerLock = -gearLock * gearMass * direction;
            var gearWithPreload = gearTarget * gearMass + gearPerLock * preload;
            var gearDirection = Vector.ConditionalSelect(Vector.LessThan(gearWithPreload, Vector<float>.Zero), new Vector<float>(-1f), Vector<float>.One);
            //The lower bound only matters for extremely strong bias on very uneven inertias, where friction would lock up by itself.
            var slidingGear = gearWithPreload / Vector.Max(new Vector<float>(0.1f), Vector<float>.One - gearPerLock * lockBias * gearDirection);
            var slidingLock = direction * (preload + lockBias * Vector.Abs(slidingGear));

            var isSticking = Vector.LessThanOrEqual(Vector.Abs(stickingLock), preload + lockBias * Vector.Abs(stickingGear));
            gear = Vector.ConditionalSelect(isSticking, stickingGear, slidingGear);
            locking = Vector.ConditionalSelect(isSticking, stickingLock, slidingLock);

            //If the gear row isn't strong enough, it stays at its limit. That also changes what the lock has to do and how much friction it has available.
            var limitedGear = Vector.Min(maximumGear, Vector.Max(-maximumGear, gear));
            ComputeError(limitedGear, gearGear, gearLock, lockLock, gearTarget, lockTarget, effectiveMassCFMScale, maximumGear, preload, lockBias, out var limitedLock, out var error, out var scale);
            var isLimited = Vector.GreaterThan(Vector.Abs(gear), maximumGear);
            gear = limitedGear;
            locking = Vector.ConditionalSelect(isLimited, limitedLock, locking);

            //Less gear impulse means less friction, so the gear row may now have to push the other way. Very strong bias can have the same effect without a limit. Both are rare.
            var isWrong = Vector.GreaterThan(error, scale * new Vector<float>(1e-4f));
            //If the complement vanishes completely, both rows want to control the same motion. When they disagree, no finite impulses can satisfy both,
            //so the lower bounds used above do not give a solution: at least one of the rows has to be at its limit.
            var wantedByLock = Vector.ConditionalSelect(Vector.GreaterThan(lockLock, minimum), gearLock * lockTarget / lockLock, gearTarget);
            var isContradictory = Vector.GreaterThan(Vector.Abs(gearTarget - wantedByLock), new Vector<float>(1e-5f) * (Vector.Abs(gearTarget) + Vector.Abs(wantedByLock)));
            var isSingular = Vector.BitwiseAnd(Vector.GreaterThan(gearMass, Vector<float>.Zero), Vector.LessThanOrEqual(lockComplement, singularity));
            var hasNoSolution = Vector.BitwiseAnd(isSingular, isContradictory);
            //The bounded result then has to satisfy at least the lock, so that the outputs don't slip and only the gear row falls short.
            locking = Vector.ConditionalSelect(hasNoSolution, limitedLock, locking);
            //The large impulses hide the disagreement in the error above, so state it directly. Combinations that are even further off must not replace the bounded result.
            error = Vector.ConditionalSelect(hasNoSolution, effectiveMassCFMScale * Vector.Abs(gearTarget - wantedByLock), error);
            isWrong = Vector.BitwiseOr(isWrong, hasNoSolution);
            if (Vector.LessThanAny(isWrong, Vector<int>.Zero))
                SolveSliding(isWrong, error, gearGear, gearLock, lockLock, gearTarget, lockTarget, effectiveMassCFMScale, maximumGear, preload, lockBias, ref gear, ref locking);
        }

        /// <summary>
        /// Finds the lock impulse that goes with a gear impulse, and how far that pair is from solving the gear row.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ComputeError(in Vector<float> gear, in Vector<float> gearGear, in Vector<float> gearLock, in Vector<float> lockLock, in Vector<float> gearTarget, in Vector<float> lockTarget,
            in Vector<float> effectiveMassCFMScale, in Vector<float> maximumGear, in Vector<float> preload, in Vector<float> lockBias, out Vector<float> locking, out Vector<float> error, out Vector<float> scale)
        {
            var maximumLock = preload + lockBias * Vector.Abs(gear);
            locking = Vector.ConditionalSelect(Vector.GreaterThan(lockLock, new Vector<float>(1e-18f)), (lockTarget - gearLock * gear) / lockLock, Vector<float>.Zero);
            locking = Vector.Min(maximumLock, Vector.Max(-maximumLock, locking));
            var remaining = effectiveMassCFMScale * (gearTarget - gearLock * locking) - gearGear * gear;
            scale = effectiveMassCFMScale * (Vector.Abs(gearTarget) + Vector.Abs(gearLock * locking)) + gearGear * Vector.Abs(gear);
            //At the limit, it's fine if the row would need an even larger impulse. It isn't fine if it would need a smaller one.
            error = Vector.ConditionalSelect(Vector.GreaterThanOrEqual(gear, maximumGear), Vector.Max(Vector<float>.Zero, -remaining),
                Vector.ConditionalSelect(Vector.LessThanOrEqual(gear, -maximumGear), Vector.Max(Vector<float>.Zero, remaining), Vector.Abs(remaining)));
        }

        /// <summary>
        /// Tries every combination of sliding direction and gear direction, and the gear limits, and keeps the best one.
        /// </summary>
        [MethodImpl(MethodImplOptions.NoInlining)]
        static void SolveSliding(in Vector<int> isWrong, Vector<float> error, in Vector<float> gearGear, in Vector<float> gearLock, in Vector<float> lockLock, in Vector<float> gearTarget, in Vector<float> lockTarget,
            in Vector<float> effectiveMassCFMScale, in Vector<float> maximumGear, in Vector<float> preload, in Vector<float> lockBias, ref Vector<float> gear, ref Vector<float> locking)
        {
            for (int i = 0; i < 6; ++i)
            {
                var gearDirection = new Vector<float>((i & 1) == 0 ? 1f : -1f);
                Vector<float> candidate;
                if (i < 4)
                {
                    //locking = lockDirection * (preload + lockBias * gearDirection * gear), inserted into the gear row.
                    var gearLockWithDirection = effectiveMassCFMScale * gearLock * new Vector<float>(i < 2 ? 1f : -1f);
                    candidate = (effectiveMassCFMScale * gearTarget - gearLockWithDirection * preload) / (gearGear + gearLockWithDirection * lockBias * gearDirection);
                    candidate = Vector.Min(maximumGear, Vector.Max(-maximumGear, candidate));
                }
                else
                    candidate = maximumGear * gearDirection;
                ComputeError(candidate, gearGear, gearLock, lockLock, gearTarget, lockTarget, effectiveMassCFMScale, maximumGear, preload, lockBias, out var candidateLock, out var candidateError, out _);
                //Invalid candidates have NaN or large errors, and are never better.
                var isBetter = Vector.BitwiseAnd(isWrong, Vector.LessThan(candidateError, error));
                gear = Vector.ConditionalSelect(isBetter, candidate, gear);
                locking = Vector.ConditionalSelect(isBetter, candidateLock, locking);
                error = Vector.ConditionalSelect(isBetter, candidateError, error);
            }
        }
    }
}
