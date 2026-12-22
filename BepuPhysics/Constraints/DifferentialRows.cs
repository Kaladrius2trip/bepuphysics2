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
        /// <param name="preload">Lock impulse that is always available.</param>
        /// <param name="lockBias">Additional lock impulse per unit of gear impulse.</param>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Solve(in Vector<float> gearGear, in Vector<float> gearLock, in Vector<float> lockLock, in Vector<float> gearTarget, in Vector<float> lockTarget,
            in Vector<float> effectiveMassCFMScale, in Vector<float> preload, in Vector<float> lockBias, out Vector<float> gear, out Vector<float> locking)
        {
            //If every body on a row is immovable, no impulse can do anything about it.
            var minimum = new Vector<float>(1e-18f);
            var gearMass = Vector.ConditionalSelect(Vector.GreaterThan(gearGear, minimum), effectiveMassCFMScale / gearGear, Vector<float>.Zero);
            //Eliminate the gear row to get the lock impulse that would hold both rows at once.
            var lockComplement = lockLock - gearLock * gearLock * gearMass;
            //When only one output can move, both rows act on the same body and the complement vanishes. The lower bound keeps the direction of sliding in that case,
            //so friction still works against a perfectly stiff gear row instead of disappearing.
            var stickingLock = Vector.ConditionalSelect(
                Vector.GreaterThan(lockLock, minimum),
                (lockTarget - gearLock * gearMass * gearTarget) / Vector.Max(lockComplement, lockLock * new Vector<float>(1e-4f)), Vector<float>.Zero);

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
        }
    }
}
