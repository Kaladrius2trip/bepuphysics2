using BepuUtilities;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace BepuPhysics.Constraints
{
    /// <summary>
    /// Measures how far shafts turn between substeps, so that gear constraints can hold tooth phase instead of only matching speeds.
    /// </summary>
    static class ShaftRotation
    {
        /// <summary>
        /// Largest phase error that a gear constraint remembers, in radians. A coupling forced further apart than this skips teeth
        /// rather than storing ever more energy and releasing it all at once when the load disappears.
        /// </summary>
        public const float MaximumPhaseError = 0.5f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Vector<float> ClampPhase(in Vector<float> phaseError)
        {
            var limit = new Vector<float>(MaximumPhaseError);
            return Vector.Min(limit, Vector.Max(-limit, phaseError));
        }

        /// <summary>
        /// Adds the whole number of revolutions that brings a turn closest to the expected one.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> AddRevolutions(in Vector<float> turn, in Vector<float> expectedTurn) =>
            turn + new Vector<float>(MathHelper.TwoPi) * Vector.Floor((expectedTurn - turn) * new Vector<float>(1f / MathHelper.TwoPi) + new Vector<float>(0.5f));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<int> IsClose(in Vector<float> turn, in Vector<float> expectedTurn) => Vector.LessThanOrEqual(Vector.Abs(turn - expectedTurn), Vector<float>.One);

        /// <summary>
        /// Computes the turn of a shaft about its axis since the previous call, and stores the current orientation for the next one.
        /// </summary>
        /// <param name="orientation">Orientation of the shaft, relative to whatever its rotation is measured against.</param>
        /// <param name="axis">Spin axis of the shaft in the same space as <paramref name="orientation"/>'s result.</param>
        /// <param name="solvedTurn">Turn predicted from the velocity at the end of the previous solve, which is what moved the shaft. Resolves which whole number of turns took place at very high speeds.</param>
        /// <param name="currentTurn">Turn predicted from the current velocity. Only used if the shaft did not move like <paramref name="solvedTurn"/>, because other constraints changed its velocity after that solve.</param>
        /// <param name="previousOrientation">Orientation from the previous call. All zeroes if there was no previous call.</param>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Vector<float> MeasureTurn(in QuaternionWide orientation, in Vector3Wide axis, in Vector<float> solvedTurn, in Vector<float> currentTurn, ref QuaternionWide previousOrientation)
        {
            QuaternionWide.Conjugate(previousOrientation, out var inversePrevious);
            QuaternionWide.ConcatenateWithoutOverlap(inversePrevious, orientation, out var change);
            var hasPrevious = Vector.GreaterThan(
                previousOrientation.X * previousOrientation.X + previousOrientation.Y * previousOrientation.Y +
                previousOrientation.Z * previousOrientation.Z + previousOrientation.W * previousOrientation.W, Vector<float>.Zero);
            previousOrientation = orientation;

            //turn = 2 * atan2(dot(change.XYZ, axis), change.W). The sign of the quaternion is irrelevant, so keep W nonnegative.
            var sine = change.X * axis.X + change.Y * axis.Y + change.Z * axis.Z;
            sine = Vector.ConditionalSelect(Vector.LessThan(change.W, Vector<float>.Zero), -sine, sine);
            var cosine = Vector.Abs(change.W);
            var absSine = Vector.Abs(sine);
            var useReciprocal = Vector.GreaterThan(absSine, cosine);
            var x = Vector.Min(absSine, cosine) / Vector.Max(new Vector<float>(1e-20f), Vector.Max(absSine, cosine));
            //Polynomial approximation of atan on [0, 1], Abramowitz and Stegun 4.4.49. Maximum error is about 2e-8.
            var x2 = x * x;
            var p = new Vector<float>(0.0028662257f);
            p = p * x2 - new Vector<float>(0.0161657367f);
            p = p * x2 + new Vector<float>(0.0429096138f);
            p = p * x2 - new Vector<float>(0.0752896400f);
            p = p * x2 + new Vector<float>(0.1065626393f);
            p = p * x2 - new Vector<float>(0.1420889944f);
            p = p * x2 + new Vector<float>(0.1999355085f);
            p = p * x2 - new Vector<float>(0.3333314528f);
            var halfTurn = x + x * x2 * p;
            halfTurn = Vector.ConditionalSelect(useReciprocal, new Vector<float>(MathHelper.PiOver2) - halfTurn, halfTurn);
            var turn = new Vector<float>(2f) * Vector.ConditionalSelect(Vector.LessThan(sine, Vector<float>.Zero), -halfTurn, halfTurn);

            //The orientations only determine the turn up to whole revolutions.
            var turnLikeSolved = AddRevolutions(turn, solvedTurn);
            var turnLikeCurrent = AddRevolutions(turn, currentTurn);
            //The current velocity alone is not enough: if something from the outside changed it since the last timestep, it says nothing about how the shaft got here.
            //If the shaft moved like neither of them, it was moved from the outside rather than by its own velocity. That should not wind up the gears.
            turn = Vector.ConditionalSelect(IsClose(turnLikeSolved, solvedTurn), turnLikeSolved,
                Vector.ConditionalSelect(IsClose(turnLikeCurrent, currentTurn), turnLikeCurrent, solvedTurn));
            return Vector.ConditionalSelect(hasPrevious, turn, Vector<float>.Zero);
        }
    }
}
