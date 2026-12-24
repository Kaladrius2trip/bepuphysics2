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

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<int> IsClose(in Vector<float> turn, in Vector<float> expectedTurn) => Vector.LessThanOrEqual(Vector.Abs(turn - expectedTurn), Vector<float>.One);

        /// <summary>
        /// Adds the whole number of revolutions that brings a rotation closest to the expected one, and computes its part about the shaft's axis.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> GetTurn(in Vector3Wide rotation, in Vector3Wide rotationAxis, in Vector<int> hasRotationAxis, in Vector3Wide shaftAxis, in Vector3Wide expectedRotation)
        {
            //After almost exactly a whole number of revolutions, the measured axis is mostly rounding error. The expected one is better then.
            Vector3Wide.Length(expectedRotation, out var expectedAngle);
            Vector3Wide.Scale(expectedRotation, Vector<float>.One / Vector.Max(new Vector<float>(1e-20f), expectedAngle), out var expectedAxis);
            Vector3Wide.ConditionalSelect(hasRotationAxis, rotationAxis, expectedAxis, out var axis);
            Vector3Wide.Subtract(expectedRotation, rotation, out var difference);
            Vector3Wide.Dot(difference, axis, out var missingAngle);
            var revolutions = Vector.Floor(missingAngle * new Vector<float>(1f / MathHelper.TwoPi) + new Vector<float>(0.5f));
            Vector3Wide.Dot(rotation, shaftAxis, out var turn);
            Vector3Wide.Dot(axis, shaftAxis, out var alignment);
            return turn + new Vector<float>(MathHelper.TwoPi) * revolutions * alignment;
        }

        /// <summary>
        /// Computes the turn of a shaft about its axis since the previous call, and stores the current orientation for the next one.
        /// </summary>
        /// <param name="orientation">Orientation of the shaft, relative to whatever its rotation is measured against.</param>
        /// <param name="axis">Spin axis of the shaft in the same space as <paramref name="orientation"/>'s result.</param>
        /// <param name="solvedRotation">Rotation predicted from the angular velocity at the end of the previous solve, which is what moved the shaft. Resolves which whole number of revolutions took place at very high speeds.</param>
        /// <param name="currentRotation">Rotation predicted from the current angular velocity. Only used if the shaft did not move like <paramref name="solvedRotation"/>, because other constraints changed its velocity after that solve.</param>
        /// <param name="previousOrientation">Orientation from the previous call. All zeroes if there was no previous call.</param>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Vector<float> MeasureTurn(in QuaternionWide orientation, in Vector3Wide axis, in Vector3Wide solvedRotation, in Vector3Wide currentRotation, ref QuaternionWide previousOrientation)
        {
            QuaternionWide.Conjugate(previousOrientation, out var inversePrevious);
            QuaternionWide.ConcatenateWithoutOverlap(inversePrevious, orientation, out var change);
            var hasPrevious = Vector.GreaterThan(
                previousOrientation.X * previousOrientation.X + previousOrientation.Y * previousOrientation.Y +
                previousOrientation.Z * previousOrientation.Z + previousOrientation.W * previousOrientation.W, Vector<float>.Zero);
            previousOrientation = orientation;

            //The shaft can swing while it spins, so the whole rotation is measured first: its angle is 2 * atan2(|change.XYZ|, change.W). The sign of the quaternion is irrelevant, so keep W nonnegative.
            //The part of the angular velocity along the shaft's axis stays constant while a constant angular velocity rotates the body,
            //so the turn about the shaft's axis is the part of the rotation vector along it. The twist of the rotation is not the same thing.
            Vector3Wide imaginary;
            var isNegative = Vector.LessThan(change.W, Vector<float>.Zero);
            imaginary.X = Vector.ConditionalSelect(isNegative, -change.X, change.X);
            imaginary.Y = Vector.ConditionalSelect(isNegative, -change.Y, change.Y);
            imaginary.Z = Vector.ConditionalSelect(isNegative, -change.Z, change.Z);
            Vector3Wide.Length(imaginary, out var sine);
            var cosine = Vector.Abs(change.W);
            var useReciprocal = Vector.GreaterThan(sine, cosine);
            var x = Vector.Min(sine, cosine) / Vector.Max(new Vector<float>(1e-20f), Vector.Max(sine, cosine));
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
            var inverseSine = Vector<float>.One / Vector.Max(new Vector<float>(1e-10f), sine);
            Vector3Wide.Scale(imaginary, inverseSine, out var rotationAxis);
            Vector3Wide.Scale(imaginary, new Vector<float>(2f) * Vector.ConditionalSelect(Vector.LessThan(sine, new Vector<float>(1e-10f)), Vector<float>.One, halfTurn * inverseSine), out var rotation);
            var hasRotationAxis = Vector.GreaterThan(sine, new Vector<float>(1e-3f));

            Vector3Wide.Dot(solvedRotation, axis, out var solvedTurn);
            Vector3Wide.Dot(currentRotation, axis, out var currentTurn);
            var turnLikeSolved = GetTurn(rotation, rotationAxis, hasRotationAxis, axis, solvedRotation);
            var turnLikeCurrent = GetTurn(rotation, rotationAxis, hasRotationAxis, axis, currentRotation);
            //The current velocity alone is not enough: if something from the outside changed it since the last timestep, it says nothing about how the shaft got here.
            //If the shaft moved like neither of them, it was moved from the outside rather than by its own velocity. That should not wind up the gears.
            var turn = Vector.ConditionalSelect(IsClose(turnLikeSolved, solvedTurn), turnLikeSolved,
                Vector.ConditionalSelect(IsClose(turnLikeCurrent, currentTurn), turnLikeCurrent, solvedTurn));
            return Vector.ConditionalSelect(hasPrevious, turn, Vector<float>.Zero);
        }
    }
}
