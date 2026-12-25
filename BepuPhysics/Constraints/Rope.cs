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
    /// Point on a body that a <see cref="Rope"/> is attached to or runs through.
    /// </summary>
    public struct RopePoint
    {
        /// <summary>
        /// Position in the local space of the body.
        /// </summary>
        public Vector3 LocalOffset;
        /// <summary>
        /// Index of the body within the constraint, from 0. Negative for unused points at the end of the list.
        /// </summary>
        public int Body;

        public RopePoint(int body, Vector3 localOffset)
        {
            Body = body;
            LocalOffset = localOffset;
        }
    }

    /// <summary>
    /// List of the points of a <see cref="Rope"/>.
    /// </summary>
    public struct RopePoints
    {
        public const int Capacity = 8;

        public RopePoint Point0;
        public RopePoint Point1;
        public RopePoint Point2;
        public RopePoint Point3;
        public RopePoint Point4;
        public RopePoint Point5;
        public RopePoint Point6;
        public RopePoint Point7;

        public RopePoint this[int index]
        {
            readonly get
            {
                CheckIndex(index);
                return Unsafe.Add(ref Unsafe.AsRef(in Point0), index);
            }
            set
            {
                CheckIndex(index);
                Unsafe.Add(ref Point0, index) = value;
            }
        }

        static void CheckIndex(int index)
        {
            if ((uint)index >= Capacity)
                throw new ArgumentOutOfRangeException(nameof(index));
        }

        /// <summary>
        /// Number of points before the first unused one.
        /// </summary>
        public readonly int Count
        {
            get
            {
                var count = 0;
                while (count < Capacity && this[count].Body >= 0)
                    ++count;
                return count;
            }
        }
    }

    /// <summary>
    /// A rope of limited length that is attached to its first and last point and slides freely through all points between them.
    /// Used by <see cref="TwoBodyRope"/>, <see cref="ThreeBodyRope"/> and <see cref="FourBodyRope"/>.
    /// </summary>
    /// <remarks>
    /// <para>The rope can only pull. It keeps the length of the path through all points at or below MaximumLength. Below that it is slack and does nothing.</para>
    /// <para>The whole rope is one constraint with one tension, no matter how often it goes back and forth, so its parts cannot work against each other.
    /// In a block and tackle, the hook is therefore pulled with the tension times the number of rope parts that hold it.</para>
    /// <para>Points between the ends can be rings, wheels, or bends around the edges of a shape. Consecutive points on the same body are connected by a straight line whose length counts.
    /// For a rope that follows an arc, use the two ends of the arc as points and subtract the difference between the arc and the straight line from MaximumLength.
    /// When bends move, appear or disappear, apply a changed description; the accumulated impulses are kept.</para>
    /// <para>Everything that cannot move, including static shapes, can share a single kinematic body. There is no friction in the points.</para>
    /// </remarks>
    public struct Rope
    {
        /// <summary>
        /// Points along the rope. At least two have to be used.
        /// </summary>
        public RopePoints Points;
        /// <summary>
        /// Length of the rope.
        /// </summary>
        public float MaximumLength;
        /// <summary>
        /// Speed at which a winch shortens the rope. Negative values let rope out. 0 for a rope of constant length.
        /// MaximumLength changes in every substep, so the pull is even; it stops at the sum of the minimum lengths. A winch does not keep bodies awake.
        /// </summary>
        public float WindingSpeed;
        /// <summary>
        /// Length of rope behind the first point that does not fit through the second one. If the start of the rope is pulled up to this distance, the rope jams and the rest of it is held there.
        /// 0 if only the attachment point itself gets stuck.
        /// </summary>
        public float MinimumStartLength;
        /// <summary>
        /// Length of rope before the last point that does not fit through the previous one. If the end of the rope is pulled up to this distance, the rope jams and the rest of it is held there.
        /// 0 if only the attachment point itself gets stuck.
        /// </summary>
        public float MinimumEndLength;
        /// <summary>
        /// Stiffness and damping of the rope.
        /// </summary>
        public SpringSettings SpringSettings;

        /// <summary>
        /// Creates a rope.
        /// </summary>
        /// <param name="maximumLength">Length of the rope.</param>
        /// <param name="springSettings">Stiffness and damping of the rope.</param>
        /// <param name="points">Points along the rope, from 2 to <see cref="RopePoints.Capacity"/>.</param>
        public Rope(float maximumLength, in SpringSettings springSettings, params ReadOnlySpan<RopePoint> points)
        {
            if (points.Length < 2 || points.Length > RopePoints.Capacity)
                throw new ArgumentException($"A rope needs from 2 to {RopePoints.Capacity} points.", nameof(points));
            Points = default;
            for (int i = 0; i < RopePoints.Capacity; ++i)
                Points[i] = i < points.Length ? points[i] : new RopePoint(-1, default);
            MaximumLength = maximumLength;
            WindingSpeed = 0;
            MinimumStartLength = 0;
            MinimumEndLength = 0;
            SpringSettings = springSettings;
        }

        [Conditional("DEBUG")]
        readonly void Validate(int bodyCount)
        {
            var count = Points.Count;
            Debug.Assert(count >= 2, "A rope needs at least two points.");
            for (int i = 0; i < RopePoints.Capacity; ++i)
                Debug.Assert(i < count ? Points[i].Body < bodyCount : Points[i].Body < 0, "Rope points must refer to bodies of the constraint, and unused points must come last.");
            Debug.Assert(ConstraintChecker.IsNonnegativeNumber(MaximumLength), "Rope.MaximumLength must be nonnegative.");
            Debug.Assert(ConstraintChecker.IsFiniteNumber(WindingSpeed), "Rope.WindingSpeed must be finite.");
            Debug.Assert(ConstraintChecker.IsNonnegativeNumber(MinimumStartLength) && ConstraintChecker.IsNonnegativeNumber(MinimumEndLength), "Rope minimum lengths must be nonnegative.");
            ConstraintChecker.AssertValid(SpringSettings, nameof(Rope));
        }

        internal readonly void Apply(ref TypeBatch batch, int bundleIndex, int innerIndex, int bodyCount)
        {
            Validate(bodyCount);
            ref var target = ref GetOffsetInstance(ref Buffer<RopePrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            for (int i = 0; i < RopePoints.Capacity; ++i)
            {
                var point = Points[i];
                ref var targetPoint = ref target.Points[i];
                Vector3Wide.WriteFirst(point.LocalOffset, ref targetPoint.LocalOffset);
                GetFirst(ref targetPoint.Body) = point.Body;
            }
            GetFirst(ref target.MaximumLength) = MaximumLength;
            GetFirst(ref target.WindingSpeed) = WindingSpeed;
            GetFirst(ref target.MinimumStartLength) = MinimumStartLength;
            GetFirst(ref target.MinimumEndLength) = MinimumEndLength;
            SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
            GetFirst(ref target.PendingWinding) = 0;
        }

        internal static void Build(ref TypeBatch batch, int bundleIndex, int innerIndex, out Rope rope)
        {
            ref var source = ref GetOffsetInstance(ref Buffer<RopePrestepData>.Get(ref batch.PrestepData, bundleIndex), innerIndex);
            rope.Points = default;
            for (int i = 0; i < RopePoints.Capacity; ++i)
            {
                ref var sourcePoint = ref source.Points[i];
                Vector3Wide.ReadFirst(sourcePoint.LocalOffset, out var localOffset);
                rope.Points[i] = new RopePoint(GetFirst(ref sourcePoint.Body), localOffset);
            }
            rope.MaximumLength = GetFirst(ref source.MaximumLength);
            rope.WindingSpeed = GetFirst(ref source.WindingSpeed);
            rope.MinimumStartLength = GetFirst(ref source.MinimumStartLength);
            rope.MinimumEndLength = GetFirst(ref source.MinimumEndLength);
            SpringSettingsWide.ReadFirst(source.SpringSettings, out rope.SpringSettings);
        }
    }

    /// <summary>
    /// A <see cref="Constraints.Rope"/> between points on two bodies.
    /// </summary>
    public struct TwoBodyRope : ITwoBodyConstraintDescription<TwoBodyRope>
    {
        public Rope Rope;

        public TwoBodyRope(in Rope rope) => Rope = rope;

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                return TwoBodyRopeTypeProcessor.BatchTypeId;
            }
        }

        public static Type TypeProcessorType => typeof(TwoBodyRopeTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new TwoBodyRopeTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            Rope.Apply(ref batch, bundleIndex, innerIndex, 2);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out TwoBodyRope description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            Rope.Build(ref batch, bundleIndex, innerIndex, out description.Rope);
        }
    }

    /// <summary>
    /// A <see cref="Constraints.Rope"/> between points on three bodies, for example a ceiling, a hook and the object that the free end is attached to.
    /// </summary>
    public struct ThreeBodyRope : IThreeBodyConstraintDescription<ThreeBodyRope>
    {
        public Rope Rope;

        public ThreeBodyRope(in Rope rope) => Rope = rope;

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                return ThreeBodyRopeTypeProcessor.BatchTypeId;
            }
        }

        public static Type TypeProcessorType => typeof(ThreeBodyRopeTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new ThreeBodyRopeTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            Rope.Apply(ref batch, bundleIndex, innerIndex, 3);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out ThreeBodyRope description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            Rope.Build(ref batch, bundleIndex, innerIndex, out description.Rope);
        }
    }

    /// <summary>
    /// A <see cref="Constraints.Rope"/> between points on four bodies.
    /// </summary>
    public struct FourBodyRope : IFourBodyConstraintDescription<FourBodyRope>
    {
        public Rope Rope;

        public FourBodyRope(in Rope rope) => Rope = rope;

        public static int ConstraintTypeId
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get
            {
                return FourBodyRopeTypeProcessor.BatchTypeId;
            }
        }

        public static Type TypeProcessorType => typeof(FourBodyRopeTypeProcessor);
        public static TypeProcessor CreateTypeProcessor() => new FourBodyRopeTypeProcessor();

        public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            Rope.Apply(ref batch, bundleIndex, innerIndex, 4);
        }

        public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out FourBodyRope description)
        {
            Debug.Assert(ConstraintTypeId == batch.TypeId, "The type batch passed to the description must match the description's expected type.");
            Rope.Build(ref batch, bundleIndex, innerIndex, out description.Rope);
        }
    }

    public struct RopePointWide
    {
        public Vector3Wide LocalOffset;
        public Vector<int> Body;
    }

    [InlineArray(RopePoints.Capacity)]
    public struct RopePointsWide
    {
        RopePointWide first;
    }

    public struct RopePrestepData
    {
        public RopePointsWide Points;
        public Vector<float> MaximumLength;
        public Vector<float> WindingSpeed;
        public Vector<float> MinimumStartLength;
        public Vector<float> MinimumEndLength;
        public SpringSettingsWide SpringSettings;
        //1 from the warm start until the first iteration of the same substep, 0 otherwise.
        public Vector<float> PendingWinding;
    }

    /// <summary>
    /// Impulses of a <see cref="Rope"/>. Divided by the substep duration, the tension is Rope + EndJam at the start of the rope and Rope + StartJam at its end.
    /// </summary>
    public struct RopeAccumulatedImpulses
    {
        /// <summary>
        /// Impulse of the freely sliding rope.
        /// </summary>
        public Vector<float> Rope;
        /// <summary>
        /// Additional impulse in everything but the first part of the rope while its start is jammed in the second point.
        /// </summary>
        public Vector<float> StartJam;
        /// <summary>
        /// Additional impulse in everything but the last part of the rope while its end is jammed in the second to last point.
        /// </summary>
        public Vector<float> EndJam;
    }

    /// <summary>
    /// Body of a rope, along with the jacobians of the rows that act on it.
    /// </summary>
    struct RopeBody
    {
        public Vector3Wide Position;
        public QuaternionWide Orientation;
        public BodyInertiaWide Inertia;
        public BodyVelocityWide Velocity;
        public RopeJacobians Jacobians;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Load(in Vector3Wide position, in QuaternionWide orientation, in BodyInertiaWide inertia, in BodyVelocityWide velocity)
        {
            Position = position;
            Orientation = orientation;
            Inertia = inertia;
            Velocity = velocity;
            Jacobians = default;
        }
    }

    struct RopeJacobian
    {
        public Vector3Wide Linear;
        public Vector3Wide Angular;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Add(in Vector3Wide linear, in Vector3Wide angular, in Vector<int> mask)
        {
            Linear += Vector3Wide.ConditionalSelect(mask, linear, default);
            Angular += Vector3Wide.ConditionalSelect(mask, angular, default);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static RopeJacobian operator -(in RopeJacobian a, in RopeJacobian b)
        {
            RopeJacobian result;
            result.Linear = a.Linear - b.Linear;
            result.Angular = a.Angular - b.Angular;
            return result;
        }
    }

    struct RopeJacobians
    {
        public RopeJacobian Rope;
        public RopeJacobian StartJam;
        public RopeJacobian EndJam;
    }

    struct RopeLengths
    {
        public Vector<float> Rope;
        public Vector<float> StartJam;
        public Vector<float> EndJam;
    }

    /// <summary>
    /// The math that ropes with any number of bodies share.
    /// </summary>
    static class RopeRows
    {
        //Rope row:      length of all parts <= maximumLength
        //Start jam row: length of all parts but the first <= maximumLength - minimumStartLength
        //End jam row:   length of all parts but the last <= maximumLength - minimumEndLength
        //Without the jam rows, a load could pull a light end through the point next to it, where the direction of the rope flips and the rope would be longer than it is.
        //All rows only pull, so nothing stops an end that flies past that point by itself, just like with a real rope.

        /// <summary>
        /// Measures the rope and computes the jacobians, which point along decreasing length.
        /// </summary>
        static void ComputePath(ref RopePrestepData prestep, Span<RopeBody> bodies, out RopeLengths lengths)
        {
            Unsafe.SkipInit(out Vector3Wide previousOffset);
            Unsafe.SkipInit(out Vector3Wide previousPosition);
            var origin = bodies[0].Position;
            var length = Vector<float>.Zero;
            var firstLength = Vector<float>.Zero;
            var lastLength = Vector<float>.Zero;
            //Until the end of the loop, the jacobians of the jam rows contain only the first and the last part of the rope.
            for (int i = 0; i < RopePoints.Capacity; ++i)
            {
                ref var point = ref prestep.Points[i];
                var isUsed = Vector.GreaterThanOrEqual(point.Body, Vector<int>.Zero);
                if (Vector.EqualsAll(isUsed, Vector<int>.Zero))
                    break;
                var bodyPosition = bodies[0].Position;
                var bodyOrientation = bodies[0].Orientation;
                for (int j = 1; j < bodies.Length; ++j)
                {
                    var isOnBody = Vector.Equals(point.Body, new Vector<int>(j));
                    bodyPosition = Vector3Wide.ConditionalSelect(isOnBody, bodies[j].Position, bodyPosition);
                    bodyOrientation = QuaternionWide.ConditionalSelect(isOnBody, bodies[j].Orientation, bodyOrientation);
                }
                QuaternionWide.TransformWithoutOverlap(point.LocalOffset, bodyOrientation, out var offset);
                var position = (bodyPosition - origin) + offset;
                if (i > 0)
                {
                    var previousBody = prestep.Points[i - 1].Body;
                    var toNext = position - previousPosition;
                    Vector3Wide.Length(toNext, out var distance);
                    //A rope between points on the same body has a length, but cannot move anything. If the points are in the same place, there is no direction to pull in.
                    var canPull = Vector.AndNot(isUsed, Vector.Equals(point.Body, previousBody)) & Vector.GreaterThan(distance, new Vector<float>(1e-9f));
                    var direction = Vector3Wide.ConditionalSelect(canPull, toNext * (Vector<float>.One / distance), default);
                    distance = Vector.ConditionalSelect(isUsed, distance, Vector<float>.Zero);
                    var isLast = isUsed;
                    if (i + 1 < RopePoints.Capacity)
                        isLast &= Vector.LessThan(prestep.Points[i + 1].Body, Vector<int>.Zero);
                    length += distance;
                    if (i == 1)
                        firstLength = distance;
                    lastLength = Vector.ConditionalSelect(isLast, distance, lastLength);

                    var reverse = -direction;
                    Vector3Wide.CrossWithoutOverlap(previousOffset, direction, out var previousAngular);
                    Vector3Wide.CrossWithoutOverlap(offset, reverse, out var angular);
                    for (int j = 0; j < bodies.Length; ++j)
                    {
                        ref var jacobians = ref bodies[j].Jacobians;
                        var isPrevious = Vector.Equals(previousBody, new Vector<int>(j));
                        var isNext = Vector.Equals(point.Body, new Vector<int>(j));
                        jacobians.Rope.Add(direction, previousAngular, isPrevious);
                        jacobians.Rope.Add(reverse, angular, isNext);
                        if (i == 1)
                        {
                            jacobians.StartJam.Add(direction, previousAngular, isPrevious);
                            jacobians.StartJam.Add(reverse, angular, isNext);
                        }
                        jacobians.EndJam.Add(direction, previousAngular, isPrevious & isLast);
                        jacobians.EndJam.Add(reverse, angular, isNext & isLast);
                    }
                }
                previousOffset = offset;
                previousPosition = position;
            }
            for (int j = 0; j < bodies.Length; ++j)
            {
                ref var jacobians = ref bodies[j].Jacobians;
                jacobians.StartJam = jacobians.Rope - jacobians.StartJam;
                jacobians.EndJam = jacobians.Rope - jacobians.EndJam;
            }
            lengths.Rope = length;
            lengths.StartJam = length - firstLength;
            lengths.EndJam = length - lastLength;
        }

        static void ApplyImpulses(Span<RopeBody> bodies, in RopeAccumulatedImpulses impulses)
        {
            for (int i = 0; i < bodies.Length; ++i)
            {
                ref var body = ref bodies[i];
                ref var jacobians = ref body.Jacobians;
                var linear = jacobians.Rope.Linear * impulses.Rope + jacobians.StartJam.Linear * impulses.StartJam + jacobians.EndJam.Linear * impulses.EndJam;
                var angular = jacobians.Rope.Angular * impulses.Rope + jacobians.StartJam.Angular * impulses.StartJam + jacobians.EndJam.Angular * impulses.EndJam;
                body.Velocity.Linear += linear * body.Inertia.InverseMass;
                body.Velocity.Angular += angular * body.Inertia.InverseInertiaTensor;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> ComputeImpulse(in Vector<float> error, in Vector<float> velocity, in Vector<float> inverseEffectiveMass, float inverseDt,
            in Vector<float> positionErrorToVelocity, in Vector<float> effectiveMassCFMScale, in Vector<float> softnessImpulseScale, ref Vector<float> accumulatedImpulse)
        {
            //Some rows may not be able to move anything, for example the jam rows of a rope without bends.
            var effectiveMass = Vector.ConditionalSelect(Vector.GreaterThan(inverseEffectiveMass, new Vector<float>(1e-18f)), effectiveMassCFMScale / inverseEffectiveMass, Vector<float>.Zero);
            InequalityHelpers.ComputeBiasVelocity(error, positionErrorToVelocity, inverseDt, out var biasVelocity);
            var csi = effectiveMass * (biasVelocity - velocity) - accumulatedImpulse * softnessImpulseScale;
            InequalityHelpers.ClampPositive(ref accumulatedImpulse, ref csi);
            return csi;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> Dot(in RopeJacobian a, in RopeJacobian b)
        {
            Vector3Wide.Dot(a.Linear, b.Linear, out var linear);
            Vector3Wide.Dot(a.Angular, b.Angular, out var angular);
            return linear + angular;
        }

        public static void WarmStart(ref RopePrestepData prestep, in RopeAccumulatedImpulses accumulatedImpulses, Span<RopeBody> bodies)
        {
            //The warm start runs exactly once per substep, but only the solve knows how long the substep is.
            prestep.PendingWinding = Vector<float>.One;
            ComputePath(ref prestep, bodies, out _);
            ApplyImpulses(bodies, accumulatedImpulses);
        }

        public static void Solve(ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, float dt, float inverseDt, Span<RopeBody> bodies)
        {
            ComputePath(ref prestep, bodies, out var lengths);

            //J * M^-1 * JT of all rows, and the speeds at which their lengths decrease.
            Vector<float> ropeRope = default, startStart = default, endEnd = default, ropeStart = default, ropeEnd = default, startEnd = default;
            Vector<float> ropeVelocity = default, startVelocity = default, endVelocity = default;
            for (int i = 0; i < bodies.Length; ++i)
            {
                ref var body = ref bodies[i];
                ref var jacobians = ref body.Jacobians;
                RopeJacobian rope, start, velocity;
                rope.Linear = jacobians.Rope.Linear * body.Inertia.InverseMass;
                rope.Angular = jacobians.Rope.Angular * body.Inertia.InverseInertiaTensor;
                start.Linear = jacobians.StartJam.Linear * body.Inertia.InverseMass;
                start.Angular = jacobians.StartJam.Angular * body.Inertia.InverseInertiaTensor;
                RopeJacobian end;
                end.Linear = jacobians.EndJam.Linear * body.Inertia.InverseMass;
                end.Angular = jacobians.EndJam.Angular * body.Inertia.InverseInertiaTensor;
                velocity.Linear = body.Velocity.Linear;
                velocity.Angular = body.Velocity.Angular;
                ropeRope += Dot(rope, jacobians.Rope);
                ropeStart += Dot(rope, jacobians.StartJam);
                ropeEnd += Dot(rope, jacobians.EndJam);
                startStart += Dot(start, jacobians.StartJam);
                startEnd += Dot(start, jacobians.EndJam);
                endEnd += Dot(end, jacobians.EndJam);
                ropeVelocity += Dot(velocity, jacobians.Rope);
                startVelocity += Dot(velocity, jacobians.StartJam);
                endVelocity += Dot(velocity, jacobians.EndJam);
            }

            var woundLength = prestep.MaximumLength - prestep.WindingSpeed * new Vector<float>(dt) * prestep.PendingWinding;
            var shortestLength = Vector.Min(prestep.MaximumLength, prestep.MinimumStartLength + prestep.MinimumEndLength);
            prestep.MaximumLength = Vector.Max(woundLength, shortestLength);
            prestep.PendingWinding = Vector<float>.Zero;

            //Solve one row after the other, with the velocity changes that the previous ones caused.
            SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out var positionErrorToVelocity, out var effectiveMassCFMScale, out var softnessImpulseScale);
            RopeAccumulatedImpulses change;
            var error = lengths.StartJam + prestep.MinimumStartLength - prestep.MaximumLength;
            change.StartJam = ComputeImpulse(error, startVelocity, startStart, inverseDt, positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, ref accumulatedImpulses.StartJam);

            error = lengths.EndJam + prestep.MinimumEndLength - prestep.MaximumLength;
            endVelocity += startEnd * change.StartJam;
            change.EndJam = ComputeImpulse(error, endVelocity, endEnd, inverseDt, positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, ref accumulatedImpulses.EndJam);

            error = lengths.Rope - prestep.MaximumLength;
            ropeVelocity += ropeStart * change.StartJam + ropeEnd * change.EndJam;
            change.Rope = ComputeImpulse(error, ropeVelocity, ropeRope, inverseDt, positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, ref accumulatedImpulses.Rope);

            ApplyImpulses(bodies, change);
        }
    }

    [InlineArray(2)]
    struct TwoRopeBodies
    {
        RopeBody first;
    }

    [InlineArray(3)]
    struct ThreeRopeBodies
    {
        RopeBody first;
    }

    [InlineArray(4)]
    struct FourRopeBodies
    {
        RopeBody first;
    }

    public struct TwoBodyRopeFunctions : ITwoBodyConstraintFunctions<RopePrestepData, RopeAccumulatedImpulses>
    {
        public static void WarmStart(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            Unsafe.SkipInit(out TwoRopeBodies bodies);
            bodies[0].Load(positionA, orientationA, inertiaA, wsvA);
            bodies[1].Load(positionB, orientationB, inertiaB, wsvB);
            RopeRows.WarmStart(ref prestep, accumulatedImpulses, bodies);
            wsvA = bodies[0].Velocity;
            wsvB = bodies[1].Velocity;
        }

        public static void Solve(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, float dt, float inverseDt,
            ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB)
        {
            Unsafe.SkipInit(out TwoRopeBodies bodies);
            bodies[0].Load(positionA, orientationA, inertiaA, wsvA);
            bodies[1].Load(positionB, orientationB, inertiaB, wsvB);
            RopeRows.Solve(ref prestep, ref accumulatedImpulses, dt, inverseDt, bodies);
            wsvA = bodies[0].Velocity;
            wsvB = bodies[1].Velocity;
        }

        public static bool RequiresIncrementalSubstepUpdates => false;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, ref RopePrestepData prestepData) { }
    }

    public struct ThreeBodyRopeFunctions : IThreeBodyConstraintFunctions<RopePrestepData, RopeAccumulatedImpulses>
    {
        public static void WarmStart(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC)
        {
            Unsafe.SkipInit(out ThreeRopeBodies bodies);
            bodies[0].Load(positionA, orientationA, inertiaA, wsvA);
            bodies[1].Load(positionB, orientationB, inertiaB, wsvB);
            bodies[2].Load(positionC, orientationC, inertiaC, wsvC);
            RopeRows.WarmStart(ref prestep, accumulatedImpulses, bodies);
            wsvA = bodies[0].Velocity;
            wsvB = bodies[1].Velocity;
            wsvC = bodies[2].Velocity;
        }

        public static void Solve(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC, float dt, float inverseDt,
            ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC)
        {
            Unsafe.SkipInit(out ThreeRopeBodies bodies);
            bodies[0].Load(positionA, orientationA, inertiaA, wsvA);
            bodies[1].Load(positionB, orientationB, inertiaB, wsvB);
            bodies[2].Load(positionC, orientationC, inertiaC, wsvC);
            RopeRows.Solve(ref prestep, ref accumulatedImpulses, dt, inverseDt, bodies);
            wsvA = bodies[0].Velocity;
            wsvB = bodies[1].Velocity;
            wsvC = bodies[2].Velocity;
        }

        public static bool RequiresIncrementalSubstepUpdates => false;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, in BodyVelocityWide wsvC, ref RopePrestepData prestepData) { }
    }

    public struct FourBodyRopeFunctions : IFourBodyConstraintFunctions<RopePrestepData, RopeAccumulatedImpulses>
    {
        public static void WarmStart(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            in Vector3Wide positionD, in QuaternionWide orientationD, in BodyInertiaWide inertiaD,
            ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC, ref BodyVelocityWide wsvD)
        {
            Unsafe.SkipInit(out FourRopeBodies bodies);
            bodies[0].Load(positionA, orientationA, inertiaA, wsvA);
            bodies[1].Load(positionB, orientationB, inertiaB, wsvB);
            bodies[2].Load(positionC, orientationC, inertiaC, wsvC);
            bodies[3].Load(positionD, orientationD, inertiaD, wsvD);
            RopeRows.WarmStart(ref prestep, accumulatedImpulses, bodies);
            wsvA = bodies[0].Velocity;
            wsvB = bodies[1].Velocity;
            wsvC = bodies[2].Velocity;
            wsvD = bodies[3].Velocity;
        }

        public static void Solve(
            in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA,
            in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB,
            in Vector3Wide positionC, in QuaternionWide orientationC, in BodyInertiaWide inertiaC,
            in Vector3Wide positionD, in QuaternionWide orientationD, in BodyInertiaWide inertiaD, float dt, float inverseDt,
            ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, ref BodyVelocityWide wsvA, ref BodyVelocityWide wsvB, ref BodyVelocityWide wsvC, ref BodyVelocityWide wsvD)
        {
            Unsafe.SkipInit(out FourRopeBodies bodies);
            bodies[0].Load(positionA, orientationA, inertiaA, wsvA);
            bodies[1].Load(positionB, orientationB, inertiaB, wsvB);
            bodies[2].Load(positionC, orientationC, inertiaC, wsvC);
            bodies[3].Load(positionD, orientationD, inertiaD, wsvD);
            RopeRows.Solve(ref prestep, ref accumulatedImpulses, dt, inverseDt, bodies);
            wsvA = bodies[0].Velocity;
            wsvB = bodies[1].Velocity;
            wsvC = bodies[2].Velocity;
            wsvD = bodies[3].Velocity;
        }

        public static bool RequiresIncrementalSubstepUpdates => false;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide wsvA, in BodyVelocityWide wsvB, in BodyVelocityWide wsvC, in BodyVelocityWide wsvD, ref RopePrestepData prestepData) { }
    }

    /// <summary>
    /// Handles the solve iterations of a bunch of ropes between two bodies.
    /// </summary>
    public class TwoBodyRopeTypeProcessor : TwoBodyTypeProcessor<RopePrestepData, RopeAccumulatedImpulses, TwoBodyRopeFunctions, AccessAll, AccessAll, AccessAll, AccessAll>
    {
        public const int BatchTypeId = 62;
    }

    /// <summary>
    /// Handles the solve iterations of a bunch of ropes between three bodies.
    /// </summary>
    public class ThreeBodyRopeTypeProcessor : ThreeBodyTypeProcessor<RopePrestepData, RopeAccumulatedImpulses, ThreeBodyRopeFunctions, AccessAll, AccessAll, AccessAll, AccessAll, AccessAll, AccessAll>
    {
        public const int BatchTypeId = 63;
    }

    /// <summary>
    /// Handles the solve iterations of a bunch of ropes between four bodies.
    /// </summary>
    public class FourBodyRopeTypeProcessor : FourBodyTypeProcessor<RopePrestepData, RopeAccumulatedImpulses, FourBodyRopeFunctions,
        AccessAll, AccessAll, AccessAll, AccessAll, AccessAll, AccessAll, AccessAll, AccessAll>
    {
        public const int BatchTypeId = 64;
    }
}
