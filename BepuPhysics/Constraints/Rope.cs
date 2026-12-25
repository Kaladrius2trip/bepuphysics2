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
    /// When bends move, appear or disappear, apply a changed description; the accumulated impulses are kept. A winch changes MaximumLength, so start from the current description of the solver if there is one.</para>
    /// <para>A free body that is much lighter than the load it guides needs short substeps, because the rope pulls it back into line with the force of the whole load.
    /// With a single such ring, a load of 100 times its mass works with one substep at 60 Hz, and 1000 times with eight. Attach fixed pulleys to a kinematic body instead of using light bodies.</para>
    /// <para>Everything that cannot move, including static shapes, can share a single kinematic body. There is no friction in the points.</para>
    /// </remarks>
    public struct Rope
    {
        /// <summary>
        /// Points along the rope. At least two have to be used. Unused ones need a negative body index, which the constructor takes care of.
        /// </summary>
        public RopePoints Points;
        /// <summary>
        /// Length of the rope.
        /// </summary>
        public float MaximumLength;
        /// <summary>
        /// Speed at which a winch shortens the rope. Negative values let rope out. 0 for a rope of constant length.
        /// MaximumLength changes in every substep, so the pull is even. It stops when the rope cannot get shorter, for example at the sum of the minimum lengths and the parts between points on the same body.
        /// A winch does not keep bodies awake.
        /// </summary>
        public float WindingSpeed;
        /// <summary>
        /// Tension above which a winch stops pulling and only holds the rope. Without a limit, the stretch and the tension keep growing while the load is stuck, and are released at once when it comes free.
        /// If the load hits something, the winch gives back a little of what it just took in, but it does not let a heavy load down.
        /// Does not matter for a rope of constant length or one that is let out.
        /// </summary>
        public float MaximumWindingForce;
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
            MaximumWindingForce = float.MaxValue;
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
            Debug.Assert(ConstraintChecker.IsNonnegativeNumber(MaximumWindingForce), "Rope.MaximumWindingForce must be nonnegative.");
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
            GetFirst(ref target.MaximumWindingForce) = MaximumWindingForce;
            GetFirst(ref target.MinimumStartLength) = MinimumStartLength;
            GetFirst(ref target.MinimumEndLength) = MinimumEndLength;
            SpringSettingsWide.WriteFirst(SpringSettings, ref target.SpringSettings);
            GetFirst(ref target.Winding) = 0;
            GetFirst(ref target.ReversibleWinding) = 0;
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
            rope.MaximumWindingForce = GetFirst(ref source.MaximumWindingForce);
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
        public Vector<float> MaximumWindingForce;
        public Vector<float> MinimumStartLength;
        public Vector<float> MinimumEndLength;
        public SpringSettingsWide SpringSettings;
        //Length that the winch takes in during the current substep. MaximumLength already contains it.
        public Vector<float> Winding;
        //Length that the winch took in and may give back. At most what a load needs that bounces off a stop: twice the stretch at the maximum force and the way at full speed within the time that the spring needs to react.
        public Vector<float> ReversibleWinding;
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
        /// <summary>
        /// Additional impulse in everything between the second and the second to last point while both ends are jammed.
        /// </summary>
        public Vector<float> BothJam;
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
        public RopeJacobian BothJam;
    }

    struct RopeLengths
    {
        public Vector<float> Rope;
        public Vector<float> StartJam;
        public Vector<float> EndJam;
        public Vector<float> BothJam;
        /// <summary>Length that a winch cannot get below, because of the minimum lengths and the parts between points on the same body.</summary>
        public Vector<float> Shortest;
    }

    /// <summary>
    /// Straight part of a rope from one point to the next.
    /// </summary>
    struct RopePart
    {
        public Vector3Wide Direction;
        /// <summary>Zero if the part cannot pull.</summary>
        public Vector<float> InverseLength;
        /// <summary>Zero if the part cannot pull.</summary>
        public Vector<float> Length;
        public Vector3Wide PreviousOffset;
        public Vector3Wide Offset;
    }

    [InlineArray(RopePoints.Capacity - 1)]
    struct RopeParts
    {
        RopePart first;
    }

    /// <summary>
    /// What a body does to the length of a row while it moves with the velocity that a unit impulse causes.
    /// </summary>
    struct RopeMotion
    {
        /// <summary>Second derivative of the length.</summary>
        public Vector<float> Curvature;
        /// <summary>Inverse of the time in which the first part vanishes.</summary>
        public Vector<float> FastestApproach;
    }

    enum RopeRow
    {
        Rope,
        StartJam,
        EndJam,
        BothJam
    }

    /// <summary>
    /// The math that ropes with any number of bodies share.
    /// </summary>
    static class RopeRows
    {
        //Rope row:      length of all parts <= maximumLength
        //Start jam row: length of all parts but the first <= maximumLength - minimumStartLength
        //End jam row:   length of all parts but the last <= maximumLength - minimumEndLength
        //Both jam row:  length of all parts but the first and the last <= maximumLength - minimumStartLength - minimumEndLength
        //The last one only says something new if both minimum lengths are positive. It needs at least four points.
        //Without the jam rows, a load could pull a light end through the point next to it, where the direction of the rope flips and the rope would be longer than it is.
        //All rows only pull, so nothing stops an end that flies past that point by itself, just like with a real rope.

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<int> CanJamAtBothEnds(ref RopePrestepData prestep) => Vector.GreaterThanOrEqual(prestep.Points[3].Body, Vector<int>.Zero) &
            Vector.GreaterThan(prestep.MinimumStartLength, Vector<float>.Zero) & Vector.GreaterThan(prestep.MinimumEndLength, Vector<float>.Zero);

        /// <summary>
        /// Measures the rope and computes the jacobians, which point along decreasing length.
        /// </summary>
        static void ComputePath(ref RopePrestepData prestep, Span<RopeBody> bodies, in Vector<int> canJamAtBothEnds, out RopeLengths lengths, out RopeParts parts)
        {
            Unsafe.SkipInit(out Vector3Wide previousOffset);
            Unsafe.SkipInit(out Vector3Wide previousPosition);
            Unsafe.SkipInit(out parts);
            var origin = bodies[0].Position;
            var length = Vector<float>.Zero;
            var firstLength = Vector<float>.Zero;
            var lastLength = Vector<float>.Zero;
            var middleLength = Vector<float>.Zero;
            var canAnyJamAtBothEnds = Vector.EqualsAny(canJamAtBothEnds, Vector<int>.AllBitsSet);
            var shortestLength = prestep.MinimumStartLength + prestep.MinimumEndLength;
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
                    var isFixed = Vector.Equals(point.Body, previousBody);
                    var canPull = Vector.AndNot(isUsed, isFixed) & Vector.GreaterThan(distance, new Vector<float>(1e-9f));
                    var inverseDistance = Vector.ConditionalSelect(canPull, Vector<float>.One / distance, Vector<float>.Zero);
                    var direction = Vector3Wide.ConditionalSelect(canPull, toNext * inverseDistance, default);
                    distance = Vector.ConditionalSelect(isUsed, distance, Vector<float>.Zero);
                    var isLast = isUsed;
                    if (i + 1 < RopePoints.Capacity)
                        isLast &= Vector.LessThan(prestep.Points[i + 1].Body, Vector<int>.Zero);
                    length += distance;
                    //The minimum length at an end can be a piece of a part that cannot get shorter anyway.
                    var fixedLength = distance;
                    if (i == 1)
                    {
                        firstLength = distance;
                        fixedLength -= Vector.Min(distance, prestep.MinimumStartLength);
                    }
                    fixedLength -= Vector.ConditionalSelect(isLast, Vector.Min(fixedLength, prestep.MinimumEndLength), Vector<float>.Zero);
                    shortestLength += Vector.ConditionalSelect(isFixed, fixedLength, Vector<float>.Zero);
                    lastLength = Vector.ConditionalSelect(isLast, distance, lastLength);

                    ref var part = ref parts[i - 1];
                    part.Direction = direction;
                    part.InverseLength = inverseDistance;
                    part.Length = Vector.ConditionalSelect(canPull, distance, Vector<float>.Zero);
                    part.PreviousOffset = previousOffset;
                    part.Offset = offset;

                    var isInMiddle = i > 1 && canAnyJamAtBothEnds ? Vector.AndNot(isUsed & canJamAtBothEnds, isLast) : Vector<int>.Zero;
                    middleLength += Vector.ConditionalSelect(isInMiddle, distance, Vector<float>.Zero);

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
                        if (i > 1 && canAnyJamAtBothEnds)
                        {
                            jacobians.BothJam.Add(direction, previousAngular, isPrevious & isInMiddle);
                            jacobians.BothJam.Add(reverse, angular, isNext & isInMiddle);
                        }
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
            lengths.BothJam = middleLength;
            lengths.Shortest = shortestLength;
        }

        static void ApplyImpulses(Span<RopeBody> bodies, in RopeAccumulatedImpulses impulses)
        {
            for (int i = 0; i < bodies.Length; ++i)
            {
                ref var body = ref bodies[i];
                ref var jacobians = ref body.Jacobians;
                var linear = jacobians.Rope.Linear * impulses.Rope + jacobians.StartJam.Linear * impulses.StartJam + jacobians.EndJam.Linear * impulses.EndJam +
                    jacobians.BothJam.Linear * impulses.BothJam;
                var angular = jacobians.Rope.Angular * impulses.Rope + jacobians.StartJam.Angular * impulses.StartJam + jacobians.EndJam.Angular * impulses.EndJam +
                    jacobians.BothJam.Angular * impulses.BothJam;
                body.Velocity.Linear += linear * body.Inertia.InverseMass;
                body.Velocity.Angular += angular * body.Inertia.InverseInertiaTensor;
            }
        }

        /// <summary>
        /// Adds what one end of a part does to the length of the part if only the body at that end moves with the velocity that a unit impulse causes.
        /// If the body at the other end can move too, it gives way, so the part does not hold anything back.
        /// </summary>
        /// <param name="direction">Direction from the other end.</param>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void AddMotion(in Vector<int> pointBody, in Vector<int> otherBody, in Vector3Wide offset, in Vector3Wide direction, in Vector<float> inverseLength, in Vector<int> isInRow,
            Span<RopeBody> bodies, Span<RopeJacobian> responses, Span<RopeMotion> motions)
        {
            var response = responses[0];
            var otherInverseMass = bodies[0].Inertia.InverseMass;
            for (int i = 1; i < responses.Length; ++i)
            {
                var isOnBody = Vector.Equals(pointBody, new Vector<int>(i));
                response.Linear = Vector3Wide.ConditionalSelect(isOnBody, responses[i].Linear, response.Linear);
                response.Angular = Vector3Wide.ConditionalSelect(isOnBody, responses[i].Angular, response.Angular);
                otherInverseMass = Vector.ConditionalSelect(Vector.Equals(otherBody, new Vector<int>(i)), bodies[i].Inertia.InverseMass, otherInverseMass);
            }
            var isHeld = isInRow & Vector.Equals(otherInverseMass, Vector<float>.Zero);
            //Points that move across the part make it longer, and points that move around their bodies accelerate towards them.
            Vector3Wide.CrossWithoutOverlap(response.Angular, offset, out var swing);
            Vector3Wide.CrossWithoutOverlap(response.Angular, swing, out var acceleration);
            var velocity = response.Linear + swing;
            Vector3Wide.CrossWithoutOverlap(velocity, direction, out var across);
            Vector3Wide.Dot(across, across, out var acrossSquared);
            Vector3Wide.Dot(acceleration, direction, out var swingCurvature);
            Vector3Wide.Dot(velocity, direction, out var speed);
            var curvature = acrossSquared * inverseLength + swingCurvature;
            var approach = -speed * inverseLength;
            for (int i = 0; i < motions.Length; ++i)
            {
                ref var motion = ref motions[i];
                var isOnBody = Vector.Equals(pointBody, new Vector<int>(i)) & isHeld;
                motion.Curvature += Vector.ConditionalSelect(isOnBody, curvature, Vector<float>.Zero);
                motion.FastestApproach = Vector.Max(motion.FastestApproach, Vector.ConditionalSelect(isOnBody, approach, Vector<float>.Zero));
            }
        }

        /// <summary>
        /// Estimates how much shorter the bodies could make a row if each of them moved as its impulse pushes it.
        /// </summary>
        /// <param name="beforeStraight">Shortening until the parts are straight.</param>
        /// <param name="beforeStop">Shortening until the parts are straight or one of them vanishes.</param>
        /// <remarks>
        /// A ring that the rope pulls straight has less and less leverage. If nothing else can give way, making the rope shorter would take any speed, or be impossible.
        /// The curvature tells where the rope is shortest. A load that is simply pulled along the rope has none, so it can make the rope as short as necessary.
        /// The results are slightly negative for a straight rope, because holding a load with it would take an infinite tension.
        /// </remarks>
        static void ComputePossibleShortening(ref RopePrestepData prestep, ref RopeParts parts, Span<RopeBody> bodies,
            Span<RopeJacobian> responses, RopeRow row, out Vector<float> beforeStraight, out Vector<float> beforeStop)
        {
            Span<RopeMotion> motions = stackalloc RopeMotion[bodies.Length];
            for (int i = 0; i < motions.Length; ++i)
                motions[i] = default;
            //Parts that cannot move do not matter for the margin.
            var length = Vector<float>.Zero;
            for (int i = row == RopeRow.StartJam || row == RopeRow.BothJam ? 1 : 0; i < RopePoints.Capacity - 1; ++i)
            {
                var isInRow = Vector.GreaterThanOrEqual(prestep.Points[i + 1].Body, Vector<int>.Zero);
                if (row == RopeRow.EndJam || row == RopeRow.BothJam)
                    isInRow = i + 2 < RopePoints.Capacity ? Vector.GreaterThanOrEqual(prestep.Points[i + 2].Body, Vector<int>.Zero) : Vector<int>.Zero;
                if (Vector.EqualsAll(isInRow, Vector<int>.Zero))
                    break;
                ref var part = ref parts[i];
                length += Vector.ConditionalSelect(isInRow, part.Length, Vector<float>.Zero);
                AddMotion(prestep.Points[i].Body, prestep.Points[i + 1].Body, part.PreviousOffset, -part.Direction, part.InverseLength, isInRow, bodies, responses, motions);
                AddMotion(prestep.Points[i + 1].Body, prestep.Points[i].Body, part.Offset, part.Direction, part.InverseLength, isInRow, bodies, responses, motions);
            }
            var margin = new Vector<float>(1e-5f) * length;
            beforeStraight = -margin;
            beforeStop = -margin;
            for (int i = 0; i < bodies.Length; ++i)
            {
                ref var jacobians = ref bodies[i].Jacobians;
                var response = Dot(responses[i], row == RopeRow.Rope ? jacobians.Rope : row == RopeRow.StartJam ? jacobians.StartJam : row == RopeRow.EndJam ? jacobians.EndJam : jacobians.BothJam);
                var straight = new Vector<float>(0.5f) * response * response / Vector.Max(motions[i].Curvature, new Vector<float>(1e-18f));
                beforeStraight += straight;
                beforeStop += Vector.Min(straight, response / Vector.Max(motions[i].FastestApproach, new Vector<float>(1e-18f)));
            }
        }

        /// <summary>
        /// Computes the impulse of a row before the limit of <see cref="LimitImpulse"/>.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> ComputeImpulse(in Vector<float> error, in Vector<float> velocity, in Vector<float> inverseEffectiveMass,
            float inverseDt, in Vector<float> positionErrorToVelocity, in Vector<float> effectiveMassCFMScale, in Vector<float> softnessImpulseScale, in Vector<float> accumulatedImpulse)
        {
            InequalityHelpers.ComputeBiasVelocity(error, positionErrorToVelocity, inverseDt, out var biasVelocity);
            var csi = effectiveMassCFMScale * Invert(inverseEffectiveMass) * (biasVelocity - velocity) - accumulatedImpulse * softnessImpulseScale;
            //Some rows cannot move anything, for example the jam rows of a rope without bends.
            return Vector.ConditionalSelect(CanMove(inverseEffectiveMass), csi, -accumulatedImpulse);
        }

        /// <summary>
        /// Limits a winch so that a row does not exceed the given accumulated impulse, neither in this substep nor when the load has come to rest and only the spring is left.
        /// </summary>
        /// <param name="speed">Speed that the winch may have. Negative if the spring is already stretched too far.</param>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void LimitWinding(in Vector<float> impulse, in Vector<float> error, in Vector<float> velocity, in Vector<float> inverseEffectiveMass, in Vector<float> angularFrequency, float inverseDt,
            in Vector<float> positionErrorToVelocity, in Vector<float> effectiveMassCFMScale, in Vector<float> softnessImpulseScale, in Vector<float> accumulatedImpulse, ref Vector<float> speed)
        {
            InequalityHelpers.ComputeBiasVelocity(error, positionErrorToVelocity, inverseDt, out var biasVelocity);
            var csi = impulse - accumulatedImpulse + accumulatedImpulse * softnessImpulseScale;
            var speedAtImpulse = Vector.Max(Vector<float>.Zero, velocity - biasVelocity + csi * inverseEffectiveMass / effectiveMassCFMScale);
            var windingAtImpulse = impulse * new Vector<float>(inverseDt) * inverseEffectiveMass / (angularFrequency * angularFrequency) - error;
            speedAtImpulse = Vector.Min(speedAtImpulse, windingAtImpulse * new Vector<float>(inverseDt) + Vector.Max(velocity, Vector<float>.Zero));
            speed = Vector.ConditionalSelect(CanMove(inverseEffectiveMass), Vector.Min(speed, speedAtImpulse), speed);
        }

        /// <summary>
        /// Lets bodies approach the shortest rope only about half way per substep, no matter how long the rope still is or how fast kinematic bodies pull it straight.
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> LimitImpulse(in Vector<float> impulse, in Vector<float> velocity, in Vector<float> drivenVelocity, in Vector<float> beforeStraight, in Vector<float> beforeStop,
            in Vector<float> inverseEffectiveMass, float inverseDt)
        {
            //A rope can always follow the body that tows it, even if it is very short. A ring cannot follow two bodies that move apart.
            var fastest = Vector.Min(beforeStraight * new Vector<float>(inverseDt) + drivenVelocity, beforeStop * new Vector<float>(inverseDt) + Vector.Max(drivenVelocity, Vector<float>.Zero));
            return Vector.ConditionalSelect(CanMove(inverseEffectiveMass), Vector.Min(impulse, (fastest - velocity) * Invert(inverseEffectiveMass)), impulse);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<int> CanMove(in Vector<float> inverseEffectiveMass) => Vector.GreaterThan(inverseEffectiveMass, new Vector<float>(1e-18f));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector<float> Invert(in Vector<float> inverseEffectiveMass) =>
            Vector.ConditionalSelect(CanMove(inverseEffectiveMass), Vector<float>.One / inverseEffectiveMass, Vector<float>.Zero);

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
            ComputePath(ref prestep, bodies, CanJamAtBothEnds(ref prestep), out _, out _);
            ApplyImpulses(bodies, accumulatedImpulses);
        }

        public static void Solve(ref RopePrestepData prestep, ref RopeAccumulatedImpulses accumulatedImpulses, float dt, float inverseDt, Span<RopeBody> bodies)
        {
            var canJamAtBothEnds = CanJamAtBothEnds(ref prestep);
            var canAnyJamAtBothEnds = Vector.EqualsAny(canJamAtBothEnds, Vector<int>.AllBitsSet);
            ComputePath(ref prestep, bodies, canJamAtBothEnds, out var lengths, out var parts);

            //J * M^-1 * JT of all rows, and the speeds at which their lengths decrease. The driven part of the speeds comes from bodies that no impulse can change.
            Span<RopeJacobian> rope = stackalloc RopeJacobian[bodies.Length];
            Span<RopeJacobian> start = stackalloc RopeJacobian[bodies.Length];
            Span<RopeJacobian> end = stackalloc RopeJacobian[bodies.Length];
            Span<RopeJacobian> both = stackalloc RopeJacobian[bodies.Length];
            Vector<float> ropeRope = default, startStart = default, endEnd = default, ropeStart = default, ropeEnd = default, startEnd = default;
            Vector<float> bothBoth = default, ropeBoth = default, startBoth = default, endBoth = default;
            Vector<float> ropeVelocity = default, startVelocity = default, endVelocity = default, bothVelocity = default;
            Vector<float> ropeDriven = default, startDriven = default, endDriven = default, bothDriven = default;
            //Bodies can always follow a common motion, for example of a crane that carries the whole rope. Only the rest of the driven velocity can stretch the rope.
            Vector3Wide commonVelocity = default;
            var drivenCount = Vector<float>.Zero;
            for (int i = 0; i < bodies.Length; ++i)
            {
                var isDriven = Vector.Equals(bodies[i].Inertia.InverseMass, Vector<float>.Zero);
                commonVelocity += Vector3Wide.ConditionalSelect(isDriven, bodies[i].Velocity.Linear, default);
                drivenCount += Vector.ConditionalSelect(isDriven, Vector<float>.One, Vector<float>.Zero);
            }
            commonVelocity *= Vector<float>.One / Vector.Max(drivenCount, Vector<float>.One);
            for (int i = 0; i < bodies.Length; ++i)
            {
                ref var body = ref bodies[i];
                ref var jacobians = ref body.Jacobians;
                rope[i].Linear = jacobians.Rope.Linear * body.Inertia.InverseMass;
                rope[i].Angular = jacobians.Rope.Angular * body.Inertia.InverseInertiaTensor;
                start[i].Linear = jacobians.StartJam.Linear * body.Inertia.InverseMass;
                start[i].Angular = jacobians.StartJam.Angular * body.Inertia.InverseInertiaTensor;
                end[i].Linear = jacobians.EndJam.Linear * body.Inertia.InverseMass;
                end[i].Angular = jacobians.EndJam.Angular * body.Inertia.InverseInertiaTensor;
                RopeJacobian velocity, driven;
                velocity.Linear = body.Velocity.Linear;
                velocity.Angular = body.Velocity.Angular;
                ref var inertia = ref body.Inertia.InverseInertiaTensor;
                driven.Linear = Vector3Wide.ConditionalSelect(Vector.Equals(body.Inertia.InverseMass, Vector<float>.Zero), velocity.Linear - commonVelocity, default);
                driven.Angular = Vector3Wide.ConditionalSelect(Vector.Equals(inertia.XX + inertia.YY + inertia.ZZ, Vector<float>.Zero), velocity.Angular, default);
                ropeRope += Dot(rope[i], jacobians.Rope);
                ropeStart += Dot(rope[i], jacobians.StartJam);
                ropeEnd += Dot(rope[i], jacobians.EndJam);
                startStart += Dot(start[i], jacobians.StartJam);
                startEnd += Dot(start[i], jacobians.EndJam);
                endEnd += Dot(end[i], jacobians.EndJam);
                ropeVelocity += Dot(velocity, jacobians.Rope);
                startVelocity += Dot(velocity, jacobians.StartJam);
                endVelocity += Dot(velocity, jacobians.EndJam);
                ropeDriven += Dot(driven, jacobians.Rope);
                startDriven += Dot(driven, jacobians.StartJam);
                endDriven += Dot(driven, jacobians.EndJam);
                if (canAnyJamAtBothEnds)
                {
                    both[i].Linear = jacobians.BothJam.Linear * body.Inertia.InverseMass;
                    both[i].Angular = jacobians.BothJam.Angular * body.Inertia.InverseInertiaTensor;
                    bothBoth += Dot(both[i], jacobians.BothJam);
                    ropeBoth += Dot(both[i], jacobians.Rope);
                    startBoth += Dot(both[i], jacobians.StartJam);
                    endBoth += Dot(both[i], jacobians.EndJam);
                    bothVelocity += Dot(velocity, jacobians.BothJam);
                    bothDriven += Dot(driven, jacobians.BothJam);
                }
            }

            ComputePossibleShortening(ref prestep, ref parts, bodies, rope, RopeRow.Rope, out var beforeStraight, out var beforeStop);
            var reachableLength = lengths.Rope - beforeStraight;

            SpringSettingsWide.ComputeSpringiness(prestep.SpringSettings, dt, out var positionErrorToVelocity, out var effectiveMassCFMScale, out var softnessImpulseScale);
            //The rows pull at the speed of the winch, so the errors do not contain the winding of this substep.
            var isPending = Vector.GreaterThan(prestep.PendingWinding, Vector<float>.Zero);
            var previousMaximumLength = prestep.MaximumLength + Vector.ConditionalSelect(isPending, Vector<float>.Zero, prestep.Winding);
            Unsafe.SkipInit(out RopeLengths errors);
            errors.Rope = lengths.Rope - previousMaximumLength;
            errors.StartJam = lengths.StartJam + prestep.MinimumStartLength - previousMaximumLength;
            errors.EndJam = lengths.EndJam + prestep.MinimumEndLength - previousMaximumLength;
            errors.BothJam = lengths.BothJam + prestep.MinimumStartLength + prestep.MinimumEndLength - previousMaximumLength;
            if (Vector.EqualsAny(isPending, Vector<int>.AllBitsSet))
            {
                //The winch may be as fast as possible without any row exceeding the maximum force together with what the others hold.
                var maximumImpulse = prestep.MaximumWindingForce * new Vector<float>(dt);
                var windingSpeed = prestep.WindingSpeed;
                LimitWinding(maximumImpulse - accumulatedImpulses.StartJam - accumulatedImpulses.EndJam - accumulatedImpulses.BothJam, errors.Rope, ropeVelocity, ropeRope, prestep.SpringSettings.AngularFrequency, inverseDt,
                    positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.Rope, ref windingSpeed);
                LimitWinding(maximumImpulse - accumulatedImpulses.Rope - accumulatedImpulses.EndJam - accumulatedImpulses.BothJam, errors.StartJam, startVelocity, startStart, prestep.SpringSettings.AngularFrequency, inverseDt,
                    positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.StartJam, ref windingSpeed);
                LimitWinding(maximumImpulse - accumulatedImpulses.Rope - accumulatedImpulses.StartJam - accumulatedImpulses.BothJam, errors.EndJam, endVelocity, endEnd, prestep.SpringSettings.AngularFrequency, inverseDt,
                    positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.EndJam, ref windingSpeed);
                if (canAnyJamAtBothEnds)
                {
                    LimitWinding(maximumImpulse - accumulatedImpulses.Rope - accumulatedImpulses.StartJam - accumulatedImpulses.EndJam, errors.BothJam, bothVelocity, bothBoth, prestep.SpringSettings.AngularFrequency, inverseDt,
                        positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.BothJam, ref windingSpeed);
                }
                //While the load moves, the winch keeps up with it. If the load stops or bounces, the winch gives back what is too much then, but it does not let a heavy load down.
                windingSpeed = Vector.Max(windingSpeed, Vector.Min(prestep.WindingSpeed, -prestep.ReversibleWinding * new Vector<float>(inverseDt)));
                var shortestLength = Vector.Min(prestep.MaximumLength, Vector.Max(lengths.Shortest, reachableLength));
                var woundLength = Vector.Max(prestep.MaximumLength - windingSpeed * new Vector<float>(dt), shortestLength);
                var winding = prestep.MaximumLength - woundLength;
                var stretch = prestep.MaximumWindingForce * Vector.Max(Vector.Max(ropeRope, bothBoth), Vector.Max(startStart, endEnd)) / (prestep.SpringSettings.AngularFrequency * prestep.SpringSettings.AngularFrequency);
                var bounce = Vector.Max(Vector<float>.Zero, prestep.WindingSpeed) / prestep.SpringSettings.AngularFrequency;
                var reversibleWinding = Vector.Min(Vector.Max(Vector<float>.Zero, prestep.ReversibleWinding + winding), new Vector<float>(2) * stretch + bounce);
                prestep.ReversibleWinding = Vector.ConditionalSelect(isPending, reversibleWinding, prestep.ReversibleWinding);
                prestep.Winding = Vector.ConditionalSelect(isPending, winding, prestep.Winding);
                prestep.MaximumLength = Vector.ConditionalSelect(isPending, woundLength, prestep.MaximumLength);
                prestep.PendingWinding = Vector<float>.Zero;
            }
            var windingVelocity = prestep.Winding * new Vector<float>(inverseDt);

            //Solve one row after the other, with the velocity changes that the previous ones caused.
            RopeAccumulatedImpulses change;
            //If the rope is too short for its path, the jam rows would pull a ring towards both ends at once. Then they only hold what they have.
            var jamLength = Vector.Max(previousMaximumLength, reachableLength);
            Vector<float> error;
            if (canAnyJamAtBothEnds || Vector.GreaterThanAny(accumulatedImpulses.BothJam, Vector<float>.Zero))
            {
                error = Vector.Min(errors.BothJam, Vector.Max(Vector<float>.Zero, lengths.BothJam + prestep.MinimumStartLength + prestep.MinimumEndLength - jamLength));
                change.BothJam = ComputeImpulse(error, bothVelocity - windingVelocity, bothBoth, inverseDt, positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.BothJam);
                if (Vector.GreaterThanAny(accumulatedImpulses.BothJam + change.BothJam, Vector<float>.Zero))
                {
                    ComputePossibleShortening(ref prestep, ref parts, bodies, both, RopeRow.BothJam, out var beforeJamStraight, out var beforeJamStop);
                    change.BothJam = LimitImpulse(change.BothJam, bothVelocity, bothDriven, beforeJamStraight, beforeJamStop, bothBoth, inverseDt);
                }
                InequalityHelpers.ClampPositive(ref accumulatedImpulses.BothJam, ref change.BothJam);
                startVelocity += startBoth * change.BothJam;
                endVelocity += endBoth * change.BothJam;
                ropeVelocity += ropeBoth * change.BothJam;
            }
            else
                change.BothJam = Vector<float>.Zero;

            error = Vector.Min(errors.StartJam, Vector.Max(Vector<float>.Zero, lengths.StartJam + prestep.MinimumStartLength - jamLength));
            change.StartJam = ComputeImpulse(error, startVelocity - windingVelocity, startStart, inverseDt, positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.StartJam);
            if (Vector.GreaterThanAny(accumulatedImpulses.StartJam + change.StartJam, Vector<float>.Zero))
            {
                ComputePossibleShortening(ref prestep, ref parts, bodies, start, RopeRow.StartJam, out var beforeJamStraight, out var beforeJamStop);
                change.StartJam = LimitImpulse(change.StartJam, startVelocity, startDriven, beforeJamStraight, beforeJamStop, startStart, inverseDt);
            }
            InequalityHelpers.ClampPositive(ref accumulatedImpulses.StartJam, ref change.StartJam);

            error = Vector.Min(errors.EndJam, Vector.Max(Vector<float>.Zero, lengths.EndJam + prestep.MinimumEndLength - jamLength));
            endVelocity += startEnd * change.StartJam;
            change.EndJam = ComputeImpulse(error, endVelocity - windingVelocity, endEnd, inverseDt, positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.EndJam);
            if (Vector.GreaterThanAny(accumulatedImpulses.EndJam + change.EndJam, Vector<float>.Zero))
            {
                ComputePossibleShortening(ref prestep, ref parts, bodies, end, RopeRow.EndJam, out var beforeJamStraight, out var beforeJamStop);
                change.EndJam = LimitImpulse(change.EndJam, endVelocity, endDriven, beforeJamStraight, beforeJamStop, endEnd, inverseDt);
            }
            InequalityHelpers.ClampPositive(ref accumulatedImpulses.EndJam, ref change.EndJam);

            ropeVelocity += ropeStart * change.StartJam + ropeEnd * change.EndJam;
            change.Rope = ComputeImpulse(errors.Rope, ropeVelocity - windingVelocity, ropeRope, inverseDt, positionErrorToVelocity, effectiveMassCFMScale, softnessImpulseScale, accumulatedImpulses.Rope);
            change.Rope = LimitImpulse(change.Rope, ropeVelocity, ropeDriven, beforeStraight, beforeStop, ropeRope, inverseDt);
            InequalityHelpers.ClampPositive(ref accumulatedImpulses.Rope, ref change.Rope);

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
