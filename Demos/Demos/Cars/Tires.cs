using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuPhysics.Trees;
using BepuUtilities;
using BepuUtilities.Memory;

namespace Demos.Demos.Cars;

/// <summary>
/// Forces between a tire and one surface during the last substep.
/// </summary>
public struct TirePatchForces
{
    public CollidableReference Other;
    /// <summary>
    /// Offset from the center of the wheel to the center of pressure.
    /// </summary>
    public Vector3 Offset;
    public Vector3 NormalDirection;
    public Vector3 LongitudinalDirection;
    public float Normal;
    public float Longitudinal;
    public float Lateral;
    /// <summary>
    /// Torque of friction against turning in place, about the normal. The self aligning torque of the side force is not included, because that force acts behind <see cref="Offset"/>.
    /// </summary>
    public float Aligning;
    /// <summary>
    /// Speed of the rubber over the surface along <see cref="LongitudinalDirection"/>. Zero if the wheel rolls freely.
    /// </summary>
    public float LongitudinalSlipSpeed;
    /// <summary>
    /// Speed of the rubber over the surface across <see cref="LongitudinalDirection"/>. Zero if the wheel moves where it points.
    /// </summary>
    public float LateralSlipSpeed;
    /// <summary>
    /// Speed at which the wheel's spin moves the tread through the patch.
    /// </summary>
    public float RollingSpeed;
    /// <summary>
    /// How much of the available grip is used: 0 for none, 1 if the whole patch slides.
    /// </summary>
    public float GripUse;

    public readonly Vector3 Force => NormalDirection * Normal + LongitudinalDirection * Longitudinal + Vector3.Cross(NormalDirection, LongitudinalDirection) * Lateral;
}

/// <summary>
/// Makes the cylinders of registered wheels behave like soft tires.
/// </summary>
/// <remarks>
/// <para>The regular collision detection finds everything that overlaps the volume of the wheel, in any direction. The volume is divided into columns of rubber: across the tread they run
/// along the radius, on the sidewalls along the axle. How far a surface reaches into each column gives a pressure, and columns that are pushed in a similar direction by the same
/// object form a patch. Every patch is one <see cref="TireContact"/> or <see cref="TireContactOneBody"/>, which replaces the regular contact constraint.</para>
/// <para>Contact points of the regular collision detection get columns of their own, so objects that fit between the columns still can't enter the tire.
/// This holds for things that are at least about 1 cm thick on a wheel of ordinary size; a needle can slip through under a heavy load.</para>
/// <para>Next to edges and on curved surfaces, the tire is measured again in every substep. At 30 m/s, a wheel moves half a meter per timestep of 1/60 s:
/// a single measurement would see it hit things with the rim that it really rolls over.</para>
/// <para>Heavy bodies that are mounted rigidly on a tire need at least two velocity iterations. With one, a hard impact can throw them back faster than they came.
/// A wheel that carries several times the rated load can break through the ground at an edge after a fall of 15 m or more.</para>
/// <para>The narrow phase callbacks must pass contacts to <see cref="TryReport{TManifold}"/> and must not create a constraint when it returns true.
/// Unregister a wheel with <see cref="Remove"/> before removing its body.</para>
/// </remarks>
public sealed unsafe class Tires : IDisposable
{
    const int MaximumPatchesPerPair = 4;
    /// <summary>
    /// How far the center of pressure may be off because of the finite size of the cells, in sectors.
    /// </summary>
    const float CenterTolerance = 0.25f;
    /// <summary>
    /// Angle by which a surface may bend around the tread to either side of the deepest point of one patch.
    /// </summary>
    const float MaximumHollowAngle = 0.55f;
    /// <summary>
    /// How far the motion within a timestep may lead away from one face of an uneven surface before the tire is measured in every substep, relative to the thickness of the rubber above the rim.
    /// </summary>
    const float MeasuringTolerance = 0.1f;
    /// <summary>
    /// How far the rim can bend, relative to the thickness of the rubber above it.
    /// </summary>
    const float RimBending = 0.3f;
    /// <summary>
    /// How many spare constraints a tire shares out among the moving things that it may touch within a timestep. Each of them gets at least one.
    /// </summary>
    const int MaximumDynamicSpares = 8;
    /// <summary>
    /// Sine of the angle between an edge and the motion of the turning tread, from which the force on the edge starts to depend on its direction and from which it does so completely. Something parallel to the tread can't turn the wheel.
    /// </summary>
    const float SmallestEdgeSine = 0.2f, LargestEdgeSine = 0.5f;

    [InlineArray(4)]
    struct Offsets
    {
        Vector3 first;
    }

    struct Report
    {
        public int Tire;
        public CollidableReference Other;
        public float Friction;
        public float RollingResistance;
        public int Count;
        //Relative to collidable A of the pair, which can be either of the two.
        public Offsets Contacts;
        public Offsets Normals;
        public Vector4 Depths;
        public bool WheelIsA;
        /// <summary>
        /// Whether anything of the other object is close enough to touch the tire within the timestep.
        /// </summary>
        public bool IsInReach;
        /// <summary>
        /// Where the wheel and the other object were when the contacts were found. Only known if the tire is measured in every substep.
        /// </summary>
        public Vector3 WheelCenter;
        public RigidPose OtherPose;
        /// <summary>
        /// Part of the circumference to look at in the next substep: the middle direction and the angle to both sides of it. 0 if all of it must be measured.
        /// </summary>
        public Vector3 WindowDirection;
        public float WindowAngle;
    }

    struct ReportComparer : IComparer<Report>
    {
        public readonly int Compare(Report x, Report y)
        {
            var tire = x.Tire.CompareTo(y.Tire);
            return tire != 0 ? tire : x.Other.Packed.CompareTo(y.Other.Packed);
        }
    }

    struct Patch
    {
        public ConstraintHandle Constraint;
        public CollidableReference Other;
        public Vector3 Normal;
        /// <summary>
        /// Average normal of what is pressed into the tire, weighted by pressure. The force itself points at the axle.
        /// </summary>
        public Vector3 SurfaceNormal;
        /// <summary>
        /// Center of pressure in the space of the other object.
        /// </summary>
        public Vector3 Anchor;
    }

    struct MeasuredPatch
    {
        public CollidableReference Other;
        public Vector3 OffsetB;
        public TirePatch Patch;
        public Vector3 SurfaceNormal;
        public Vector3 Anchor;
        public bool Used;
    }

    sealed class Tire
    {
        public BodyHandle Wheel;
        public TireDescription Description;
        public readonly List<Patch> Patches = new();
        public readonly List<MeasuredPatch> Measured = new();
        public int ReportStart, ReportCount;
        /// <summary>
        /// Whether what the tire touches changes noticeably within a timestep, because it isn't just a plane.
        /// </summary>
        public bool MeasureSubsteps;
        public float[] CellPressures;
        //State after the last two timesteps, for drawing the tire between them.
        public float[] Compressions, PreviousCompressions;
        public readonly List<TirePatchForces> PreviousForces = new();
        public bool GridStartsAtX, Settled;
        //Whether the wheel slept before the collision detection of this timestep, which doesn't look for pairs of sleeping things.
        public bool WasAsleep;
    }

    /// <summary>
    /// A column of rubber that something reaches into, or is about to.
    /// </summary>
    struct Cell
    {
        public Vector3 Offset;
        public Vector3 Normal;
        /// <summary>
        /// Direction in which the column of rubber points, away from the axle or from the middle of the wheel.
        /// </summary>
        public Vector3 Direction;
        /// <summary>
        /// Increase of the compression per unit of motion against the normal.
        /// </summary>
        public float Scale;
        public float Weight;
        public float Depth;
        public float RimDepth;
        public float Area;
        public float Stiffness;
        public int Index;
        public int Group;
    }

    struct Hit
    {
        public float Depth;
        public Vector3 Offset;
        public Vector3 Normal;
        /// <summary>
        /// 1 if the column stands on the surface, 0 if it only grazes it.
        /// </summary>
        public float Weight;
    }

    struct ClosestHit : IShapeRayHitHandler
    {
        public float T;
        public Vector3 Normal;
        public readonly bool AllowTest(int childIndex) => true;
        public void OnRayHit(in RayData ray, ref float maximumT, float t, Vector3 normal, int childIndex)
        {
            //A column that begins inside of an object says nothing about where its surface is; columns in the other directions do.
            if (t > 0 && t < T)
            {
                T = t;
                Normal = normal;
                maximumT = t;
            }
        }
    }

    sealed class Worker
    {
        public readonly List<Report> Reports = new();
        public readonly List<Cell> Cells = new();
        public Hit[] Hits = Array.Empty<Hit>();
    }

    readonly Simulation simulation;
    readonly List<Tire> tires = new();
    readonly Stack<int> freeIndices = new();
    int[] bodyToTire = Array.Empty<int>();
    Worker[] workers = { new() };
    readonly List<Report> reports = new();
    readonly List<int> activeTires = new();
    IThreadDispatcher dispatcher;
    int nextJob;
    readonly Action<int> measureWorker;
    //Substeps start on a single thread, while the pools of the dispatcher may be in use.
    readonly Worker substepWorker = new();
    readonly BufferPool substepPool = new();

    /// <summary>
    /// Whether to keep the state of every cell for <see cref="GetCellPressures"/> and <see cref="GetCellCompressions"/>.
    /// </summary>
    public bool RecordPressures;

    public Tires(Simulation simulation)
    {
        this.simulation = simulation;
        measureWorker = MeasureWorker;
        simulation.Timestepper.BeforeCollisionDetection += Prepare;
        simulation.Timestepper.CollisionsDetected += Update;
        simulation.Solver.SubstepStarted += MeasureSubstep;
    }

    public void Dispose()
    {
        simulation.Timestepper.BeforeCollisionDetection -= Prepare;
        simulation.Timestepper.CollisionsDetected -= Update;
        simulation.Solver.SubstepStarted -= MeasureSubstep;
        substepPool.Clear();
    }

    /// <summary>
    /// Turns a wheel into a soft tire. Its shape must be a cylinder, whose local Y axis is the axle.
    /// </summary>
    public void Add(BodyHandle wheel, in TireDescription description)
    {
        if (wheel.Value >= bodyToTire.Length)
        {
            var oldLength = bodyToTire.Length;
            Array.Resize(ref bodyToTire, Math.Max(wheel.Value + 1, oldLength * 2));
            Array.Fill(bodyToTire, -1, oldLength, bodyToTire.Length - oldLength);
        }
        if (bodyToTire[wheel.Value] >= 0)
            throw new ArgumentException("The wheel already has a tire.");
        var tire = new Tire { Wheel = wheel, Description = description, CellPressures = new float[CellCount(description)],
            Compressions = new float[CellCount(description)], PreviousCompressions = new float[CellCount(description)] };
        if (freeIndices.TryPop(out var index))
            tires[index] = tire;
        else
        {
            index = tires.Count;
            tires.Add(tire);
        }
        bodyToTire[wheel.Value] = index;
    }

    /// <summary>
    /// Makes a wheel rigid again.
    /// </summary>
    public void Remove(BodyHandle wheel)
    {
        var index = bodyToTire[wheel.Value];
        var tire = tires[index];
        foreach (var patch in tire.Patches)
        {
            if (Exists(tire, patch))
                simulation.Solver.Remove(patch.Constraint);
        }
        bodyToTire[wheel.Value] = -1;
        tires[index] = null;
        freeIndices.Push(index);
    }

    Tire Get(BodyHandle wheel) => tires[bodyToTire[wheel.Value]];

    public TireDescription GetDescription(BodyHandle wheel) => Get(wheel).Description;

    /// <summary>
    /// Changes the rubber of a tire. Its patches stay, with the deflection that holds a wheel on a slope. The numbers of sectors, lanes and rings can't change. Does not wake the wheel up.
    /// </summary>
    public void SetDescription(BodyHandle wheel, in TireDescription description)
    {
        var tire = Get(wheel);
        ref var old = ref tire.Description;
        if (description.Sectors != old.Sectors || description.Lanes != old.Lanes || description.Rings != old.Rings)
            throw new ArgumentException("The numbers of cells can't change.");
        tire.Description = description;
    }

    static int CellCount(in TireDescription tire) => tire.Sectors * (tire.Lanes + 2 * tire.Rings);

    /// <summary>
    /// Gets the pressures of the last timestep, if <see cref="RecordPressures"/> is set. For each sector, there is a value per lane from -Y to +Y,
    /// then a value per ring of the sidewall at -Y from the axle outward, then the same for +Y.
    /// </summary>
    public ReadOnlySpan<float> GetCellPressures(BodyHandle wheel) => Get(wheel).CellPressures;

    /// <summary>
    /// Gets how far the surface of each cell is pushed in, if <see cref="RecordPressures"/> is set. The order is that of <see cref="GetCellPressures"/>.
    /// </summary>
    /// <remarks>Unlike the pressures, this is the shape of the tire: a cell that several columns share is as deep as the deepest of them, and it fades out where a surface only grazes the cell.</remarks>
    /// <param name="previous">Whether to get the values of the timestep before the last one.</param>
    public ReadOnlySpan<float> GetCellCompressions(BodyHandle wheel, bool previous = false) => previous ? Get(wheel).PreviousCompressions : Get(wheel).Compressions;

    /// <summary>
    /// Gets the result that <see cref="GetForces"/> had before the last timestep, if <see cref="RecordPressures"/> is set.
    /// </summary>
    public ReadOnlySpan<TirePatchForces> GetPreviousForces(BodyHandle wheel) => System.Runtime.InteropServices.CollectionsMarshal.AsSpan(Get(wheel).PreviousForces);

    /// <summary>
    /// Direction from the axle to the middle of a sector.
    /// </summary>
    public static Vector3 GetSectorDirection(in TireDescription tire, Vector3 axis, int sector)
    {
        return GetSectorDirection(tire, axis, GetGridStart(axis), sector);
    }

    /// <summary>
    /// Gets the direction from the center of a wheel to one of its sectors, in the grid of its last measurement.
    /// </summary>
    /// <param name="axis">Current direction of the axle. It can have turned a little since the tire was measured.</param>
    public Vector3 GetSectorDirection(BodyHandle wheel, Vector3 axis, int sector) => GetSectorDirection(Get(wheel).Description, axis, GetGridStart(wheel, axis), sector);

    static Vector3 GetSectorDirection(in TireDescription tire, Vector3 axis, Vector3 gridStart, int sector)
    {
        var (sin, cos) = MathF.SinCos((sector + 0.5f) * MathF.Tau / tire.Sectors);
        return gridStart * cos + Vector3.Cross(axis, gridStart) * sin;
    }

    /// <summary>
    /// Direction in which the first sector begins.
    /// </summary>
    public static Vector3 GetGridStart(Vector3 axis)
    {
        GetGridBasis(axis, out var x, out _);
        return x;
    }

    /// <summary>
    /// Direction in which the first sector of <see cref="GetCellCompressions"/> begins if the axle of the wheel has the given direction.
    /// </summary>
    /// <remarks>A wheel that tips over changes the sector it starts with. Until the next timestep measures the tire again, the values still belong to the old one.</remarks>
    public Vector3 GetGridStart(BodyHandle wheel, Vector3 axis)
    {
        var startsAtX = Get(wheel).GridStartsAtX;
        //A wheel that was just put somewhere else can point along the old direction.
        if (MathF.Abs(startsAtX ? axis.X : axis.Y) > 0.99f)
            return GetGridStart(axis);
        GetGridBasis(axis, startsAtX, out var x, out _);
        return x;
    }

    //The grid turns with the axle, but not with the wheel's spin. A rolling wheel on flat ground therefore always uses the same columns, and rolling can't cause any noise.
    static bool GridStartsAtX(Vector3 axis) => MathF.Abs(axis.Y) >= 0.9f;

    static void GetGridBasis(Vector3 axis, out Vector3 x, out Vector3 y) => GetGridBasis(axis, GridStartsAtX(axis), out x, out y);

    static void GetGridBasis(Vector3 axis, bool startsAtX, out Vector3 x, out Vector3 y)
    {
        var reference = startsAtX ? Vector3.UnitX : Vector3.UnitY;
        x = Vector3.Normalize(reference - axis * Vector3.Dot(axis, reference));
        y = Vector3.Cross(axis, x);
    }

    /// <summary>
    /// Duration of the last timestep. Whoever scales the accumulated impulses for another duration has to set it, too, so that forces are still right before the next timestep.
    /// </summary>
    public float TimestepDuration { get; set; } = 1 / 60f;
    /// <summary>
    /// Duration of the substeps that the accumulated impulses belong to.
    /// </summary>
    public float SubstepDuration => TimestepDuration / simulation.Solver.SubstepCount;

    struct ImpulseCollector : IForEach<float>
    {
        public Vector4 First;
        int index;
        public void LoopBody(float impulse)
        {
            if (index < 4)
                First[index] = impulse;
            ++index;
        }
    }

    /// <summary>
    /// Reads the forces of all patches of a tire.
    /// </summary>
    /// <param name="wheel">Wheel to read.</param>
    /// <param name="substepDuration">Duration of a substep: the timestep divided by the number of substeps.</param>
    /// <param name="forces">List to append the forces to.</param>
    public void GetForces(BodyHandle wheel, float substepDuration, List<TirePatchForces> forces)
    {
        var tire = Get(wheel);
        foreach (var state in tire.Patches)
        {
            //Patches without a direction are only spares.
            if (state.Normal == default || !Exists(tire, state))
                continue;
            ReadPatch(state, out var patch);
            var collector = new ImpulseCollector();
            simulation.Solver.EnumerateAccumulatedImpulses(state.Constraint, ref collector);
            var values = collector.First / substepDuration;
            var wheelBody = simulation.Bodies[wheel];
            var spin = wheelBody.Velocity.Angular;
            var slip = wheelBody.Velocity.Linear + Vector3.Cross(spin, patch.Offset);
            if (state.Other.Mobility != CollidableMobility.Static)
            {
                var other = simulation.Bodies[state.Other.BodyHandle];
                slip -= other.Velocity.Linear + Vector3.Cross(other.Velocity.Angular, wheelBody.Pose.Position + patch.Offset - other.Pose.Position);
                spin -= other.Velocity.Angular;
            }
            var loss = 1 / (1 + patch.LoadSensitivity * values.X);
            var saturation = new Vector2(
                patch.LongitudinalStiffness * patch.Deflection.X / MathF.Max(1e-5f, patch.LongitudinalFriction * loss),
                patch.LateralStiffness * patch.Deflection.Y / MathF.Max(1e-5f, patch.LateralFriction * loss)) / patch.RelaxationLength;
            forces.Add(new TirePatchForces
            {
                Other = state.Other,
                Offset = patch.Offset,
                NormalDirection = patch.Normal,
                LongitudinalDirection = patch.Longitudinal,
                Normal = values.X,
                Longitudinal = values.Y,
                Lateral = values.Z,
                Aligning = values.W,
                LongitudinalSlipSpeed = Vector3.Dot(slip, patch.Longitudinal),
                LateralSlipSpeed = Vector3.Dot(slip, Vector3.Cross(patch.Normal, patch.Longitudinal)),
                RollingSpeed = MathF.Abs(Vector3.Dot(spin, patch.Axis)) * patch.RollingRadius,
                //The whole patch slides once the bristles are bent three times as far as the first of them can bear.
                GripUse = MathF.Min(1, saturation.Length() / 3)
            });
        }
    }

    void ReadPatch(in Patch state, out TirePatch patch)
    {
        if (state.Other.Mobility == CollidableMobility.Static)
        {
            simulation.Solver.GetDescription(state.Constraint, out TireContactOneBody description);
            patch = description.Patch;
        }
        else
        {
            simulation.Solver.GetDescription(state.Constraint, out TireContact description);
            patch = description.Patch;
        }
    }

    struct FirstBody : IForEach<int>
    {
        public int Reference;
        int count;
        public void LoopBody(int reference)
        {
            if (count++ == 0)
                Reference = reference;
        }
    }

    /// <summary>
    /// Checks whether a patch still has its constraint. Removing a body also removes its constraints, and their handles can be used again.
    /// </summary>
    bool Exists(Tire tire, in Patch patch)
    {
        var solver = simulation.Solver;
        if (!solver.ConstraintExists(patch.Constraint))
            return false;
        var expectedType = patch.Other.Mobility == CollidableMobility.Static ? TireContactOneBodyTypeProcessor.BatchTypeId : TireContactTypeProcessor.BatchTypeId;
        if (solver.HandleToConstraint[patch.Constraint.Value].TypeId != expectedType)
            return false;
        var bodies = simulation.Bodies;
        if (!bodies.BodyExists(tire.Wheel))
            return false;
        ref var constraints = ref bodies[tire.Wheel].Constraints;
        for (int i = 0; i < constraints.Count; ++i)
        {
            if (constraints[i].ConnectingConstraintHandle == patch.Constraint)
                return true;
        }
        return false;
    }

    /// <summary>
    /// Offers a contact manifold to the tires. Call this from <see cref="INarrowPhaseCallbacks.ConfigureContactManifold{TManifold}(int, CollidablePair, ref TManifold, out PairMaterialProperties)"/>.
    /// </summary>
    /// <param name="workerIndex">Index of the worker given to the callback.</param>
    /// <param name="pair">Pair given to the callback.</param>
    /// <param name="manifold">Manifold given to the callback.</param>
    /// <param name="surfaceFriction">Multiplier for the friction of the tire: 1 for dry asphalt, less for slippery surfaces.</param>
    /// <param name="surfaceRollingResistance">Rolling resistance of a surface that gives way, such as sand, relative to the load. The higher one of the tire and the surface counts.</param>
    /// <returns>True if a tire takes care of the pair, so that no contact constraint must be created.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool TryReport<TManifold>(int workerIndex, CollidablePair pair, ref TManifold manifold, float surfaceFriction, float surfaceRollingResistance = 0) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        var tireA = GetTireIndex(pair.A);
        var tireB = GetTireIndex(pair.B);
        if (tireA < 0 && tireB < 0)
            return false;
        //When two tires touch, one of them is treated as a rigid cylinder.
        var wheelIsA = tireB < 0 || (tireA >= 0 && tireA < tireB);
        if (manifold.Count == 0)
            return true;
        Report report = default;
        report.Tire = wheelIsA ? tireA : tireB;
        report.Other = wheelIsA ? pair.B : pair.A;
        report.WheelIsA = wheelIsA;
        report.Friction = surfaceFriction;
        report.RollingResistance = surfaceRollingResistance;
        report.Count = Math.Min(4, manifold.Count);
        for (int i = 0; i < report.Count; ++i)
        {
            manifold.GetContact(i, out var offset, out var normal, out var depth, out _);
            report.Contacts[i] = offset;
            report.Depths[i] = depth;
            report.Normals[i] = wheelIsA ? normal : -normal;
        }
        workers[workerIndex].Reports.Add(report);
        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    int GetTireIndex(CollidableReference collidable)
    {
        if (collidable.Mobility == CollidableMobility.Static)
            return -1;
        var handle = collidable.BodyHandle.Value;
        return handle < bodyToTire.Length ? bodyToTire[handle] : -1;
    }

    void Prepare(float dt, IThreadDispatcher threadDispatcher)
    {
        var count = threadDispatcher == null ? 1 : threadDispatcher.ThreadCount;
        if (workers.Length < count)
        {
            var oldCount = workers.Length;
            Array.Resize(ref workers, count);
            for (int i = oldCount; i < count; ++i)
                workers[i] = new Worker();
        }
        foreach (var tire in tires)
        {
            if (tire != null && simulation.Bodies.BodyExists(tire.Wheel))
                tire.WasAsleep = !simulation.Bodies[tire.Wheel].Awake;
        }
    }

    void Update(float dt, IThreadDispatcher threadDispatcher)
    {
        reports.Clear();
        foreach (var worker in workers)
        {
            reports.AddRange(worker.Reports);
            worker.Reports.Clear();
        }
        //Threads find pairs in a random order. Sorting makes the results repeatable.
        reports.Sort(default(ReportComparer));

        //The narrow phase wakes bodies up when it creates a constraint between them and something that is awake. It never gets to do that for a tire.
        foreach (var report in reports)
        {
            var wheel = tires[report.Tire].Wheel;
            if (!simulation.Bodies[wheel].Awake && Hits(report, dt))
                simulation.Awakener.AwakenBody(wheel);
        }

        activeTires.Clear();
        for (int i = 0; i < tires.Count; ++i)
        {
            var tire = tires[i];
            if (tire == null || !simulation.Bodies.BodyExists(tire.Wheel))
                continue;
            var awake = simulation.Bodies[tire.Wheel].Awake;
            if (RecordPressures && (awake || !tire.Settled))
                RecordPreviousState(tire, awake && !tire.WasAsleep, dt / simulation.Solver.SubstepCount);
            //The constraints of a sleeping wheel keep holding it, and nothing about it can change.
            if (!awake)
                continue;
            tire.ReportCount = 0;
            tire.MeasureSubsteps = false;
            tire.Measured.Clear();
            activeTires.Add(i);
        }
        for (int i = 0; i < reports.Count; ++i)
        {
            var tire = tires[reports[i].Tire];
            if (tire.ReportCount++ == 0)
                tire.ReportStart = i;
        }

        TimestepDuration = dt;
        dispatcher = threadDispatcher;
        nextJob = -1;
        if (threadDispatcher != null && reports.Count > 4)
            threadDispatcher.DispatchWorkers(measureWorker, Math.Min(threadDispatcher.ThreadCount, (reports.Count + 1) / 2));
        else
            MeasureWorker(0);
        dispatcher = null;

        //Forget all lost constraints first. New ones could get the same handles.
        foreach (var index in activeTires)
        {
            var tire = tires[index];
            for (int i = tire.Patches.Count - 1; i >= 0; --i)
            {
                if (!Exists(tire, tire.Patches[i]))
                    tire.Patches.RemoveAt(i);
            }
        }
        foreach (var index in activeTires)
            UpdateConstraints(tires[index]);
    }

    /// <summary>
    /// Checks whether something hits a sleeping wheel in this timestep. Contacts are also reported for things that only pass by.
    /// </summary>
    bool Hits(in Report report, float dt)
    {
        //Pairs always contain something that is awake, so this can't be a static.
        var other = simulation.Bodies[report.Other.BodyHandle];
        for (int i = 0; i < report.Count; ++i)
        {
            var offset = report.WheelIsA ? report.Contacts[i] + simulation.Bodies[tires[report.Tire].Wheel].Pose.Position - other.Pose.Position : report.Contacts[i];
            var approach = Vector3.Dot(other.Velocity.Linear + Vector3.Cross(other.Velocity.Angular, offset), report.Normals[i]);
            if (report.Depths[i] + MathF.Max(0, approach) * dt > 0)
                return true;
        }
        return false;
    }

    void RecordPreviousState(Tire tire, bool awake, float substepDuration)
    {
        tire.Settled = !awake;
        tire.PreviousForces.Clear();
        GetForces(tire.Wheel, substepDuration, tire.PreviousForces);
        if (awake)
        {
            (tire.Compressions, tire.PreviousCompressions) = (tire.PreviousCompressions, tire.Compressions);
            Array.Clear(tire.Compressions);
        }
        else
            tire.Compressions.CopyTo(tire.PreviousCompressions, 0);
    }

    void MeasureWorker(int workerIndex)
    {
        var pool = dispatcher == null ? simulation.BufferPool : dispatcher.WorkerPools[workerIndex];
        int job;
        while ((job = Interlocked.Increment(ref nextJob)) < activeTires.Count)
        {
            var tire = tires[activeTires[job]];
            if (RecordPressures && !tire.WasAsleep)
                Array.Clear(tire.CellPressures);
            for (int i = 0; i < tire.ReportCount; ++i)
            {
                //Other threads work on other reports.
                Measure(tire, ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(reports)[tire.ReportStart + i], workers[workerIndex], pool, false);
            }
            if (RecordPressures)
            {
                //When the first sector suddenly lies somewhere else, nothing between the two states makes sense.
                QuaternionEx.TransformUnitY(simulation.Bodies[tire.Wheel].Pose.Orientation, out var axis);
                var startsAtX = GridStartsAtX(axis);
                if (startsAtX != tire.GridStartsAtX)
                    tire.Compressions.CopyTo(tire.PreviousCompressions, 0);
                tire.GridStartsAtX = startsAtX;
            }
        }
    }

    static RigidPose Predict(in BodyReference body, float dt)
    {
        PoseIntegration.Integrate(body.Pose, body.Velocity, dt, out var pose);
        return pose;
    }

    /// <summary>
    /// Measures tires next to edges where they will be in this substep. Substeps integrate poses first, using the velocities that the previous one ended with.
    /// </summary>
    void MeasureSubstep(int substepIndex)
    {
        //The bodies haven't moved yet since the timestep's own measurement. But if something was removed since then, that measurement has to do.
        if (substepIndex == 0)
        {
            foreach (var index in activeTires)
            {
                var tire = tires[index];
                if (tire != null && tire.MeasureSubsteps)
                    tire.MeasureSubsteps = IsComplete(tire);
            }
            return;
        }
        var dt = SubstepDuration;
        foreach (var index in activeTires)
        {
            var tire = tires[index];
            if (tire == null || !tire.MeasureSubsteps)
                continue;
            tire.Measured.Clear();
            var center = Predict(simulation.Bodies[tire.Wheel], dt).Position;
            for (int i = 0; i < tire.ReportCount; ++i)
            {
                //The contacts of the regular collision detection stay where they are on the other object.
                ref var stored = ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(reports)[tire.ReportStart + i];
                if (!stored.IsInReach)
                    continue;
                var report = stored;
                var otherPose = report.Other.Mobility == CollidableMobility.Static ? report.OtherPose : Predict(simulation.Bodies[report.Other.BodyHandle], dt);
                var turn = QuaternionEx.Concatenate(QuaternionEx.Conjugate(report.OtherPose.Orientation), otherPose.Orientation);
                var oldOffsetB = report.OtherPose.Position - report.WheelCenter;
                for (int j = 0; j < report.Count; ++j)
                {
                    var oldOffset = report.WheelIsA ? report.Contacts[j] : report.Contacts[j] + oldOffsetB;
                    var fromOther = QuaternionEx.Transform(oldOffset - oldOffsetB, turn);
                    var offset = fromOther + otherPose.Position - center;
                    report.Contacts[j] = report.WheelIsA ? offset : fromOther;
                    report.Normals[j] = QuaternionEx.Transform(report.Normals[j], turn);
                    report.Depths[j] += Vector3.Dot(offset - oldOffset, report.Normals[j]);
                }
                Measure(tire, ref report, substepWorker, substepPool, true);
                stored.WindowDirection = report.WindowDirection;
                stored.WindowAngle = report.WindowAngle;
            }
            UpdateConstraintsInSubstep(tire);
            //Another solve without collision detection must not use the same contacts again.
            if (substepIndex == simulation.Solver.SubstepCount - 1)
                tire.MeasureSubsteps = false;
        }
    }

    bool IsComplete(Tire tire)
    {
        if (!simulation.Bodies.BodyExists(tire.Wheel))
            return false;
        for (int i = 0; i < tire.ReportCount; ++i)
        {
            var other = reports[tire.ReportStart + i].Other;
            if (other.Mobility == CollidableMobility.Static ? !simulation.Statics.StaticExists(other.StaticHandle) :
                !simulation.Bodies.BodyExists(other.BodyHandle) || !simulation.Bodies[other.BodyHandle].Collidable.Shape.Exists)
                return false;
        }
        foreach (var patch in tire.Patches)
        {
            if (!Exists(tire, patch))
                return false;
        }
        return true;
    }

    /// <summary>
    /// Finds what a tire touches.
    /// </summary>
    /// <param name="ahead">Whether to measure where the bodies will be after the next substep has integrated their poses, instead of where they are.</param>
    void Measure(Tire tire, ref Report report, Worker worker, BufferPool pool, bool ahead)
    {
        var duration = ahead ? SubstepDuration : TimestepDuration;
        var description = tire.Description;
        var wheel = simulation.Bodies[tire.Wheel];
        var wheelPose = ahead ? Predict(wheel, duration) : wheel.Pose;
        var center = wheelPose.Position;
        QuaternionEx.TransformUnitY(wheelPose.Orientation, out var axis);
        GetGridBasis(axis, out var gridX, out var gridY);

        RigidPose otherPose;
        TypedIndex shape;
        Vector3 relativeVelocity = wheel.Velocity.Linear;
        Vector3* minimum, maximum;
        if (report.Other.Mobility == CollidableMobility.Static)
        {
            var other = simulation.Statics[report.Other.StaticHandle];
            otherPose = other.Pose;
            shape = other.Shape;
            simulation.BroadPhase.GetStaticBoundsPointers(other.Static.BroadPhaseIndex, out minimum, out maximum);
        }
        else
        {
            var other = simulation.Bodies[report.Other.BodyHandle];
            otherPose = ahead ? Predict(other, duration) : other.Pose;
            shape = other.Collidable.Shape;
            relativeVelocity -= other.Velocity.Linear + Vector3.Cross(other.Velocity.Angular, center - otherPose.Position);
            if (other.Awake)
                simulation.BroadPhase.GetActiveBoundsPointers(other.Collidable.BroadPhaseIndex, out minimum, out maximum);
            else
                simulation.BroadPhase.GetStaticBoundsPointers(other.Collidable.BroadPhaseIndex, out minimum, out maximum);
        }
        var otherMinimum = *minimum - center;
        var otherMaximum = *maximum - center;
        if (ahead && report.Other.Mobility != CollidableMobility.Static)
        {
            //The bounds are those from the start of the timestep.
            var motion = otherPose.Position - report.OtherPose.Position;
            var turn = QuaternionEx.Concatenate(QuaternionEx.Conjugate(report.OtherPose.Orientation), otherPose.Orientation);
            var turnedBy = new Vector3(MathF.Min(1, 2 * new Vector3(turn.X, turn.Y, turn.Z).Length()) * Vector3.Distance(otherMinimum, otherMaximum));
            otherMinimum += motion - turnedBy;
            otherMaximum += motion + turnedBy;
        }
        var shapes = simulation.Shapes[shape.Type];
        var shapeIndex = shape.Index;

        //Look beyond the surface of the tire as far as the wheel could get until the next measurement.
        var reach = description.Radius * 0.02f + relativeVelocity.Length() * duration;
        var halfWidth = description.Width * 0.5f;
        var lanes = description.Lanes;
        var rings = description.Rings;
        var stride = lanes + 2 * rings;
        var cellCount = CellCount(description);
        if (worker.Hits.Length < cellCount)
            worker.Hits = new Hit[cellCount];
        var hits = worker.Hits;
        var cells = worker.Cells;
        cells.Clear();
        var ringWidth = description.Radius / rings;
        var laneWidth = description.Width / lanes;
        var sectorAngle = MathF.Tau / description.Sectors;

        var hitsSomething = false;
        bool Cast(Vector3 origin, Vector3 direction, float length, out Hit hit)
        {
            var ray = new RayData { Origin = center + origin, Direction = direction };
            var handler = new ClosestHit { T = float.MaxValue };
            var maximumT = length + reach;
            shapes.RayTest(shapeIndex, otherPose, ray, ref maximumT, pool, ref handler);
            hit.Weight = 0;
            hit.Offset = origin + direction * handler.T;
            hit.Normal = handler.Normal;
            hit.Depth = length - handler.T;
            if (handler.T == float.MaxValue)
                return false;
            hitsSomething = true;
            var slope = Vector3.Dot(hit.Normal, direction);
            if (slope > 0)
            {
                //Shapes should report the side that the ray comes from. Don't rely on it.
                hit.Normal = -hit.Normal;
                slope = -slope;
            }
            //A surface along the column does not compress it. The transition must be smooth: a wheel can rest at any angle, and would shake if a tiny turn changed the force by much.
            hit.Weight = SmoothStep((-slope - 0.1f) / 0.25f);
            return hit.Weight > 0;
        }
        //Something that reaches deep into the tire keeps the direction in which it entered.
        float FavorKnownDirection(float depth, Vector3 normal, CollidableReference other)
        {
            var known = 0f;
            foreach (ref readonly var patch in System.Runtime.InteropServices.CollectionsMarshal.AsSpan(tire.Patches))
            {
                if (patch.Other.Packed == other.Packed)
                    known = MathF.Max(known, SmoothStep((Vector3.Dot(patch.SurfaceNormal, normal) - 0.7f) / 0.2f));
            }
            return depth * (1 - 0.75f * known);
        }
        float LaneRadius(float offset)
        {
            var relative = offset / halfWidth;
            return description.Radius - description.Crown * relative * relative;
        }
        //The face of the rim lies behind the rubber around it.
        float FaceDepth(float radius) => radius < description.RimRadius ? halfWidth - description.RimRecess : halfWidth;

        //The regular contacts tell which parts of the tire to look at. The window is as wide as a patch that is compressed down to the rim.
        Span<Vector3> contactDirections = stackalloc Vector3[4];
        for (int i = 0; i < report.Count; ++i)
        {
            var offset = report.WheelIsA ? report.Contacts[i] : report.Contacts[i] + otherPose.Position - center;
            offset -= axis * Vector3.Dot(offset, axis);
            var length = offset.Length();
            //A contact at the axle says nothing about the direction.
            contactDirections[i] = length > description.Radius * 0.1f ? offset / length : default;
        }
        var touchesSide = false;
        for (int i = 0; i < report.Count; ++i)
            touchesSide |= MathF.Abs(Vector3.Dot(report.Normals[i], axis)) > 0.3f;
        var windowCos = MathF.Min(0.7f, description.RimRadius / description.Radius - 0.02f);
        var lookedAtDirection = report.WindowDirection;
        var lookedAtCos = report.WindowAngle > 0 ? MathF.Cos(report.WindowAngle) : -2;
        Vector3 hitDirections = default;
        Span<bool> isHit = stackalloc bool[description.Sectors];
        isHit.Clear();

        for (int sector = 0; sector < description.Sectors; ++sector)
        {
            var (sin, cos) = MathF.SinCos((sector + 0.5f) * sectorAngle);
            var radial = gridX * cos + gridY * sin;
            var sectorHits = hits.AsSpan(sector * stride, stride);
            sectorHits.Fill(new Hit { Depth = float.MinValue });

            //In a substep, the wheel may have moved on to parts that the contacts don't tell about.
            var isNear = ahead && Vector3.Dot(lookedAtDirection, radial) >= lookedAtCos;
            for (int i = 0; i < report.Count && !ahead; ++i)
                isNear |= contactDirections[i] == default || Vector3.Dot(contactDirections[i], radial) > windowCos;
            if (!isNear)
                continue;
            //Skip sectors that don't come near the other object.
            var end = radial * (description.Radius + reach);
            var sideways = Vector3.Abs(axis) * (halfWidth + reach);
            var sectorMinimum = Vector3.Min(default, end) - sideways;
            var sectorMaximum = Vector3.Max(default, end) + sideways;
            if (Vector3.Max(sectorMinimum, otherMinimum) != Vector3.Min(Vector3.Max(sectorMinimum, otherMinimum), Vector3.Min(sectorMaximum, otherMaximum)))
                continue;

            hitsSomething = false;
            for (int lane = 0; lane < lanes; ++lane)
            {
                var offset = (lane + 0.5f) * laneWidth - halfWidth;
                if (Cast(axis * offset, radial, LaneRadius(offset), out var hit))
                    sectorHits[lane] = hit;
            }
            //Columns of the sidewalls only matter where something reaches deeper than their radius, or comes from the side.
            var reachedRadius = description.Radius;
            for (int lane = 0; lane < lanes; ++lane)
                reachedRadius = MathF.Min(reachedRadius, description.Radius - sectorHits[lane].Depth);
            for (int ring = 0; ring < rings; ++ring)
            {
                var radius = (ring + 0.5f) * ringWidth;
                if (!touchesSide && radius < reachedRadius)
                    continue;
                var origin = radial * radius;
                var faceDepth = FaceDepth(radius);
                if (Cast(origin, -axis, faceDepth, out var hit))
                    sectorHits[lanes + ring] = hit;
                if (Cast(origin, axis, faceDepth, out hit))
                    sectorHits[lanes + rings + ring] = hit;
            }

            isHit[sector] = hitsSomething;
            if (hitsSomething)
                hitDirections += radial;

            //Something between the columns of both sidewalls is stuck into the tread. The sidewalls must not pinch it.
            for (int ring = 0; ring < rings; ++ring)
            {
                ref var lower = ref sectorHits[lanes + ring];
                ref var upper = ref sectorHits[lanes + rings + ring];
                if (lower.Depth > 0 && upper.Depth > 0)
                {
                    var (lowerDepth, upperDepth) = (lower.Depth * lower.Weight, upper.Depth * upper.Weight);
                    lower.Weight *= MathF.Max(0, 1 - upperDepth / lowerDepth);
                    upper.Weight *= MathF.Max(0, 1 - lowerDepth / upperDepth);
                }
            }

            //Near the shoulder, an object is within reach of columns of both kinds. It belongs to the direction in which it entered less deeply.
            for (int direction = 0; direction < 2; ++direction)
            {
                var sign = direction * 2 - 1;
                var sideHits = sectorHits.Slice(lanes + direction * rings, rings);
                var sideDepth = 0f;
                Vector3 sideNormal = default, treadNormal = default;
                for (int ring = 0; ring < rings; ++ring)
                {
                    if (sideHits[ring].Depth * sideHits[ring].Weight > sideDepth)
                    {
                        sideDepth = sideHits[ring].Depth * sideHits[ring].Weight;
                        sideNormal = sideHits[ring].Normal;
                    }
                }
                //How much of a lane lies in the part of the tread that the side columns have found the object in.
                float GetOverlap(int lane) => Math.Clamp((((lane + 0.5f) * laneWidth - halfWidth) * sign - halfWidth + sideDepth) / laneWidth + 0.5f, 0, 1);
                var treadDepth = 0f;
                for (int lane = 0; lane < lanes; ++lane)
                {
                    var depth = sectorHits[lane].Depth * sectorHits[lane].Weight * GetOverlap(lane);
                    if (depth > treadDepth)
                    {
                        treadDepth = depth;
                        treadNormal = sectorHits[lane].Normal;
                    }
                }
                var treadShare = 1f;
                if (sideDepth > 0 && treadDepth > 0)
                {
                    var favoredSide = FavorKnownDirection(sideDepth, sideNormal, report.Other);
                    var favoredTread = FavorKnownDirection(treadDepth, treadNormal, report.Other);
                    treadShare = SmoothStep((favoredSide / (favoredSide + favoredTread) - 0.25f) * 2);
                }
                for (int lane = 0; lane < lanes; ++lane)
                {
                    var offset = ((lane + 0.5f) * laneWidth - halfWidth) * sign;
                    //Each lane belongs to the side that it is closer to. A lane exactly in the middle goes to +Y.
                    if ((lane * 2 + 1 >= lanes) != (direction == 1) || sectorHits[lane].Depth == float.MinValue)
                        continue;
                    var share = sectorHits[lane].Depth > 0 ? 1 + (treadShare - 1) * GetOverlap(lane) : 1;
                    AddCell(cells, sectorHits[lane], radial, laneWidth * description.Radius * sectorAngle, share,
                        description.TreadStiffness, LaneRadius(offset) - description.RimRadius, sector * stride + lane);
                }
                var sideShare = treadDepth > 0 && sideDepth > 0 ? 1 - treadShare : 1;
                for (int ring = 0; ring < rings; ++ring)
                {
                    if (sideHits[ring].Depth == float.MinValue)
                        continue;
                    var radius = (ring + 0.5f) * ringWidth;
                    AddCell(cells, sideHits[ring], axis * sign, radius * sectorAngle * ringWidth, sideHits[ring].Depth > 0 ? sideShare : 1,
                        description.SidewallStiffness, radius < description.RimRadius ? 0 : halfWidth * 0.6f, sector * stride + lanes + direction * rings + ring);
                }
            }
        }

        report.WindowAngle = 0;
        if (ahead && hitDirections.LengthSquared() > 1)
        {
            //Whatever touches the wheel in the next substep is within reach now. It can only turn about the axle as far as the wheel moves.
            report.WindowDirection = Vector3.Normalize(hitDirections);
            var smallestCos = 1f;
            for (int sector = 0; sector < description.Sectors; ++sector)
            {
                var (sin, cos) = MathF.SinCos((sector + 0.5f) * sectorAngle);
                if (isHit[sector])
                    smallestCos = MathF.Min(smallestCos, Vector3.Dot(report.WindowDirection, gridX * cos + gridY * sin));
            }
            report.WindowAngle = MathF.Acos(MathF.Max(-1, smallestCos)) + 2 * sectorAngle + MathF.Asin(MathF.Min(1, reach / description.RimRadius));
            if (report.WindowAngle >= MathF.PI)
                report.WindowAngle = 0;
        }

        //Something small may have slipped between the columns. The regular contacts know about it, so give them columns too, unless their neighbors already carry the load.
        Vector3 middle = default;
        for (int i = 0; i < report.Count; ++i)
            middle += report.Contacts[i] / report.Count;
        //Once something small is deep inside, the regular contacts may point to its sides only. Look again where it was pushed into the tread before.
        Hit followed = default;
        Vector3 followedRadial = default;
        float followedAlong = 0, followedArea = 0;
        foreach (ref readonly var patch in System.Runtime.InteropServices.CollectionsMarshal.AsSpan(tire.Patches))
        {
            if (patch.Other.Packed != report.Other.Packed || MathF.Abs(Vector3.Dot(patch.Normal, axis)) > 0.7f)
                continue;
            QuaternionEx.TransformWithoutOverlap(patch.Anchor, otherPose.Orientation, out var offset);
            offset += otherPose.Position - center;
            var along = Vector3.Dot(offset, axis);
            var radial = offset - axis * along;
            var radius = radial.Length();
            if (radius < 1e-5f * description.Radius || MathF.Abs(along) > halfWidth)
                continue;
            radial /= radius;
            if (Cast(axis * along, radial, LaneRadius(along), out var hit) && hit.Depth > followed.Depth)
            {
                followed = hit;
                followedRadial = radial;
                followedAlong = along;
            }
        }
        //Neighbors that already carry a few times the load of one more column make it unnecessary.
        var gridCellCount = cells.Count;
        float GetMissingShare(in Hit hit, float stiffness)
        {
            var support = 0f;
            var reachSquared = 4 * laneWidth * laneWidth;
            for (int i = 0; i < gridCellCount; ++i)
            {
                var cell = cells[i];
                var distanceSquared = Vector3.DistanceSquared(cell.Offset, hit.Offset);
                if (cell.Depth > 0 && distanceSquared < reachSquared)
                    support += cell.Stiffness * cell.Depth * cell.Area * cell.Scale * (1 - distanceSquared / reachSquared);
            }
            return MathF.Max(0, 1 - support / (3 * stiffness * hit.Depth * laneWidth * description.Radius * sectorAngle));
        }
        void AddTreadColumn(in Hit hit, Vector3 radial, float along, float area)
        {
            var lane = Math.Clamp((int)((along + halfWidth) / laneWidth), 0, lanes - 1);
            var index = GetSector(radial) * stride + lane;
            AddCell(cells, hit, radial, area, GetMissingShare(hit, description.TreadStiffness),
                description.TreadStiffness, LaneRadius(along) - description.RimRadius, index);
        }
        int GetSector(Vector3 radial)
        {
            var angle = MathF.Atan2(Vector3.Dot(radial, gridY), Vector3.Dot(radial, gridX));
            return Math.Clamp((int)((angle < 0 ? angle + MathF.Tau : angle) / sectorAngle), 0, description.Sectors - 1);
        }
        var columnArea = laneWidth * description.Radius * sectorAngle;
        for (int i = 0; i < report.Count; ++i)
        {
            if (report.Depths[i] <= 0)
                continue;
            var normal = report.Normals[i];
            var toMiddle = middle - report.Contacts[i];
            var inward = toMiddle * MathF.Min(1, 0.004f * description.Radius / MathF.Max(1e-12f, toMiddle.Length())) - normal * (0.002f * description.Radius);
            float along = 0, radius = 0;
            Vector3 radial = default, radialTread = default;
            Hit tread = default, side = default;
            bool hitTread = false, hitSide = false;
            var sign = 1;
            //Contacts lie on the surface of either of the two objects, and on the very edges of thin ones. Look a little inside of the other object at both places.
            for (int attempt = 0; attempt < 2; ++attempt)
            {
                var offset = report.Contacts[i] + inward + normal * (attempt * report.Depths[i]);
                if (!report.WheelIsA)
                    offset += otherPose.Position - center;
                var candidateAlong = Vector3.Dot(offset, axis);
                var candidateRadial = offset - axis * candidateAlong;
                var candidateRadius = candidateRadial.Length();
                if (candidateRadius < 1e-5f * description.Radius)
                    continue;
                candidateRadial /= candidateRadius;
                candidateAlong = Math.Clamp(candidateAlong, -halfWidth * 0.98f, halfWidth * 0.98f);
                candidateRadius = MathF.Min(candidateRadius, description.Radius * 0.98f);
                var candidateSign = candidateAlong < 0 ? -1 : 1;
                if (Cast(axis * candidateAlong, candidateRadial, LaneRadius(candidateAlong), out var hit) && hit.Depth > tread.Depth)
                {
                    hitTread = true;
                    tread = hit;
                    along = candidateAlong;
                    radialTread = candidateRadial;
                }
                if (Cast(candidateRadial * candidateRadius, axis * candidateSign, FaceDepth(candidateRadius), out hit) && hit.Depth > side.Depth)
                {
                    hitSide = true;
                    side = hit;
                    sign = candidateSign;
                    radius = candidateRadius;
                    radial = candidateRadial;
                }
            }
            if (hitTread && hitSide)
                hitTread = FavorKnownDirection(tread.Depth, tread.Normal, report.Other) <= FavorKnownDirection(side.Depth, side.Normal, report.Other);
            else if (!hitTread && !hitSide)
                continue;
            if (hitTread)
                AddTreadColumn(tread, radialTread, along, columnArea);
            else if (followed.Depth > 0 && FavorKnownDirection(1, side.Normal, report.Other) == 1)
                followedArea += columnArea;
            else
            {
                var ring = Math.Clamp((int)(radius / ringWidth), 0, rings - 1);
                var index = GetSector(radial) * stride + lanes + (sign > 0 ? rings : 0) + ring;
                AddCell(cells, side, axis * sign, columnArea, GetMissingShare(side, description.SidewallStiffness),
                    description.SidewallStiffness, radius < description.RimRadius ? 0 : halfWidth * 0.6f, index);
            }
        }

        if (followedArea > 0)
            AddTreadColumn(followed, followedRadial, followedAlong, followedArea);

        if (!ahead)
        {
            //Something narrow can be between all rays for now.
            report.IsInReach = cells.Count > 0 || hitDirections != default;
            for (int i = 0; i < report.Count; ++i)
                report.IsInReach |= report.Depths[i] + relativeVelocity.Length() * duration > 0;
        }
        if (cells.Count > 0)
            CreatePatches(tire, report, new Target { Shapes = shapes, ShapeIndex = shapeIndex, Pose = otherPose, WheelCenter = center, Pool = pool }, relativeVelocity, stride, lanes, axis, otherPose.Position - center, otherPose.Orientation, cells, ahead);
    }

    static float SmoothStep(float x)
    {
        x = Math.Clamp(x, 0, 1);
        return x * x * (3 - 2 * x);
    }

    static void AddCell(List<Cell> cells, in Hit hit, Vector3 direction, float area, float share, float stiffness, float rimDepth, int index)
    {
        var weight = hit.Weight * share;
        area *= weight;
        if (area <= 0)
            return;
        Cell cell;
        cell.Weight = weight;
        cell.Offset = hit.Offset;
        cell.Normal = hit.Normal;
        cell.Direction = direction;
        //Pressure acts along the normal of the surface, on the area that the column covers there. This makes the force the gradient of an elastic energy.
        cell.Scale = 1 / MathF.Max(0.25f, -Vector3.Dot(direction, hit.Normal));
        cell.Depth = hit.Depth;
        cell.RimDepth = rimDepth;
        cell.Area = area;
        cell.Stiffness = stiffness;
        cell.Index = index;
        cell.Group = -1;
        cells.Add(cell);
    }

    static float GetPressure(in Cell cell, float depth) => cell.Stiffness * MathF.Max(0, depth);

    /// <summary>
    /// Outline of what makes a dent, seen along its edge in the plane of the wheel: the outermost two of its faces and the edge between them.
    /// </summary>
    ref struct Outline
    {
        ReadOnlySpan<Cell> cells;
        int group;
        Hit other;
        Vector3 inward, sideways, axis, center, normal, shear;
        float range;
        Vector2 normalA, normalB, corner;
        float angleA, angleB, supportA, supportB;
        bool isEmpty, hasCorner;

        /// <summary>
        /// Moves something along the edge into the plane of the wheel. This makes no difference to the edge, even if it is oblique to the axle.
        /// </summary>
        readonly Vector2 Project(Vector3 v)
        {
            v += shear * Vector3.Dot(v, axis);
            return new(Vector3.Dot(v, inward), Vector3.Dot(v, sideways));
        }

        //The other face of an edge may belong to another patch. Faces that look at each other, like those of a groove, don't make an edge.
        readonly bool Contains(in Cell cell) => cell.Group == group ||
            range > 0 && Vector3.DistanceSquared(cell.Offset, center) < range * range &&
            Vector3.Dot(cell.Offset - center, normal) < 0.01f * range && Vector3.Dot(center - cell.Offset, cell.Normal) < 0.01f * range;

        void AddNormal(Vector3 faceNormal)
        {
            //The normal of the line in which the face cuts the plane of the wheel, which doesn't depend on the shear.
            var projected = new Vector2(Vector3.Dot(faceNormal, inward), Vector3.Dot(faceNormal, sideways));
            //A side face has no direction in this plane.
            if (projected.LengthSquared() < 0.1f)
                return;
            var angle = MathF.Atan2(projected.Y, projected.X);
            angleA = MathF.Min(angleA, angle);
            angleB = MathF.Max(angleB, angle);
        }

        void AddPoint(Vector3 point)
        {
            var offset = Project(point);
            supportA = MathF.Max(supportA, Vector2.Dot(offset, normalA));
            supportB = MathF.Max(supportB, Vector2.Dot(offset, normalB));
        }

        /// <param name="edge">Direction of the edge, or zero if there is none.</param>
        /// <param name="other">A point on the other face of the edge if no column reaches it. Its weight is zero if there is none.</param>
        public static Outline Create(ReadOnlySpan<Cell> cells, int group, Vector3 axis, Vector3 outward, Vector3 center, Vector3 normal, Vector3 edge, float range, in Hit other)
        {
            var alongAxis = Vector3.Dot(edge, axis);
            Outline outline = default;
            outline.cells = cells;
            outline.group = group;
            outline.other = other;
            outline.inward = -outward;
            outline.sideways = Vector3.Cross(axis, outward);
            outline.axis = axis;
            outline.center = center;
            outline.normal = normal;
            outline.range = edge == default ? 0 : range;
            //An edge that is almost parallel to the plane of the wheel never cuts it.
            outline.shear = edge * (-alongAxis / MathF.Max(alongAxis * alongAxis, 0.04f));
            outline.angleA = float.MaxValue;
            outline.angleB = float.MinValue;
            Vector3 previous = default;
            foreach (ref readonly var cell in cells)
            {
                if (cell.Normal == previous || !outline.Contains(cell))
                    continue;
                previous = cell.Normal;
                outline.AddNormal(cell.Normal);
            }
            if (other.Weight > 0)
                outline.AddNormal(other.Normal);
            if (outline.angleA > outline.angleB)
            {
                outline.isEmpty = true;
                return outline;
            }
            outline.normalA = new(MathF.Cos(outline.angleA), MathF.Sin(outline.angleA));
            outline.normalB = new(MathF.Cos(outline.angleB), MathF.Sin(outline.angleB));
            outline.supportA = outline.supportB = float.MinValue;
            foreach (ref readonly var cell in cells)
            {
                if (outline.Contains(cell))
                    outline.AddPoint(cell.Offset);
            }
            if (other.Weight > 0)
                outline.AddPoint(other.Offset);
            var determinant = outline.normalA.X * outline.normalB.Y - outline.normalA.Y * outline.normalB.X;
            outline.hasCorner = MathF.Abs(determinant) > 0.02f;
            if (outline.hasCorner)
                outline.corner = new Vector2(outline.supportA * outline.normalB.Y - outline.supportB * outline.normalA.Y, outline.supportB * outline.normalA.X - outline.supportA * outline.normalB.X) / determinant;
            return outline;
        }

        //Distance between the outline and the axle after the axle has moved.
        readonly float GetDistance(Vector2 motion)
        {
            if (hasCorner)
            {
                var toAxle = motion - corner;
                var angle = MathF.Atan2(toAxle.Y, toAxle.X);
                if (angle >= angleA && angle <= angleB)
                    return toAxle.Length();
            }
            return MathF.Max(Vector2.Dot(motion, normalA) - supportA, Vector2.Dot(motion, normalB) - supportB);
        }

        /// <summary>
        /// Gets the speed along the normal of the force at which the wheel moves past the outline instead of into it.
        /// </summary>
        public readonly float GetPassingSpeed(Vector3 forceNormal, Vector3 velocity, float dt)
        {
            if (isEmpty)
                return 0;
            var planarNormal = new Vector2(Vector3.Dot(forceNormal, inward), Vector3.Dot(forceNormal, sideways));
            var planarVelocity = Project(velocity);
            var closing = -Vector2.Dot(planarNormal, planarVelocity);
            if (closing <= 0)
                return 0;
            var motion = planarVelocity * dt;
            var distance = GetDistance(default);
            var closest = GetDistance(motion);
            var lengthSquared = motion.LengthSquared();
            if (hasCorner)
                closest = MathF.Min(closest, GetDistance(motion * Math.Clamp(Vector2.Dot(corner, motion) / lengthSquared, 0, 1)));
            if (angleA != angleB)
            {
                //Something small can end before its faces meet, but the points that were hit are certainly there.
                foreach (ref readonly var cell in cells)
                {
                    if (!Contains(cell))
                        continue;
                    var offset = Project(cell.Offset);
                    var share = Math.Clamp(Vector2.Dot(offset, motion) / lengthSquared, 0, 1);
                    closest = MathF.Min(closest, (offset - motion * share).Length());
                }
            }
            //What comes from the side of the wheel can't roll past it.
            var length = planarNormal.Length();
            return SmoothStep((length - 0.2f) / 0.3f) * MathF.Max(0, closing - length * MathF.Max(0, distance - closest) / dt);
        }
    }

    void CreatePatches(Tire tire, in Report report, in Target target, Vector3 relativeVelocity, int stride, int lanes, Vector3 axis, Vector3 offsetB, Quaternion orientationB, List<Cell> cells, bool ahead)
    {
        ref var description = ref tire.Description;
        var span = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(cells);
        //A force along the normal of one face is wrong as soon as the wheel has moved on to another. That matters if the difference isn't small compared to the thickness of the rubber.
        var turned = MeasuringTolerance * (description.Radius - description.RimRadius) / MathF.Max(1e-6f, relativeVelocity.Length() * TimestepDuration);
        var isUneven = false;
        foreach (ref readonly var cell in span)
            isUneven |= Vector3.Cross(cell.Normal, span[0].Normal).LengthSquared() > turned * turned || (turned < 1 && Vector3.Dot(cell.Normal, span[0].Normal) < 0);
        tire.MeasureSubsteps |= isUneven;
        if (RecordPressures && !ahead)
        {
            foreach (ref var cell in span)
            {
                tire.CellPressures[cell.Index] += GetPressure(cell, cell.Depth);
                ref var compression = ref tire.Compressions[cell.Index];
                compression = MathF.Max(compression, cell.Depth * MathF.Min(1, cell.Weight));
            }
        }
        for (int group = 0; group < MaximumPatchesPerPair; ++group)
        {
            //Start with the deepest cell that has no patch yet, and take everything that belongs to the same dent.
            var seed = -1;
            for (int i = 0; i < span.Length; ++i)
            {
                if (span[i].Group < 0 && (seed < 0 || span[i].Depth > span[seed].Depth))
                    seed = i;
            }
            if (seed < 0)
                break;
            var seedNormal = span[seed].Normal;
            var isTread = span[seed].Index % stride < lanes;
            if (isTread)
            {
                TakeDent(span, seed, group, axis, stride, lanes, description.Sectors, 0.05f * (description.Radius - description.RimRadius));
                //Pressure on a round tread points at the axle.
                var alongAxis = Vector3.Dot(seedNormal, axis);
                seedNormal = axis * alongAxis - span[seed].Direction * MathF.Sqrt(MathF.Max(0, 1 - alongAxis * alongAxis));
            }
            else
            {
                var minimumDot = group == MaximumPatchesPerPair - 1 ? 0 : 0.85f;
                foreach (ref var cell in span)
                {
                    if (cell.Group < 0 && cell.Index % stride >= lanes && Vector3.Dot(cell.Normal, seedNormal) >= minimumDot)
                        cell.Group = group;
                }
            }
            CreatePatch(tire, report, target, relativeVelocity, axis, offsetB, orientationB, span, group, isTread, seedNormal, ahead, ahead || isUneven ? SubstepDuration : TimestepDuration);
        }
    }

    /// <summary>
    /// Puts the columns of the tread around the deepest one into a group, up to where the tread is pressed in deeper again. Both faces of an edge make one dent, but the ground and a step on it make two.
    /// A hollow that wraps around the tread is split, too: it holds the wheel from several sides, which takes several forces that respond within the timestep.
    /// </summary>
    static void TakeDent(Span<Cell> cells, int seed, int group, Vector3 axis, int stride, int lanes, int sectors, float tolerance)
    {
        var alongAxis = Vector3.Dot(cells[seed].Normal, axis);
        bool Fits(in Cell cell) => cell.Group < 0 && cell.Index % stride < lanes && MathF.Abs(Vector3.Dot(cell.Normal, axis) - alongAxis) < 0.5f;
        Span<float> depths = stackalloc float[sectors];
        depths.Fill(float.MinValue);
        Span<Vector3> normals = stackalloc Vector3[sectors];
        foreach (ref readonly var cell in cells)
        {
            var sector = cell.Index / stride;
            if (Fits(cell) && cell.Depth > depths[sector])
            {
                depths[sector] = cell.Depth;
                normals[sector] = cell.Normal;
            }
        }
        Span<bool> taken = stackalloc bool[sectors];
        taken.Clear();
        var start = cells[seed].Index / stride;
        taken[start] = true;
        for (int step = -1; step <= 1; step += 2)
        {
            var lowest = depths[start];
            //The normals turn along with the tread in a hollow, and against it at an edge.
            float turn = 0, smallestTurn = 0;
            var previous = start;
            for (int i = 1; i < sectors; ++i)
            {
                var sector = ((start + step * i) % sectors + sectors) % sectors;
                if (taken[sector] || depths[sector] == float.MinValue || depths[sector] > lowest + tolerance)
                    break;
                if (normals[sector] != normals[previous])
                    turn += step * MathF.Atan2(Vector3.Dot(Vector3.Cross(normals[previous], normals[sector]), axis), Vector3.Dot(normals[previous], normals[sector]));
                smallestTurn = MathF.Min(smallestTurn, turn);
                if (turn > smallestTurn + MaximumHollowAngle)
                    break;
                previous = sector;
                lowest = MathF.Min(lowest, depths[sector]);
                taken[sector] = true;
            }
        }
        foreach (ref var cell in cells)
        {
            if (Fits(cell) && taken[cell.Index / stride])
                cell.Group = group;
        }
    }

    static void EvaluateForce(ReadOnlySpan<Cell> cells, int group, Vector3 normal, float compression, out float force, out float stiffness)
    {
        force = 0;
        stiffness = 0;
        foreach (ref readonly var cell in cells)
        {
            if (cell.Group != group)
                continue;
            var alignment = Vector3.Dot(cell.Normal, normal);
            if (alignment <= 0)
                continue;
            var scale = cell.Scale * alignment;
            var depth = cell.Depth + compression * scale;
            if (depth <= 0)
                continue;
            force += GetPressure(cell, depth) * cell.Area * scale;
            stiffness += cell.Stiffness * cell.Area * scale * scale;
        }
    }

    /// <summary>
    /// Gets by which angle the direction from the axle has to turn so that it lies between the normals of the faces, and whether there is only one face.
    /// </summary>
    static float GetAngleToNormals(ReadOnlySpan<Cell> cells, int group, Vector3 axis, Vector3 outward, out bool isFlat)
    {
        var sideways = Vector3.Cross(axis, outward);
        float smallest = float.MaxValue, largest = float.MinValue;
        isFlat = true;
        Vector3 previous = default;
        foreach (ref readonly var cell in cells)
        {
            if (cell.Group != group || cell.Normal == previous)
                continue;
            isFlat &= previous == default;
            previous = cell.Normal;
            float x = -Vector3.Dot(cell.Normal, outward), y = Vector3.Dot(cell.Normal, sideways);
            //A side face has no direction in this plane.
            if (x * x + y * y < 0.1f)
                continue;
            var angle = MathF.Atan2(y, x);
            smallest = MathF.Min(smallest, angle);
            largest = MathF.Max(largest, angle);
        }
        return smallest > largest ? 0 : Math.Clamp(0, smallest, largest);
    }

    /// <summary>
    /// Finds the direction of the edge that faces around a point make, if there is one.
    /// </summary>
    /// <param name="clarity">One if there is a single edge, down to zero if edges in all directions are equally close, as at a corner.</param>
    static bool TryGetEdge(ReadOnlySpan<Cell> cells, Vector3 center, Vector3 normal, float range, out Vector3 edge, out float clarity)
    {
        edge = default;
        clarity = 0;
        //Every edge of the face is perpendicular to its normal. The directions have no sign, so add up their squares.
        var x = Vector3.Normalize(Vector3.Cross(normal, MathF.Abs(normal.X) < 0.7f ? Vector3.UnitX : Vector3.UnitY));
        var y = Vector3.Cross(normal, x);
        float xx = 0, xy = 0, yy = 0;
        foreach (ref readonly var cell in cells)
        {
            var side = Vector3.Cross(cell.Normal, normal);
            if (side.LengthSquared() < 1e-4f)
                continue;
            var weight = cell.Area * cell.Weight * MathF.Max(0, 1 - Vector3.Distance(cell.Offset, center) / range);
            var along = new Vector2(Vector3.Dot(side, x), Vector3.Dot(side, y));
            xx += along.X * along.X * weight;
            xy += along.X * along.Y * weight;
            yy += along.Y * along.Y * weight;
        }
        var sum = xx + yy;
        if (sum < 1e-12f)
            return false;
        var difference = new Vector2(xx - yy, 2 * xy);
        clarity = difference.Length() / sum;
        var (sin, cos) = MathF.SinCos(0.5f * MathF.Atan2(difference.Y, difference.X));
        edge = x * cos + y * sin;
        return true;
    }

    /// <summary>
    /// Finds the direction of an edge if the columns of rubber only reach one of its faces. They would miss the other one if it is almost parallel to them.
    /// </summary>
    static bool TryFindEdge(in Target target, Vector3 center, Vector3 normal, Vector3 axis, Vector3 forward, in TireDescription description, out Vector3 edge, out float clarity, out Hit other)
    {
        edge = default;
        clarity = 1;
        other = default;
        var torque = Vector3.Dot(normal, forward);
        //Without an edge, the center of pressure lies where the normal has no torque.
        if (MathF.Abs(torque) < 0.02f)
            return false;
        //The other face takes the torque away, so it is on the side toward which it has to push. Look back at it from there, just below this face.
        var beyond = forward - normal * torque;
        var length = beyond.Length();
        if (length < 0.1f)
            return false;
        beyond *= -MathF.Sign(torque) / length;
        var ray = new RayData { Origin = target.WheelCenter + center + beyond * description.Radius - normal * (0.02f * description.Radius), Direction = -beyond };
        var handler = new ClosestHit { T = float.MaxValue };
        var maximumT = description.Radius * 1.5f;
        target.Shapes.RayTest(target.ShapeIndex, target.Pose, ray, ref maximumT, target.Pool, ref handler);
        if (handler.T < float.MaxValue)
            edge = Vector3.Cross(handler.Normal, normal);
        if (edge.LengthSquared() > 0.04f)
            other = new Hit { Offset = ray.Origin + ray.Direction * handler.T - target.WheelCenter, Normal = Vector3.Dot(handler.Normal, beyond) < 0 ? -handler.Normal : handler.Normal, Weight = 1 };
        else
            edge = axis - normal * Vector3.Dot(axis, normal);
        length = edge.Length();
        if (length < 0.1f)
            return false;
        edge /= length;
        return true;
    }

    /// <summary>
    /// What a tire touches.
    /// </summary>
    readonly struct Target
    {
        public required ShapeBatch Shapes { get; init; }
        public required int ShapeIndex { get; init; }
        public required RigidPose Pose { get; init; }
        public required Vector3 WheelCenter { get; init; }
        public required BufferPool Pool { get; init; }
    }

    void CreatePatch(Tire tire, in Report report, in Target target, Vector3 relativeVelocity, Vector3 axis, Vector3 offsetB, Quaternion orientationB, ReadOnlySpan<Cell> cells, int group, bool isTread, Vector3 normal, bool ahead, float duration)
    {
        ref var description = ref tire.Description;
        var rimDepth = description.Radius - description.RimRadius;

        //The motion that brings the first cell into contact; negative if something touches already.
        var touch = float.MaxValue;
        var rim = float.MaxValue;
        foreach (ref readonly var cell in cells)
        {
            if (cell.Group != group)
                continue;
            var scale = cell.Scale * MathF.Max(0.1f, Vector3.Dot(cell.Normal, normal));
            touch = MathF.Min(touch, -cell.Depth / scale);
            //The less a column belongs to this surface, the later it hits the rim.
            rim = MathF.Min(rim, (cell.RimDepth - cell.Depth) / scale + rimDepth * (1 / cell.Weight - 1));
        }
        var start = MathF.Max(0, touch + 0.02f * rimDepth);
        if (touch <= -0.02f * rimDepth)
            start = 0;

        //Center and direction of the pressure.
        var total = 0f;
        Vector3 center = default, direction = default;
        foreach (ref readonly var cell in cells)
        {
            if (cell.Group != group)
                continue;
            var force = GetPressure(cell, cell.Depth + start * cell.Scale * Vector3.Dot(cell.Normal, normal)) * cell.Area * cell.Scale;
            total += force;
            center += cell.Offset * force;
            direction += cell.Normal * force;
        }
        if (!(total > 0) || direction.LengthSquared() < 1e-6f * total * total)
            return;
        center /= total;
        direction /= total;
        //Small things are looked for where they really were, so remember that before the center moves.
        QuaternionEx.TransformWithoutOverlap(center - offsetB, QuaternionEx.Conjugate(orientationB), out var anchor);

        //A round tire looks the same after any turn about its axle, so pressure can't spin it: at an edge, where the force lies between the normals of both faces, it has no torque about the axle.
        var alongAxis = Vector3.Dot(center, axis);
        var outward = center - axis * alongAxis;
        var radius = outward.Length();
        var passing = 0f;
        normal = direction / direction.Length();
        if (radius > 0.05f * description.Radius)
        {
            outward /= radius;
            //The finite size of the cells moves the center of pressure a little. On a plain surface, only its normal counts.
            var angle = Math.Clamp(GetAngleToNormals(cells, group, axis, outward, out var isFlat), -CenterTolerance * MathF.Tau / description.Sectors, CenterTolerance * MathF.Tau / description.Sectors);
            outward = outward * MathF.Cos(angle) - Vector3.Cross(axis, outward) * MathF.Sin(angle);
            if (isTread)
                center = axis * alongAxis + outward * radius;
            var range = 0.5f * description.Radius;
            var faceNormal = normal;
            Hit other = default;
            if (TryGetEdge(cells, center, normal, range, out var edge, out var clarity) || TryFindEdge(target, center, normal, axis, Vector3.Cross(axis, outward), description, out edge, out clarity, out other))
            {
                //The faces of an edge may belong to different patches, and only together they have no torque. Remove it from each of them, but keep the force perpendicular to the edge, because nothing can push along an edge.
                var turning = Vector3.Cross(axis, outward);
                turning -= edge * Vector3.Dot(turning, edge);
                var sine = turning.Length();
                var share = clarity * SmoothStep((sine - SmallestEdgeSine) / (LargestEdgeSine - SmallestEdgeSine));
                if (share > 0)
                {
                    turning /= sine;
                    direction -= turning * (Vector3.Dot(direction, turning) * share);
                    var length = direction.Length();
                    if (length < 1e-3f)
                        return;
                    normal = direction / length;
                }
            }
            //Nothing rolls past a plane.
            if (!isFlat || edge != default)
                passing = Outline.Create(cells, group, axis, outward, center, faceNormal, edge, range, other).GetPassingSpeed(normal, relativeVelocity, duration);
        }

        TirePatch patch = default;
        patch.Offset = center;
        patch.Normal = normal;
        patch.Axis = axis;
        var forward = Vector3.Cross(axis, normal);
        var tread = forward.Length();
        if (tread < 0.1f)
        {
            //The sidewall has no rolling direction. Use the direction in which the wheel's surface moves.
            forward = Vector3.Cross(center, axis);
            forward -= normal * Vector3.Dot(forward, normal);
            if (forward.LengthSquared() < 1e-10f * description.Radius * description.Radius)
                forward = Vector3.Cross(normal, MathF.Abs(normal.X) < 0.7f ? Vector3.UnitX : Vector3.UnitY);
        }
        patch.Longitudinal = Vector3.Normalize(forward);
        var side = Vector3.Cross(normal, patch.Longitudinal);

        float varianceX = 0, varianceY = 0;
        foreach (ref readonly var cell in cells)
        {
            if (cell.Group != group)
                continue;
            var weight = GetPressure(cell, cell.Depth + start * cell.Scale * Vector3.Dot(cell.Normal, normal)) * cell.Area * cell.Scale / total;
            var x = Vector3.Dot(cell.Offset - center, patch.Longitudinal);
            var y = Vector3.Dot(cell.Offset - center, side);
            varianceX += x * x * weight;
            varianceY += y * y * weight;
        }

        //Tangents of a convex curve never exceed it, so the maximum of a few of them is a good approximation that is exact where the wheel is now.
        EvaluateForce(cells, group, normal, start, out var force0, out var stiffness0);
        EvaluateForce(cells, group, normal, start + 0.12f * rimDepth, out var force1, out var stiffness1);
        EvaluateForce(cells, group, normal, start + 0.4f * rimDepth, out var force2, out var stiffness2);
        patch.Stiffnesses = new Vector3(stiffness0, stiffness1, stiffness2);
        patch.Forces = new Vector3(force0, force1, force2) - patch.Stiffnesses * new Vector3(start, start + 0.12f * rimDepth, start + 0.4f * rimDepth);
        //The rim is hard, so its stiffness hardly depends on the size of what hits it.
        //Something may show up far inside of the rim, for example after teleporting. Don't shoot it out.
        patch.RimCompression = MathF.Max(rim, -0.2f * rimDepth);
        patch.SolidCompression = MathF.Max(rim + RimBending * rimDepth, patch.RimCompression);
        EvaluateForce(cells, group, normal, patch.RimCompression, out _, out var stiffnessAtRim);
        patch.RimStiffness = stiffnessAtRim + description.RimStiffness;
        patch.MeasuredAhead = ahead ? 1 : 0;

        patch.DampingTime = description.DampingTime;
        patch.PassingSpeed = passing;
        patch.RollingRadius = (center - axis * Vector3.Dot(center, axis)).Length() * tread;
        patch.Spread = new Vector2(varianceX, varianceY);
        //The variance of a parabolic pressure distribution is a fifth of its squared half length.
        patch.HalfLength = MathF.Min(description.Radius * 0.5f, MathF.Sqrt(5 * varianceX));
        patch.TwistRadius = MathF.Sqrt(varianceX + varianceY) + 0.01f * description.Radius;
        patch.RollingResistance = MathF.Max(description.RollingResistance, report.RollingResistance) * description.Radius;
        var friction = report.Friction * (1 + description.LoadSensitivity);
        patch.LongitudinalFriction = description.LongitudinalFriction * friction;
        patch.LateralFriction = description.LateralFriction * friction;
        patch.SlidingFriction = description.SlidingFriction;
        patch.SlidingSpeed = description.SlidingSpeed;
        patch.LoadSensitivity = description.LoadSensitivity / description.ReferenceLoad;
        patch.LongitudinalStiffness = description.LongitudinalStiffness;
        patch.LateralStiffness = description.LateralStiffness;
        patch.RelaxationLength = description.RelaxationLength;
        tire.Measured.Add(new MeasuredPatch { Other = report.Other, OffsetB = offsetB, Patch = patch, SurfaceNormal = direction / direction.Length(), Anchor = anchor });
    }

    bool HasReport(Tire tire, CollidableReference other)
    {
        for (int i = 0; i < tire.ReportCount; ++i)
        {
            if (reports[tire.ReportStart + i].Other.Packed == other.Packed)
                return true;
        }
        return false;
    }

    /// <summary>
    /// Finds a new measurement for a constraint that is free. Constraints with statics don't refer to them, so any of them will do.
    /// </summary>
    static int FindUnused(in Patch state, ReadOnlySpan<MeasuredPatch> measured)
    {
        //If there are too few spares, the patches that press the hardest matter most.
        var best = -1;
        var highestForce = float.NegativeInfinity;
        for (int i = 0; i < measured.Length; ++i)
        {
            var other = measured[i].Other;
            var force = measured[i].Patch.Forces.X + measured[i].Patch.Stiffnesses.X * measured[i].Patch.Compression;
            if (!measured[i].Used && force > highestForce && (other.Packed == state.Other.Packed || (other.Mobility == CollidableMobility.Static && state.Other.Mobility == CollidableMobility.Static)))
            {
                best = i;
                highestForce = force;
            }
        }
        return best;
    }

    /// <summary>
    /// Finds the new measurement that continues a patch: the one with the most similar direction. Returns -1 if there is none.
    /// </summary>
    static int FindContinuation(in Patch state, ReadOnlySpan<MeasuredPatch> measured, float minimumDot)
    {
        var best = -1;
        for (int i = 0; i < measured.Length; ++i)
        {
            var dot = Vector3.Dot(measured[i].Patch.Normal, state.Normal);
            if (!measured[i].Used && measured[i].Other.Packed == state.Other.Packed && dot > minimumDot)
            {
                best = i;
                minimumDot = dot;
            }
        }
        return best;
    }

    /// <summary>
    /// Continues a patch with a new measurement. The rubber stays bent the way it was.
    /// </summary>
    static void Continue(ref Patch state, in TirePatch old, ref MeasuredPatch target)
    {
        target.Used = true;
        state.Normal = target.Patch.Normal;
        state.SurfaceNormal = target.SurfaceNormal;
        state.Anchor = target.Anchor;
        var deflection = old.Longitudinal * old.Deflection.X + Vector3.Cross(old.Normal, old.Longitudinal) * old.Deflection.Y;
        target.Patch.Deflection = new Vector3(
            Vector3.Dot(deflection, target.Patch.Longitudinal),
            Vector3.Dot(deflection, Vector3.Cross(target.Patch.Normal, target.Patch.Longitudinal)), old.Deflection.Z);
    }

    void ApplyInSubstep(in Patch state, in TirePatch patch, Vector3 offsetB)
    {
        if (state.Other.Mobility == CollidableMobility.Static)
            simulation.Solver.ApplyDescriptionWithoutWaking(state.Constraint, new TireContactOneBody { Patch = patch });
        else
            simulation.Solver.ApplyDescriptionWithoutWaking(state.Constraint, new TireContact { OffsetB = offsetB, Patch = patch });
    }

    void ClearImpulses(in Patch state)
    {
        var reference = simulation.Solver.GetConstraintReference(state.Constraint);
        BundleIndexing.GetBundleIndices(reference.IndexInTypeBatch, out var bundleIndex, out var innerIndex);
        ref var bundle = ref Unsafe.Add(ref Unsafe.AsRef<TireContactAccumulatedImpulses>(reference.TypeBatch.AccumulatedImpulses.Memory), bundleIndex);
        ref var lanes = ref Unsafe.As<TireContactAccumulatedImpulses, Vector<float>>(ref GatherScatter.GetOffsetInstance(ref bundle, innerIndex));
        for (int i = 0; i < Unsafe.SizeOf<TireContactAccumulatedImpulses>() / Unsafe.SizeOf<Vector<float>>(); ++i)
            GatherScatter.GetFirst(ref Unsafe.Add(ref lanes, i)) = 0;
    }

    /// <summary>
    /// Creates a patch without any force. Another surface may show up during the timestep, but constraints can't be added while the solver runs.
    /// </summary>
    void AddSpare(Tire tire, in Report report)
    {
        QuaternionEx.TransformUnitY(simulation.Bodies[tire.Wheel].Pose.Orientation, out var axis);
        GetGridBasis(axis, out var longitudinal, out var normal);
        var patch = new TirePatch
        {
            Normal = normal, Axis = axis, Longitudinal = longitudinal,
            RelaxationLength = 1, TwistRadius = 1, SlidingSpeed = 1, LongitudinalStiffness = 1, LateralStiffness = 1
        };
        var constraint = report.Other.Mobility == CollidableMobility.Static ?
            simulation.Solver.Add(tire.Wheel, new TireContactOneBody { Patch = patch }) :
            simulation.Solver.Add(tire.Wheel, report.Other.BodyHandle, new TireContact { OffsetB = report.OtherPose.Position - report.WheelCenter, Patch = patch });
        tire.Patches.Add(new Patch { Constraint = constraint, Other = report.Other });
    }

    /// <summary>
    /// Gives the existing constraints to what was measured in a substep. What is left over exerts no force.
    /// </summary>
    void UpdateConstraintsInSubstep(Tire tire)
    {
        var measured = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(tire.Measured);
        var patches = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(tire.Patches);
        Span<bool> isContinued = stackalloc bool[patches.Length];
        for (int i = 0; i < patches.Length; ++i)
        {
            ref var state = ref patches[i];
            var best = FindContinuation(state, measured, 0.7f);
            //A wheel that just woke up doesn't know yet what it stands on. Those patches stay as they are.
            isContinued[i] = best >= 0 || (state.Normal != default && !HasReport(tire, state.Other));
            if (best < 0)
                continue;
            ReadPatch(state, out var old);
            Continue(ref state, old, ref measured[best]);
            ApplyInSubstep(state, measured[best].Patch, measured[best].OffsetB);
        }
        for (int i = 0; i < patches.Length; ++i)
        {
            if (isContinued[i])
                continue;
            ref var state = ref patches[i];
            ClearImpulses(state);
            var next = FindUnused(state, measured);
            if (next >= 0)
            {
                ref var target = ref measured[next];
                target.Used = true;
                state = new Patch { Constraint = state.Constraint, Other = target.Other, Normal = target.Patch.Normal, SurfaceNormal = target.SurfaceNormal, Anchor = target.Anchor };
                ApplyInSubstep(state, target.Patch, target.OffsetB);
            }
            else if (state.Normal != default)
            {
                ReadPatch(state, out var old);
                old.Forces = old.Stiffnesses = old.Deflection = default;
                old.RimStiffness = 0;
                state = new Patch { Constraint = state.Constraint, Other = state.Other };
                //Without a force, it doesn't matter where the patch is.
                ApplyInSubstep(state, old, default);
            }
        }
    }

    void UpdateConstraints(Tire tire)
    {
        var measured = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(tire.Measured);
        var solver = simulation.Solver;
        //Keep the constraints of patches that still exist, so that their impulses and deflections carry over.
        //A wheel that just woke up has no reports about what it stood on, so those patches stay as they were for one more timestep.
        for (int i = tire.WasAsleep ? -1 : tire.Patches.Count - 1; i >= 0; --i)
        {
            var state = tire.Patches[i];
            var best = FindContinuation(state, measured, 0.7f);
            if (best < 0)
            {
                solver.Remove(state.Constraint);
                tire.Patches.RemoveAt(i);
                continue;
            }
            ref var target = ref measured[best];
            ReadPatch(state, out var old);
            Continue(ref state, old, ref target);
            tire.Patches[i] = state;
            if (target.Other.Mobility == CollidableMobility.Static)
                solver.ApplyDescription(state.Constraint, new TireContactOneBody { Patch = target.Patch });
            else
                solver.ApplyDescription(state.Constraint, new TireContact { OffsetB = target.OffsetB, Patch = target.Patch });
        }
        foreach (ref var target in measured)
        {
            if (target.Used)
                continue;
            var constraint = target.Other.Mobility == CollidableMobility.Static ?
                solver.Add(tire.Wheel, new TireContactOneBody { Patch = target.Patch }) :
                solver.Add(tire.Wheel, target.Other.BodyHandle, new TireContact { OffsetB = target.OffsetB, Patch = target.Patch });
            tire.Patches.Add(new Patch { Constraint = constraint, Other = target.Other, Normal = target.Patch.Normal, SurfaceNormal = target.SurfaceNormal, Anchor = target.Anchor });
        }
        if (!tire.MeasureSubsteps || solver.SubstepCount == 1)
            return;
        int staticSpares = 0, lastStatic = 0, dynamicCount = 0;
        for (int i = 0; i < tire.ReportCount; ++i)
        {
            var report = reports[tire.ReportStart + i];
            if (report.IsInReach && report.Other.Mobility != CollidableMobility.Static)
                ++dynamicCount;
        }
        //Every constraint of a wheel needs its own batch, so a pile of small things gets fewer spares each.
        var dynamicSpares = Math.Clamp(MaximumDynamicSpares / Math.Max(1, dynamicCount), 1, MaximumPatchesPerPair);
        for (int i = 0; i < tire.ReportCount; ++i)
        {
            ref var report = ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(reports)[tire.ReportStart + i];
            report.WheelCenter = simulation.Bodies[tire.Wheel].Pose.Position;
            report.OtherPose = report.Other.Mobility == CollidableMobility.Static ? simulation.Statics[report.Other.StaticHandle].Pose : simulation.Bodies[report.Other.BodyHandle].Pose;
            if (!report.IsInReach)
                continue;
            if (report.Other.Mobility == CollidableMobility.Static)
            {
                lastStatic = i;
                staticSpares = Math.Min(MaximumPatchesPerPair, staticSpares + MaximumPatchesPerPair - CountPatches(tire, report.Other));
                continue;
            }
            for (int j = Math.Min(dynamicSpares, MaximumPatchesPerPair - CountPatches(tire, report.Other)); j > 0; --j)
                AddSpare(tire, report);
        }
        //All statics share the same spares.
        for (int i = 0; i < staticSpares; ++i)
            AddSpare(tire, reports[tire.ReportStart + lastStatic]);
    }

    static int CountPatches(Tire tire, CollidableReference other)
    {
        var count = 0;
        foreach (var patch in tire.Patches)
        {
            if (patch.Other.Packed == other.Packed)
                ++count;
        }
        return count;
    }
}
