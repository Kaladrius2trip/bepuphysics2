using System;

namespace Demos.Demos.Cars;

/// <summary>
/// Shape and rubber of a soft tire. The wheel's body stays rigid; its cylinder is the undeformed outer surface of the tire.
/// </summary>
public struct TireDescription
{
    /// <summary>
    /// Outer radius of the tire without load. Should match the radius of the wheel's cylinder.
    /// </summary>
    public float Radius;
    /// <summary>
    /// Width of the tire. Should match the length of the wheel's cylinder.
    /// </summary>
    public float Width;
    /// <summary>
    /// Radius of the rim. Anything that reaches it is stopped, but not thrown back.
    /// </summary>
    public float RimRadius;
    /// <summary>
    /// How far the face of the rim lies behind the surface of the sidewalls.
    /// </summary>
    public float RimRecess;
    /// <summary>
    /// How much smaller the radius is at the edges of the tread than in the middle. Gives the contact patch rounded ends.
    /// </summary>
    public float Crown;
    /// <summary>
    /// Pressure of the tread per unit of compression.
    /// </summary>
    public float TreadStiffness;
    /// <summary>
    /// Pressure of the sidewalls per unit of compression along the axle.
    /// </summary>
    public float SidewallStiffness;
    /// <summary>
    /// Stiffness of the rim in units of force per unit of compression, no matter how small the thing is that reaches it. The rim takes up the energy of an impact instead of returning it.
    /// </summary>
    public float RimStiffness;
    /// <summary>
    /// Damping of the tire relative to its stiffness. Higher values take more energy out of a bounce.
    /// </summary>
    public float DampingTime;
    /// <summary>
    /// Coefficient of friction along the rolling direction at the reference load. Multiplied by the friction of the surface.
    /// </summary>
    public float LongitudinalFriction;
    /// <summary>
    /// Coefficient of friction across the rolling direction at the reference load. Multiplied by the friction of the surface.
    /// </summary>
    public float LateralFriction;
    /// <summary>
    /// Fraction of the friction that is left when the tire slides quickly.
    /// </summary>
    public float SlidingFriction;
    /// <summary>
    /// Sliding speed at which half of the difference between full and sliding friction is lost.
    /// </summary>
    public float SlidingSpeed;
    /// <summary>
    /// Load that the tire is made for.
    /// </summary>
    public float ReferenceLoad;
    /// <summary>
    /// How quickly the coefficient of friction drops with load. 0 for none; with 0.15, twice the reference load leaves 88% of it.
    /// </summary>
    public float LoadSensitivity;
    /// <summary>
    /// Longitudinal force per unit of load and slip ratio, for small slip.
    /// </summary>
    public float LongitudinalStiffness;
    /// <summary>
    /// Lateral force per unit of load and radian of slip angle, for small angles.
    /// </summary>
    public float LateralStiffness;
    /// <summary>
    /// Rolling distance over which the tire's force follows a change of slip.
    /// </summary>
    public float RelaxationLength;
    /// <summary>
    /// Rolling resistance force as a fraction of the load.
    /// </summary>
    public float RollingResistance;
    /// <summary>
    /// Number of cells around the tire.
    /// </summary>
    public int Sectors;
    /// <summary>
    /// Number of cells across the tread.
    /// </summary>
    public int Lanes;
    /// <summary>
    /// Number of rings of cells on each sidewall, from the axle to the tread.
    /// </summary>
    public int Rings;

    /// <summary>
    /// Creates a road tire that is compressed by the given distance when it carries its load on flat ground.
    /// </summary>
    public static TireDescription Create(float radius, float width, float load, float deflection)
    {
        TireDescription tire;
        tire.Radius = radius;
        tire.Width = width;
        tire.RimRadius = radius * 0.65f;
        tire.RimRecess = width * 0.1f;
        tire.Crown = deflection * 0.5f;
        tire.LongitudinalFriction = 1.05f;
        tire.LateralFriction = 1;
        tire.SlidingFriction = 0.75f;
        tire.SlidingSpeed = 3;
        tire.ReferenceLoad = load;
        tire.LoadSensitivity = 0.15f;
        tire.LongitudinalStiffness = 24;
        tire.LateralStiffness = 17;
        tire.RelaxationLength = radius;
        tire.RollingResistance = 0.012f;
        tire.Sectors = 120;
        tire.Lanes = 5;
        tire.Rings = 5;
        //About 8% of critical damping for the load bouncing on the tire. Light parts like the wheel itself are damped more.
        tire.DampingTime = 0.16f / MathF.Sqrt(1.5f * 10 / deflection);

        //Load of a tire with unit stiffness: pressure is proportional to the compression along the radius.
        const int steps = 64;
        var sum = 0f;
        for (int i = 0; i < steps; ++i)
        {
            var lateral = (i + 0.5f) / steps * 2 - 1;
            var laneRadius = radius - tire.Crown * lateral * lateral;
            var limit = MathF.Acos(MathF.Min(1, (radius - deflection) / laneRadius));
            for (int j = 0; j < steps; ++j)
            {
                var angle = (j + 0.5f) / steps * limit;
                var cos = MathF.Cos(angle);
                sum += (laneRadius - (radius - deflection) / cos) / cos * (2 * limit * radius / steps) * (width / steps);
            }
        }
        tire.TreadStiffness = load / sum;
        tire.SidewallStiffness = tire.TreadStiffness * 0.6f;
        tire.RimStiffness = 20 * load / deflection;
        return tire;
    }

    /// <summary>
    /// Converts a tire that is described in meters to a scene with another unit of length, and to another mass of the vehicle.
    /// </summary>
    /// <param name="length">Units per meter.</param>
    /// <param name="mass">Factor for the mass, and so for all forces.</param>
    public readonly TireDescription Rescale(float length, float mass)
    {
        var tire = this;
        tire.Radius *= length;
        tire.Width *= length;
        tire.RimRadius *= length;
        tire.RimRecess *= length;
        tire.Crown *= length;
        tire.SlidingSpeed *= length;
        tire.RelaxationLength *= length;
        //The acceleration of gravity has the unit of length too, so forces grow with it.
        tire.ReferenceLoad *= mass * length;
        tire.TreadStiffness *= mass / (length * length);
        tire.SidewallStiffness *= mass / (length * length);
        tire.RimStiffness *= mass;
        return tire;
    }
}
