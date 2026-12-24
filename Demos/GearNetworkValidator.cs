using System;
using System.Collections.Generic;

namespace Demos;

/// <summary>
/// Validates a network of gear couplings before any constraints are created, for a sandbox-style constructor.
/// Each coupling asserts <c>wTo = ratio * wFrom</c> about the shafts' spin axes. A closed loop of gears is only
/// physically consistent if the product of ratios around it is 1; an inconsistent loop over-constrains the solver
/// and produces jitter or exploding impulses, so it should be rejected (or one coupling dropped).
/// <para>Uses a weighted union-find: each shaft tracks its spin ratio relative to its component root, so adding a
/// coupling either merges two components or checks the implied ratio of an existing loop in near-constant time.</para>
/// <para>Scope: 2-body gear couplings (the common cycle source). Planetary/differential (3-body sum) relations are
/// not pairwise ratios and are not folded into this check; validate those by other means.</para>
/// </summary>
public sealed class GearNetworkValidator
{
    readonly Dictionary<int, int> parent = new();
    readonly Dictionary<int, float> ratioToParent = new(); // wNode = ratioToParent * wParent
    readonly List<string> warnings = new();

    const float RelativeTolerance = 1e-3f;

    /// <summary>Human-readable warnings for inconsistent or degenerate couplings rejected so far.</summary>
    public IReadOnlyList<string> Warnings => warnings;

    void EnsureShaft(int id)
    {
        if (!parent.ContainsKey(id))
        {
            parent[id] = id;
            ratioToParent[id] = 1f;
        }
    }

    // Returns the component root of 'id' and the ratio r such that w_id = r * w_root.
    // ponytail: no path compression. Sandbox gear networks are tiny; O(depth) walk is fine. Add compression if a
    // network ever gets thousands of shafts deep.
    (int root, float ratioToRoot) Find(int id)
    {
        EnsureShaft(id);
        var ratio = 1f;
        var current = id;
        while (parent[current] != current)
        {
            ratio *= ratioToParent[current];
            current = parent[current];
        }
        return (current, ratio);
    }

    /// <summary>
    /// Registers a gear coupling <c>wTo = ratio * wFrom</c>. Returns true if accepted (new coupling or a consistent
    /// redundant loop), false if it creates an inconsistent loop or is degenerate (in which case a warning is recorded).
    /// </summary>
    public bool AddGear(int from, int to, float ratio)
    {
        if (ratio == 0f || !float.IsFinite(ratio))
        {
            warnings.Add($"gear {from}->{to}: degenerate ratio {ratio}");
            return false;
        }

        var (rootFrom, ratioFrom) = Find(from); // w_from = ratioFrom * w_rootFrom
        var (rootTo, ratioTo) = Find(to);       // w_to   = ratioTo   * w_rootTo

        if (rootFrom == rootTo)
        {
            // Same component already: the loop implies w_to/w_from = ratioTo/ratioFrom. It must match the requested ratio.
            var implied = ratioTo / ratioFrom;
            // Relative to the ratios themselves: reduction chains have ratios far below 1. Written so that an implied ratio that is not finite is rejected, too.
            if (!(MathF.Abs(implied - ratio) <= RelativeTolerance * MathF.Min(MathF.Abs(implied), MathF.Abs(ratio))))
            {
                warnings.Add($"inconsistent gear loop: coupling {from}->{to} ratio {ratio:0.###} conflicts with implied ratio {implied:0.###}");
                return false;
            }
            return true; // consistent, redundant loop
        }

        // Merge components: attach rootTo under rootFrom.
        // w_to = ratio * w_from  =>  ratioTo * w_rootTo = ratio * ratioFrom * w_rootFrom  =>  w_rootTo = (ratio * ratioFrom / ratioTo) * w_rootFrom
        parent[rootTo] = rootFrom;
        ratioToParent[rootTo] = ratio * ratioFrom / ratioTo;
        return true;
    }
}
