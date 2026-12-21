// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;

namespace AdvancedRagdoll;

// Biomechanics grabs (Ragdoll.BioGrab.cs): the arithmetic, free of the simulation so the tests can drive it.
//
//   force budget   one grabber exerts one bounded total force; the grips share it by what each needs, not equally
//   reach          two held points cannot be further apart, or closer, than the chain of bones between them allows;
//                  targets that ask for more are pulled back onto what the chain can reach
//   coupling       each held point follows its target through a critically damped spring-damper sized on the mass
//                  it drives (a virtual coupling), not on the one light body it happens to hold
//   slip           a grip that stays saturated slides along its bone towards the pull, a bounded distance
internal static class GripMechanics
{
    // --- Force budget -------------------------------------------------------------------------------------------------

    /// <summary>A grip whose force reached this fraction of its cap in the last step is saturated: it would have used
    /// more. Guess (a tolerance on the solver's clamp, not a measured quantity).</summary>
    internal const float SaturatedFraction = .95f;

    /// <summary>A saturated grip asks for this much more than it got, so the share moves towards it step by step.
    /// Guess.</summary>
    internal const float SaturatedHeadroom = .5f;

    /// <summary>Every grip keeps at least this fraction of an equal share, so a grip that needed nothing a moment ago
    /// can still take up load. Guess.</summary>
    internal const float MinimumShareOfEqual = .2f;

    /// <summary>The caps follow the demand with this time constant (seconds), so they do not chatter from step to step.
    /// Guess, of the order of a muscle's activation time (Zajac 1989, 10-20 ms activation, 40-60 ms deactivation; from
    /// memory).</summary>
    internal const float BudgetTimeConstant = .05f;

    /// <summary>What a grip asks for, from the force it applied in the last step and its cap then.</summary>
    internal static float Demand(float appliedForce, float cap)
    {
        if (!(appliedForce > 0) || !float.IsFinite(appliedForce)) return 0f;
        return cap > 0 && appliedForce >= SaturatedFraction * cap ? cap * (1 + SaturatedHeadroom) : appliedForce;
    }

    /// <summary>The total split by demand: every grip gets a floor of <see cref="MinimumShareOfEqual"/> of an equal
    /// share, the rest goes in proportion to demand; the caps sum to <paramref name="total"/>. With no demand at all the
    /// split is equal.</summary>
    internal static void Share(ReadOnlySpan<float> demand, float total, Span<float> caps)
    {
        var n = demand.Length;
        if (n == 0) return;
        if (!(total > 0))
        {
            for (var i = 0; i < n; i++) caps[i] = 0f;
            return;
        }
        var floor = MinimumShareOfEqual * total / n;
        var rest = total - n * floor;
        var sum = 0f;
        for (var i = 0; i < n; i++) sum += Valid(demand[i]);
        for (var i = 0; i < n; i++)
            caps[i] = floor + (sum > 0 ? rest * Valid(demand[i]) / sum : rest / n);

        static float Valid(float d) => float.IsFinite(d) && d > 0 ? d : 0f;
    }

    /// <summary>One step of a first-order follower with time constant <see cref="BudgetTimeConstant"/>, discretized
    /// exactly (the same path at any step).</summary>
    internal static float Follow(float current, float goal, float dt)
        => goal + (current - goal) * MathF.Exp(-MathF.Max(0f, dt) / BudgetTimeConstant);

    // --- Reach --------------------------------------------------------------------------------------------------------

    /// <summary>Targets are kept within this fraction of the chain's full length: a chain pulled exactly straight has
    /// every joint on its stop. Guess.</summary>
    internal const float ReachFraction = .97f;

    /// <summary>The distances the two ends of a chain of rigid links joined by ball joints can take:
    /// [max(0, 2 * longest - total), total] (the workspace of a serial chain of spherical joints: the triangle
    /// inequality applied link by link). Joint limits only shrink it.</summary>
    internal static (float Min, float Max) Reach(ReadOnlySpan<float> links)
    {
        float total = 0f, longest = 0f;
        foreach (var l in links)
        {
            if (!(l > 0) || !float.IsFinite(l)) continue;
            total += l;
            longest = MathF.Max(longest, l);
        }
        return (MathF.Max(0f, 2 * longest - total), total);
    }

    /// <summary>Moves two targets along the line between them until their distance lies in
    /// [<paramref name="min"/>, <paramref name="max"/>]; <paramref name="weightA"/> (0..1) of the correction goes to
    /// <paramref name="a"/>, the rest to <paramref name="b"/>. Returns how far they were moved in all.</summary>
    internal static float Project(ref Vector3 a, ref Vector3 b, float min, float max, float weightA)
    {
        if (!(max > 0) || max < min) return 0f;
        var d = b - a;
        var length = d.Length();
        float goal;
        if (length > max) goal = max;
        else if (length < min) goal = min;
        else return 0f;
        var axis = length > 1e-6f ? d / length : Vector3.UnitX;
        var excess = length - goal; // > 0: too far apart, < 0: too close
        var w = Math.Clamp(weightA, 0f, 1f);
        a += axis * (excess * w);
        b -= axis * (excess * (1 - w));
        return MathF.Abs(excess);
    }

    // --- Coupling -----------------------------------------------------------------------------------------------------

    /// <summary>The coupling's natural frequency on the mass it drives (Hz). Chosen so the body hangs at most
    /// g / (2 pi f)^2 = 1.6 cm below a still hand under its full weight and follows hand motion up to a few hertz
    /// (voluntary arm motion stays below about 5 Hz; from memory). Guess.</summary>
    internal const float CouplingFrequency = 4f;

    /// <summary>Critical damping: the held point reaches a moved target without overshoot (Colgate, Stanley &amp;
    /// Brown 1995, virtual coupling for haptic display; from memory).</summary>
    internal const float CouplingDamping = 1f;

    /// <summary>
    /// A soft constraint's spring is defined on the effective mass of what it holds (BEPU: frequency and damping ratio
    /// on the constraint's effective mass, integrated implicitly, so independent of the step). A grip holds one light
    /// body (a head, a hand) but drives a whole body behind it, so a coupling of stiffness k = M w^2 and damping
    /// c = 2 z M w on the driven mass M becomes, on the held body's effective mass m: w' = w sqrt(M / m),
    /// z' = z sqrt(M / m). Returns the frequency (Hz) and damping ratio to hand to the constraint.
    /// </summary>
    internal static (float Frequency, float DampingRatio) Coupling(float drivenMass, float effectiveMass,
        float frequency = CouplingFrequency, float damping = CouplingDamping)
    {
        if (!(drivenMass > 0) || !(effectiveMass > 0)) return (frequency, damping);
        var ratio = MathF.Sqrt(drivenMass / effectiveMass);
        return (frequency * ratio, damping * ratio);
    }

    /// <summary>The effective mass of a point at <paramref name="offset"/> (world, from the centre of mass) of a body
    /// along <paramref name="direction"/>: 1 / (1/m + (r x n) . I^-1 (r x n)).</summary>
    internal static float EffectiveMass(float inverseMass, Vector3 offset, Vector3 direction,
        Func<Vector3, float> inverseMomentAbout)
    {
        var n = direction.LengthSquared() > 1e-12f ? Vector3.Normalize(direction) : -Vector3.UnitY;
        var arm = Vector3.Cross(offset, n);
        var rotational = 0f;
        var l = arm.Length();
        if (l > 1e-6f) rotational = l * l * inverseMomentAbout(arm / l);
        var w = inverseMass + rotational;
        return w > 0 ? 1f / w : 0f;
    }

    // --- Slip ---------------------------------------------------------------------------------------------------------

    /// <summary>A grip saturated this long (seconds) starts to slide. Guess: longer than a jerk, shorter than a hold.
    /// </summary>
    internal const float SlipDelay = .15f;

    /// <summary>How fast a sliding grip moves along the bone (m/s) when the pull is along it. Guess.</summary>
    internal const float SlipSpeed = .3f;

    /// <summary>The new position of a grip along its bone (body frame, metres from the body's centre) after one step of
    /// slip towards the pull. <paramref name="pullAlong"/>: the pull's direction cosine with the bone (-1..1);
    /// <paramref name="halfLength"/>: the grip stays within +-halfLength of the centre (the bone's own segment).</summary>
    internal static float Slip(float position, float pullAlong, float saturatedSeconds, float halfLength, float dt)
    {
        if (saturatedSeconds < SlipDelay || !(halfLength > 0) || !(dt > 0)) return position;
        var next = position + SlipSpeed * Math.Clamp(pullAlong, -1f, 1f) * dt;
        var bound = MathF.Max(halfLength, MathF.Abs(position)); // never pulled back in if it started outside
        return Math.Clamp(next, -bound, bound);
    }
}
