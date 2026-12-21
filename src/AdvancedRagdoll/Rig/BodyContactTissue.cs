// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;

namespace AdvancedRagdoll;

/// <summary>
/// The contact materials of the Biomechanics body (Ragdoll.BioContacts.cs): how far the tissue between two bodies of
/// the same ragdoll gives before bone meets bone, and the friction of a body part on the ground. Plain numbers, no
/// BEPU types. Sources are given per constant; "memory" marks a number written from memory and not checked against
/// the paper, "guess" one chosen for the order of magnitude only. Nothing here was tuned to a recording.
/// </summary>
internal static class BodyContactTissue
{
    // === Self contact ===============================================================================================

    /// <summary>
    /// The tissue on one side of a self contact: its Young's modulus (Pa) and how deep it can be pressed before bone is
    /// met (m). Soft is relaxed muscle under fat (belly, chest, thigh, calf, upper arm, buttocks); bony is skin over
    /// bone (head, elbow, knee, the front of the shin, hands, feet).
    /// </summary>
    internal readonly record struct Tissue(float Modulus, float Layer);

    /// <summary>Indentation modulus of relaxed muscle and fat in vivo, about 10-50 kPa at small strain (memory: indentation
    /// studies of the thigh and buttock for pressure-ulcer models, e.g. Linder-Ganz et al. 2007, J Biomech 40:1443;
    /// Then et al. 2007). 25 kPa: a middle value.</summary>
    internal const float SoftModulus = 25e3f;

    /// <summary>Skin and the thin layer over a bone: several times stiffer than muscle (memory: skin indentation moduli of
    /// 0.1-0.5 MPa over bony sites). 150 kPa: a guess inside that range.</summary>
    internal const float BonyModulus = 150e3f;

    /// <summary>Poisson's ratio of soft tissue, nearly incompressible (memory: 0.45-0.49 in the same models).</summary>
    internal const float Poisson = 0.49f;

    /// <summary>The depth a soft region gives before bone takes the load (m), per region. Guesses for the order of
    /// magnitude: a fraction (about a third to a half) of the muscle and fat over the bone.</summary>
    internal const float BellyLayer = 0.025f, ChestLayer = 0.015f, PelvisLayer = 0.025f, ThighLayer = 0.025f,
        CalfLayer = 0.02f, UpperArmLayer = 0.015f, ForearmLayer = 0.01f, NeckLayer = 0.01f;

    /// <summary>Skin over bone gives a few millimetres (guess).</summary>
    internal const float BonyLayer = 0.004f;

    /// <summary>The contact's Hertz stiffness K in F = K d^1.5 for two tissues and the effective radius of curvature of
    /// the touching surfaces: K = 4/3 E* sqrt(R), 1/E* = (1 - nu^2)/E1 + (1 - nu^2)/E2 (Hertz 1882; the elastic part of
    /// Hunt and Crossley 1975, J Appl Mech 42:440, both memory).</summary>
    internal static float HertzStiffness(Tissue a, Tissue b, float radius)
    {
        if (!(a.Modulus > 0) || !(b.Modulus > 0) || !(radius > 0)) return 0;
        var effective = 1f / ((1 - Poisson * Poisson) / a.Modulus + (1 - Poisson * Poisson) / b.Modulus);
        return 4f / 3f * effective * MathF.Sqrt(radius);
    }

    /// <summary>The effective radius of two curved surfaces, 1/R = 1/R1 + 1/R2.</summary>
    internal static float EffectiveRadius(float a, float b)
        => a > 0 && b > 0 ? 1f / (1f / a + 1f / b) : MathF.Max(0, MathF.Max(a, b));

    /// <summary>
    /// The elastic force of the contact at depth <paramref name="depth"/>: Hertz F = K d^1.5 while the two layers give
    /// (d up to <paramref name="layer"/>, both layers together), then bone on bone: the force at the layer plus
    /// <paramref name="hard"/> (N/m) times the depth beyond it. Continuous and rising, so stiffness grows with depth.
    /// </summary>
    internal static float Force(float depth, float stiffness, float layer, float hard)
    {
        if (!(depth > 0)) return 0;
        if (depth <= layer) return stiffness * depth * MathF.Sqrt(depth);
        return stiffness * layer * MathF.Sqrt(layer) + hard * (depth - layer);
    }

    /// <summary>The Hunt-Crossley dissipation c in F = K d^1.5 (1 + 1.5 c v) (s/m): OpenSim's HuntCrossleyForce form
    /// (Sherman, Seth and Delp), with c about 1-2 s/m in its gait models' foot contacts (memory). 1.5: a middle value
    /// for soft tissue.</summary>
    internal const float Dissipation = 1.5f;

    /// <summary>
    /// The spring the solver's soft contact needs at depth <paramref name="depth"/> to give the force of
    /// <see cref="Force"/> there: k = F/d (the secant stiffness: the solver's spring pushes k d at that depth) as a
    /// frequency for the contact's effective mass m, f = sqrt(k/m) / 2 pi; and the damping ratio of the Hunt-Crossley
    /// dissipation, b = 1.5 c F, zeta = b / (2 sqrt(k m)). The frequency stays between <paramref name="minFrequency"/>
    /// and <paramref name="maxFrequency"/>, the damping ratio between <paramref name="minDamping"/> and 2.
    /// </summary>
    internal static (float Frequency, float DampingRatio) Spring(float depth, float stiffness, float layer, float hard,
        float mass, float minFrequency, float maxFrequency, float minDamping)
    {
        var d = MathF.Max(depth, MinimumDepth);
        var force = Force(d, stiffness, layer, hard);
        var k = force / d;
        if (!(mass > 0) || !(k > 0)) return (minFrequency, Math.Clamp(minDamping, 0, 2));
        var frequency = Math.Clamp(MathF.Sqrt(k / mass) / (2 * MathF.PI), minFrequency, maxFrequency);
        // The spring the solver will use (after the clamp), so the ratio describes the damping actually applied.
        var used = mass * MathF.Pow(2 * MathF.PI * frequency, 2);
        var damping = 1.5f * Dissipation * force / (2 * MathF.Sqrt(used * mass));
        return (frequency, Math.Clamp(damping, minDamping, 2));
    }

    /// <summary>The depth the spring is evaluated at when a contact is just touching or still apart (m): a contact found
    /// ahead of touching carries nothing, and the solver needs a spring there (numerical floor).</summary>
    internal const float MinimumDepth = 0.001f;

    /// <summary>The Hertz stiffness of a tissue pressed on the ground, which does not give: 1/E* = (1 - nu^2)/E.</summary>
    internal static float HertzStiffnessOnRigid(Tissue a, float radius)
        => a.Modulus > 0 && radius > 0 ? 4f / 3f * a.Modulus / (1 - Poisson * Poisson) * MathF.Sqrt(radius) : 0;

    // === Resting on the ground =======================================================================================

    /// <summary>The half-width of the patch a curved body of radius <paramref name="radius"/> pressed
    /// <paramref name="depth"/> into a flat surface touches: a = sqrt(R d) (Hertz, memory).</summary>
    internal static float PatchRadius(float radius, float depth) => MathF.Sqrt(MathF.Max(0, radius) * MathF.Max(0, depth));

    /// <summary>How much of the patch the centre of pressure may use before a body resting on it rolls: a body on a
    /// patch of half-width a carries a moment up to N a only with all the pressure at the edge; half of that (guess: the
    /// pressure of a soft patch does not gather at its edge).</summary>
    internal const float RollingLever = 0.5f;

    /// <summary>The largest moment a resting patch holds against rolling (N m): RollingLever N a.</summary>
    internal static float RollingMoment(float normalForce, float patchRadius)
        => RollingLever * MathF.Max(0, normalForce) * MathF.Max(0, patchRadius);

    /// <summary>The largest moment a patch holds against turning about its normal (N m): for a circular Hertz patch
    /// 3 pi / 16 mu N a (Johnson 1985, Contact Mechanics, memory).</summary>
    internal static float SpinMoment(float friction, float normalForce, float patchRadius)
        => 3f * MathF.PI / 16f * MathF.Max(0, friction) * MathF.Max(0, normalForce) * MathF.Max(0, patchRadius);

    // === Ground friction ============================================================================================

    /// <summary>The friction of a body part on the ground: static and kinetic coefficients.</summary>
    internal readonly record struct Friction(float Static, float Kinetic);

    /// <summary>Clothing on a floor (the trunk, pelvis, thighs, upper arms): textile on concrete or wood about 0.4-0.7
    /// static (guess from the order of textile friction data; a clothed body sliding on a road, from pedestrian throw
    /// reconstructions, about 0.4-0.8 kinetic, memory). 0.8 static, 0.6 kinetic was measured as well: no better.</summary>
    internal static readonly Friction Cloth = new(0.6f, 0.45f);

    /// <summary>The knee and the shin on the ground. A kneeling body rests most of its weight on the bony front of
    /// the knee and the shin's edge, which press into the ground through a thin layer and grip it: with the cloth value
    /// the knees of a kneeling body slid forward and the body sat back onto its heels (measured; the change is between
    /// 0.8 and 0.9). No velocity dependence (guess: no data found for this contact).</summary>
    internal static readonly Friction Knee = new(1f, 1f);

    /// <summary>Bare skin on a dry floor (hands, forearms, neck): skin friction coefficients of about 0.4-1 on dry rough
    /// surfaces (memory: Derler and Gerhardt 2012, Tribol Lett 45:1, review).</summary>
    internal static readonly Friction Skin = new(0.8f, 0.6f);

    /// <summary>The head: hair over the scalp slides more easily than skin (guess).</summary>
    internal static readonly Friction Hair = new(0.5f, 0.35f);

    /// <summary>Shoe soles on a dry floor: static coefficients about 0.6-1 (memory: Chang et al. 2001, Ergonomics 44:1217,
    /// slip-resistance review).</summary>
    internal static readonly Friction Sole = new(0.9f, 0.7f);

    /// <summary>The slip speed of the Stribeck curve (m/s): the friction falls from static to kinetic over about this
    /// slip. Guess: soft materials show it at millimetres to centimetres per second.</summary>
    internal const float StribeckSpeed = 0.03f;

    /// <summary>mu(v) = mu_k + (mu_s - mu_k) exp(-(v / v0)^2) (the Stribeck form without its viscous term; e.g. Andersson,
    /// Soderberg and Bjorklund 2007, Tribol Int 40:580, memory).</summary>
    internal static float Coefficient(Friction friction, float slip)
    {
        if (!float.IsFinite(slip)) return friction.Kinetic;
        var x = slip / StribeckSpeed;
        return friction.Kinetic + (friction.Static - friction.Kinetic) * MathF.Exp(-x * x);
    }
}
