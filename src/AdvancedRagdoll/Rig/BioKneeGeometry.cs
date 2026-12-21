// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;

namespace AdvancedRagdoll;

// Biomechanics: the geometry of the one anatomical knee (Ragdoll.BioKnee.cs builds the constraints from it).
//
// The knee coordinate theta is the signed angle of a shin direction about the knee axis n, measured in a frame the
// thigh carries: t0 is the reference pose's shin direction (projected off n), f0 = n x t0 the way the shin folds, so
// theta = 0 in the reference pose and flexion is positive. Every bound is written as "the angle between a direction
// the child carries and one the parent carries stays under a maximum", which is what a BEPU SwingLimit enforces:
//   theta >= lo   <=>  angle(s, Fold(lo + 90 deg)) <= 90 deg
//   theta <= hi   <=>  angle(s, Fold(hi - 90 deg)) <= 90 deg
//   sideways      <=>  angle(s, +n) <= 90 deg - psiRef + slack  and  angle(s, -n) <= 90 deg + psiRef + slack
internal static class BioKneeGeometry
{
    /// <summary>
    /// What a start pose outside a bound is given: the bound opens to the pose plus this, and closes again only as the
    /// joint comes back (<see cref="Ratchet"/>). The same 0.05 rad as the other start-pose containments (ContainStart).
    /// </summary>
    internal const float StartMargin = 0.05f;

    /// <summary>The lever of the load the stops are sized for: the body's weight at 0.1 m from the knee.</summary>
    internal const float LoadLever = 0.1f;

    /// <summary>How far that load may push a stop: 3 degrees.</summary>
    internal const float LoadDeflection = 3f * MathF.PI / 180f;

    /// <summary>
    /// The shank's sideways play about the knee, either side (varus / valgus laxity of an extended knee is a few
    /// degrees; a guess within that).
    /// </summary>
    internal const float SidewaysSlack = 2f * MathF.PI / 180f;

    /// <summary>Damping ratio of the stops (critical).</summary>
    internal const float StopDamping = 1f;

    /// <summary>
    /// The knee axis in the reference pose: perpendicular to the thigh, and to the direction the shin folds, which is
    /// backwards (the body's forward reversed) off the thigh. Not the cross product of thigh and shin: a reference pose
    /// stands with the leg nearly straight, and what bend it has is mostly sideways (the legs of an A-pose), which
    /// would turn the axis towards the front.
    /// </summary>
    internal static Vector3 KneeAxis(Vector3 thigh, Vector3 forward)
    {
        thigh = Vector3.Normalize(thigh);
        var back = -forward - thigh * Vector3.Dot(-forward, thigh);
        if (back.LengthSquared() < 1e-6f) return Vector3.Zero;
        return Vector3.Normalize(Vector3.Cross(thigh, Vector3.Normalize(back)));
    }

    /// <summary>The frame theta is measured in: the reference shin direction off the axis, and the fold direction.</summary>
    internal static bool Frame(Vector3 axis, Vector3 referenceShin, out Vector3 t0, out Vector3 f0)
    {
        var t = referenceShin - axis * Vector3.Dot(referenceShin, axis);
        if (t.LengthSquared() < 1e-6f) { t0 = f0 = Vector3.Zero; return false; }
        t0 = Vector3.Normalize(t);
        f0 = Vector3.Cross(axis, t0);
        return true;
    }

    /// <summary>The direction at knee angle <paramref name="theta"/> in the frame (t0, f0).</summary>
    internal static Vector3 Fold(Vector3 t0, Vector3 f0, float theta) => MathF.Cos(theta) * t0 + MathF.Sin(theta) * f0;

    /// <summary>The knee angle of a shin direction, and how far it leans off the knee's plane (towards +n positive).</summary>
    internal static float Theta(Vector3 shin, Vector3 t0, Vector3 f0) =>
        MathF.Atan2(Vector3.Dot(shin, f0), Vector3.Dot(shin, t0));

    internal static float Lean(Vector3 shin, Vector3 axis) =>
        MathF.Asin(Math.Clamp(Vector3.Dot(Vector3.Normalize(shin), axis), -1f, 1f));

    internal static float Angle(Vector3 a, Vector3 b) =>
        MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)), -1f, 1f));

    /// <summary>
    /// The maximum a bound starts with: its anatomical value, or the start pose plus <see cref="StartMargin"/> when the
    /// pose is already past it.
    /// </summary>
    internal static float Admit(float anatomical, float measured) =>
        measured > anatomical ? MathF.Min(MathF.PI, measured + StartMargin) : anatomical;

    /// <summary>
    /// The ratchet: an opened bound follows the joint back towards its anatomical value, never away from it. Depends on
    /// the measured angle only, not on time.
    /// </summary>
    internal static float Ratchet(float anatomical, float current, float measured) =>
        MathF.Max(anatomical, MathF.Min(current, measured + StartMargin));

    /// <summary>
    /// The spring frequency (Hz) that holds a stop to <see cref="LoadDeflection"/> under the body's weight at
    /// <see cref="LoadLever"/>: k = m g l / deflection, f = sqrt(k / I) / 2 pi with I the effective moment of the two
    /// bodies about the stop's axis (1 / inverseMoment). Capped at half the solver's substep rate, where a BEPU spring
    /// stops getting stiffer.
    /// </summary>
    internal static float StopFrequency(float bodyMass, float inverseMoment, float substepRate)
    {
        var k = bodyMass * RagdollTuning.Gravity * LoadLever / LoadDeflection;
        var f = MathF.Sqrt(k * inverseMoment) / (2 * MathF.PI);
        return float.IsFinite(f) ? Math.Clamp(f, 1f, substepRate * .5f) : substepRate * .5f;
    }
}
