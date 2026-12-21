// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
namespace AdvancedRagdoll;

// The pieces of the biomechanics' passive tissue model that are not the leg curves (PassiveLegMoments): a two-joint
// tendon, the progressive resistance of a ball joint towards the end of its range, the ratchet that takes back a limit
// opened for the hand-off pose, and the implicit step that turns a moment into an impulse.
internal static class PassiveTissue
{
    // === Implicit moment ===========================================================================================

    /// <summary>
    /// The angular impulse of one step on one joint coordinate for an elastic moment <paramref name="moment"/> whose
    /// local stiffness is <paramref name="stiffness"/> (-dM/dq, N*m/rad, at least 0) and a viscous moment
    /// -<paramref name="damping"/> w (N*m*s/rad): J = dt (M - (beta K dt + d) w) / (1 + dt (beta K dt + d) / I), with w
    /// the coordinate's rate and 1/I the coordinate's inverse moment of inertia (the two bodies' together).
    /// <para>
    /// The viscous moment is fully implicit. The elastic one is implicit by the fraction beta of its stiffness, the
    /// smallest that keeps the step stable with a factor two of margin: with a = K dt^2 / I and c = d dt / I, the step
    /// (velocity, then position with the new velocity) is stable for a (1 - 2 beta) &lt;= 4 + 2c, so
    /// beta = max(0, (1 - (2 + c) / a) / 2). A joint whose own frequency the step resolves (a &lt;= 2 + c) gets beta 0:
    /// symplectic Euler, no numerical damping; only a joint too stiff for the step (its period near two steps or less)
    /// is damped numerically, by about beta K dt in N*m*s/rad, up to K dt / 2 as a grows. That part is what remains of
    /// the step dependence: a frequency the step cannot represent is taken out, not followed.
    /// </para>
    /// </summary>
    internal static float Impulse(float moment, float stiffness, float damping, float speed, float inverseMoment, float dt)
    {
        if (!(dt > 0) || !(inverseMoment > 0)) return 0;
        var k = MathF.Max(0, stiffness);
        var d = MathF.Max(0, damping);
        var a = k * dt * dt * inverseMoment;
        var c = d * dt * inverseMoment;
        var beta = a > 2 + c ? 0.5f * (1 - (2 + c) / a) : 0;
        var resist = beta * k * dt + d;
        var j = dt * (moment - resist * speed) / (1 + dt * resist * inverseMoment);
        return float.IsFinite(j) ? j : 0;
    }

    // === The moment as a spring in the solver ======================================================================

    /// <summary>A spring in the solver (a servo's or a soft limit's): its zero <see cref="Target"/> on the coordinate,
    /// its frequency (Hz) and damping ratio, which BEPU takes relative to the constraint's effective mass, and the most
    /// moment it may give (N*m; infinite for a linear spring).</summary>
    internal readonly record struct Spring(float Target, float Frequency, float DampingRatio, float MaximumForce)
    {
        /// <summary>No spring: the constraint is to stay open.</summary>
        internal bool Open => !(Frequency > 0) || !(MaximumForce > 0);
    }

    /// <summary>
    /// A passive moment linearised where the joint is, as a spring the solver applies: at the coordinate's value
    /// <paramref name="q"/> the moment is <paramref name="moment"/> (positive towards a larger q) and falls with q at the
    /// local stiffness <paramref name="stiffness"/> (-dM/dq, N*m/rad); the tissue's viscosity is
    /// <paramref name="damping"/> (N*m*s/rad); 1/I is the coordinate's inverse moment of inertia (both bodies).
    /// <para>
    /// The spring's zero lies at q + M/K, so it gives M now and follows the curve's slope as the joint moves within the
    /// step; its frequency is sqrt(K/I) / 2pi and its damping ratio d / (2 sqrt(K I)), so stiffness and viscosity are the
    /// tissue's in N*m/rad and N*m*s/rad at any step length. Above <paramref name="maxFrequency"/> the stiffness is cut
    /// to that frequency's and the zero moved so that the moment now stays M. A coordinate where the curve has no slope
    /// (held at a value past the range the curves were fitted on) gets the constant moment: a spring whose zero lies
    /// one radian away, capped at |M|.
    /// </para>
    /// <para>
    /// In the solver the moment is part of the same solve as gravity, the contacts and the joints, spread over its
    /// substeps and warm-started: a joint held still by the ground has a constant spring force that the contacts carry,
    /// and the bodies can come to rest and sleep. Applied as an impulse before the solve (Impulse) the same moment put
    /// one to five radians per second on the light segments every step, which the constraints took out again within the
    /// step, leaving them shaking (measured on the replay recordings).
    /// </para>
    /// </summary>
    internal static Spring Linearise(float q, float moment, float stiffness, float damping, float inverseMoment,
        float maxFrequency)
    {
        if (!(inverseMoment > 0) || !float.IsFinite(q) || !float.IsFinite(moment) || !(maxFrequency > 0)) return default;
        var d = MathF.Max(0, damping);
        if (!(stiffness > 0) || !float.IsFinite(stiffness))
        {
            if (moment == 0) return default;
            // The constant moment: the spring saturates at it everywhere within a radian.
            var k0 = MathF.Abs(moment) / ConstantMomentReach * 10;
            var w0 = MathF.Min(MathF.Sqrt(k0 * inverseMoment), 2 * MathF.PI * maxFrequency);
            return new(q + MathF.Sign(moment) * ConstantMomentReach, w0 / (2 * MathF.PI), d * inverseMoment / (2 * w0),
                MathF.Abs(moment));
        }
        var w = MathF.Sqrt(stiffness * inverseMoment);
        var k = stiffness;
        if (w > 2 * MathF.PI * maxFrequency)
        {
            w = 2 * MathF.PI * maxFrequency;
            k = w * w / inverseMoment;
        }
        // c = 2 zeta w I, so zeta = c (1/I) / (2 w).
        return new(q + moment / k, w / (2 * MathF.PI), d * inverseMoment / (2 * w), float.MaxValue);
    }

    /// <summary>How far (rad) the zero of a constant-moment spring lies from the joint: it stays saturated over a
    /// step's motion.</summary>
    private const float ConstantMomentReach = 1f;

    /// <summary>The highest spring frequency (Hz) the passive moments get: the spine's (Ragdoll.Torso.cs), well inside
    /// what the solver's 16 substeps at 60 steps a second hold.</summary>
    internal const float MaxFrequency = 120f;


    // === Two-joint tendon ==========================================================================================

    /// <summary>
    /// A tendon path over two joints: its stretch beyond slack is s = ArmA qA + ArmB qB (each arm signed, so that a
    /// positive product lengthens the path), its force F = Stiffness max(0, s)^2, and the generalized force on each
    /// coordinate is -Arm F (the tendon pulls the coordinates back towards slack).
    /// </summary>
    internal readonly record struct Tendon(float ArmA, float ArmB, float Stiffness)
    {
        internal (float MomentA, float MomentB, float StiffnessA, float StiffnessB) Evaluate(float qA, float qB)
        {
            var s = ArmA * qA + ArmB * qB;
            if (!(s > 0) || !(Stiffness > 0)) return default;
            var force = Stiffness * s * s;
            return (-ArmA * force, -ArmB * force, 2 * Stiffness * s * ArmA * ArmA, 2 * Stiffness * s * ArmB * ArmB);
        }

        /// <summary>The tendon whose moment on coordinate B is <paramref name="momentB"/> in magnitude at the
        /// stretch (qA, qB).</summary>
        internal static Tendon Through(float armA, float armB, float qA, float qB, float momentB)
        {
            var s = armA * qA + armB * qB;
            return s > 0 && armB != 0 ? new(armA, armB, MathF.Abs(momentB) / (MathF.Abs(armB) * s * s)) : default;
        }
    }

    // === End of range ==============================================================================================

    /// <summary>
    /// Progressive resistance towards the end of a ball joint's range, zero where the tissue is slack: with
    /// e(x) = exp(Rate (x - limit)), M = AtLimit (e(angle) - e(slack)) / (1 - e(slack)) for angle past
    /// <paramref name="slack"/> (the angle the reference pose has, the relaxed one), 0 short of it; the moment pushes the
    /// angle back (returned positive), its stiffness is dM/dangle. It is AtLimit at the limit. Past the limit the moment
    /// stays at AtLimit and the stiffness is 0: the hard limit is the wall there, and a pose handed over past it is not
    /// thrown back by an exponential that has left its range. A slack at or past the limit (a cap the reference pose
    /// already presses) gives nothing.
    /// </summary>
    internal static (float Moment, float Stiffness) EndRange(float angle, float limit, float slack, float atLimit, float rate)
    {
        if (!(atLimit > 0) || !(slack < limit) || !(angle > slack)) return default;
        var floor = MathF.Exp(rate * (slack - limit));
        var past = angle >= limit;
        var e = MathF.Exp(rate * (MathF.Min(angle, limit) - limit));
        var scale = atLimit / (1 - floor);
        return ((e - floor) * scale, past ? 0 : rate * e * scale);
    }

    /// <summary>The exponential rate of the end-range resistance, per radian: the hip flexion exponent of Riener and
    /// Edrich (1999), 0.0750 per degree (PassiveLegMoments), taken for the ball joints the paper did not measure.</summary>
    internal const float EndRangeRate = 0.0750f * 180f / MathF.PI;

    /// <summary>
    /// End-range resistance with no hard limit behind it (an axial rotation without a twist constraint): inside the
    /// range <see cref="EndRange"/> from a slack of 0 (the reference pose), past the limit it goes on rising with the
    /// slope it has at the limit, M = AtLimit + K (angle - limit), so it is the wall. Moment returned positive, pushing
    /// the angle back.
    /// </summary>
    internal static (float Moment, float Stiffness) Wall(float angle, float limit, float atLimit, float rate)
    {
        if (!(limit > 0) || !(atLimit > 0) || !(angle > 0)) return default;
        if (angle <= limit) return EndRange(angle, limit, 0, atLimit, rate);
        var slope = EndRange(limit - 1e-4f, limit, 0, atLimit, rate).Stiffness;
        return (atLimit + slope * (angle - limit), slope);
    }

    // === Limit ratchet =============================================================================================

    /// <summary>
    /// An upper limit opened to hold the hand-off pose comes back only as the joint itself does:
    /// opened' = min(opened, current + margin), and the limit in force is max(anatomical, opened'). It never opens
    /// again, never pushes the joint, and is the anatomical limit once the joint has come inside it.
    /// </summary>
    internal static float TightenUpper(float opened, float current, float margin)
        => float.IsFinite(current) ? MathF.Min(opened, current + margin) : opened;

    /// <summary>The lower-limit mirror of <see cref="TightenUpper"/>: opened' = max(opened, current - margin), the
    /// limit in force min(anatomical, opened').</summary>
    internal static float TightenLower(float opened, float current, float margin)
        => float.IsFinite(current) ? MathF.Max(opened, current - margin) : opened;
}
