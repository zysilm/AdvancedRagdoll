// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;

namespace AdvancedRagdoll;

// Residual muscle tone after death, in joint space (Ragdoll.FallResponse.cs).
//
//   tau = a(t) * clamp(k * (q - q_handoff) + d * qdot, +-f * G),   a(t) = exp(-t / T),   t = seconds since death
//
// G is the joint's gravity moment: the mass carried beyond the joint times g times the distance from the joint to that
// mass's centre. k = StiffnessPerGravityMoment * G, d critically damps k on the joint's effective inertia, f = 1.
// The torque only resists: it pulls towards the pose at the hand-off and never past it, and the stiffness only decays,
// so it stores at most a(t) * k * dq^2 / 2 and returns no more than that. Integrated implicitly (backward Euler), so it
// is stable and converges to the same motion at any time step.
internal static class MuscleTone
{
    // Muscle deactivation time constants (seconds): about 40 ms (Zajac 1989 / Winters 1990, the defaults OpenSim
    // quotes) to 50 ms (young) and 60 ms (old adults) in Thelen 2003. Which region gets which end of that range is the
    // design's order (legs first, trunk, head and neck last), not a measurement.
    internal const float LegTimeConstant = .040f;
    internal const float TrunkTimeConstant = .050f;
    internal const float NeckTimeConstant = .060f;

    // Intrinsic joint stiffness as a fraction of the load stiffness m*g*h: 0.91 +- 0.23 at the ankle in quiet standing
    // (Loram & Lakie 2002, J Physiol 545:1041). Below 1, so tone alone cannot hold a standing body up; used for every
    // joint (an extrapolation from the ankle).
    internal const float StiffnessPerGravityMoment = .91f;

    // The torque bound as a multiple of the gravity moment: residual tone can carry the limb's weight, not lift more.
    internal const float TorqueLimitPerGravityMoment = 1f;

    // Below this the tone is over and the subsystem stops.
    internal const float Negligible = 1e-3f;

    internal static float Activation(float secondsSinceDeath, float timeConstant) =>
        timeConstant > 0 && secondsSinceDeath >= 0 ? MathF.Exp(-secondsSinceDeath / timeConstant) : 0f;

    // Critical damping of a stiffness on an effective inertia 1 / inverseMoment.
    internal static float CriticalDamping(float stiffness, float inverseMoment) =>
        stiffness > 0 && inverseMoment > 0 ? 2 * MathF.Sqrt(stiffness / inverseMoment) : 0f;

    /// <summary>
    /// The angular impulse (positive = against <paramref name="error"/>) for one step of the tone on one joint axis.
    /// <paramref name="error"/> is the angle away from the hand-off pose (>= 0) and <paramref name="speed"/> the
    /// relative angular speed along the same axis (positive = moving further away). The stiffness, damping and torque
    /// limit are already scaled by the activation.
    /// </summary>
    internal static float Impulse(float error, float speed, float stiffness, float damping, float torqueLimit,
        float inverseMoment, float dt)
    {
        if (!(dt > 0) || !(inverseMoment > 0) || !(torqueLimit > 0) || !float.IsFinite(error) || !float.IsFinite(speed))
            return 0f;
        var kd = damping + dt * stiffness;
        var j = dt * (stiffness * error + kd * speed) / (1 + dt * kd * inverseMoment);
        var cap = torqueLimit * dt;
        j = Math.Clamp(j, -cap, cap);
        // Never past the hand-off pose: at most the impulse that brings the error to zero by the end of the step.
        var toPose = (error / dt + speed) / inverseMoment;
        return MathF.Min(j, MathF.Max(toPose, 0f));
    }
}
