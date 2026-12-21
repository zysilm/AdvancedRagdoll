// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;

namespace AdvancedRagdoll;

// Passive joint resistance shared by the biomechanics subsystems.
internal static class PassiveResistance
{
    internal static Vector3 RotationVector(Quaternion q)
    {
        var v = new Vector3(q.X, q.Y, q.Z);
        if (q.W < 0) v = -v;
        var s = v.Length();
        return s < 1e-6f ? Vector3.Zero : v * (2 * MathF.Atan2(s, MathF.Abs(q.W)) / s);
    }

    // Implicit damped spring with torque and acceleration bounds. Stop resisting
    // when the joint is already returning faster than its passive response.
    internal static float Impulse(float excess, float speed, float stiffness, float torqueLimit,
        float inverseMoment, float dt)
    {
        var k = stiffness * MathF.Min(1, excess * 5);
        var damping = 1.5f * MathF.Sqrt(k / inverseMoment);
        var kd = damping + dt * k;
        var j = dt * (k * excess + kd * speed) / (1 + dt * kd * inverseMoment);
        return Math.Clamp(j, 0, MathF.Min(torqueLimit, 40 / inverseMoment) * dt);
    }
}
