// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;

namespace AdvancedRagdoll;

internal static class TorsoResponse
{
    internal static Vector3 RotationVector(Quaternion q)
    {
        var v = new Vector3(q.X, q.Y, q.Z);
        if (q.W < 0) v = -v;
        var s = v.Length();
        return s < 1e-6f ? Vector3.Zero : v * (2 * MathF.Atan2(s, MathF.Abs(q.W)) / s);
    }

    // Clavicle motion represents the shoulder girdle on rigs without scapula bodies.
    // Elevation begins beyond 60 degrees. Keep the target inside the clavicle cone.
    internal static Vector3 Girdle(Vector3 arm, Vector3 up, Vector3 forward, Vector3 outward)
    {
        var lift = Math.Clamp((Vector3.Dot(arm, up) + .5f) * .18f, 0, .24f);
        var reach = Math.Clamp(Vector3.Dot(arm, forward), -.5f, 1f) * .16f;
        return Vector3.Cross(outward, lift * up + reach * forward);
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
