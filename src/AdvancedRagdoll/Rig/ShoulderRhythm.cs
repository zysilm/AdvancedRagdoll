// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;

namespace AdvancedRagdoll;

internal static class ShoulderRhythm
{
    // Clavicle motion represents the shoulder girdle on rigs without scapula bodies.
    // Elevation begins beyond 60 degrees. Keep the target inside the clavicle cone.
    internal static Vector3 Girdle(Vector3 arm, Vector3 up, Vector3 forward, Vector3 outward)
    {
        var lift = Math.Clamp((Vector3.Dot(arm, up) + .5f) * .18f, 0, .24f);
        var reach = Math.Clamp(Vector3.Dot(arm, forward), -.5f, 1f) * .16f;
        return Vector3.Cross(outward, lift * up + reach * forward);
    }
}
