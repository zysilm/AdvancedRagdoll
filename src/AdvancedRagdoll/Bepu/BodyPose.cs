// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System.Numerics;

namespace AdvancedRagdoll;

/// <summary>
/// Whether a pose from the host may enter a simulation. One body with a non-finite pose corrupts the broad-phase
/// tree for good, and a later step can then overflow the stack, which ends the process. NaN fails every test here.
/// </summary>
internal static class BodyPose
{
    /// <summary>Farthest usable position (m from the origin). Maps span a few kilometres and parked colliders lie up to
    /// about 13 km out; at 100 km a float still resolves 8 mm. Anything farther is not a place.</summary>
    internal const float MaxDistance = 100_000f;
    /// <summary>Farthest usable vertex of one bone's surface (m from the bone): more than any creature's size.</summary>
    internal const float MaxReach = 100f;

    internal static bool IsUsable(Vector3 position) => position.LengthSquared() <= MaxDistance * MaxDistance;

    /// <summary>Also: the rotation is finite and long enough to normalize.</summary>
    internal static bool IsUsable(Vector3 position, Quaternion rotation)
        => IsUsable(position) && float.IsFinite(rotation.LengthSquared()) && rotation.LengthSquared() >= 1e-8f;
}
