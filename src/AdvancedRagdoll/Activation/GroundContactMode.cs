// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;

namespace AdvancedRagdoll;

/// <summary>While physics waits for the moment a <see cref="RagdollTriggerMode"/> finds: what contact starts it
/// early. Does not matter with <see cref="RagdollTriggerMode.FixedDelay"/>, which nothing starts early.</summary>
public enum GroundContactMode
{
    /// <summary>The head, body or a limb reaching the ground, flat or rising, and the body coming down on another character.</summary>
    Standard = 0,
    /// <summary>As <see cref="Standard"/>, but on flat ground only when the head or chest has clearly sunk into it.</summary>
    Relaxed = 1,
    /// <summary>Ground only where it rises toward the body (a slope, a step); and another character.</summary>
    SlopesOnly = 2,
    /// <summary>Nothing: neither the ground nor another character.</summary>
    Disabled = 3,
}

/// <summary>The names of the <see cref="GroundContactMode"/> choices, and reading one from a saved number.</summary>
internal static class GroundContact
{
    public static readonly string[] Labels =
    {
        "Standard",
        "Relaxed",
        "Only on slopes",
        "Disabled",
    };

    public static GroundContactMode ClampMode(int mode)
        => (GroundContactMode)Math.Clamp(mode, 0, Labels.Length - 1);
}
