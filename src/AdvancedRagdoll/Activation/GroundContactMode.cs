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
    /// <summary>Between <see cref="Standard"/> and <see cref="Relaxed"/>: on flat ground the upper body has arrived:
    /// the head or chest within 6.5 cm of the ground and nearly still for 0.1 s, or 1.5 cm into it, with the other one
    /// of the two below 25 cm (a kneeling body bowing its head does not count); or the hips 5 cm into it with the head
    /// or chest within 15 cm. No prediction; hands, forearms and shins
    /// never count. The same rules as the others for rising ground and another character. Added after the others:
    /// saved numbers stay valid.</summary>
    Balanced = 4,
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
        "Balanced",
    };

    public static GroundContactMode ClampMode(int mode)
        => mode >= Labels.Length ? GroundContactMode.Disabled : (GroundContactMode)Math.Max(mode, 0); // too large: the safe end, as before the choices grew
}
