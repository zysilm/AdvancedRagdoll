// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;

namespace AdvancedRagdoll.SkeletonProfiles;

/// <summary>
/// A humanoid skeleton's bones by the part each plays, for <see cref="HumanoidProfile.Create"/>. The names are the
/// skeleton's own. Every bone must be below the bone of the part above it (the hand below the forearm, the forearm
/// below the upper arm, ...), not necessarily its direct child.
/// </summary>
public sealed record HumanoidBones
{
    /// <summary>The pelvis.</summary>
    public required string Pelvis { get; init; }
    /// <summary>The spine bones from the pelvis upwards; the last one is the chest, where the clavicles hang. One to
    /// three are simulated; with more, the lowest, the middle and the last are, and the others move with their
    /// parents (a warning says so).</summary>
    public required IReadOnlyList<string> Spine { get; init; }
    /// <summary>The neck, or null for a skeleton without one (the head then hangs on the chest).</summary>
    public string? Neck { get; init; }
    /// <summary>The head.</summary>
    public required string Head { get; init; }
    /// <summary>The bones of the character's left arm and leg.</summary>
    public required HumanoidLimbs Left { get; init; }
    /// <summary>The bones of the character's right arm and leg.</summary>
    public required HumanoidLimbs Right { get; init; }
}

/// <summary>The bones of one side's arm and leg.</summary>
public sealed record HumanoidLimbs
{
    /// <summary>The clavicle, between the chest and the upper arm.</summary>
    public required string Clavicle { get; init; }
    /// <summary>The upper arm, shoulder to elbow.</summary>
    public required string UpperArm { get; init; }
    /// <summary>The forearm, elbow to wrist.</summary>
    public required string Forearm { get; init; }
    /// <summary>The hand.</summary>
    public required string Hand { get; init; }
    /// <summary>The thigh, hip to knee.</summary>
    public required string Thigh { get; init; }
    /// <summary>The lower leg, knee to ankle.</summary>
    public required string Shin { get; init; }
    /// <summary>The foot.</summary>
    public required string Foot { get; init; }
    /// <summary>The toes (the ball of the foot), or null. Not a body of its own: it gives the foot its length and
    /// direction.</summary>
    public string? Toes { get; init; }
    /// <summary>A short bone between the thigh and <see cref="Shin"/>, on a skeleton whose lower leg has two segments;
    /// null for one.</summary>
    public string? KneeSegment { get; init; }
    /// <summary>The first bone of each finger, the thumb first. Each gets a small body; together they share the hand's
    /// mass. Both sides list the same number of fingers, in the same order.</summary>
    public IReadOnlyList<string> Fingers { get; init; } = Array.Empty<string>();
}
