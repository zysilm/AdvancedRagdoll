// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System.Collections.Generic;

namespace AdvancedRagdoll.SkeletonProfiles;

/// <summary>What is wrong with (an error) or worth knowing about (a warning) the bones given to
/// <see cref="HumanoidProfile.Create"/>.</summary>
public enum ProfileIssueCode
{
    /// <summary>A part's bone is not given, or not in the skeleton.</summary>
    MissingBone,
    /// <summary>One bone is given for two parts.</summary>
    BoneUsedTwice,
    /// <summary>A part's bone is not below the bone of the part above it (the hand below the forearm, ...).</summary>
    NotBelowParentPart,
    /// <summary>A segment has no length in the reference pose (its bone and the next one are at one point).</summary>
    ZeroLengthSegment,
    /// <summary>The skeleton has no reference pose; the body's shapes and joint frames are measured on it.</summary>
    NoReferencePose,
    /// <summary>The head is not above the pelvis in the reference pose, or the forward direction is not horizontal: the
    /// library works in a model space with +Y up.</summary>
    ModelSpaceNotYUp,
    /// <summary>The skeleton is far larger than a human body in metres.</summary>
    LooksLikeCentimetres,
    /// <summary>The left side's bones lie on the character's right.</summary>
    LeftRightSwapped,
    /// <summary>Warning: the spine has more than three bones; the ones between the simulated three move with their
    /// parents.</summary>
    ExtraSpineBonesCarried,
    /// <summary>Warning: no fingers are given; each hand is one body.</summary>
    NoFingers,
    /// <summary>The two sides list different numbers of fingers.</summary>
    FingerCountsDiffer,
    /// <summary>An option is out of range (a mass, a share, a size or a range that is not a positive finite number, or a
    /// forward direction of zero length).</summary>
    InvalidOption,
}

/// <summary>One finding of <see cref="HumanoidProfile.Create"/>: its code, the bone it is about (null when it is about
/// no single bone) and a sentence that says what to change.</summary>
public readonly record struct ProfileIssue(ProfileIssueCode Code, string? Bone, string Message)
{
    /// <summary>The code and the message.</summary>
    public override string ToString() => $"{Code}: {Message}";
}

/// <summary>What <see cref="HumanoidProfile.Create"/> returns: the profile, or the errors that stopped it; and any
/// warnings.</summary>
public sealed class HumanoidProfileResult
{
    internal HumanoidProfileResult(SkeletonProfile? profile, IReadOnlyList<ProfileIssue> errors, IReadOnlyList<ProfileIssue> warnings)
    {
        Profile = profile;
        Errors = errors;
        Warnings = warnings;
    }

    /// <summary>The profile; null when there are errors.</summary>
    public SkeletonProfile? Profile { get; }
    /// <summary>True when the profile was made.</summary>
    public bool Succeeded => Profile != null;
    /// <summary>What stopped the profile; empty when it was made.</summary>
    public IReadOnlyList<ProfileIssue> Errors { get; }
    /// <summary>What the profile was made despite.</summary>
    public IReadOnlyList<ProfileIssue> Warnings { get; }
}
