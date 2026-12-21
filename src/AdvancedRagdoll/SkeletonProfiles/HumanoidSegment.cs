// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

namespace AdvancedRagdoll.SkeletonProfiles;

/// <summary>A side of the body, as the character sees it.</summary>
public enum Side
{
    /// <summary>The character's left.</summary>
    Left,
    /// <summary>The character's right.</summary>
    Right,
}

/// <summary>A part of a humanoid body, named by the role it plays rather than by a bone name. The skeleton profile says
/// which bone plays each part. The spine parts, the neck and the head have no side; the others come in pairs.</summary>
public enum HumanoidSegment
{
    /// <summary>The pelvis.</summary>
    Pelvis,
    /// <summary>The lowest simulated spine segment.</summary>
    LowerSpine,
    /// <summary>The middle simulated spine segment.</summary>
    MidSpine,
    /// <summary>The highest simulated spine segment: the chest, where the clavicles hang.</summary>
    Chest,
    /// <summary>The neck.</summary>
    Neck,
    /// <summary>The head.</summary>
    Head,
    /// <summary>A clavicle.</summary>
    Clavicle,
    /// <summary>An upper arm, shoulder to elbow.</summary>
    UpperArm,
    /// <summary>A forearm, elbow to wrist.</summary>
    Forearm,
    /// <summary>A hand.</summary>
    Hand,
    /// <summary>The fingers of a hand (several bones; no single bone plays this part).</summary>
    Finger,
    /// <summary>A thigh, hip to knee.</summary>
    Thigh,
    /// <summary>A short segment just below the knee, on skeletons whose lower leg has two segments.</summary>
    KneeSegment,
    /// <summary>A lower leg, knee to ankle.</summary>
    Shin,
    /// <summary>A foot.</summary>
    Foot,
}
