// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Numerics;

namespace AdvancedRagdoll.SkeletonProfiles;

/// <summary>
/// A joint's range of motion in radians: flexion and extension (the forward and backward bend), abduction and
/// adduction (out to the side and across the body), and the axial twist's lower and upper bound. A hinge (knee,
/// elbow) uses flexion, extension (its hyperextension) and the twist; the ankle reads flexion as dorsiflexion and
/// extension as plantarflexion.
/// </summary>
public readonly record struct JointRange(float Flexion, float Extension, float Abduction, float Adduction, float AxialMin, float AxialMax)
{
    /// <summary>A range given in degrees.</summary>
    public static JointRange Degrees(float flexion, float extension, float abduction, float adduction, float axialMin, float axialMax)
    {
        const float r = MathF.PI / 180f;
        return new(flexion * r, extension * r, abduction * r, adduction * r, axialMin * r, axialMax * r);
    }
}

/// <summary>The ranges of motion of the hip, knee, ankle, shoulder and elbow.</summary>
public sealed record HumanoidRanges
{
    /// <summary>The thigh on the pelvis.</summary>
    public JointRange Hip { get; init; }
    /// <summary>The lower leg on the thigh: flexion and hyperextension, and the lower leg's twist. On a lower leg of two
    /// segments the two knee hinges share it.</summary>
    public JointRange Knee { get; init; }
    /// <summary>The foot on the lower leg: dorsiflexion (flexion), plantarflexion (extension), and inversion and eversion
    /// as the twist.</summary>
    public JointRange Ankle { get; init; }
    /// <summary>The upper arm on the clavicle, from the arm hanging at the side.</summary>
    public JointRange Shoulder { get; init; }
    /// <summary>The forearm on the upper arm: flexion and hyperextension, and pronation and supination as the
    /// twist.</summary>
    public JointRange Elbow { get; init; }

    /// <summary>
    /// The ranges of a relaxed adult body, in degrees: hip flexion 95 (with the knee straight the hamstrings stop it
    /// short of the clinical 120), extension 20, abduction 45, adduction 25, twist ±40; knee flexion 135, hyperextension
    /// 5, twist ±10; ankle dorsiflexion 20, plantarflexion 45, twist ±20; shoulder flexion 170, extension 50, abduction
    /// 170, adduction 40, twist ±90; elbow flexion 145, hyperextension 5, twist ±80.
    /// </summary>
    public static HumanoidRanges Default { get; } = new()
    {
        Hip = JointRange.Degrees(95f, 20f, 45f, 25f, -40f, 40f),
        Knee = JointRange.Degrees(135f, 5f, 0f, 0f, -10f, 10f),
        Ankle = JointRange.Degrees(20f, 45f, 0f, 0f, -20f, 20f),
        Shoulder = JointRange.Degrees(170f, 50f, 170f, 40f, -90f, 90f),
        Elbow = JointRange.Degrees(145f, 5f, 0f, 0f, -80f, 80f),
    };
}

/// <summary>Tuning of one segment; anything left null is derived from the skeleton.</summary>
public sealed record SegmentTuning
{
    /// <summary>The segment's share of the total mass, per side for a sided segment. The hand's share includes its
    /// fingers, the foot's its toes.</summary>
    public float? MassFraction { get; init; }
    /// <summary>For an arm or leg segment (upper arm, forearm, thigh, lower leg): half its thickness as a share of its
    /// length; its body reaches from its joint to the next one. For the short knee segment: its capsule's radius as a
    /// share of the whole lower leg.</summary>
    public float? Thickness { get; init; }
    /// <summary>For a box body (hand, foot): its half sizes in metres. X across the segment, Y along it, Z through it
    /// (the palm's normal on a hand, the sole's on a foot). Given for the short knee segment, it makes that segment a
    /// box too, Z forward.</summary>
    public Vector3? BoxHalfExtents { get; init; }
}

/// <summary>Options of <see cref="HumanoidProfile.Create"/>.</summary>
public sealed record HumanoidOptions
{
    /// <summary>The direction the character faces in model space; horizontal (model space is Y up).</summary>
    public Vector3 Forward { get; init; } = Vector3.UnitZ;
    /// <summary>The body's mass in kilograms; the segments get their shares of it.</summary>
    public float TotalMass { get; init; } = 70f;
    /// <summary>The joints' ranges of motion.</summary>
    public HumanoidRanges Ranges { get; init; } = HumanoidRanges.Default;
    /// <summary>Per-segment tuning; a segment not listed is derived.</summary>
    public IReadOnlyDictionary<HumanoidSegment, SegmentTuning> Tuning { get; init; } =
        ImmutableDictionary<HumanoidSegment, SegmentTuning>.Empty;
}
