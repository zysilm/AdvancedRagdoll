// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System.Numerics;

namespace AdvancedRagdoll.SkeletonProfiles;

/// <summary>
/// The numbers <see cref="HumanoidProfile.Create"/> derives a humanoid's bodies with. The mass shares are Winter's
/// segment table (Biomechanics and Motor Control of Human Movement, table 3.1), cut as the library's bodies are. The
/// shapes are shares of the skeleton's own measures in its reference pose (the width of the hips and of the shoulders,
/// each segment's length): the hand-tuned humanoid table the library was developed with, divided by the bone lengths of
/// a humanoid of the same proportions.
/// </summary>
internal static class HumanoidDefaults
{
    // Shares of the total mass, per side for the sided ones; they add up to 1.
    public const float PelvisShare = 0.142f;
    public const float LowerSpineShare = 0.139f;
    public const float MidSpineShare = 0.110f;
    // The chest's .104 less the two clavicles' .010 each.
    public const float ChestShare = 0.086f;
    public const float NeckShare = 0.045f;
    public const float HeadShare = 0.036f;
    public const float ClavicleShare = 0.010f;
    public const float UpperArmShare = 0.028f;
    public const float ForearmShare = 0.016f;
    /// <summary>The hand with its fingers; the palm keeps <see cref="PalmShare"/> of it when fingers have bodies.</summary>
    public const float HandGroupShare = 0.006f;
    public const float PalmShare = 0.75f;
    public const float ThighShare = 0.100f;
    /// <summary>The lower leg; on two segments, the short knee segment takes <see cref="KneeSegmentShare"/> of it (its
    /// share of the length).</summary>
    public const float LowerLegShare = 0.0465f;
    public const float KneeSegmentShare = 0.0065f;
    /// <summary>The foot with its toes.</summary>
    public const float FootGroupShare = 0.0145f;
    public const float FootShare = 0.85f;

    /// <summary>The torso's capsules: radius and half length as shares of the hips' width (pelvis, lower spine) or the
    /// shoulders' width (the rest).</summary>
    public readonly record struct TorsoShape(
        float PelvisRadius, float PelvisHalfLength, float LowerSpineRadius, float LowerSpineHalfLength,
        float ChestRadius, float ChestHalfLength, float NeckRadius, float NeckHalfLength,
        float HeadRadius, float HeadHalfLength, float ClavicleRadius, float ClavicleHalfLength);

    public static readonly TorsoShape Torso = new(
        PelvisRadius: 0.525f, PelvisHalfLength: 0.30f, LowerSpineRadius: 0.50f, LowerSpineHalfLength: 0.25f,
        ChestRadius: 0.25f, ChestHalfLength: 0.14f, NeckRadius: 0.11f, NeckHalfLength: 0.083f,
        HeadRadius: 0.22f, HeadHalfLength: 0.11f, ClavicleRadius: 0.07f, ClavicleHalfLength: 0.11f);

    /// <summary>An arm or leg segment, as shares of its length: half its thickness (the body reaches from joint to
    /// joint), and the least box it is (half width, half length, half depth).</summary>
    public readonly record struct LimbShape(float Thickness, float Width, float HalfLength, float Depth);

    // The arm's thickness is measured on real bodies (the skin half way along the bone, on the slimmest body); the
    // leg's is the thigh and the calf of a slim adult.
    public static readonly LimbShape UpperArm = new(0.135f, 0.118f, 0.29f, 0.088f);
    public static readonly LimbShape Forearm = new(0.130f, 0.127f, 0.30f, 0.093f);
    public static readonly LimbShape Thigh = new(0.14f, 0.11f, 0.29f, 0.11f);
    public static readonly LimbShape Shin = new(0.10f, 0.105f, 0.475f, 0.075f);

    /// <summary>The hand's box as shares of its length (wrist to knuckles): across, along, through the palm.</summary>
    public static readonly Vector3 Hand = new(0.30f, 0.43f, 0.22f);
    /// <summary>The foot's box as shares of its length (ankle to the ball of the foot): across, along, through the
    /// sole.</summary>
    public static readonly Vector3 Foot = new(0.25f, 0.32f, 0.13f);
    /// <summary>The short knee segment's capsule: its radius as a share of the whole lower leg, its half length as a share
    /// of its own length.</summary>
    public const float KneeSegmentRadius = 0.078f;
    public const float KneeSegmentHalfLength = 0.60f;

    /// <summary>A finger's capsule as shares of the hand's length.</summary>
    public const float FingerRadius = 0.12f;
    public const float FingerHalfLength = 0.36f;

    /// <summary>A hand with neither fingers nor a child bone: its length as a share of the forearm's.</summary>
    public const float HandPerForearm = 0.35f;
    /// <summary>A foot with neither toes nor a child bone: its length as a share of the lower leg's.</summary>
    public const float FootPerShin = 0.33f;
}
