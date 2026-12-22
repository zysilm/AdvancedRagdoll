// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Numerics;

namespace AdvancedRagdoll.SkeletonProfiles;

/// <summary>
/// Everything the ragdoll knows about one kind of skeleton: which bone plays which anatomical part,
/// the bodies and joints to build for it, its ranges of motion and mass budget, the bones it is
/// recognised by, and the tuning of its class. Immutable. The ragdoll code asks the profile for
/// "the pelvis", "the hand bones", "the left thigh" instead of naming bones itself
/// (docs/ARCHITECTURE.md §3).
///
/// The tables are not public: a host gets a profile from <see cref="Auto"/>, which stands for the rig generated from a
/// skeleton's own topology (also used when a profile's signature bones are not all present). Every table has a
/// default (empty, or none), so a profile sets only what it has.
/// </summary>
public sealed class SkeletonProfile
{
    // The class tuning of a hand-made humanoid profile; before the profiles below that read it.
    internal static readonly SkeletonClassConstants HumanoidClassConstants =
        new(MaxLinearVelocity: 18f, MaxAngularVelocity: 14f, MinSolverIterations: 0);

    /// <summary>The profile's name, for logs.</summary>
    public string Name { get; internal init; } = "";

    /// <summary>True for the generated rig (<see cref="Auto"/>): its bodies come from the skeleton's own topology.</summary>
    public bool IsAuto { get; internal init; }

    /// <summary>The character's forward axis in skeleton space.</summary>
    internal Vector3 Forward { get; init; } = Vector3.UnitZ;

    /// <summary>Bones every skeleton of this kind has. All present: this profile fits; otherwise the generated rig is used.</summary>
    internal ImmutableArray<string> SignatureBones { get; init; } = ImmutableArray<string>.Empty;

    internal SkeletonLandmarks Landmarks { get; init; } = SkeletonLandmarks.Empty;
    internal SkeletonBoneClasses Classes { get; init; } = SkeletonBoneClasses.None;

    /// <summary>
    /// Suffixes that mark a bone's side: the left one first, then the right one. Stripped (in this
    /// order) to look a bone up in the side-free tables.
    /// </summary>
    internal ImmutableArray<string> SideSuffixes { get; init; } = ImmutableArray<string>.Empty;

    /// <summary>Anatomical role by bone name: the first matching rule wins.</summary>
    internal ImmutableArray<BoneRule<SkeletonBoneRole>> RoleRules { get; init; } = ImmutableArray<BoneRule<SkeletonBoneRole>>.Empty;

    /// <summary>The bodies, in build order, with their default shapes, masses and joints.</summary>
    internal ImmutableArray<SkeletonBoneDefinition> BoneDefinitions { get; init; } = ImmutableArray<SkeletonBoneDefinition>.Empty;

    /// <summary>Range of motion per side-stripped bone name.</summary>
    internal ImmutableDictionary<string, JointRom> RangeOfMotion { get; init; } = ImmutableDictionary<string, JointRom>.Empty;

    internal SkeletonMassBudget MassBudget { get; init; } = SkeletonMassBudget.Empty;

    /// <summary>Hinges whose axis is taken from the reference pose.</summary>
    internal ImmutableArray<HingeFrameTarget> HingeFrameTargets { get; init; } = ImmutableArray<HingeFrameTarget>.Empty;

    /// <summary>Segments whose collision volume is fitted to the body mesh.</summary>
    internal ImmutableArray<StructuralMeshFitter.Target> FitTargets { get; init; } = ImmutableArray<StructuralMeshFitter.Target>.Empty;

    /// <summary>Left/right pairs of fitted segments that must agree.</summary>
    internal ImmutableArray<(string Left, string Right)> FitPairs { get; init; } = ImmutableArray<(string Left, string Right)>.Empty;

    /// <summary>Density relative to water by bone name: the first matching rule wins; 1 otherwise.</summary>
    internal ImmutableArray<BoneRule<float>> BuoyancyDensities { get; init; } = ImmutableArray<BoneRule<float>>.Empty;

    /// <summary>Places walkers aim for on a lying body.</summary>
    internal ImmutableArray<StompLandmark> StompLandmarks { get; init; } = ImmutableArray<StompLandmark>.Empty;

    /// <summary>Bones that arrive when the body lands (the rest follows through).</summary>
    internal ImmutableArray<string> ImpactTorsoBones { get; init; } = ImmutableArray<string>.Empty;

    /// <summary>Bones whose joints are released on landing so the limbs follow through.</summary>
    internal ImmutableArray<string> ImpactFollowThroughBones { get; init; } = ImmutableArray<string>.Empty;

    /// <summary>The spine bones a standing support holds upright.</summary>
    internal ImmutableArray<string> StandingSupportSpine { get; init; } = ImmutableArray<string>.Empty;

    /// <summary>Which bone of another character's skeleton is the one it attacks with (light collision).</summary>
    internal BoneScoreTable LightCollisionAttackScores { get; init; } = BoneScoreTable.Empty;

    /// <summary>Which bone of another character's skeleton its light collision body follows.</summary>
    internal BoneScoreTable LightCollisionFollowScores { get; init; } = BoneScoreTable.Empty;

    internal FaceLandmarkVocabulary FaceLandmarks { get; init; } = FaceLandmarkVocabulary.Empty;
    internal HairBoneNaming HairBones { get; init; } = HairBoneNaming.None;
    internal DigitNaming Digits { get; init; } = DigitNaming.None;

    internal SkeletonClassConstants ClassConstants { get; init; } = HumanoidClassConstants;

    /// <summary>Parameters of the generated rig; set on <see cref="Auto"/> only.</summary>
    internal GenericRigParameters? GenericRig { get; init; }

    /// <summary>The anatomical role a bone's name gives it; false when no rule matches.</summary>
    internal bool TryGetRole(string name, out SkeletonBoneRole role) => BoneRules.TryFirst(RoleRules, name, out role);

    /// <summary>The name without its side suffix, for the side-free tables.</summary>
    internal string StripSide(string name)
    {
        foreach (var suffix in SideSuffixes)
            if (name.Length > suffix.Length && name.EndsWith(suffix))
                return name.Substring(0, name.Length - suffix.Length);
        return name;
    }

    /// <summary>The side of a sided bone: true for the left, false for the right, null when it has none. By the side
    /// suffixes; a profile without them looks the bone up among its sided landmarks.</summary>
    internal bool? SideOf(string boneName)
    {
        if (SideSuffixes.Length >= 2)
            return boneName.EndsWith(SideSuffixes[0], StringComparison.Ordinal) ? true
                : boneName.EndsWith(SideSuffixes[1], StringComparison.Ordinal) ? false
                : null;
        var l = Landmarks;
        foreach (var sided in new[] { l.Clavicle, l.UpperArm, l.Forearm, l.Hand, l.Thigh, l.Shin, l.Calf, l.Foot, l.Toes })
        {
            if (sided.Left.Length > 0 && sided.Left == boneName) return true;
            if (sided.Right.Length > 0 && sided.Right == boneName) return false;
        }
        return null;
    }

    internal bool TryGetRangeOfMotion(string boneName, out JointRom rom)
        => RangeOfMotion.TryGetValue(StripSide(boneName), out rom);

    /// <summary>Density of a body part relative to water.</summary>
    internal float BuoyancyDensity(string boneName)
    {
        if (string.IsNullOrEmpty(boneName)) return 1f;
        return BoneRules.TryFirst(BuoyancyDensities, boneName, out var density) ? density : 1.0f;
    }

    /// <summary>
    /// The generated rig: no named bones; the bodies come from the skeleton's own topology.
    /// </summary>
    public static SkeletonProfile Auto() => AutoProfile;

    private static readonly SkeletonProfile AutoProfile = new()
    {
        Name = "auto",
        IsAuto = true,
        Forward = Vector3.UnitZ,
        SignatureBones = ImmutableArray<string>.Empty,
        Landmarks = new SkeletonLandmarks
        {
            Pelvis = "", BellyFollow = "", LowerSpine = "", MidSpine = "", Chest = "", Neck = "", Head = "",
            Clavicle = default, UpperArm = default, Forearm = default, Hand = default,
            Thigh = default, Shin = default, Calf = default, Foot = default, Toes = default,
        },
        Classes = new SkeletonBoneClasses
        {
            Cloth = BoneNameClass.None, SoftTissue = BoneNameClass.None, Weapon = BoneNameClass.None,
            Clavicle = BoneNameClass.None, UpperArm = BoneNameClass.None, Forearm = BoneNameClass.None,
            Hand = BoneNameClass.None, Thigh = BoneNameClass.None, Shin = BoneNameClass.None,
            Calf = BoneNameClass.None, Foot = BoneNameClass.None, Toe = BoneNameClass.None,
            LongLimbRoots = BoneNameClass.None, HairContact = BoneNameClass.None,
        },
        SideSuffixes = ImmutableArray<string>.Empty,
        RoleRules = ImmutableArray<BoneRule<SkeletonBoneRole>>.Empty,
        BoneDefinitions = ImmutableArray<SkeletonBoneDefinition>.Empty,
        RangeOfMotion = ImmutableDictionary<string, JointRom>.Empty,
        MassBudget = new SkeletonMassBudget
        {
            Fractions = ImmutableDictionary<string, float>.Empty,
            ProximalFingers = ImmutableArray<SidedBone>.Empty,
            HandGroupFraction = 0f, PalmShare = 0f, FingersShare = 0f,
            FootGroupFraction = 0f, FootShare = 0f, ToesShare = 0f,
        },
        HingeFrameTargets = ImmutableArray<HingeFrameTarget>.Empty,
        BuoyancyDensities = ImmutableArray<BoneRule<float>>.Empty,
        StompLandmarks = ImmutableArray<StompLandmark>.Empty,
        ImpactTorsoBones = ImmutableArray<string>.Empty,
        ImpactFollowThroughBones = ImmutableArray<string>.Empty,
        StandingSupportSpine = ImmutableArray<string>.Empty,
        LightCollisionAttackScores = BoneScoreTable.Empty,
        LightCollisionFollowScores = BoneScoreTable.Empty,
        FaceLandmarks = FaceLandmarkVocabulary.Empty,
        HairBones = HairBoneNaming.None,
        Digits = DigitNaming.None,
        // Generic rigs build a stiffer, less-conditioned constraint network: more solver iterations,
        // and a tighter velocity clamp per frame to stop energy blow-up (tiny bodies spin up fastest).
        ClassConstants = new SkeletonClassConstants(MaxLinearVelocity: 12f, MaxAngularVelocity: 16f, MinSolverIterations: 16),
        // The min-segment threshold is adaptive to skeleton size: large rigs (toads) use the cap so
        // a dense cluster of tiny bodies is not simulated; small rigs (bats) use the floor so their
        // small bones (wings/limbs) still get bodies and the ragdoll articulates.
        GenericRig = new GenericRigParameters
        {
            MinSegmentCap = 0.08f,
            MinSegmentFloor = 0.02f,
            MinSegmentFactor = 0.06f,
            MaxBodies = 40,
            SwingLimit = 0.6f,
            TwistLimit = 0.35f,
        },
    };

    /// <summary>
    /// The fit target for a segment, its kind (foot, hand, upper knee, thigh) taken from the
    /// profile's bone classes.
    /// </summary>
    internal static StructuralMeshFitter.Target FitTarget(SkeletonBoneClasses classes, string bone, string child,
        bool useBox, int minimumSamples, int hullSlices = 0)
        => new(bone, child, useBox, minimumSamples, hullSlices,
            classes.Foot.Matches(bone) ? StructuralMeshFitter.SegmentKind.Foot
            : classes.Hand.Matches(bone) ? StructuralMeshFitter.SegmentKind.Hand
            : classes.Shin.Matches(bone) ? StructuralMeshFitter.SegmentKind.UpperKnee
            : classes.Thigh.Matches(bone) ? StructuralMeshFitter.SegmentKind.Thigh
            : StructuralMeshFitter.SegmentKind.Other);
}
