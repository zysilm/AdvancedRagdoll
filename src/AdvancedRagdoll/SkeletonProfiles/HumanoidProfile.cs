// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Linq;
using System.Numerics;
using AdvancedRagdoll.Hosting;

namespace AdvancedRagdoll.SkeletonProfiles;

/// <summary>
/// Makes the skeleton profile of a humanoid from the bones that play its parts: the bodies with their shapes, masses,
/// joints and ranges of motion, derived from the skeleton's reference pose. Model space must be Y up and in metres.
/// </summary>
public static class HumanoidProfile
{
    /// <summary>
    /// Checks the bones against the skeleton and its reference pose and makes the profile. Bad input does not throw:
    /// the result carries the errors (and no profile), and the warnings.
    /// </summary>
    /// <param name="name">The profile's name, for logs.</param>
    /// <param name="bones">The bone of every part.</param>
    /// <param name="skeleton">The skeleton's body (<see cref="ISkeletonPose.GetPart"/> 0), with its reference pose.</param>
    /// <param name="options">Forward direction, total mass, ranges of motion and per-segment tuning; null for the
    /// defaults.</param>
    /// <exception cref="ArgumentNullException"><paramref name="bones"/> or <paramref name="skeleton"/> is null.</exception>
    public static HumanoidProfileResult Create(string name, HumanoidBones bones, SkeletonPart skeleton, HumanoidOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(bones);
        ArgumentNullException.ThrowIfNull(skeleton);
        return new Builder(name ?? "", bones, skeleton, options ?? new HumanoidOptions()).Run();
    }

    private sealed class Builder(string name, HumanoidBones bones, SkeletonPart skeleton, HumanoidOptions options)
    {
        private static readonly string[] SideNames = { "Left", "Right" };

        private readonly List<ProfileIssue> errors = new();
        private readonly List<ProfileIssue> warnings = new();
        private readonly Dictionary<string, int> boneIndex = new(StringComparer.Ordinal);
        // Every part, by label ("Left.Forearm", "Spine[1]"), in order: its bone, or null when it is not given.
        private readonly List<(string Label, string? Bone)> partList = new();
        private readonly Dictionary<string, string?> parts = new(StringComparer.Ordinal);
        private BoneTransform[] model = Array.Empty<BoneTransform>();

        public HumanoidProfileResult Run()
        {
            CheckOptions();
            for (var i = 0; i < skeleton.BoneNames.Count; i++)
                boneIndex.TryAdd(skeleton.BoneNames[i] ?? "", i);
            CollectParts();
            if (errors.Count == 0) CheckReferencePose();
            if (errors.Count == 0) CheckHierarchy();
            if (errors.Count == 0) CheckGeometry();
            if (errors.Count > 0) return new HumanoidProfileResult(null, errors.ToArray(), warnings.ToArray());
            var profile = Build();
            return new HumanoidProfileResult(profile, Array.Empty<ProfileIssue>(), warnings.ToArray());
        }

        // --- Checks ---

        private void Error(ProfileIssueCode code, string? bone, string message) => errors.Add(new ProfileIssue(code, bone, message));

        private static bool Positive(float value) => float.IsFinite(value) && value > 0f;

        private void CheckOptions()
        {
            if (!Positive(options.TotalMass))
                Error(ProfileIssueCode.InvalidOption, null, $"TotalMass {options.TotalMass} is not a positive number of kilograms");
            var f = options.Forward;
            if (!float.IsFinite(f.X) || !float.IsFinite(f.Y) || !float.IsFinite(f.Z) || f.LengthSquared() < 1e-8f)
                Error(ProfileIssueCode.InvalidOption, null, $"Forward {f} is not a direction");
            else if (new Vector3(f.X, 0f, f.Z).Length() < 0.7f * f.Length())
                Error(ProfileIssueCode.ModelSpaceNotYUp, null,
                    $"Forward {f} is not horizontal; the library works in a model space with +Y up: convert the pose to Y up in your ISkeletonPose adapter");
            var ranges = options.Ranges ?? HumanoidRanges.Default;
            foreach (var (joint, r) in new[] { ("Hip", ranges.Hip), ("Knee", ranges.Knee), ("Ankle", ranges.Ankle), ("Shoulder", ranges.Shoulder), ("Elbow", ranges.Elbow) })
            {
                var all = new[] { r.Flexion, r.Extension, r.Abduction, r.Adduction, r.AxialMin, r.AxialMax };
                if (all.Any(v => !float.IsFinite(v)) || r.Flexion < 0f || r.Extension < 0f || r.Abduction < 0f || r.Adduction < 0f ||
                    r.AxialMin > r.AxialMax)
                    Error(ProfileIssueCode.InvalidOption, null,
                        $"Ranges.{joint}: flexion, extension, abduction and adduction must be 0 or more, and AxialMin at most AxialMax ({r})");
            }
            foreach (var (segment, tuning) in options.Tuning ?? ImmutableDictionary<HumanoidSegment, SegmentTuning>.Empty)
            {
                if (tuning == null) continue;
                if (tuning.MassFraction is { } m && !(float.IsFinite(m) && m >= 0f))
                    Error(ProfileIssueCode.InvalidOption, null, $"Tuning[{segment}].MassFraction {m} is not a share of 0 or more");
                if (tuning.Thickness is { } t && !Positive(t))
                    Error(ProfileIssueCode.InvalidOption, null, $"Tuning[{segment}].Thickness {t} is not a positive share");
                if (tuning.BoxHalfExtents is { } b && !(Positive(b.X) && Positive(b.Y) && Positive(b.Z)))
                    Error(ProfileIssueCode.InvalidOption, null, $"Tuning[{segment}].BoxHalfExtents {b} are not positive sizes in metres");
            }
        }

        private void Part(string label, string? bone, bool required)
        {
            if (string.IsNullOrEmpty(bone))
            {
                partList.Add((label, null));
                parts[label] = null;
                if (required) Error(ProfileIssueCode.MissingBone, null, $"{label} is not given");
                return;
            }
            partList.Add((label, bone));
            parts[label] = bone;
            if (!boneIndex.ContainsKey(bone))
                Error(ProfileIssueCode.MissingBone, bone, $"{label} '{bone}' is not in the skeleton");
        }

        private void CollectParts()
        {
            Part("Pelvis", bones.Pelvis, true);
            var spine = bones.Spine ?? Array.Empty<string>();
            if (spine.Count == 0) Error(ProfileIssueCode.MissingBone, null, "Spine lists no bone; give at least the chest");
            for (var i = 0; i < spine.Count; i++) Part($"Spine[{i}]", spine[i], true);
            Part("Neck", bones.Neck, false);
            Part("Head", bones.Head, true);
            for (var side = 0; side < 2; side++)
            {
                var s = SideNames[side];
                var limbs = side == 0 ? bones.Left : bones.Right;
                if (limbs == null)
                {
                    Error(ProfileIssueCode.MissingBone, null, $"{s} is not given");
                    continue;
                }
                Part($"{s}.Clavicle", limbs.Clavicle, true);
                Part($"{s}.UpperArm", limbs.UpperArm, true);
                Part($"{s}.Forearm", limbs.Forearm, true);
                Part($"{s}.Hand", limbs.Hand, true);
                var fingers = limbs.Fingers ?? Array.Empty<string>();
                for (var i = 0; i < fingers.Count; i++) Part($"{s}.Fingers[{i}]", fingers[i], true);
                Part($"{s}.Thigh", limbs.Thigh, true);
                Part($"{s}.KneeSegment", limbs.KneeSegment, false);
                Part($"{s}.Shin", limbs.Shin, true);
                Part($"{s}.Foot", limbs.Foot, true);
                Part($"{s}.Toes", limbs.Toes, false);
            }
            if (bones.Left != null && bones.Right != null)
            {
                var left = bones.Left.Fingers?.Count ?? 0;
                var right = bones.Right.Fingers?.Count ?? 0;
                if (left != right)
                    Error(ProfileIssueCode.FingerCountsDiffer, null,
                        $"Left lists {left} finger(s) and Right {right}; list the same fingers, in the same order, on both sides");
                if (string.IsNullOrEmpty(bones.Left.KneeSegment) != string.IsNullOrEmpty(bones.Right.KneeSegment))
                    Error(ProfileIssueCode.MissingBone, null,
                        "KneeSegment is given on one side only; give it on both sides or on neither");
                if (string.IsNullOrEmpty(bones.Left.Toes) != string.IsNullOrEmpty(bones.Right.Toes))
                    Error(ProfileIssueCode.MissingBone, null, "Toes is given on one side only; give it on both sides or on neither");
            }

            var usedBy = new Dictionary<string, string>(StringComparer.Ordinal);
            foreach (var (label, bone) in partList)
            {
                if (bone == null) continue;
                if (usedBy.TryGetValue(bone, out var first))
                    Error(ProfileIssueCode.BoneUsedTwice, bone, $"{label} '{bone}' is also {first}; every part needs a bone of its own");
                else
                    usedBy[bone] = label;
            }
        }

        private void CheckReferencePose()
        {
            var count = skeleton.BoneNames.Count;
            if (skeleton.ReferencePose == null || skeleton.ReferencePose.Length != count ||
                skeleton.ParentIndices == null || skeleton.ParentIndices.Length != count)
            {
                Error(ProfileIssueCode.NoReferencePose, null,
                    $"the skeleton has no reference pose (SkeletonPart.ReferencePose has {skeleton.ReferencePose?.Length ?? 0} transform(s) " +
                    $"for {count} bone(s)); the bodies' shapes and the joints' frames are measured on it");
                return;
            }
            for (var i = 0; i < count; i++)
                if (skeleton.ParentIndices[i] >= i)
                {
                    Error(ProfileIssueCode.NoReferencePose, skeleton.BoneNames[i],
                        $"bone {i} '{skeleton.BoneNames[i]}' comes before its parent; SkeletonPart lists every parent before its children");
                    return;
                }
            model = ArraySkeleton.ToModelSpace(skeleton.ParentIndices, skeleton.ReferencePose);
        }

        private string? Bone(string label) => parts.TryGetValue(label, out var bone) ? bone : null;
        private Vector3 At(string label) => model[boneIndex[Bone(label)!]].Position;

        private bool IsBelow(int child, int ancestor)
        {
            for (var b = (int)skeleton.ParentIndices[child]; b >= 0; b = skeleton.ParentIndices[b])
                if (b == ancestor) return true;
            return false;
        }

        private void Below(string childLabel, string parentLabel)
        {
            if (Bone(childLabel) is not { } child || Bone(parentLabel) is not { } parent) return;
            if (!IsBelow(boneIndex[child], boneIndex[parent]))
                Error(ProfileIssueCode.NotBelowParentPart, child, $"{childLabel} '{child}' is not below {parentLabel} '{parent}'");
        }

        private string ChestLabel => $"Spine[{bones.Spine.Count - 1}]";

        private void CheckHierarchy()
        {
            Below("Spine[0]", "Pelvis");
            for (var i = 1; i < bones.Spine.Count; i++) Below($"Spine[{i}]", $"Spine[{i - 1}]");
            Below("Neck", ChestLabel);
            Below("Head", Bone("Neck") != null ? "Neck" : ChestLabel);
            foreach (var s in SideNames)
            {
                Below($"{s}.Clavicle", ChestLabel);
                Below($"{s}.UpperArm", $"{s}.Clavicle");
                Below($"{s}.Forearm", $"{s}.UpperArm");
                Below($"{s}.Hand", $"{s}.Forearm");
                for (var i = 0; Bone($"{s}.Fingers[{i}]") != null; i++) Below($"{s}.Fingers[{i}]", $"{s}.Hand");
                Below($"{s}.Thigh", "Pelvis");
                Below($"{s}.KneeSegment", $"{s}.Thigh");
                Below($"{s}.Shin", Bone($"{s}.KneeSegment") != null ? $"{s}.KneeSegment" : $"{s}.Thigh");
                Below($"{s}.Foot", $"{s}.Shin");
                Below($"{s}.Toes", $"{s}.Foot");
            }
        }

        private void CheckGeometry()
        {
            var up = At("Head") - At("Pelvis");
            var height = up.Length();
            if (height > 3f)
                Error(ProfileIssueCode.LooksLikeCentimetres, null,
                    $"pelvis to head is {height:F1} units in the reference pose; the library works in metres: scale the pose in your ISkeletonPose adapter");
            else if (height < 1e-4f || up.Y < 0.7f * height)
                Error(ProfileIssueCode.ModelSpaceNotYUp, null,
                    $"the head is {up.X:F2} along +X, {up.Y:F2} along +Y and {up.Z:F2} along +Z from the pelvis in the reference pose; " +
                    "the library works in a model space with +Y up: convert the pose to Y up in your ISkeletonPose adapter");

            foreach (var s in SideNames)
            {
                var lower = Bone($"{s}.KneeSegment") != null ? $"{s}.KneeSegment" : $"{s}.Shin";
                foreach (var (a, b) in new[]
                         {
                             ($"{s}.Clavicle", $"{s}.UpperArm"), ($"{s}.UpperArm", $"{s}.Forearm"), ($"{s}.Forearm", $"{s}.Hand"),
                             ($"{s}.Thigh", lower), ($"{s}.KneeSegment", $"{s}.Shin"), ($"{s}.Shin", $"{s}.Foot"),
                         })
                {
                    if (Bone(a) == null || Bone(b) == null) continue;
                    var length = Vector3.Distance(At(a), At(b));
                    if (length < 0.005f)
                        Error(ProfileIssueCode.ZeroLengthSegment, Bone(a),
                            $"{a} '{Bone(a)}' and {b} '{Bone(b)}' are {length * 1000f:F1} mm apart in the reference pose; the segment needs a length");
                }
            }

            if (errors.Count > 0) return;
            foreach (var part in new[] { "UpperArm", "Thigh" })
            {
                var across = Vector3.Dot(At($"Left.{part}") - At($"Right.{part}"), Lateral);
                if (across <= 0f)
                    Error(ProfileIssueCode.LeftRightSwapped, Bone($"Left.{part}"),
                        $"Left.{part} '{Bone($"Left.{part}")}' lies on the character's right (its left is Cross(+Y, Forward) = " +
                        $"({Lateral.X:F2}, {Lateral.Y:F2}, {Lateral.Z:F2})); swap Left and Right, or check Forward");
            }
        }

        private Vector3 Forward => Vector3.Normalize(new Vector3(options.Forward.X, 0f, options.Forward.Z));
        // The character's left, as the shoulder model reads it.
        private Vector3 Lateral => Vector3.Normalize(Vector3.Cross(Vector3.UnitY, Forward));

        // --- The profile ---

        private SkeletonProfile Build()
        {
            var spine = bones.Spine;
            var n = spine.Count;
            // The simulated spine slots: one bone is the chest; two are the lower spine and the chest; with more than
            // three, the lowest, the middle and the last.
            var lowerSpine = n >= 2 ? spine[0] : "";
            var midSpine = n == 3 ? spine[1] : n > 3 ? spine[(n - 1) / 2] : "";
            var chest = spine[n - 1];
            if (n > 3)
            {
                var carried = spine.Where(b => b != lowerSpine && b != midSpine && b != chest).ToArray();
                warnings.Add(new ProfileIssue(ProfileIssueCode.ExtraSpineBonesCarried, carried[0],
                    $"{string.Join(", ", carried)} move with their parents; the library simulates three spine segments " +
                    $"('{lowerSpine}', '{midSpine}', '{chest}')"));
            }
            if ((bones.Left.Fingers?.Count ?? 0) == 0)
                warnings.Add(new ProfileIssue(ProfileIssueCode.NoFingers, null, "no fingers are given: each hand is one body"));

            var neck = bones.Neck ?? "";
            var head = bones.Head;
            var suffixes = SideSuffixes();
            string Key(string bone) => suffixes.Length == 2 ? StripSide(bone, suffixes) : bone;
            SidedBone Sided(string part)
            {
                var left = Bone($"Left.{part}");
                var right = Bone($"Right.{part}");
                return left == null || right == null ? SidedBone.None : new SidedBone(Key(left), left, right);
            }
            var hasKneeSegment = Bone("Left.KneeSegment") != null;
            var fingerCount = bones.Left.Fingers?.Count ?? 0;

            var landmarks = new SkeletonLandmarks
            {
                Pelvis = bones.Pelvis,
                LowerSpine = lowerSpine,
                MidSpine = midSpine,
                Chest = chest,
                Neck = neck,
                Head = head,
                Clavicle = Sided("Clavicle"),
                UpperArm = Sided("UpperArm"),
                Forearm = Sided("Forearm"),
                Hand = Sided("Hand"),
                Thigh = Sided("Thigh"),
                // The library's two knee-region slots: the short segment below the knee (may be absent) and the long one.
                Shin = Sided("KneeSegment"),
                Calf = Sided("Shin"),
                Foot = Sided("Foot"),
                Toes = Sided("Toes"),
            };
            static BoneNameClass Class(SidedBone b) => b.Left.Length == 0 ? BoneNameClass.None : BoneNameClass.Exact(b.Left, b.Right);
            BoneNameClass Keys(params SidedBone[] sided) =>
                BoneNameClass.Exact(sided.Where(b => b.Left.Length > 0).SelectMany(b => new[] { Key(b.Left), Key(b.Right) }).Distinct().ToArray());
            var classes = new SkeletonBoneClasses
            {
                Clavicle = Class(landmarks.Clavicle),
                UpperArm = Class(landmarks.UpperArm),
                Forearm = Class(landmarks.Forearm),
                Hand = Class(landmarks.Hand),
                Thigh = Class(landmarks.Thigh),
                Shin = Class(landmarks.Shin),
                Calf = Class(landmarks.Calf),
                Foot = Class(landmarks.Foot),
                Toe = Class(landmarks.Toes),
                // The long segments whose inertia about their own axis is corrected: the upper arm, the forearm, the thigh
                // and the knee-region segment below it.
                LongLimbRoots = Keys(landmarks.UpperArm, landmarks.Forearm, landmarks.Thigh, hasKneeSegment ? landmarks.Shin : landmarks.Calf),
            };
            var fingers = Enumerable.Range(0, fingerCount)
                .Select(i => new SidedBone(Key(bones.Left.Fingers![i]), bones.Left.Fingers[i], bones.Right.Fingers![i])).ToArray();

            var spineBones = new[] { lowerSpine, midSpine, chest }.Where(b => b.Length > 0).ToArray();
            static BoneNameClass Exact(params string[] names) => BoneNameClass.Exact(names.Where(b => b.Length > 0).ToArray());
            static BoneNameClass Both(params SidedBone[] sided) =>
                BoneNameClass.Exact(sided.Where(b => b.Left.Length > 0).SelectMany(b => new[] { b.Left, b.Right }).ToArray());

            return new SkeletonProfile
            {
                Name = name,
                Forward = Forward,
                SignatureBones = ImmutableArray.Create(bones.Pelvis, spine[0], neck.Length > 0 ? neck : head,
                    landmarks.UpperArm.Left, landmarks.UpperArm.Right, landmarks.Thigh.Left, landmarks.Thigh.Right),
                Landmarks = landmarks,
                Classes = classes,
                SideSuffixes = suffixes.ToImmutableArray(),
                RoleRules = ImmutableArray.Create(
                    Rule(Exact(bones.Pelvis), SkeletonBoneRole.Pelvis),
                    Rule(Exact(spine.Append(neck).ToArray()), SkeletonBoneRole.Spine),
                    Rule(Exact(head), SkeletonBoneRole.Head),
                    Rule(classes.Clavicle.Or(classes.UpperArm), SkeletonBoneRole.Shoulder),
                    Rule(classes.Forearm, SkeletonBoneRole.Elbow),
                    Rule(classes.Hand, SkeletonBoneRole.Hand),
                    Rule(classes.Thigh, SkeletonBoneRole.Hip),
                    Rule(classes.Shin, SkeletonBoneRole.Knee),
                    Rule(classes.Calf, SkeletonBoneRole.Knee),
                    Rule(classes.Foot.Or(classes.Toe), SkeletonBoneRole.Foot)),
                BoneDefinitions = BoneDefinitions(landmarks, fingers),
                RangeOfMotion = RangeOfMotion(landmarks, hasKneeSegment, Key),
                MassBudget = MassBudget(landmarks, fingers, hasKneeSegment, Key),
                HingeFrameTargets = HingeFrameTargets(landmarks, hasKneeSegment),
                // Densities relative to water: the chest holds the lungs and is lightest, the lower legs and feet are
                // heaviest, so a body floats chest up with the legs trailing.
                BuoyancyDensities = ImmutableArray.Create(
                    Rule(Exact(spine.ToArray()), 0.78f),
                    Rule(Exact(bones.Pelvis), 0.96f),
                    Rule(Exact(neck, head), 1.02f),
                    Rule(Both(landmarks.Thigh), 1.03f),
                    Rule(Both(landmarks.Shin, landmarks.Calf, landmarks.Foot, landmarks.Toes), 1.09f),
                    Rule(Both(landmarks.Clavicle, landmarks.UpperArm, landmarks.Forearm), 1.04f),
                    Rule(Both(landmarks.Hand).Or(Both(fingers)), 1.08f)),
                ImpactTorsoBones = ImmutableArray.Create(bones.Pelvis).AddRange(spineBones),
                ImpactFollowThroughBones = new[]
                {
                    landmarks.Clavicle.Left, landmarks.Clavicle.Right, landmarks.UpperArm.Left, landmarks.UpperArm.Right,
                    landmarks.Forearm.Left, landmarks.Forearm.Right, landmarks.Hand.Left, landmarks.Hand.Right, neck, head,
                }.Where(b => b.Length > 0).ToImmutableArray(),
                StandingSupportSpine = spineBones.ToImmutableArray(),
                ClassConstants = SkeletonProfile.HumanoidClassConstants,
            };
        }

        private static BoneRule<T> Rule<T>(BoneNameClass match, T value) => new(match, value);

        /// <summary>The side suffixes, the left one first, when every pair of sided bones differs only in a common suffix
        /// that starts at a separator ("_l" and "_r"); none otherwise (the tables then key both sides by their full
        /// names).</summary>
        private string[] SideSuffixes()
        {
            string? left = null, right = null;
            foreach (var (label, bone) in partList)
            {
                if (bone == null || !label.StartsWith("Left.", StringComparison.Ordinal)) continue;
                var other = Bone("Right." + label.Substring(5));
                if (other == null) return Array.Empty<string>();
                var common = 0;
                while (common < bone.Length && common < other.Length && bone[common] == other[common]) common++;
                if (common > 0 && !char.IsLetterOrDigit(bone[common - 1])) common--;
                if (common == 0 || common >= bone.Length || common >= other.Length || char.IsLetterOrDigit(bone[common]))
                    return Array.Empty<string>();
                var l = bone.Substring(common);
                var r = other.Substring(common);
                if (l == r) return Array.Empty<string>();
                if (left == null) { left = l; right = r; }
                else if (l != left || r != right) return Array.Empty<string>();
            }
            return left == null ? Array.Empty<string>() : new[] { left, right! };
        }

        private static string StripSide(string bone, string[] suffixes)
        {
            foreach (var suffix in suffixes)
                if (bone.Length > suffix.Length && bone.EndsWith(suffix, StringComparison.Ordinal))
                    return bone.Substring(0, bone.Length - suffix.Length);
            return bone;
        }

        private static ImmutableArray<HingeFrameTarget> HingeFrameTargets(SkeletonLandmarks l, bool hasKneeSegment)
        {
            var targets = ImmutableArray.CreateBuilder<HingeFrameTarget>();
            // The knees (the upper knee hinges of both sides, then the lower ones), then the elbows.
            if (hasKneeSegment)
            {
                foreach (var left in new[] { true, false })
                    targets.Add(new HingeFrameTarget(l.Shin.For(left), l.Thigh.For(left), l.Calf.For(left)));
                foreach (var left in new[] { true, false })
                    targets.Add(new HingeFrameTarget(l.Calf.For(left), l.Shin.For(left), l.Foot.For(left)));
            }
            else
                foreach (var left in new[] { true, false })
                    targets.Add(new HingeFrameTarget(l.Calf.For(left), l.Thigh.For(left), l.Foot.For(left)));
            foreach (var left in new[] { true, false })
                targets.Add(new HingeFrameTarget(l.Forearm.For(left), l.UpperArm.For(left), l.Hand.For(left)));
            return targets.ToImmutable();
        }

        private ImmutableDictionary<string, JointRom> RangeOfMotion(SkeletonLandmarks l, bool hasKneeSegment, Func<string, string> key)
        {
            var ranges = options.Ranges ?? HumanoidRanges.Default;
            var table = new Dictionary<string, JointRom>(StringComparer.Ordinal);
            void Add(SidedBone bone, JointRange r)
            {
                var rom = new JointRom(r.Flexion, r.Extension, r.Abduction, r.Adduction, r.AxialMin, r.AxialMax);
                table[key(bone.Left)] = rom;
                table[key(bone.Right)] = rom;
            }
            if (hasKneeSegment)
            {
                // The knee's flexion shared by its two hinges as a two-segment lower leg bends, the long lower one more
                // (50 and 85 of 135 degrees); each keeps the whole hyperextension and twist.
                var knee = ranges.Knee;
                Add(l.Shin, knee with { Flexion = knee.Flexion * (50f / 135f) });
                Add(l.Calf, knee with { Flexion = knee.Flexion * (85f / 135f) });
            }
            else
                Add(l.Calf, ranges.Knee);
            Add(l.Forearm, ranges.Elbow);
            Add(l.Thigh, ranges.Hip);
            Add(l.UpperArm, ranges.Shoulder);
            Add(l.Foot, ranges.Ankle);
            return table.ToImmutableDictionary(StringComparer.Ordinal);
        }

        private SegmentTuning? Tuning(HumanoidSegment segment) =>
            options.Tuning != null && options.Tuning.TryGetValue(segment, out var t) ? t : null;

        private SkeletonMassBudget MassBudget(SkeletonLandmarks l, SidedBone[] fingers, bool hasKneeSegment, Func<string, string> key)
        {
            float Share(HumanoidSegment segment, float derived) => Tuning(segment)?.MassFraction ?? derived;
            // A missing spine slot's share goes to the slot below it (or to the chest), a missing neck's to the head.
            float lower = HumanoidDefaults.LowerSpineShare, mid = HumanoidDefaults.MidSpineShare, chest = HumanoidDefaults.ChestShare;
            if (l.MidSpine.Length == 0) { lower += mid; mid = 0f; }
            if (l.LowerSpine.Length == 0) { chest += lower; lower = 0f; }
            float head = HumanoidDefaults.HeadShare, neck = HumanoidDefaults.NeckShare;
            if (l.Neck.Length == 0) { head += neck; neck = 0f; }

            var fractions = new Dictionary<string, float>(StringComparer.Ordinal);
            void Set(string bone, float share) { if (bone.Length > 0) fractions[key(bone)] = share; }
            void Sided(SidedBone bone, float share) { Set(bone.Left, share); Set(bone.Right, share); }
            Set(l.Pelvis, Share(HumanoidSegment.Pelvis, HumanoidDefaults.PelvisShare));
            Set(l.LowerSpine, Share(HumanoidSegment.LowerSpine, lower));
            Set(l.MidSpine, Share(HumanoidSegment.MidSpine, mid));
            Set(l.Chest, Share(HumanoidSegment.Chest, chest));
            Set(l.Neck, Share(HumanoidSegment.Neck, neck));
            Set(l.Head, Share(HumanoidSegment.Head, head));
            Sided(l.Clavicle, Share(HumanoidSegment.Clavicle, HumanoidDefaults.ClavicleShare));
            Sided(l.UpperArm, Share(HumanoidSegment.UpperArm, HumanoidDefaults.UpperArmShare));
            Sided(l.Forearm, Share(HumanoidSegment.Forearm, HumanoidDefaults.ForearmShare));
            Sided(l.Thigh, Share(HumanoidSegment.Thigh, HumanoidDefaults.ThighShare));
            if (hasKneeSegment)
            {
                Sided(l.Shin, Share(HumanoidSegment.KneeSegment, HumanoidDefaults.KneeSegmentShare));
                Sided(l.Calf, Share(HumanoidSegment.Shin, HumanoidDefaults.LowerLegShare - HumanoidDefaults.KneeSegmentShare));
            }
            else
                Sided(l.Calf, Share(HumanoidSegment.Shin, HumanoidDefaults.LowerLegShare));
            var footGroup = Share(HumanoidSegment.Foot, HumanoidDefaults.FootGroupShare);
            Sided(l.Foot, footGroup);
            return new SkeletonMassBudget
            {
                Fractions = fractions.ToImmutableDictionary(StringComparer.Ordinal),
                ProximalFingers = fingers.ToImmutableArray(),
                HandGroupFraction = Share(HumanoidSegment.Hand, HumanoidDefaults.HandGroupShare),
                PalmShare = HumanoidDefaults.PalmShare,
                FingersShare = 1f - HumanoidDefaults.PalmShare,
                FootGroupFraction = footGroup,
                FootShare = HumanoidDefaults.FootShare,
                ToesShare = 1f - HumanoidDefaults.FootShare,
                TotalMass = options.TotalMass,
            };
        }

        // --- Bodies ---

        private Vector3 Position(string bone) => model[boneIndex[bone]].Position;
        private Quaternion Rotation(string bone) => model[boneIndex[bone]].Rotation;
        private float Length(string a, string b) => Vector3.Distance(Position(a), Position(b));

        /// <summary>A model-space direction in the bone's own axes, as the reference pose has them.</summary>
        private Vector3 InBone(string bone, Vector3 direction) =>
            Vector3.Normalize(Vector3.Transform(direction, Quaternion.Inverse(Rotation(bone))));

        private static Vector3 Off(Vector3 v, Vector3 axis) => v - axis * Vector3.Dot(v, axis);

        private int? FirstChildApart(string bone)
        {
            var index = boneIndex[bone];
            for (var i = index + 1; i < skeleton.ParentIndices.Length; i++)
                if (skeleton.ParentIndices[i] == index && Vector3.Distance(model[i].Position, model[index].Position) > 0.01f)
                    return i;
            return null;
        }

        /// <summary>Where a hand reaches to: the middle of its finger bones, else its first child, else on along its
        /// forearm.</summary>
        private Vector3 HandEnd(string hand, string forearm, IReadOnlyList<string> fingerNames)
        {
            if (fingerNames.Count > 0)
                return fingerNames.Aggregate(Vector3.Zero, (sum, f) => sum + Position(f)) / fingerNames.Count;
            if (FirstChildApart(hand) is { } child) return model[child].Position;
            return Position(hand) + (Position(hand) - Position(forearm)) * HumanoidDefaults.HandPerForearm;
        }

        /// <summary>Where a foot reaches to: its toes, else its first child, else forward.</summary>
        private Vector3 FootEnd(string foot, string toes, string shin)
        {
            if (toes.Length > 0) return Position(toes);
            if (FirstChildApart(foot) is { } child) return model[child].Position;
            return Position(foot) + Forward * (Length(shin, foot) * HumanoidDefaults.FootPerShin);
        }

        private ImmutableArray<SkeletonBoneDefinition> BoneDefinitions(SkeletonLandmarks l, SidedBone[] fingers)
        {
            var list = new List<SkeletonBoneDefinition>();
            var hipWidth = Vector3.Distance(Position(l.Thigh.Left), Position(l.Thigh.Right));
            var shoulderWidth = Vector3.Distance(Position(l.UpperArm.Left), Position(l.UpperArm.Right));
            var total = options.TotalMass;
            // The same budget keyed by every bone's full name: the bodies' own masses (the ragdoll takes them from the
            // budget as well).
            var budget = MassBudget(l, fingers, l.Shin.Left.Length > 0, b => b);
            float Mass(string bone) => budget.Fractions.TryGetValue(bone, out var f) ? f * total : 0f;

            void Add(string bone, string description, float radius, float halfLength, float swing, JointKind joint, float twist,
                Func<SkeletonBoneDefinition, SkeletonBoneDefinition>? more = null)
            {
                var definition = new SkeletonBoneDefinition
                {
                    Name = bone,
                    Description = description,
                    Enabled = true,
                    CapsuleRadius = radius,
                    CapsuleHalfLength = halfLength,
                    Mass = Mass(bone),
                    SwingLimit = swing,
                    Joint = joint,
                    TwistMinAngle = -twist,
                    TwistMaxAngle = twist,
                };
                list.Add(more != null ? more(definition) : definition);
            }

            // The torso: capsules sized by the width of the hips and of the shoulders. The limits are those of the
            // hand-tuned humanoid table.
            var t = HumanoidDefaults.Torso;
            Add(l.Pelvis, "Pelvis", t.PelvisRadius * hipWidth, t.PelvisHalfLength * hipWidth, 0.2f, JointKind.Ball, 0f);
            if (l.LowerSpine.Length > 0)
                Add(l.LowerSpine, "Lower Spine", t.LowerSpineRadius * hipWidth, t.LowerSpineHalfLength * hipWidth, 0.2f, JointKind.Ball, 0.1f);
            if (l.MidSpine.Length > 0)
                Add(l.MidSpine, "Mid Spine", t.ChestRadius * shoulderWidth, t.ChestHalfLength * shoulderWidth, 0.15f, JointKind.Ball, 0.15f);
            Add(l.Chest, "Chest", t.ChestRadius * shoulderWidth, t.ChestHalfLength * shoulderWidth, 0.15f, JointKind.Ball, 0.2f);
            if (l.Neck.Length > 0)
                Add(l.Neck, "Neck", t.NeckRadius * shoulderWidth, t.NeckHalfLength * shoulderWidth, 0.5f, JointKind.Ball, 0.3f);
            Add(l.Head, "Head", t.HeadRadius * shoulderWidth, t.HeadHalfLength * shoulderWidth, 0.35f, JointKind.Ball, 0.1f);
            foreach (var left in Sides)
                Add(l.Clavicle.For(left), Described(left, "Clavicle"), t.ClavicleRadius * shoulderWidth, t.ClavicleHalfLength * shoulderWidth,
                    0.35f, JointKind.Ball, 0.15f);

            // The arms: bodies from joint to joint, LimbThickness thick; the box sizes are the least they are.
            foreach (var left in Sides)
                Add(l.UpperArm.For(left), Described(left, "Upper Arm"), 0f, 0f, 1.35f, JointKind.Ball, 0.65f,
                    b => Limb(b, HumanoidSegment.UpperArm, HumanoidDefaults.UpperArm, l.Forearm.For(left)));
            foreach (var left in Sides)
                Add(l.Forearm.For(left), Described(left, "Forearm"), 0f, 0f, MathF.PI / 2, JointKind.Hinge, 1.25f,
                    b => Limb(b, HumanoidSegment.Forearm, HumanoidDefaults.Forearm, l.Hand.For(left)));
            foreach (var left in Sides)
            {
                var hand = l.Hand.For(left);
                var fingerNames = Limbs(left).Fingers ?? Array.Empty<string>();
                var end = HandEnd(hand, l.Forearm.For(left), fingerNames);
                var length = MathF.Max(0.01f, Vector3.Distance(Position(hand), end));
                var along = Vector3.Normalize(end - Position(hand));
                // The palm's normal: square to the hand and across its knuckles (the second finger to the last); without
                // three fingers, square to the hand and the forward direction (a hand held out to the side has its palm
                // down, a hanging one has it to the side).
                var normal = fingerNames.Count >= 3
                    ? Vector3.Cross(along, Position(fingerNames[1]) - Position(fingerNames[^1]))
                    : Vector3.Cross(Forward, along);
                normal = Off(normal, along);
                if (normal.LengthSquared() < 1e-8f) normal = Off(Lateral, along);
                var box = Tuning(HumanoidSegment.Hand)?.BoxHalfExtents ?? HumanoidDefaults.Hand * length;
                var palm = budget.HandGroupFraction * (fingers.Length > 0 ? budget.PalmShare : 1f) * total;
                Add(hand, Described(left, "Hand"), 0.5f * MathF.Min(box.X, box.Z), box.Y, 0.4f, JointKind.Ball, 0.15f,
                    b => Box(b, box, InBone(hand, Vector3.Normalize(normal))) with { Mass = palm });
            }
            // The middle finger first: the hand's body points at its first child body.
            var fingerOrder = Enumerable.Range(0, fingers.Length).OrderBy(i => i == fingers.Length / 2 ? 0 : 1).ThenBy(i => i);
            foreach (var i in fingerOrder)
                foreach (var left in Sides)
                {
                    var hand = l.Hand.For(left);
                    var handLength = Vector3.Distance(Position(hand), HandEnd(hand, l.Forearm.For(left), Limbs(left).Fingers));
                    var mass = budget.HandGroupFraction * budget.FingersShare / fingers.Length * total;
                    Add(fingers[i].For(left), Described(left, $"Finger {i + 1}"), HumanoidDefaults.FingerRadius * handLength,
                        HumanoidDefaults.FingerHalfLength * handLength, 0.3f, JointKind.Ball, 0.2f, b => b with { Mass = mass });
                }

            // The legs.
            var hasKneeSegment = l.Shin.Left.Length > 0;
            foreach (var left in Sides)
                Add(l.Thigh.For(left), Described(left, "Thigh"), 0f, 0f, 1.3f, JointKind.Ball, 0.5f,
                    b => Limb(b, HumanoidSegment.Thigh, HumanoidDefaults.Thigh, hasKneeSegment ? l.Shin.For(left) : l.Calf.For(left)));
            if (hasKneeSegment)
                foreach (var left in Sides)
                {
                    var knee = l.Shin.For(left);
                    var segment = Length(knee, l.Calf.For(left));
                    var lowerLeg = segment + Length(l.Calf.For(left), l.Foot.For(left));
                    // A capsule along the segment (a small box at the knee keeps the resting body from settling); a box only
                    // when the tuning gives one, its section facing forward.
                    var radius = Tuning(HumanoidSegment.KneeSegment)?.Thickness is { } thickness ? thickness * lowerLeg : HumanoidDefaults.KneeSegmentRadius * lowerLeg;
                    var halfLength = HumanoidDefaults.KneeSegmentHalfLength * segment;
                    var along = Vector3.Normalize(Position(l.Calf.For(left)) - Position(knee));
                    var front = Off(Forward, along);
                    Add(knee, Described(left, "Knee Segment"), radius, halfLength, MathF.PI / 2, JointKind.Hinge, 0.1f,
                        b => Tuning(HumanoidSegment.KneeSegment)?.BoxHalfExtents is { } box
                            ? Box(b, box, front.LengthSquared() > 1e-6f ? InBone(knee, Vector3.Normalize(front)) : null)
                            : b);
                }
            foreach (var left in Sides)
                Add(l.Calf.For(left), Described(left, "Shin"), 0f, 0f, MathF.PI / 2, JointKind.Hinge, 0.1f,
                    b => Limb(b, HumanoidSegment.Shin, HumanoidDefaults.Shin, l.Foot.For(left)));
            foreach (var left in Sides)
            {
                var foot = l.Foot.For(left);
                var end = FootEnd(foot, l.Toes.For(left), l.Calf.For(left));
                var length = MathF.Max(0.01f, Vector3.Distance(Position(foot), end));
                var along = Vector3.Normalize(end - Position(foot));
                // The sole's normal: up, square to the foot.
                var sole = Off(Vector3.UnitY, along);
                if (sole.LengthSquared() < 1e-6f) sole = Off(Forward, along);
                var box = Tuning(HumanoidSegment.Foot)?.BoxHalfExtents ?? HumanoidDefaults.Foot * length;
                var footMass = budget.FootGroupFraction * total;
                Add(foot, Described(left, "Foot"), 0.5f * MathF.Min(box.X, box.Z), box.Y, 0.3f, JointKind.Ball, 0.65f,
                    b => Box(b, box, InBone(foot, Vector3.Normalize(sole))) with { Mass = footMass });
            }
            // The toes are no body of their own (the foot reaches to them).
            if (l.Toes.Left.Length > 0)
                foreach (var left in Sides)
                    Add(l.Toes.For(left), Described(left, "Toes"), 0.02f, 0.02f, 0.3f, JointKind.Ball, 0.1f,
                        b => b with { Enabled = false, Mass = 0f });

            // A body's parent bone is the nearest bone above it that has a body; the bones between move with it.
            var defined = new HashSet<string>(list.Select(b => b.Name), StringComparer.Ordinal);
            return list.Select(b => b with { SkeletonParent = DefinedAncestor(b.Name, defined) }).ToImmutableArray();
        }

        private static readonly bool[] Sides = { true, false };

        private HumanoidLimbs Limbs(bool left) => left ? bones.Left : bones.Right;

        private string? DefinedAncestor(string bone, HashSet<string> defined)
        {
            for (var b = (int)skeleton.ParentIndices[boneIndex[bone]]; b >= 0; b = skeleton.ParentIndices[b])
                if (defined.Contains(skeleton.BoneNames[b])) return skeleton.BoneNames[b];
            return null;
        }

        private static string Described(bool left, string part) => (left ? "Left " : "Right ") + part;

        private static SkeletonBoneDefinition Box(SkeletonBoneDefinition b, Vector3 box, Vector3? sectionAxis) => b with
        {
            Shape = BodyShape.Box,
            BoxHalfExtentX = box.X,
            BoxHalfExtentY = box.Y,
            BoxHalfExtentZ = box.Z,
            SectionAxis = sectionAxis,
        };

        /// <summary>An arm or leg segment: its body reaches from its joint to the next part's, half as thick as the share
        /// of its length the tuning or the default gives; the capsule and box sizes are the least it is.</summary>
        private SkeletonBoneDefinition Limb(SkeletonBoneDefinition b, HumanoidSegment segment, HumanoidDefaults.LimbShape shape, string next)
        {
            var length = Length(b.Name, next);
            var tuning = Tuning(segment);
            var box = tuning?.BoxHalfExtents ?? new Vector3(shape.Width, shape.HalfLength, shape.Depth) * length;
            return b with
            {
                CapsuleRadius = MathF.Min(box.X, box.Z),
                CapsuleHalfLength = box.Y,
                LimbThickness = tuning?.Thickness ?? shape.Thickness,
                BoxHalfExtentX = box.X,
                BoxHalfExtentY = box.Y,
                BoxHalfExtentZ = box.Z,
            };
        }
    }
}
