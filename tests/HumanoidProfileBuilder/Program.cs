// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

// HumanoidProfile.Create. (1) Every issue code, with its message. (2) The collapse golden test's humanoid (the bone
// structure of the hand-written humanoid profiles: three spine bones, a lower leg in two segments, "_l"/"_r") given to
// Create: what is derived from the role table must be what that test writes by hand (landmarks, signature bones,
// classes, roles, densities, impact bones, standing support), the tables must be the hand-tuned humanoid's (masses,
// ranges of motion, hinges, limits), and the torso, hand and foot shapes must come out at the hand-tuned sizes (the
// shape shares were taken from them). (3) The standard humanoid's variants. Exit code 0 when every check passes.

using System.Collections.Immutable;
using System.Numerics;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;

var failures = new List<string>();
void Check(bool ok, string what)
{
    Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {what}");
    if (!ok) failures.Add(what);
}
const float Deg = MathF.PI / 180f;

// --- (1) Issues ---
Console.WriteLine("Issues:");
var golden = Golden.Part();
void Expect(string what, HumanoidProfileResult result, ProfileIssueCode code, string text, bool warning = false)
{
    var list = warning ? result.Warnings : result.Errors;
    var found = list.Any(i => i.Code == code && i.Message.Contains(text, StringComparison.Ordinal));
    Check(found && (warning ? result.Succeeded : !result.Succeeded),
        $"{what}: {code} ({(list.Count > 0 ? string.Join(" | ", list.Select(i => i.Message)) : "nothing")})");
}
Expect("a bone not in the skeleton", Create(Golden.Bones() with { Left = Golden.Limbs("_l") with { Hand = "wrist_l" } }),
    ProfileIssueCode.MissingBone, "Left.Hand 'wrist_l' is not in the skeleton");
Expect("a part not given", Create(Golden.Bones() with { Head = "" }), ProfileIssueCode.MissingBone, "Head is not given");
Expect("no spine", Create(Golden.Bones() with { Spine = Array.Empty<string>() }), ProfileIssueCode.MissingBone, "Spine lists no bone");
Expect("a knee segment on one side", Create(Golden.Bones() with { Right = Golden.Limbs("_r") with { KneeSegment = null } }),
    ProfileIssueCode.MissingBone, "KneeSegment is given on one side only");
Expect("one bone for two parts", Create(Golden.Bones() with { Right = Golden.Limbs("_r") with { Hand = "hand_l" } }),
    ProfileIssueCode.BoneUsedTwice, "Right.Hand 'hand_l' is also Left.Hand");
Expect("a hand not below its forearm",
    Create(Golden.Bones() with { Left = Golden.Limbs("_l") with { Forearm = "arm_b_r" }, Right = Golden.Limbs("_r") with { Forearm = "arm_b_l" } }),
    ProfileIssueCode.NotBelowParentPart, "Left.Hand 'hand_l' is not below Left.Forearm 'arm_b_r'");
Expect("a zero-length forearm", Create(Golden.Bones(), Golden.Part(p => p[Golden.Index("hand_l")] = p[Golden.Index("arm_b_l")])),
    ProfileIssueCode.ZeroLengthSegment, "Left.Forearm 'arm_b_l' and Left.Hand 'hand_l' are 0.0 mm apart");
Expect("no reference pose", Create(Golden.Bones(), new SkeletonPart { BoneNames = golden.BoneNames, ParentIndices = golden.ParentIndices }),
    ProfileIssueCode.NoReferencePose, "the skeleton has no reference pose (SkeletonPart.ReferencePose has 0 transform(s) for 28 bone(s))");
Expect("Z up", Create(Golden.Bones(), Golden.Part(p => { for (var i = 0; i < p.Length; i++) p[i] = new Vector3(p[i].X, -p[i].Z, p[i].Y); })),
    ProfileIssueCode.ModelSpaceNotYUp, "along +Z from the pelvis");
Expect("forward up", Create(Golden.Bones(), golden, new HumanoidOptions { Forward = Vector3.UnitY }), ProfileIssueCode.ModelSpaceNotYUp,
    "Forward <0, 1, 0> is not horizontal");
Expect("centimetres", Create(Golden.Bones(), Golden.Part(p => { for (var i = 0; i < p.Length; i++) p[i] *= 100f; })),
    ProfileIssueCode.LooksLikeCentimetres, "units in the reference pose; the library works in metres");
Expect("left and right swapped", Create(Golden.Bones() with { Left = Golden.Limbs("_r"), Right = Golden.Limbs("_l") }),
    ProfileIssueCode.LeftRightSwapped, "Left.UpperArm 'arm_a_r' lies on the character's right");
Expect("facing backwards", Create(Golden.Bones(), golden, new HumanoidOptions { Forward = -Vector3.UnitZ }),
    ProfileIssueCode.LeftRightSwapped, "lies on the character's right (its left is Cross(+Y, Forward)");
Expect("finger counts", Create(Golden.Bones() with { Left = Golden.Limbs("_l") with { Fingers = new[] { "hand_end_l" } } }),
    ProfileIssueCode.FingerCountsDiffer, "Left lists 1 finger(s) and Right 0");
Expect("no mass", Create(Golden.Bones(), golden, new HumanoidOptions { TotalMass = 0f }), ProfileIssueCode.InvalidOption,
    "TotalMass 0 is not a positive number of kilograms");
Expect("a negative range", Create(Golden.Bones(), golden,
        new HumanoidOptions { Ranges = HumanoidRanges.Default with { Elbow = JointRange.Degrees(-10f, 5f, 0f, 0f, -80f, 80f) } }),
    ProfileIssueCode.InvalidOption, "Ranges.Elbow");
Expect("a bad box", Create(Golden.Bones(), golden, new HumanoidOptions
    {
        Tuning = new Dictionary<HumanoidSegment, SegmentTuning> { [HumanoidSegment.Hand] = new() { BoxHalfExtents = new Vector3(0.02f, -1f, 0.01f) } },
    }), ProfileIssueCode.InvalidOption, "Tuning[Hand].BoxHalfExtents");
Expect("no fingers", Create(Golden.Bones()), ProfileIssueCode.NoFingers, "each hand is one body", warning: true);
var five = StandardSkeleton.Make(new StandardVariant(FiveSpine: true));
Expect("five spine bones", HumanoidProfile.Create("five", five.Bones, five.Part), ProfileIssueCode.ExtraSpineBonesCarried,
    "spine_02, spine_04 move with their parents; the library simulates three spine segments ('spine_01', 'spine_03', 'spine_05')", warning: true);
var everyCode = Enum.GetValues<ProfileIssueCode>();
Console.WriteLine($"  ({everyCode.Length} codes)");

// --- (2) The collapse golden humanoid ---
Console.WriteLine("The collapse golden test's humanoid:");
var made = Create(Golden.Bones());
Check(made.Succeeded && made.Warnings.Count == 1, $"made, warnings: {string.Join(" | ", made.Warnings)}");
var p = made.Profile!;
var g = GoldenHumanoid.Profile;
Check(p.Landmarks with { BellyFollow = g.Landmarks.BellyFollow } == g.Landmarks, "landmarks as written by hand (the belly helper aside)");
Check(p.Landmarks.BellyFollow == "", "no belly helper");
Check(p.SignatureBones.SequenceEqual(g.SignatureBones), $"signature bones: {string.Join(", ", p.SignatureBones)}");
Check(p.SideSuffixes.SequenceEqual(g.SideSuffixes), $"side suffixes: {string.Join(" ", p.SideSuffixes)}");
Check(p.ImpactTorsoBones.SequenceEqual(g.ImpactTorsoBones), $"impact torso bones: {string.Join(", ", p.ImpactTorsoBones)}");
Check(p.ImpactFollowThroughBones.SequenceEqual(g.ImpactFollowThroughBones), "impact follow-through bones");
Check(p.StandingSupportSpine.SequenceEqual(g.StandingSupportSpine), "standing support spine");
Check(p.Forward == Vector3.UnitZ && p.ClassConstants == g.ClassConstants, "forward and class constants");
// The hand-written profile names its classes and roles by prefix ("hand_"), which also takes in the skeleton's tip
// bones (hand_end_l); Create names the bones themselves. The tips have no body; they are left out of the comparison.
var names = golden.BoneNames.Where(n => !n.Contains("_end")).ToArray();
foreach (var (what, mine, theirs) in new[]
         {
             ("clavicle", p.Classes.Clavicle, g.Classes.Clavicle), ("upper arm", p.Classes.UpperArm, g.Classes.UpperArm),
             ("forearm", p.Classes.Forearm, g.Classes.Forearm), ("hand", p.Classes.Hand, g.Classes.Hand),
             ("thigh", p.Classes.Thigh, g.Classes.Thigh), ("knee segment", p.Classes.Shin, g.Classes.Shin),
             ("lower leg", p.Classes.Calf, g.Classes.Calf), ("foot", p.Classes.Foot, g.Classes.Foot), ("toe", p.Classes.Toe, g.Classes.Toe),
         })
{
    var differ = names.Where(n => mine.Matches(n) != theirs.Matches(n)).ToArray();
    Check(differ.Length == 0, $"class {what}: the same bones{(differ.Length > 0 ? " (not: " + string.Join(", ", differ) + ")" : "")}");
}
var stripped = names.Select(n => p.StripSide(n)).Distinct().ToArray();
var longDiffer = stripped.Where(n => p.Classes.LongLimbRoots.Matches(n) != g.Classes.LongLimbRoots.Matches(n)).ToArray();
Check(longDiffer.Length == 0, $"long limb roots: the same{(longDiffer.Length > 0 ? " (not: " + string.Join(", ", longDiffer) + ")" : "")}");
var roleDiffer = names.Where(n => p.TryGetRole(n, out var a) != g.TryGetRole(n, out var b) || a != b).ToArray();
Check(roleDiffer.Length == 0, $"roles: the same{(roleDiffer.Length > 0 ? " (not: " + string.Join(", ", roleDiffer) + ")" : "")}");
var densityDiffer = names.Where(n => p.BuoyancyDensity(n) != g.BuoyancyDensity(n)).ToArray();
Check(densityDiffer.Length == 0, $"densities: the same{(densityDiffer.Length > 0 ? " (not: " + string.Join(", ", densityDiffer) + ")" : "")}");

// The hand-tuned humanoid's tables, on these names.
var masses = new Dictionary<string, float>
{
    ["leg_a"] = 0.100f, ["leg_b"] = 0.0065f, ["leg_c"] = 0.0400f, ["leg_d"] = 0.0145f, ["arm_a"] = 0.028f, ["arm_b"] = 0.016f,
    ["head"] = 0.036f, ["neck"] = 0.045f, ["pelvis"] = 0.142f, ["spine_a"] = 0.139f, ["spine_b"] = 0.110f, ["spine_c"] = 0.086f,
    ["clavicle"] = 0.010f,
};
var b = p.MassBudget;
Check(b.Fractions.Count == masses.Count && masses.All(m => b.Fractions.TryGetValue(m.Key, out var f) && MathF.Abs(f - m.Value) < 1e-6f),
    $"mass shares: {string.Join(", ", b.Fractions.OrderBy(f => f.Key).Select(f => $"{f.Key} {f.Value:0.####}"))}");
var sided = new[] { "leg_a", "leg_b", "leg_c", "leg_d", "arm_a", "arm_b", "clavicle" };
var sum = masses.Sum(m => sided.Contains(m.Key) ? 2 * m.Value : m.Value) + 2 * b.HandGroupFraction;
Check(MathF.Abs(sum - 1f) < 1e-5f && b.HandGroupFraction == 0.006f && b.PalmShare == 0.75f && b.FingersShare == 0.25f &&
      b.FootGroupFraction == 0.0145f && b.FootShare == 0.85f && MathF.Abs(b.ToesShare - 0.15f) < 1e-6f && b.TotalMass == 70f,
    $"the shares add up to {sum:F5}; hand and foot groups; total mass {b.TotalMass} kg");
var roms = new Dictionary<string, JointRom>
{
    ["leg_b"] = new(50 * Deg, 5 * Deg, 0, 0, -10 * Deg, 10 * Deg),
    ["leg_c"] = new(85 * Deg, 5 * Deg, 0, 0, -10 * Deg, 10 * Deg),
    ["arm_b"] = new(145 * Deg, 5 * Deg, 0, 0, -80 * Deg, 80 * Deg),
    ["leg_a"] = new(95 * Deg, 20 * Deg, 45 * Deg, 25 * Deg, -40 * Deg, 40 * Deg),
    ["arm_a"] = new(170 * Deg, 50 * Deg, 170 * Deg, 40 * Deg, -90 * Deg, 90 * Deg),
    ["leg_d"] = new(20 * Deg, 45 * Deg, 0, 0, -20 * Deg, 20 * Deg),
};
static bool Near(JointRom a, JointRom b) =>
    new[] { a.FlexionMax - b.FlexionMax, a.ExtensionMax - b.ExtensionMax, a.AbductionMax - b.AbductionMax, a.AdductionMax - b.AdductionMax,
        a.AxialMin - b.AxialMin, a.AxialMax - b.AxialMax }.All(d => MathF.Abs(d) < 1e-5f);
Check(p.RangeOfMotion.Count == roms.Count && roms.All(r => p.RangeOfMotion.TryGetValue(r.Key, out var mine) && Near(mine, r.Value)),
    $"ranges of motion: {string.Join(", ", p.RangeOfMotion.Keys.Order())}");
var hinges = new[]
{
    new HingeFrameTarget("leg_b_l", "leg_a_l", "leg_c_l"), new HingeFrameTarget("leg_b_r", "leg_a_r", "leg_c_r"),
    new HingeFrameTarget("leg_c_l", "leg_b_l", "leg_d_l"), new HingeFrameTarget("leg_c_r", "leg_b_r", "leg_d_r"),
    new HingeFrameTarget("arm_b_l", "arm_a_l", "hand_l"), new HingeFrameTarget("arm_b_r", "arm_a_r", "hand_r"),
};
Check(p.HingeFrameTargets.SequenceEqual(hinges), "hinge frames: both upper knees, both lower knees, both elbows");

// The bodies: the same bones, parents, joints and limits as the hand-written table; the torso, hands and feet at its sizes.
var mineDefs = p.BoneDefinitions.ToDictionary(d => d.Name);
var theirDefs = g.BoneDefinitions.ToDictionary(d => d.Name);
Check(mineDefs.Keys.Order().SequenceEqual(theirDefs.Keys.Order()), $"the same bones: {string.Join(", ", p.BoneDefinitions.Select(d => d.Name))}");
foreach (var (name, t) in theirDefs)
{
    if (!mineDefs.TryGetValue(name, out var m)) continue;
    var same = m.SkeletonParent == t.SkeletonParent && m.Joint == t.Joint && m.Enabled == t.Enabled &&
               MathF.Abs(m.SwingLimit - t.SwingLimit) < 1e-6f && MathF.Abs(m.TwistMaxAngle - t.TwistMaxAngle) < 1e-6f &&
               MathF.Abs(m.TwistMinAngle - t.TwistMinAngle) < 0.011f;
    if (!same)
        Check(false, $"{name}: parent {m.SkeletonParent}/{t.SkeletonParent}, joint {m.Joint}/{t.Joint}, swing {m.SwingLimit}/{t.SwingLimit}, " +
                     $"twist {m.TwistMinAngle}..{m.TwistMaxAngle}/{t.TwistMinAngle}..{t.TwistMaxAngle}, enabled {m.Enabled}/{t.Enabled}");
}
Check(true, "parents, joints, swing and twist limits as written by hand (each bone)");
foreach (var name in new[] { "pelvis", "spine_a", "spine_b", "spine_c", "neck", "head", "clavicle_l" })
{
    var (m, t) = (mineDefs[name], theirDefs[name]);
    Check(Within(m.CapsuleRadius, t.CapsuleRadius) && Within(m.CapsuleHalfLength, t.CapsuleHalfLength),
        $"{name}: radius {m.CapsuleRadius:F4} half length {m.CapsuleHalfLength:F4} (hand-tuned {t.CapsuleRadius:F4} {t.CapsuleHalfLength:F4})");
}
foreach (var name in new[] { "leg_b_l" })
{
    var (m, t) = (mineDefs[name], theirDefs[name]);
    Check(m.Shape == BodyShape.Capsule && Within(m.CapsuleRadius, t.CapsuleRadius) && Within(m.CapsuleHalfLength, t.CapsuleHalfLength),
        $"{name}: capsule radius {m.CapsuleRadius:F4} half length {m.CapsuleHalfLength:F4} (hand-tuned {t.CapsuleRadius:F4} {t.CapsuleHalfLength:F4})");
}
var boxKnee = Create(Golden.Bones(), golden, new HumanoidOptions
{
    Tuning = new Dictionary<HumanoidSegment, SegmentTuning> { [HumanoidSegment.KneeSegment] = new() { BoxHalfExtents = new Vector3(0.04f, 0.03f, 0.03f) } },
}).Profile!.BoneDefinitions.First(d => d.Name == "leg_b_l");
Check(boxKnee.Shape == BodyShape.Box && boxKnee.SectionAxis is { } kneeFront && kneeFront.Z > 0.99f,
    $"a knee segment tuned to a box: its section axis {boxKnee.SectionAxis} faces forward");
var hand = mineDefs["hand_l"];
Check(hand.Shape == BodyShape.Box && Within(hand.BoxHalfExtentX, 0.025f) && Within(hand.BoxHalfExtentY, 0.035f) && Within(hand.BoxHalfExtentZ, 0.018f) &&
      hand.SectionAxis != null,
    $"hand: box {hand.BoxHalfExtentX:F4} {hand.BoxHalfExtentY:F4} {hand.BoxHalfExtentZ:F4} (hand-tuned 0.025 0.035 0.018), section axis {hand.SectionAxis}");
var foot = mineDefs["leg_d_l"];
Check(foot.Shape == BodyShape.Box && Within(foot.BoxHalfExtentX, 0.035f) && Within(foot.BoxHalfExtentY, 0.045f) && Within(foot.BoxHalfExtentZ, 0.018f),
    $"foot: box {foot.BoxHalfExtentX:F4} {foot.BoxHalfExtentY:F4} {foot.BoxHalfExtentZ:F4} (the library's foot box 0.035 0.045 0.018)");
// The foot's section axis: up from the sole, in the foot's axes (the golden skeleton's bones are not rotated).
var sole = foot.SectionAxis ?? Vector3.Zero;
Check(sole.Y > 0.8f, $"foot: section axis {sole} faces up");
Check(mineDefs["arm_a_l"].LimbThickness == 0.135f && mineDefs["arm_b_l"].LimbThickness == 0.130f, "arm thickness as measured on bodies");
var masses70 = p.BoneDefinitions.Where(d => d.Enabled).Sum(d => d.Mass);
Check(MathF.Abs(masses70 - 70f) < 0.01f, $"the bodies' own masses add up to {masses70:F3} kg");

// --- (3) The standard humanoid ---
Console.WriteLine("The standard humanoid:");
foreach (var variant in new[]
         {
             new StandardVariant(), new StandardVariant(APose: true), new StandardVariant(FiveSpine: true),
             new StandardVariant(KneeSegment: true), new StandardVariant(APose: true, SideFirstNames: true),
         })
{
    var s = StandardSkeleton.Make(variant);
    var r = HumanoidProfile.Create("standard", s.Bones, s.Part, new HumanoidOptions { TotalMass = 80f });
    if (!r.Succeeded) { Check(false, $"{variant}: {string.Join(" | ", r.Errors)}"); continue; }
    var q = r.Profile!;
    var defs = q.BoneDefinitions;
    var total = defs.Where(d => d.Enabled).Sum(d => d.Mass);
    var parentsOk = defs.All(d => d.SkeletonParent == null ? d.Name == s.Bones.Pelvis : defs.Any(o => o.Name == d.SkeletonParent));
    var keysOk = defs.Where(d => d.Joint == JointKind.Hinge).All(d => q.TryGetRangeOfMotion(d.Name, out _)) &&
                 q.TryGetRangeOfMotion(s.Bones.Left.Thigh, out _) && q.TryGetRangeOfMotion(s.Bones.Right.UpperArm, out _);
    var sectionOk = defs.Where(d => d.Shape == BodyShape.Box).All(d => d.SectionAxis is { } a && MathF.Abs(a.Length() - 1f) < 1e-4f);
    var sideOk = q.SideOf(s.Bones.Left.Foot) == true && q.SideOf(s.Bones.Right.Foot) == false && q.SideOf(s.Bones.Pelvis) == null;
    Check(MathF.Abs(total - 80f) < 0.01f && parentsOk && keysOk && sectionOk && sideOk,
        $"{variant}: {defs.Count(d => d.Enabled)} bodies, {total:F2} kg, suffixes [{string.Join(" ", q.SideSuffixes)}], " +
        $"spine {q.Landmarks.LowerSpine}/{q.Landmarks.MidSpine}/{q.Landmarks.Chest}, warnings {r.Warnings.Count}");
}

if (failures.Count > 0)
{
    Console.WriteLine($"HumanoidProfileBuilder: {failures.Count} check(s) failed.");
    return 1;
}
Console.WriteLine("HumanoidProfileBuilder: all checks passed.");
return 0;

static bool Within(float value, float expected) => MathF.Abs(value - expected) <= 0.1f * MathF.Abs(expected);

HumanoidProfileResult Create(HumanoidBones bones, SkeletonPart? part = null, HumanoidOptions? options = null) =>
    HumanoidProfile.Create("golden", bones, part ?? golden, options);

/// <summary>The collapse golden test's standing humanoid (narrow stance) as a skeleton part, and its role table.</summary>
static class Golden
{
    private static readonly SyntheticSkeleton Skeleton = GoldenHumanoid.Skeleton(1, Stance.NarrowStraight);

    public static int Index(string name) => Array.IndexOf(Skeleton.Names, name);

    /// <summary>The parent-local reference pose of the standing skeleton (bones not rotated); <paramref name="edit"/>
    /// changes its model-space positions first.</summary>
    public static SkeletonPart Part(Action<Vector3[]>? edit = null)
    {
        var positions = (Vector3[])Skeleton.Positions.Clone();
        edit?.Invoke(positions);
        var local = new BoneTransform[positions.Length];
        for (var i = 0; i < local.Length; i++)
        {
            var parent = Skeleton.Parents[i];
            local[i] = new BoneTransform(parent >= 0 ? positions[i] - positions[parent] : positions[i], Quaternion.Identity, Vector3.One);
        }
        return new SkeletonPart { BoneNames = Skeleton.Names, ParentIndices = Skeleton.Parents, ReferencePose = local };
    }

    public static HumanoidBones Bones() => new()
    {
        Pelvis = "pelvis",
        Spine = new[] { "spine_a", "spine_b", "spine_c" },
        Neck = "neck",
        Head = "head",
        Left = Limbs("_l"),
        Right = Limbs("_r"),
    };

    public static HumanoidLimbs Limbs(string s) => new()
    {
        Clavicle = "clavicle" + s, UpperArm = "arm_a" + s, Forearm = "arm_b" + s, Hand = "hand" + s,
        Thigh = "leg_a" + s, KneeSegment = "leg_b" + s, Shin = "leg_c" + s, Foot = "leg_d" + s, Toes = "leg_e" + s,
    };
}

namespace AdvancedRagdoll.Tests
{
    /// <summary>What tests/CollapseGolden/Humanoid.cs builds its standing skeleton into: names, parents and model-space
    /// positions (that test's own skeleton type belongs to its host, which this test does not use).</summary>
    internal sealed class SyntheticSkeleton(nint actor, string[] names, short[] parents, Vector3[] positions)
    {
        public readonly nint Actor = actor;
        public readonly string[] Names = names;
        public readonly short[] Parents = parents;
        public readonly Vector3[] Positions = positions;
    }
}
