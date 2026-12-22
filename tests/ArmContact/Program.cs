// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// Arms against the body they belong to and against each other. The synthetic humanoid of the contact golden test, with
// limb thickness on its arms (SkeletonBoneDefinition.LimbThickness), lies on its back on flat ground:
//   1. Sizes: an arm's bodies reach from joint to joint and are as thick as the profile says.
//   2. Swung: an upright arm leaning across the body falls over the chest. The half of the upper arm towards the elbow
//      must be stopped at the chest. (The two are two joints apart: such pairs had no contact at all.)
//   3. At the side, and folded on the chest: what overlaps at the start must not be pushed away, and the arms come to rest.
//   4. Crossed: one arm falls across the other, and both across each other. They must not sink into each other.
//      (Bodies of a fixed length left the far half of each arm empty, and the arms crossed through that.)
// Run: dotnet run -c Release
using System;
using System.Collections.Immutable;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;

const nint Actor = 0x1001;
const float UpperThickness = 0.135f, ForeThickness = 0.13f;
var profile = WithLimbThickness(GoldenHumanoid.Profile);
var failures = 0;

var down = new Vector3(0f, -1f, 0f);
Check("swung across the chest", (new(-0.35f, 0.1f, 1f), new(-0.35f, 0.1f, 1f)), null, r =>
    r.UpperInChest < 0.02f && r.Rests, r => $"elbow half of the upper arm {r.UpperInChest * 100:F1} cm into the chest at most (under 2)");
Check("at the side", (down, down), (down, down), r =>
    r.Moved < 0.05f && r.Peak < 1f && r.Rests, r => $"elbows moved {r.Moved * 100:F1} cm (under 5), fastest {r.Peak:F2} m/s (under 1)");
Check("folded on the chest", (new(0.12f, -1f, 0.15f), new(-1f, 0.45f, 0.25f)), (new(0.12f, -1f, 0.15f), new(-1f, 0.05f, 0.25f)), r =>
    r.Moved < 0.08f && r.Peak < 1.5f && r.Rests, r => $"elbows moved {r.Moved * 100:F1} cm (under 8), fastest {r.Peak:F2} m/s (under 1.5)");
CheckCrossed("one arm falls across the other", (new(-0.35f, -1f, 0.75f), new(-0.8f, -0.5f, 0.05f)), (new(-0.4f, -0.6f, 1f), new(-0.4f, -0.6f, 1f)));
CheckCrossed("both cross at the elbows", (new(-0.9f, -0.2f, 1f), new(-0.9f, -0.2f, 1f)), (new(-0.9f, 0.15f, 1f), new(-0.9f, 0.15f, 1f)));

Console.WriteLine(failures == 0 ? "PASS" : $"FAILED ({failures})");
return failures == 0 ? 0 : 1;

// Directions of an upper arm and its forearm in the character's own space: x away from the body (negative: across it),
// y up, z forward. Null: the reference pose.
void Check(string name, (Vector3 Upper, Vector3 Fore)? left, (Vector3 Upper, Vector3 Fore)? right, Func<Result, bool> passes, Func<Result, string> text)
{
    var result = Run(left, right);
    var ok = result.Problem == null && passes(result);
    if (!ok) failures++;
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {name}: {result.Problem ?? text(result)}; {(result.Rests ? $"at rest after {result.RestTime:F1} s" : "not at rest")}");
}

void CheckCrossed(string name, (Vector3 Upper, Vector3 Fore) left, (Vector3 Upper, Vector3 Fore) right) => Check(name, left, right, r =>
    r.ArmsMet && r.ArmInArm < 0.015f && r.ArmInArmEnd < 0.01f && r.Rests,
    r => $"arms {(r.ArmsMet ? "met" : "never met")}, {r.ArmInArm * 100:F1} cm into each other at most (under 1.5), {r.ArmInArmEnd * 100:F1} at the end (under 1)");

Result Run((Vector3 Upper, Vector3 Fore)? left, (Vector3 Upper, Vector3 Fore)? right)
{
    var output = new Output();
    var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    skeleton.Reference = ParentRelative(skeleton);
    if (left is { } l) PoseArm(skeleton, "_l", l.Upper, l.Fore);
    if (right is { } r) PoseArm(skeleton, "_r", r.Upper, r.Fore);
    // On its back: forward points up.
    skeleton.RootTransform = new RootTransform(new Vector3(0f, 0.12f, 0f), Quaternion.CreateFromAxisAngle(Vector3.UnitX, -MathF.PI / 2f), Vector3.One);
    var skeletons = new SyntheticSkeletons();
    skeletons.ByActor[Actor] = skeleton;
    var clock = new ManualClock();
    using var ragdoll = new Ragdoll(new RagdollHostServices
    {
        Skeletons = skeletons,
        World = new SyntheticWorld((_, _) => 0f),
        Actors = new SyntheticActors(skeletons),
        Colliders = new SyntheticColliders(output),
        Settings = new SyntheticSettings(),
        Log = new OutputLog(output),
        Clock = clock,
        Random = new SeededRandom(output, 5),
        Scheduler = new InlineScheduler(),
        Build = new RagdollBuildInfo(false, true, "arm-contact"),
    }, NoCollapseProfiles.Instance, profile);
    ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);

    var result = new Result();
    const int Frames = 600;
    string[] parts = { "arm_a_l", "arm_b_l", "arm_a_r", "arm_b_r" };
    var previous = new Vector3[4];
    var start = new Vector3[4];
    var frames = 0;
    var lastMoved = 0;
    for (var frame = 0; frame < Frames + 60 && frames < Frames; frame++)
    {
        clock.Now += (long)MathF.Round(clock.Frequency / 60f);
        ragdoll.OnRenderFrame();
        if (!ragdoll.IsSimulationReady) continue;
        var arms = parts.Select(p => ragdoll.TryGetBoneCapsule(p, out var c) ? c : default).ToArray();
        ragdoll.TryGetBoneCapsule("spine_c", out var chest);
        if (frames == 0)
        {
            foreach (var (arm, bone, next, share) in new[] { (arms[0], "arm_a_l", "arm_b_l", UpperThickness), (arms[1], "arm_b_l", "hand_l", ForeThickness) })
            {
                var length = Vector3.Distance(skeleton.ModelPosition(skeleton.Index(bone)), skeleton.ModelPosition(skeleton.Index(next)));
                if (MathF.Abs(arm.HalfLength * 2f + arm.Radius - length) > 0.002f || arm.Radius < share * length - 0.001f)
                    result.Problem = $"{bone} is {length * 100:F1} cm long, its body {arm.HalfLength * 200:F1} cm and {arm.Radius * 100:F1} cm thick";
            }
        }
        for (var i = 0; i < 4; i++)
        {
            var end = End(arms[i], 1f);
            if (frames == 0) start[i] = end;
            else
            {
                var speed = Vector3.Distance(end, previous[i]) * 60f;
                // Sideways: the whole body drops a little at first, which says nothing of the arms.
                result.Peak = MathF.Max(result.Peak, MathF.Abs(end.X - previous[i].X) * 60f);
                if (speed > 0.02f) lastMoved = frames;
            }
            result.Moved = MathF.Max(result.Moved, i % 2 == 0 ? MathF.Abs(end.X - start[i].X) : 0f);
            previous[i] = end;
        }
        for (var side = 0; side < 4; side += 2)
            result.UpperInChest = MathF.Max(result.UpperInChest, Overlap(End(arms[side], 0f), End(arms[side], 1f), arms[side].Radius,
                End(chest, -1f), End(chest, 1f), chest.Radius));
        result.ArmInArmEnd = float.MinValue;
        foreach (var (a, b) in new[] { (0, 2), (0, 3), (1, 2), (1, 3) })
            result.ArmInArmEnd = MathF.Max(result.ArmInArmEnd, Overlap(End(arms[a], -1f), End(arms[a], 1f), arms[a].Radius,
                End(arms[b], -1f), End(arms[b], 1f), arms[b].Radius));
        result.ArmInArm = MathF.Max(result.ArmInArm, result.ArmInArmEnd);
        result.ArmsMet |= result.ArmInArmEnd > -0.005f;
        frames++;
    }
    if (frames < Frames) result.Problem = "physics did not run: " + string.Join(" | ", output.Problems.Take(3));
    result.RestTime = lastMoved / 60f;
    result.Rests = lastMoved < Frames - 60;
    return result;
}

static Vector3 End(Ragdoll.BoneCapsule c, float end) => c.Center + Vector3.Transform(Vector3.UnitY, c.Orientation) * (c.HalfLength * end);

// How far two capsules are into each other (negative: apart).
static float Overlap(Vector3 a0, Vector3 a1, float ra, Vector3 b0, Vector3 b1, float rb)
{
    var nearest = float.MaxValue;
    for (var i = 0; i <= 50; i++)
    {
        var p = Vector3.Lerp(a0, a1, i / 50f);
        var axis = b1 - b0;
        var t = Math.Clamp(Vector3.Dot(p - b0, axis) / axis.LengthSquared(), 0f, 1f);
        nearest = MathF.Min(nearest, Vector3.Distance(p, b0 + axis * t));
    }
    return ra + rb - nearest;
}

// Turns an arm's bones so that its segments point the given ways; their rotations turn with them.
static void PoseArm(SyntheticSkeleton skeleton, string side, Vector3 upper, Vector3 fore)
{
    string[] names = { "arm_a" + side, "arm_b" + side, "hand" + side, "hand_end" + side };
    var bones = names.Select(skeleton.Index).ToArray();
    var reference = bones.Select(skeleton.ModelPosition).ToArray();
    if (side == "_r") { upper.X = -upper.X; fore.X = -fore.X; }
    var directions = new[] { Vector3.Normalize(upper), Vector3.Normalize(fore), Vector3.Normalize(fore) };
    var position = reference[0];
    var rotation = Quaternion.Identity;
    for (var i = 0; i < 4; i++)
    {
        if (i < 3)
        {
            var along = reference[i + 1] - reference[i];
            var carried = Vector3.Normalize(Vector3.Transform(along, rotation));
            rotation = Quaternion.Normalize(Between(carried, directions[i]) * rotation);
            skeleton.Pose[bones[i]] = new BoneQs { Translation = new Vector4(position, 0f), Rotation = rotation, Scale = new Vector4(1f, 1f, 1f, 0f) };
            position += Vector3.Transform(along, rotation);
        }
        else skeleton.Pose[bones[i]] = new BoneQs { Translation = new Vector4(position, 0f), Rotation = rotation, Scale = new Vector4(1f, 1f, 1f, 0f) };
    }
}

static Quaternion Between(Vector3 a, Vector3 b)
{
    var axis = Vector3.Cross(a, b);
    if (axis.LengthSquared() < 1e-10f) return Quaternion.Identity;
    return Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), MathF.Acos(Math.Clamp(Vector3.Dot(a, b), -1f, 1f)));
}

// The skeleton's model pose (identity rotations) as a parent-relative reference pose.
static BoneQs[] ParentRelative(SyntheticSkeleton skeleton)
{
    var reference = new BoneQs[skeleton.Pose.Length];
    for (var i = 0; i < reference.Length; i++)
    {
        var parent = skeleton.Parents[i];
        var local = parent >= 0 ? skeleton.ModelPosition(i) - skeleton.ModelPosition(parent) : skeleton.ModelPosition(i);
        reference[i] = new BoneQs { Translation = new Vector4(local, 0f), Rotation = Quaternion.Identity, Scale = new Vector4(1f, 1f, 1f, 0f) };
    }
    return reference;
}

// The golden humanoid's profile with a thickness on its arms (its properties are init-only: copied one by one).
static SkeletonProfile WithLimbThickness(SkeletonProfile source)
{
    var copy = (SkeletonProfile)System.Runtime.CompilerServices.RuntimeHelpers.GetUninitializedObject(typeof(SkeletonProfile));
    foreach (var property in typeof(SkeletonProfile).GetProperties(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic))
        if (property.CanWrite)
            property.SetValue(copy, property.GetValue(source));
    typeof(SkeletonProfile).GetProperty(nameof(SkeletonProfile.BoneDefinitions), BindingFlags.Instance | BindingFlags.NonPublic)!.SetValue(copy, source.BoneDefinitions.Select(b =>
        b.Name.StartsWith("arm_a_") ? b with { LimbThickness = UpperThickness } :
        b.Name.StartsWith("arm_b_") ? b with { LimbThickness = ForeThickness } : b).ToImmutableArray());
    return copy;
}

internal sealed class Result
{
    public string? Problem;
    public float UpperInChest, ArmInArm = float.MinValue, ArmInArmEnd, Moved, Peak, RestTime;
    public bool ArmsMet, Rests;
}

/// <summary>What the linked host writes to (log lines, random draws); only warnings and errors are kept.</summary>
internal sealed class Output
{
    public readonly System.Collections.Generic.List<string> Problems = new();
    public void Line(string line)
    {
        if (line.StartsWith("RW", StringComparison.Ordinal) || line.StartsWith("RE", StringComparison.Ordinal)) Problems.Add(line);
    }
    public static string F(float v) => BitConverter.SingleToUInt32Bits(v).ToString("X8");
    public static string V(Vector3 v) => $"{F(v.X)},{F(v.Y)},{F(v.Z)}";
    public static string Q(Quaternion q) => $"{F(q.X)},{F(q.Y)},{F(q.Z)},{F(q.W)}";
}
