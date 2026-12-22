// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The Biomechanics contacts (src/AdvancedRagdoll/Ragdoll/Ragdoll.BioContacts.cs, Rig/BodyContactTissue.cs).
//   1. The numbers: the tissue force rises with depth and stays continuous where bone meets bone; an arm's weight
//      presses soft tissue about a centimetre and skin over bone a few millimetres; the contact spring stiffens with
//      depth; friction falls from static to kinetic with the slip speed.
//   2. The synthetic humanoid of the contact golden test (arms as thick as in tests/ArmContact) on its back on flat
//      ground, Biomechanics on, beside the same run with it off (printed, not compared):
//      a. arms folded on the chest: they lie on it (into it no deeper than the two tissue layers, not pushed off) and
//         come to rest;
//      b. arms at the side: the body comes to rest and the feet do not slide once it lies;
//      c. dragged by the left ankle at 1 m/s: nothing flies off, and the right leg trails behind the pelvis.
// Run: dotnet run -c Release
using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;

const nint Actor = 0x1001;
var failures = 0;
void Expect(bool ok, string text)
{
    if (!ok) failures++;
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {text}");
}

// === 1. The numbers ==================================================================================================
{
    var soft = new BodyContactTissue.Tissue(BodyContactTissue.SoftModulus, BodyContactTissue.UpperArmLayer);
    var belly = new BodyContactTissue.Tissue(BodyContactTissue.SoftModulus, BodyContactTissue.BellyLayer);
    var bony = new BodyContactTissue.Tissue(BodyContactTissue.BonyModulus, BodyContactTissue.BonyLayer);
    var radius = BodyContactTissue.EffectiveRadius(0.045f, 0.15f);
    var kSoft = BodyContactTissue.HertzStiffness(soft, belly, radius);
    var kBony = BodyContactTissue.HertzStiffness(bony, bony, radius);
    const float hard = 18000f, mass = 1.2f;
    var layer = soft.Layer + belly.Layer;
    float DepthUnder(float k, float l, float load)
    {
        float lo = 0, hi = 0.2f;
        for (var i = 0; i < 60; i++) { var mid = 0.5f * (lo + hi); if (BodyContactTissue.Force(mid, k, l, hard) < load) lo = mid; else hi = mid; }
        return lo;
    }
    var jump = MathF.Abs(BodyContactTissue.Force(layer + 1e-5f, kSoft, layer, hard) - BodyContactTissue.Force(layer - 1e-5f, kSoft, layer, hard));
    Expect(jump < 0.5f, $"force continuous where bone meets bone (step {jump:F3} N)");
    var rising = true;
    float lastForce = 0, lastSecant = 0, lastFrequency = 0;
    for (var d = 0.002f; d < 0.08f; d += 0.002f)
    {
        var f = BodyContactTissue.Force(d, kSoft, layer, hard);
        var (frequency, damping) = BodyContactTissue.Spring(d, kSoft, layer, hard, mass, 1f, 20f, 0.36f);
        rising &= f > lastForce && f / d >= lastSecant - 1e-3f && frequency >= lastFrequency - 1e-4f && damping is >= 0.36f and <= 2f;
        lastForce = f; lastSecant = f / d; lastFrequency = frequency;
    }
    Expect(rising, "force, secant stiffness and spring frequency rise with depth; damping ratio within 0.36..2");
    var armOnBelly = DepthUnder(kSoft, layer, 6f);
    var boneOnBone = DepthUnder(kBony, 2 * bony.Layer, 6f);
    Expect(armOnBelly is > 0.005f and < 0.025f, $"6 N (a forearm's share) presses arm on belly {armOnBelly * 100:F2} cm (0.5..2.5)");
    Expect(boneOnBone < 0.006f, $"6 N presses bone on bone {boneOnBone * 100:F2} cm (under 0.6)");
    var mu0 = BodyContactTissue.Coefficient(BodyContactTissue.Cloth, 0f);
    var mu1 = BodyContactTissue.Coefficient(BodyContactTissue.Cloth, 1f);
    var muMid = BodyContactTissue.Coefficient(BodyContactTissue.Cloth, BodyContactTissue.StribeckSpeed);
    Expect(MathF.Abs(mu0 - BodyContactTissue.Cloth.Static) < 1e-5f && MathF.Abs(mu1 - BodyContactTissue.Cloth.Kinetic) < 1e-4f
        && muMid < mu0 && muMid > mu1, $"friction {mu0:F2} at rest, {muMid:F3} at v0, {mu1:F3} sliding");
}

// === 2. The rig ======================================================================================================
const float UpperThickness = 0.135f, ForeThickness = 0.13f;
var profile = WithLimbThickness(GoldenHumanoid.Profile);
var down = new Vector3(0f, -1f, 0f);
var folded = ((new Vector3(0.12f, -1f, 0.15f), new Vector3(-1f, 0.45f, 0.25f)), (new Vector3(0.12f, -1f, 0.15f), new Vector3(-1f, 0.05f, 0.25f)));

foreach (var bio in new[] { false, true })
{
    var tag = bio ? "Biomechanics" : "off (printed only)";
    var f = Run(bio, folded.Item1, folded.Item2, drag: false);
    Console.WriteLine($"     folded on the chest, {tag}: arms into the chest {f.ArmInChestEnd * 100:F1} cm at the end (deepest {f.ArmInChestMax * 100:F1}), " +
        $"start {f.ArmInChestStart * 100:F1}; elbows moved {f.ElbowMoved * 100:F1} cm; {(f.Rests ? $"at rest after {f.RestTime:F1} s" : "not at rest")}; {f.Problem}");
    var s = Run(bio, (down, down), (down, down), drag: false);
    Console.WriteLine($"     arms at the side, {tag}: feet slid {s.FootSlide * 100:F2} cm after 2 s; {(s.Rests ? $"at rest after {s.RestTime:F1} s" : "not at rest")}; {s.Problem}");
    var d = Run(bio, (down, down), (down, down), drag: true);
    Console.WriteLine($"     dragged by the left ankle, {tag}: pelvis {d.PelvisAdvance:F2} m, right foot {d.FootAdvance:F2} m (lag {d.Lag:F2} m), fastest body {d.Peak:F2} m/s; {d.Problem}");
    if (!bio) continue;
    // Pressed in no deeper than the forearm's and the chest's layers together (1 + 1.5 cm) past the overlap the pose
    // started with, plus half a centimetre; pushed out by no more than a centimetre.
    var layers = BodyContactTissue.ForearmLayer + BodyContactTissue.ChestLayer;
    Expect(f.Problem == null && f.ArmInChestEnd - f.ArmInChestStart < layers + 0.005f && f.ArmInChestEnd > f.ArmInChestStart - 0.01f && f.Rests,
        $"folded arms lie on the chest: pressed in {(f.ArmInChestEnd - f.ArmInChestStart) * 100:F1} cm past the start (under {(layers + 0.005f) * 100:F1}), not pushed out over 1 cm, at rest");
    Expect(s.Problem == null && s.Rests && s.FootSlide < 0.02f, "arms at the side: at rest, feet slid under 2 cm from 2 s to 10 s");
    Expect(d.Problem == null && d.Peak < 6f && d.Lag > 0.05f, "dragged: no body faster than 6 m/s, right foot trails the pelvis by over 5 cm");
}

Console.WriteLine(failures == 0 ? "PASS" : $"FAILED ({failures})");
return failures == 0 ? 0 : 1;

Result Run(bool biomechanics, (Vector3 Upper, Vector3 Fore) left, (Vector3 Upper, Vector3 Fore) right, bool drag)
{
    var output = new Output();
    var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    skeleton.Reference = ParentRelative(skeleton);
    PoseArm(skeleton, "_l", left.Upper, left.Fore);
    PoseArm(skeleton, "_r", right.Upper, right.Fore);
    // On its back: forward points up, the head towards -Z, the feet towards +Z.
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
        Settings = new BioSettings(biomechanics),
        Log = new OutputLog(output),
        Clock = clock,
        Random = new SeededRandom(output, 5),
        Scheduler = new InlineScheduler(),
        Build = new RagdollBuildInfo(false, true, "bio-contact"),
    }, NoCollapseProfiles.Instance, profile);
    ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);

    var result = new Result();
    const int Frames = 600;
    string[] arms = { "arm_a_l", "arm_b_l", "arm_a_r", "arm_b_r" };
    string[] trunk = { "spine_b", "spine_c" };
    string[] all = GoldenHumanoid.Profile.BoneDefinitions.Where(b => b.Enabled).Select(b => b.Name).ToArray();
    var previous = new Dictionary<string, Vector3>();
    Vector3[] elbowStart = new Vector3[2], footAt2 = new Vector3[2];
    Vector3 pelvisAtGrab = default, footAtGrab = default;
    int? grab = null;
    Vector3 grabStart = default;
    var frames = 0;
    var lastMoved = 0;
    for (var frame = 0; frame < Frames + 60 && frames < Frames; frame++)
    {
        clock.Now += (long)MathF.Round(clock.Frequency / 60f);
        var seconds = frames / 60f;
        if (drag && ragdoll.IsSimulationReady)
        {
            if (grab == null && seconds >= 1f && ragdoll.GetBodyWorldPosition("leg_d_l") is { } ankle)
            {
                grabStart = ankle + new Vector3(0f, 0.3f, 0f);
                grab = ragdoll.CreateGrabConstraint("leg_d_l", grabStart);
                pelvisAtGrab = ragdoll.GetBodyWorldPosition("pelvis") ?? default;
                footAtGrab = ragdoll.GetBodyWorldPosition("leg_d_r") ?? default;
            }
            else if (grab is { } slot && seconds <= 3f)
            {
                ragdoll.UpdateGrabTarget(slot, grabStart + new Vector3(0f, 0f, seconds - 1f));
                result.PelvisAdvance = (ragdoll.GetBodyWorldPosition("pelvis") ?? default).Z - pelvisAtGrab.Z;
                result.FootAdvance = (ragdoll.GetBodyWorldPosition("leg_d_r") ?? default).Z - footAtGrab.Z;
            }
        }
        ragdoll.OnRenderFrame();
        if (!ragdoll.IsSimulationReady) continue;
        foreach (var name in all)
        {
            if (ragdoll.GetBodyWorldPosition(name) is not { } p) continue;
            if (previous.TryGetValue(name, out var was))
            {
                var speed = Vector3.Distance(p, was) * 60f;
                result.Peak = MathF.Max(result.Peak, speed);
                if (speed > 0.02f) lastMoved = frames;
            }
            previous[name] = p;
        }
        var capsules = arms.Select(p => ragdoll.TryGetBoneCapsule(p, out var c) ? c : default).ToArray();
        var into = float.MinValue;
        foreach (var arm in capsules)
            foreach (var t in trunk)
                if (ragdoll.TryGetBoneCapsule(t, out var chest))
                    into = MathF.Max(into, Overlap(End(arm, -1f), End(arm, 1f), arm.Radius, End(chest, -1f), End(chest, 1f), chest.Radius));
        if (frames == 0) result.ArmInChestStart = into;
        result.ArmInChestMax = MathF.Max(result.ArmInChestMax, into);
        result.ArmInChestEnd = into;
        for (var side = 0; side < 2; side++)
        {
            var elbow = End(capsules[side * 2], 1f);
            if (frames == 0) elbowStart[side] = elbow;
            result.ElbowMoved = MathF.Max(result.ElbowMoved, Vector3.Distance(elbow, elbowStart[side]));
            var foot = ragdoll.GetBodyWorldPosition(side == 0 ? "leg_d_l" : "leg_d_r") ?? default;
            if (frames == 120) footAt2[side] = foot;
            if (frames > 120) result.FootSlide = MathF.Max(result.FootSlide, new Vector2(foot.X - footAt2[side].X, foot.Z - footAt2[side].Z).Length());
        }
        frames++;
    }
    if (frames < Frames) result.Problem = "physics did not run: " + string.Join(" | ", output.Problems.Take(3));
    result.Lag = result.PelvisAdvance - result.FootAdvance;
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

// Turns an arm's bones so that its segments point the given ways (x away from the body, y up, z forward).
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
    public float ArmInChestStart, ArmInChestMax = float.MinValue, ArmInChestEnd, ElbowMoved, FootSlide, Peak, RestTime;
    public float PelvisAdvance, FootAdvance, Lag;
    public bool Rests;
}

/// <summary>Biomechanics on or off (with the anatomical range of motion it implies); everything else as the synthetic host has it.</summary>
internal sealed class BioSettings : IHostSettingsSource
{
    private readonly bool on;
    public BioSettings(bool on) => this.on = on;
    public bool Refresh(HostSettings settings)
    {
        settings.Biomechanics = on;
        settings.RagdollAnatomicalRom = on;
        return false;
    }
}

/// <summary>What the linked host writes to: only warnings and errors are kept.</summary>
internal sealed class Output
{
    public readonly List<string> Problems = new();
    public void Line(string line)
    {
        if (line.StartsWith("RW", StringComparison.Ordinal) || line.StartsWith("RE", StringComparison.Ordinal)) Problems.Add(line);
    }
    public static string F(float v) => BitConverter.SingleToUInt32Bits(v).ToString("X8");
    public static string V(Vector3 v) => $"{F(v.X)},{F(v.Y)},{F(v.Z)}";
    public static string Q(Quaternion q) => $"{F(q.X)},{F(q.Y)},{F(q.Z)},{F(q.W)}";
}
