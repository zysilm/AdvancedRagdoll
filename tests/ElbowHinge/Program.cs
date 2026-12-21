// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The elbow of a rig whose hinge frames come from the reference pose (SkeletonProfile.HingeFrameTargets).
// The synthetic humanoid of the contact golden test gets a reference pose (its standing pose, arms hanging, elbows
// bent 12 degrees forward) and elbow hinge frame targets, is handed over with the elbows posed at a chosen bend, and
// hangs from a grab on the chest, so gravity pulls both arms straight.
//   1. Handed over bent 90 degrees: both elbows must straighten to under 10 degrees. (With the fold direction riding
//      the forearm instead of the upper arm, the hyperextension wall sat about 17 degrees below the hand-off bend,
//      whatever it was, and the elbow stopped there.)
//   2. Handed over bent 30 degrees the wrong way (against the reference pose's fold direction): a bend that large is
//      the plane the elbow hinges in, so it is plain flexion, the first frame does not move it and the arm hangs
//      straight afterwards. Handed over bent 8 degrees the wrong way: that small a bend still leans on the reference
//      axis, by which it is past the hyperextension wall; the wall opens to hold it (the first frame does not move it;
//      5 degrees with the wall left at its anatomical place).
//   3. Handed over bent 50 degrees with the forearm bone rolled 75 degrees about its own length (a pronated forearm,
//      as animations pose it): the elbow must still straighten to under 10 degrees, and the first frame must not move
//      it. The hinge axis is the normal of the plane the arm is bent in, not an axis read from the forearm bone's
//      frame: that one rolls with the bone, ends up 42 degrees from the upper arm instead of 90, and the forearm can
//      then only circle the upper arm (it ended at 47 degrees).
//   4. Handed over in the reference pose and swung: the hand that holds the chest moves it half a metre forward and
//      back, once every two seconds. A dead elbow has no torque of its own, so the forearm must lag and lead the upper
//      arm: each elbow must flex past 20 degrees at some point of the swing. (With a servo pulling the elbow
//      straight, as the knee has, the arm swung as one rod and neither elbow passed 10 degrees.)
// Run: dotnet run -c Release
using System;
using System.Collections.Immutable;
using System.Numerics;
using System.Reflection;
using System.Text;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;

const nint Actor = 0x1001;
var profile = WithElbowHingeFrames(GoldenHumanoid.Profile);
var failures = 0;

failures += Run("bent 90", handOffBend: 90f, maxEndBend: 10f, maxFirstFrameMove: float.PositiveInfinity);
failures += Run("bent 30 the wrong way", handOffBend: -30f, maxEndBend: 10f, maxFirstFrameMove: 3f);

failures += Run("bent 8 the wrong way", handOffBend: -8f, maxEndBend: 10f, maxFirstFrameMove: 3f);
failures += Run("bent 50, forearm rolled 75", handOffBend: 50f, maxEndBend: 10f, maxFirstFrameMove: 3f, forearmRoll: 75f);
failures += RunSwing("held and swung", minPeakBend: 20f);

Console.WriteLine(failures == 0 ? "PASS" : $"FAILED ({failures})");
return failures == 0 ? 0 : 1;

int Run(string name, float handOffBend, float maxEndBend, float maxFirstFrameMove, float forearmRoll = 0f)
{
    var output = new Output();
    var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    skeleton.Reference = ParentRelative(skeleton);
    foreach (var side in new[] { "_l", "_r" })
        PoseElbow(skeleton, side, handOffBend, forearmRoll);
    // High above the ground: nothing but the grab holds the body.
    skeleton.RootTransform = new RootTransform(new Vector3(0f, 2f, 0f), Quaternion.Identity, Vector3.One);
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
        Build = new RagdollBuildInfo(false, true, "elbow-hinge"),
    }, NoCollapseProfiles.Instance, profile);
    ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);

    int? grab = null;
    var physicsFrames = 0;
    float startBend = float.NaN, endBend = float.NaN;
    for (var frame = 0; frame < 400 && physicsFrames < 300; frame++)
    {
        clock.Now += (long)MathF.Round(clock.Frequency / 60f);
        if (ragdoll.IsSimulationReady && grab == null && ragdoll.GetBodyWorldPosition("spine_c") is { } chest)
            grab = ragdoll.CreateGrabConstraint("spine_c", chest);
        ragdoll.OnRenderFrame();
        if (!ragdoll.IsSimulationReady || grab == null)
            continue;
        var bend = MathF.Max(Bend(ragdoll, "_l"), Bend(ragdoll, "_r"));
        if (physicsFrames == 0) startBend = bend;
        endBend = bend;
        physicsFrames++;
    }

    // How far the first frame of physics moved the elbow from the bend it was handed over in.
    var firstFrameMove = MathF.Abs(MathF.Abs(handOffBend) - startBend);
    var failed = !(physicsFrames == 300) || !(endBend < maxEndBend) || !(firstFrameMove < maxFirstFrameMove);
    Console.WriteLine($"{(failed ? "FAIL" : "ok  ")} {name}: {physicsFrames} physics frames; the more bent elbow ended at {endBend:F1} degrees " +
                      $"(must end under {maxEndBend:F0}); the first frame moved it {firstFrameMove:F1} degrees" +
                      $"{(float.IsFinite(maxFirstFrameMove) ? $" (must stay under {maxFirstFrameMove:F0})" : "")}");
    if (failed)
        foreach (var line in output.Problems) Console.WriteLine("  " + line);
    return failed ? 1 : 0;
}

int RunSwing(string name, float minPeakBend)
{
    var output = new Output();
    var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    skeleton.Reference = ParentRelative(skeleton);
    skeleton.RootTransform = new RootTransform(new Vector3(0f, 2f, 0f), Quaternion.Identity, Vector3.One);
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
        Build = new RagdollBuildInfo(false, true, "elbow-hinge"),
    }, NoCollapseProfiles.Instance, profile);
    ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);

    const int SettleFrames = 120, SwingFrames = 360;
    int? grab = null;
    var held = Vector3.Zero;
    var physicsFrames = 0;
    float peakLeft = 0f, peakRight = 0f;
    for (var frame = 0; frame < 600 && physicsFrames < SettleFrames + SwingFrames; frame++)
    {
        clock.Now += (long)MathF.Round(clock.Frequency / 60f);
        if (ragdoll.IsSimulationReady && grab == null && ragdoll.GetBodyWorldPosition("spine_c") is { } chest)
        {
            held = chest;
            grab = ragdoll.CreateGrabConstraint("spine_c", chest);
        }
        if (grab != null && physicsFrames > SettleFrames)
            ragdoll.UpdateGrabTarget(grab.Value,
                held + new Vector3(0f, 0f, 0.5f * MathF.Sin((physicsFrames - SettleFrames) / 60f * MathF.PI)));
        ragdoll.OnRenderFrame();
        if (!ragdoll.IsSimulationReady || grab == null)
            continue;
        if (physicsFrames > SettleFrames)
        {
            peakLeft = MathF.Max(peakLeft, Bend(ragdoll, "_l"));
            peakRight = MathF.Max(peakRight, Bend(ragdoll, "_r"));
        }
        physicsFrames++;
    }

    var failed = !(physicsFrames == SettleFrames + SwingFrames) || !(MathF.Min(peakLeft, peakRight) > minPeakBend);
    Console.WriteLine($"{(failed ? "FAIL" : "ok  ")} {name}: {physicsFrames} physics frames; while the chest swung the elbows flexed to " +
                      $"{peakLeft:F1} (left) and {peakRight:F1} (right) degrees at most (each must pass {minPeakBend:F0})");
    if (failed)
        foreach (var line in output.Problems) Console.WriteLine("  " + line);
    return failed ? 1 : 0;
}

// The angle between the upper arm's and the forearm's bodies (their capsule axes), degrees.
static float Bend(Ragdoll ragdoll, string side)
{
    if (!ragdoll.TryGetBoneCapsule("arm_a" + side, out var upper) || !ragdoll.TryGetBoneCapsule("arm_b" + side, out var fore))
        return float.NaN;
    var a = Vector3.Transform(Vector3.UnitY, upper.Orientation);
    var b = Vector3.Transform(Vector3.UnitY, fore.Orientation);
    return MathF.Acos(Math.Clamp(Vector3.Dot(a, b), -1f, 1f)) * 180f / MathF.PI;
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

// Turns the forearm, the hand and its tip about the elbow's own axis (as the reference pose defines it) until the
// elbow is bent by the given angle; negative = the wrong way. The bones' rotations turn with them, as an animation's do.
static void PoseElbow(SyntheticSkeleton skeleton, string side, float bendDegrees, float rollDegrees = 0f)
{
    int upper = skeleton.Index("arm_a" + side), fore = skeleton.Index("arm_b" + side), hand = skeleton.Index("hand" + side),
        tip = skeleton.Index("hand_end" + side);
    var pivot = skeleton.ModelPosition(fore);
    var upperDir = Vector3.Normalize(pivot - skeleton.ModelPosition(upper));
    var foreDir = Vector3.Normalize(skeleton.ModelPosition(hand) - pivot);
    var fold = Vector3.Normalize(foreDir - upperDir * Vector3.Dot(foreDir, upperDir));
    var axis = Vector3.Normalize(Vector3.Cross(upperDir, fold));
    var referenceBend = MathF.Acos(Math.Clamp(Vector3.Dot(upperDir, foreDir), -1f, 1f));
    var turn = Quaternion.CreateFromAxisAngle(axis, bendDegrees * MathF.PI / 180f - referenceBend);
    // The roll is about the turned forearm's own length: the bones keep their places and only their rotations roll.
    var roll = Quaternion.CreateFromAxisAngle(Vector3.Normalize(Vector3.Transform(foreDir, turn)), rollDegrees * MathF.PI / 180f);
    var rotation = Quaternion.Normalize(roll * turn);
    foreach (var bone in new[] { fore, hand, tip })
    {
        var position = pivot + Vector3.Transform(skeleton.ModelPosition(bone) - pivot, turn);
        skeleton.Pose[bone] = new BoneQs { Translation = new Vector4(position, 0f), Rotation = rotation, Scale = new Vector4(1f, 1f, 1f, 0f) };
    }
}

// The golden humanoid's profile with the elbows' hinge frames taken from the reference pose (the profile's properties
// are init-only; a copy is made property by property).
static SkeletonProfile WithElbowHingeFrames(SkeletonProfile source)
{
    var copy = (SkeletonProfile)System.Runtime.CompilerServices.RuntimeHelpers.GetUninitializedObject(typeof(SkeletonProfile));
    foreach (var property in typeof(SkeletonProfile).GetProperties(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic))
        if (property.CanWrite)
            property.SetValue(copy, property.GetValue(source));
    typeof(SkeletonProfile).GetProperty(nameof(SkeletonProfile.HingeFrameTargets), BindingFlags.Instance | BindingFlags.NonPublic)!.SetValue(copy, ImmutableArray.Create(
        new HingeFrameTarget("arm_b_l", "arm_a_l", "hand_l"),
        new HingeFrameTarget("arm_b_r", "arm_a_r", "hand_r")));
    return copy;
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
