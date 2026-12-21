// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// Scenarios of the death guidance (Ragdoll.PoseHold.cs): each profile on a kneeling and a side-lying synthetic pose,
// the knee buckle's standing gate, Auto, a grab and a landing while the body is held. See README.md.
using System;
using System.Numerics;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Tests;

internal static class GuidanceScenarios
{
    private static float? Flat(float x, float z) => 0f;

    private static Vector3 P(SyntheticSkeleton s, int i) => new(s.Pose[i].Translation.X, s.Pose[i].Translation.Y, s.Pose[i].Translation.Z);

    /// <summary>Kneeling, sitting back on the heels, torso upright: hips low, thighs forward, shins flat on the ground.</summary>
    internal static void Kneel(Rig rig)
    {
        var s = rig.Skeleton;
        for (var i = 1; i < 18; i++) s.SetBone(i, P(s, i) - new Vector3(0f, 0.60f, 0f));
        for (var side = 0; side < 2; side++)
        {
            var sx = side == 0 ? 1f : -1f;
            var b = side == 0 ? 18 : 23;
            s.SetBone(b, new Vector3(0.10f * sx, 0.31f, 0f));
            s.SetBone(b + 1, new Vector3(0.12f * sx, 0.07f, 0.33f));
            s.SetBone(b + 2, new Vector3(0.12f * sx, 0.06f, 0.28f));
            s.SetBone(b + 3, new Vector3(0.12f * sx, 0.06f, -0.12f));
            s.SetBone(b + 4, new Vector3(0.12f * sx, 0.03f, -0.24f));
        }
        var root = s.RootTransform;
        s.RootTransform = new RootTransform(root.Position + new Vector3(0f, 0.02f, 0f), root.Rotation, root.Scale);
        rig.Output.Line("pose kneeling");
    }

    /// <summary>Lying on its left side, <paramref name="height"/> above the ground, knees as in the stance.</summary>
    internal static void LieOnSide(Rig rig, float height = 0.27f)
    {
        var s = rig.Skeleton;
        var root = s.RootTransform;
        s.RootTransform = new RootTransform(root.Position + new Vector3(0f, height, 0f),
            Quaternion.Normalize(root.Rotation * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2f)), root.Scale);
        rig.Output.Line($"pose side-lying {Output.F(height)}");
    }

    private static void Run(Output output, RagdollTensionProfile profile, Stance stance, Action<Rig>? pose, int seed, int frames = 420,
        float x = 0f, float z = 0f, float yaw = 0f)
    {
        using var rig = new Rig(output, Flat, stance, x, z, yaw, seed);
        rig.Settings.Guidance = profile;
        pose?.Invoke(rig);
        rig.Activate(0.05f);
        for (var f = 0; f < frames; f++) rig.RenderFrame();
        output.Summary = rig.Finals();
    }

    public static void HoldLegsKneeling(Output o) => Run(o, RagdollTensionProfile.HoldLegs, Stance.WideBent, Kneel, 11, x: 0.2f, z: -0.1f, yaw: 20f);
    public static void HoldLegsSideLying(Output o) => Run(o, RagdollTensionProfile.HoldLegs, Stance.WideBent, r => LieOnSide(r), 12);
    public static void HoldPoseKneeling(Output o) => Run(o, RagdollTensionProfile.HoldPose, Stance.WideBent, Kneel, 13);
    public static void HoldPoseSideLying(Output o) => Run(o, RagdollTensionProfile.HoldPose, Stance.Staggered, r => LieOnSide(r), 14, x: -0.3f, yaw: -40f);
    public static void SlowSlumpKneeling(Output o) => Run(o, RagdollTensionProfile.SlowSlump, Stance.WideBent, Kneel, 15);
    public static void SlowSlumpSideLying(Output o) => Run(o, RagdollTensionProfile.SlowSlump, Stance.WideBent, r => LieOnSide(r), 16);
    /// <summary>The knee buckle begins on a standing body.</summary>
    public static void KneeBuckleStanding(Output o) => Run(o, RagdollTensionProfile.KneeBuckle, Stance.NarrowStraight, null, 17, 300);
    /// <summary>The knee buckle does nothing on a lying body.</summary>
    public static void KneeBuckleSideLying(Output o) => Run(o, RagdollTensionProfile.KneeBuckle, Stance.WideBent, r => LieOnSide(r), 18, 300);
    public static void AutoStanding(Output o) => Run(o, RagdollTensionProfile.Auto, Stance.Staggered, null, 19, 300);
    public static void AutoKneeling(Output o) => Run(o, RagdollTensionProfile.Auto, Stance.WideBent, Kneel, 20);
    public static void AutoSideLying(Output o) => Run(o, RagdollTensionProfile.Auto, Stance.WideBent, r => LieOnSide(r), 21);

    /// <summary>Grabbed while the legs are held: the hold ends at once; released, the body falls as it is.</summary>
    public static void HoldGrabbed(Output output)
    {
        using var rig = new Rig(output, Flat, Stance.WideBent, 0f, 0f, 0f, seed: 22);
        rig.Settings.Guidance = RagdollTensionProfile.HoldLegs;
        Kneel(rig);
        rig.Activate(0.05f);
        int? slot = null;
        for (var f = 0; f < 360; f++)
        {
            if (f == 60)
                rig.Call("CreateGrabConstraint spine_c", () =>
                {
                    slot = rig.Ragdoll.CreateGrabConstraint("spine_c", (rig.Ragdoll.GetBodyWorldPosition("spine_c") ?? Vector3.Zero) + new Vector3(0f, 0.2f, 0f));
                    return slot;
                });
            if (f == 150 && slot is { } s) rig.Call("RemoveGrabConstraint", () => rig.Ragdoll.RemoveGrabConstraint(s));
            rig.RenderFrame();
        }
        output.Summary = rig.Finals();
    }

    /// <summary>Held from the start, dropped from 0.9 m: the landing releases the follow-through joints, which come
    /// back to their tension, and the ground hold takes the places the bodies land in.</summary>
    public static void HoldLanding(Output output)
    {
        using var rig = new Rig(output, Flat, Stance.WideBent, 0f, 0f, 0f, seed: 23);
        rig.Settings.Guidance = RagdollTensionProfile.HoldPose;
        LieOnSide(rig, 0.9f);
        rig.Activate(0.05f);
        for (var f = 0; f < 420; f++) rig.RenderFrame();
        output.Summary = rig.Finals() + (rig.Logged("landing at") ? "; landed" : "; no landing");
    }

    /// <summary>Kicked while the legs are held: everything fades out within 0.3 s.</summary>
    public static void HoldKicked(Output output)
    {
        using var rig = new Rig(output, Flat, Stance.WideBent, 0f, 0f, 0f, seed: 24);
        rig.Settings.Guidance = RagdollTensionProfile.HoldLegs;
        LieOnSide(rig);
        rig.Activate(0.05f);
        for (var f = 0; f < 300; f++)
        {
            if (f == 70) rig.Call("ApplyImpulse pelvis", () => rig.Ragdoll.ApplyImpulse("pelvis", new Vector3(0.6f, 1.2f, 0f)));
            rig.RenderFrame();
        }
        output.Summary = rig.Finals();
    }
}
