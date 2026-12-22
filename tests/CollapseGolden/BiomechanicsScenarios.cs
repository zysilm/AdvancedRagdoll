// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// Scenarios with Biomechanics on (HostSettings.Biomechanics and the anatomical ranges of motion, as the plugin's choice
// "Biomechanics" sets them; no death guidance): a standing, a kneeling and a side-lying fall, both wrists lifted and let
// go one after the other, and an ankle dragged by an anchored grip. See README.md.
using System;
using System.Numerics;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Tests;

internal static class BiomechanicsScenarios
{
    private static float? Flat(float x, float z) => 0f;

    private static Rig NewRig(Output output, Stance stance, int seed, float x = 0f, float z = 0f, float yaw = 0f)
    {
        var rig = new Rig(output, Flat, stance, x, z, yaw, seed);
        rig.Settings.Biomechanics = true;
        rig.Skeleton.Reference = ReferencePose();
        output.Line("biomechanics on, reference pose: the narrow straight stance");
        return rig;
    }

    /// <summary>The narrow straight stance, parent-local, as the reference pose: the joint frames and the Biomechanics
    /// parts that need one (passive tissue, torso, shoulder) come from it.</summary>
    private static BoneQs[] ReferencePose()
    {
        var stand = GoldenHumanoid.Skeleton(Rig.Actor, Stance.NarrowStraight);
        var local = new BoneQs[stand.Pose.Length];
        for (var i = 0; i < local.Length; i++)
        {
            var p = stand.Pose[i].Translation;
            var parent = stand.Parents[i];
            var q = parent >= 0 ? stand.Pose[parent].Translation : Vector4.Zero;
            local[i] = new BoneQs { Translation = new Vector4(p.X - q.X, p.Y - q.Y, p.Z - q.Z, 0f), Rotation = Quaternion.Identity, Scale = new Vector4(1f, 1f, 1f, 0f) };
        }
        return local;
    }

    private static void Fall(Output output, Stance stance, Action<Rig>? pose, int seed, float x = 0f, float z = 0f, float yaw = 0f)
    {
        using var rig = NewRig(output, stance, seed, x, z, yaw);
        pose?.Invoke(rig);
        rig.Activate(0.05f);
        for (var f = 0; f < 360; f++) rig.RenderFrame();
        output.Summary = rig.Finals();
    }

    public static void Standing(Output o) => Fall(o, Stance.NarrowStraight, null, 31, x: 0.2f, z: 0.1f, yaw: 15f);
    public static void Kneeling(Output o) => Fall(o, Stance.WideBent, GuidanceScenarios.Kneel, 32);
    public static void SideLying(Output o) => Fall(o, Stance.Staggered, r => GuidanceScenarios.LieOnSide(r, 0.6f), 33, yaw: -30f);

    /// <summary>Both wrists caught while the body falls, lifted 0.8 m and pulled apart further than the arms reach; one
    /// grip retuned; the left let go first, the right a moment later: the grips share one force budget, the targets are
    /// pulled back onto what the chain reaches, and each hand opens over a moment.</summary>
    public static void WristsLiftRelease(Output output)
    {
        using var rig = NewRig(output, Stance.NarrowStraight, 34);
        rig.Activate(0.05f);
        int? left = null, right = null;
        Vector3 leftFrom = default, rightFrom = default;
        for (var f = 0; f < 420; f++)
        {
            if (f == 60)
            {
                leftFrom = rig.Ragdoll.GetBodyWorldPosition("hand_l") ?? Vector3.Zero;
                rightFrom = rig.Ragdoll.GetBodyWorldPosition("hand_r") ?? Vector3.Zero;
                rig.Call("CreateGrabConstraint hand_l", () => left = rig.Ragdoll.CreateGrabConstraint("hand_l", leftFrom));
                rig.Call("CreateGrabConstraint hand_r", () => right = rig.Ragdoll.CreateGrabConstraint("hand_r", rightFrom));
            }
            if (f > 60 && f <= 260)
            {
                var lift = new Vector3(0f, 0.8f * MathF.Min(1f, (f - 60) / 90f), 0f);
                // Then pulled apart, further than the arms reach.
                var spread = new Vector3(0.9f * Math.Clamp((f - 150) / 60f, 0f, 1f), 0f, 0f);
                if (left is { } l && f <= 240) rig.Ragdoll.UpdateGrabTarget(l, leftFrom + lift + spread);
                if (right is { } r) rig.Ragdoll.UpdateGrabTarget(r, rightFrom + lift - spread);
            }
            if (f == 120 && left is { } tuned) rig.Call("SetGrabTuning left", () => rig.Ragdoll.SetGrabTuning(tuned, 1500f, 12f, 90f));
            if (f == 240 && left is { } a) rig.Call("RemoveGrabConstraint left", () => rig.Ragdoll.RemoveGrabConstraint(a));
            if (f == 260 && right is { } b) rig.Call("RemoveGrabConstraint right", () => rig.Ragdoll.RemoveGrabConstraint(b));
            rig.RenderFrame();
        }
        output.Summary = rig.Finals();
    }

    /// <summary>Refused grabs (before physics, an unknown bone, a grip point that is not finite); then the left ankle of a
    /// body lying on its side, held at a point on its surface and dragged 2 m along the ground, and let go.</summary>
    public static void AnkleDragAnchored(Output output)
    {
        using var rig = NewRig(output, Stance.WideBent, 35);
        GuidanceScenarios.LieOnSide(rig);
        rig.Call("CreateGrabConstraint before physics", () => rig.Ragdoll.CreateGrabConstraint("leg_d_l", Vector3.Zero));
        rig.Activate(0.05f);
        int? ankle = null;
        Vector3 from = default;
        for (var f = 0; f < 420; f++)
        {
            if (f == 50)
            {
                rig.Call("CreateGrabConstraint unknown", () => rig.Ragdoll.CreateGrabConstraint("no_such_bone", Vector3.Zero));
                rig.Call("CreateGrabConstraintAt not finite", () =>
                    rig.Ragdoll.CreateGrabConstraintAt("leg_d_l", new Vector3(float.NaN, 0f, 0f), Vector3.Zero));
            }
            if (f == 60)
            {
                from = (rig.Ragdoll.GetBodyWorldPosition("leg_d_l") ?? Vector3.Zero) + new Vector3(0f, 0.03f, 0f);
                rig.Call("CreateGrabConstraintAt leg_d_l", () => ankle = rig.Ragdoll.CreateGrabConstraintAt("leg_d_l", from, from, 0, 1000f, 4f, 30f));
            }
            if (f > 60 && f <= 300 && ankle is { } s)
                rig.Ragdoll.UpdateGrabTarget(s, from + new Vector3(2f * MathF.Min(1f, (f - 60) / 180f), 0.25f, 0f));
            if (f == 300 && ankle is { } h) rig.Call("RemoveGrabConstraint", () => rig.Ragdoll.RemoveGrabConstraint(h));
            rig.RenderFrame();
        }
        output.Summary = rig.Finals();
    }
}
