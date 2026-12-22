// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// A standard humanoid skeleton of about 1.75 m, built on the public API only: the bone names of a common game-engine
// mannequin (pelvis, spine_01.., clavicle_l, upperarm_l, lowerarm_l, hand_l, thigh_l, calf_l, foot_l, ball_l, fingers,
// twist bones), or the same skeleton with side-first names (LeftUpperArm). Model space is Y up, metres, facing +Z, the
// character's left on +X. Every bone's reference rotation turns its +X along the bone, with a roll of its own, as an
// engine skeleton's bones are: nothing may assume identity rotations. Variants: T-pose or A-pose, three spine bones or
// five (with two neck bones), a lower leg of one segment or two.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;

namespace AdvancedRagdoll.Tests;

internal sealed record StandardVariant(bool APose = false, bool FiveSpine = false, bool KneeSegment = false, bool SideFirstNames = false)
{
    public override string ToString() =>
        $"{(APose ? "A-pose" : "T-pose")}, {(FiveSpine ? "5 spine + 2 neck" : "3 spine")}, " +
        $"{(KneeSegment ? "two-segment lower leg" : "one-segment lower leg")}{(SideFirstNames ? ", side-first names" : "")}";
}

internal sealed class StandardSkeleton
{
    public required string[] Names { get; init; }
    public required short[] Parents { get; init; }
    /// <summary>Parent-local reference pose.</summary>
    public required BoneTransform[] Reference { get; init; }
    /// <summary>The model-space reference pose.</summary>
    public required BoneTransform[] Model { get; init; }
    public required HumanoidBones Bones { get; init; }
    public required StandardVariant Variant { get; init; }

    public SkeletonPart Part => new() { BoneNames = Names, ParentIndices = Parents, ReferencePose = Reference };
    public int Index(string name) => Array.IndexOf(Names, name);

    /// <summary>A bone's name: the mannequin's ("upperarm_l"), or side-first ("LeftUpperArm").</summary>
    private static string N(StandardVariant v, string part, bool? left)
    {
        if (left == null) return v.SideFirstNames ? Pascal(part) : part;
        return v.SideFirstNames ? (left.Value ? "Left" : "Right") + Pascal(part) : part + (left.Value ? "_l" : "_r");
    }

    private static string Pascal(string s) => string.Concat(s.Split('_').Select(w => char.ToUpperInvariant(w[0]) + w.Substring(1)));

    public static StandardSkeleton Make(StandardVariant v)
    {
        var bones = new List<(string Name, string? Parent, Vector3 Position)>();
        void Add(string name, string? parent, Vector3 position) => bones.Add((name, parent, position));

        Add(N(v, "root", null), null, Vector3.Zero);
        var pelvis = N(v, "pelvis", null);
        Add(pelvis, N(v, "root", null), new(0f, 0.98f, 0f));
        var spineHeights = v.FiveSpine ? new[] { 1.03f, 1.10f, 1.18f, 1.26f, 1.34f } : new[] { 1.06f, 1.18f, 1.32f };
        var spine = new List<string>();
        var parent = pelvis;
        for (var i = 0; i < spineHeights.Length; i++)
        {
            var name = N(v, $"spine_0{i + 1}", null);
            Add(name, parent, new(0f, spineHeights[i], -0.01f - 0.005f * MathF.Sin(i)));
            spine.Add(name);
            parent = name;
        }
        var chest = parent;
        var neck = N(v, "neck_01", null);
        Add(neck, chest, new(0f, 1.48f, 0f));
        var headParent = neck;
        if (v.FiveSpine)
        {
            Add(N(v, "neck_02", null), neck, new(0f, 1.54f, 0.01f));
            headParent = N(v, "neck_02", null);
        }
        var head = N(v, "head", null);
        Add(head, headParent, new(0f, 1.60f, 0.02f));

        foreach (var left in new[] { true, false })
        {
            var x = left ? 1f : -1f;
            var clavicle = N(v, "clavicle", left);
            Add(clavicle, chest, new(0.03f * x, 1.45f, 0.01f));
            var shoulder = new Vector3(0.17f * x, 1.44f, -0.01f);
            Add(N(v, "upperarm", left), clavicle, shoulder);
            // T-pose: the arm out to the side; A-pose: 45 degrees down. Palms down in the T-pose, in at the A-pose.
            var down = v.APose ? MathF.PI / 4f : 0f;
            var along = new Vector3(MathF.Cos(down) * x, -MathF.Sin(down), 0f);
            var elbow = shoulder + along * 0.28f + new Vector3(0f, 0f, -0.01f);
            var wrist = elbow + along * 0.25f + new Vector3(0f, 0f, 0.01f);
            Add(N(v, "upperarm_twist_01", left), N(v, "upperarm", left), (shoulder + elbow) * 0.5f);
            Add(N(v, "lowerarm", left), N(v, "upperarm", left), elbow);
            Add(N(v, "hand", left), N(v, "lowerarm", left), wrist);
            var across = Vector3.UnitZ; // thumb side forward
            var fingers = new[] { ("thumb_01", 0.03f, 0.045f), ("index_01", 0.095f, 0.025f), ("middle_01", 0.10f, 0.005f),
                ("ring_01", 0.095f, -0.015f), ("pinky_01", 0.085f, -0.033f) };
            foreach (var (finger, reach, spread) in fingers)
                Add(N(v, finger, left), N(v, "hand", left), wrist + along * reach + across * spread);
        }
        foreach (var left in new[] { true, false })
        {
            var x = left ? 1f : -1f;
            var thigh = N(v, "thigh", left);
            Add(thigh, pelvis, new(0.095f * x, 0.94f, 0f));
            var calfParent = thigh;
            if (v.KneeSegment)
            {
                Add(N(v, "knee", left), thigh, new(0.10f * x, 0.54f, 0.012f));
                calfParent = N(v, "knee", left);
            }
            var calf = N(v, "calf", left);
            Add(calf, calfParent, new(0.10f * x, v.KneeSegment ? 0.49f : 0.53f, 0.01f));
            Add(N(v, "calf_twist_01", left), calf, new(0.102f * x, 0.32f, -0.005f));
            Add(N(v, "foot", left), calf, new(0.105f * x, 0.09f, -0.02f));
            Add(N(v, "ball", left), N(v, "foot", left), new(0.11f * x, 0.02f, 0.12f));
        }

        var names = bones.Select(b => b.Name).ToArray();
        var parents = bones.Select(b => b.Parent == null ? (short)-1 : (short)Array.IndexOf(names, b.Parent)).ToArray();
        // Model rotations: +X along the bone (to its first child, or on from its parent at a tip), rolled by a
        // per-bone angle.
        var model = new BoneTransform[names.Length];
        for (var i = 0; i < names.Length; i++)
        {
            var child = Array.FindIndex(parents, p => p == i);
            Vector3 direction = child >= 0 ? bones[child].Position - bones[i].Position
                : parents[i] >= 0 ? bones[i].Position - bones[parents[i]].Position : Vector3.UnitY;
            if (direction.LengthSquared() < 1e-8f) direction = Vector3.UnitY;
            var rotation = Quaternion.CreateFromAxisAngle(Vector3.Normalize(direction), 0.37f * i) * Arc(Vector3.UnitX, Vector3.Normalize(direction));
            model[i] = new BoneTransform(bones[i].Position, Quaternion.Normalize(rotation), Vector3.One);
        }
        var reference = new BoneTransform[names.Length];
        for (var i = 0; i < names.Length; i++)
        {
            var p = parents[i];
            if (p < 0) { reference[i] = model[i]; continue; }
            var inverse = Quaternion.Inverse(model[p].Rotation);
            reference[i] = new BoneTransform(Vector3.Transform(model[i].Position - model[p].Position, inverse),
                Quaternion.Normalize(inverse * model[i].Rotation), Vector3.One);
        }

        HumanoidLimbs Limbs(bool left) => new()
        {
            Clavicle = N(v, "clavicle", left), UpperArm = N(v, "upperarm", left), Forearm = N(v, "lowerarm", left), Hand = N(v, "hand", left),
            Fingers = new[] { "thumb_01", "index_01", "middle_01", "ring_01", "pinky_01" }.Select(f => N(v, f, left)).ToArray(),
            Thigh = N(v, "thigh", left), KneeSegment = v.KneeSegment ? N(v, "knee", left) : null, Shin = N(v, "calf", left),
            Foot = N(v, "foot", left), Toes = N(v, "ball", left),
        };
        return new StandardSkeleton
        {
            Names = names,
            Parents = parents,
            Reference = reference,
            Model = model,
            Variant = v,
            Bones = new HumanoidBones
            {
                Pelvis = pelvis,
                Spine = spine,
                Neck = neck,
                Head = head,
                Left = Limbs(true),
                Right = Limbs(false),
            },
        };
    }

    /// <summary>The shortest rotation from one unit direction to another.</summary>
    private static Quaternion Arc(Vector3 from, Vector3 to)
    {
        var dot = Vector3.Dot(from, to);
        if (dot > 0.999999f) return Quaternion.Identity;
        if (dot < -0.999999f) return Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI);
        var axis = Vector3.Normalize(Vector3.Cross(from, to));
        return Quaternion.CreateFromAxisAngle(axis, MathF.Acos(dot));
    }
}
