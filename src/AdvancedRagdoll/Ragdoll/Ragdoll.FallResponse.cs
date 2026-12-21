// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;

namespace AdvancedRagdoll;

// Biomechanics: residual muscle tone after death, and the protective reaction of a body that is still conscious.
//
// Tone (Rig/MuscleTone.cs) works in joint space only: each joint resists leaving the pose it had at the hand-off, with
// a torque that fades with the time since death (the death animation's time before the hand-off counts), so a late
// hand-off finds the muscles already slack. Nothing pushes against the world and nothing acts on the feet: which way
// the body falls comes from its centre of mass, its velocity and what supports it.
public unsafe partial class Ragdoll
{
    private readonly record struct ToneJoint(BodyHandle Parent, BodyHandle Child, Quaternion HandoffRelative,
        float TimeConstant, float GravityMoment);
    private readonly List<ToneJoint> toneJoints = new();
    // Seconds since death (the activation) at the current substep; infinite when the tone is over.
    private float sinceDeath = float.PositiveInfinity;

    /// <summary>The host says the character is still conscious when physics takes over (for example knocked down, not
    /// killed): Biomechanics then lets it brace with its arms. Off by default and for deaths; read when physics starts.
    /// </summary>
    internal bool Conscious { get; set; }

    // The protective reaction (conscious bodies only).
    private bool bracing;
    private float braceHeight;
    private BodyHandle braceChest, leftSupport, rightSupport;
    private BodyHandle? leftPalm, rightPalm;
    private Vector3 braceForward;

    private void ResetFallResponse()
    {
        toneJoints.Clear();
        sinceDeath = float.PositiveInfinity;
        bracing = false;
    }

    private void BeginFallResponse()
    {
        // Every host activates the ragdoll at the death, so the time it has been active is the time since death.
        sinceDeath = MathF.Max(0f, elapsed);
        var l = skeletonProfile.Landmarks;
        var leg = MuscleTone.LegTimeConstant;
        var trunk = MuscleTone.TrunkTimeConstant;
        var neck = MuscleTone.NeckTimeConstant;
        foreach (var left in new[] { true, false })
        {
            Add(l.Pelvis, l.Thigh.For(left), leg);
            // The knee spans the short stub below it: thigh to the long lower leg.
            Add(l.Thigh.For(left), ctx.FindBodyHandle(l.Calf.For(left)).HasValue ? l.Calf.For(left) : l.Shin.For(left), leg);
            Add(ctx.FindBodyHandle(l.Clavicle.For(left)).HasValue ? l.Clavicle.For(left) : l.Chest, l.UpperArm.For(left), trunk);
            Add(l.UpperArm.For(left), l.Forearm.For(left), trunk);
        }
        string? previous = null;
        foreach (var bone in new[] { l.Pelvis, l.LowerSpine, l.MidSpine, l.Chest })
        {
            if (!ctx.FindBodyHandle(bone).HasValue) continue;
            if (previous != null) Add(previous, bone, trunk);
            previous = bone;
        }
        if (ctx.FindBodyHandle(l.Neck).HasValue)
        {
            Add(l.Chest, l.Neck, neck);
            Add(l.Neck, l.Head, neck);
        }
        else Add(l.Chest, l.Head, neck);

        BeginBrace();
        log.Info($"Biomechanics: actor=0x{targetCharacterAddress:X} tone joints={toneJoints.Count} sinceDeath={sinceDeath:F2}s " +
            $"legs={MuscleTone.Activation(sinceDeath, leg):F2} trunk={MuscleTone.Activation(sinceDeath, trunk):F2} " +
            $"neck={MuscleTone.Activation(sinceDeath, neck):F2} brace={bracing}");

        void Add(string parent, string child, float timeConstant)
        {
            if (ctx.FindBodyHandle(parent) is not { } p || ctx.FindBodyHandle(child) is not { } c || p.Equals(c)) return;
            var a = simulation!.Bodies.GetBodyReference(p);
            var b = simulation.Bodies.GetBodyReference(c);
            var moment = GravityMoment(child, parent);
            if (!(moment > 0) || !float.IsFinite(moment)) return;
            toneJoints.Add(new(p, c, Quaternion.Normalize(Quaternion.Conjugate(a.Pose.Orientation) * b.Pose.Orientation),
                timeConstant, moment));
        }
    }

    // The largest gravity moment about the joint above a bone: the mass of the bone and every body hanging from it,
    // times g, times the distance from the joint to that mass's centre (any pose; mass and size scaled).
    private float GravityMoment(string bone, string parent)
    {
        var root = ragdollBones.FindIndex(x => x.Name == bone);
        if (root < 0) return 0f;
        var byBone = new Dictionary<int, int>(ragdollBones.Count);
        for (var i = 0; i < ragdollBones.Count; i++) byBone[ragdollBones[i].BoneIndex] = i;
        var mass = 0f;
        var centre = Vector3.Zero;
        for (var i = 0; i < ragdollBones.Count; i++)
        {
            var at = i;
            for (var guard = 0; guard < 64 && at >= 0 && at != root; guard++)
                at = byBone.TryGetValue(ragdollBones[at].ParentBoneIndex, out var up) ? up : -1;
            if (at != root || !(ragdollBones[i].Mass > 0)) continue;
            mass += ragdollBones[i].Mass;
            centre += ragdollBones[i].Mass * simulation!.Bodies.GetBodyReference(ragdollBones[i].BodyHandle).Pose.Position;
        }
        if (!(mass > 0)) return 0f;
        centre /= mass;
        // The joint: the bone's origin, as the skeleton write-back reconstructs it. A bone whose origin is its own
        // centre (the head) turns about the end of its parent: the parent's origin is the far bound of that.
        ctx.GetBonePoseFromBody(ragdollBones[root], out var joint, out _, out _, out _);
        var lever = Vector3.Distance(centre, joint);
        var above = ragdollBones.FindIndex(x => x.Name == parent);
        if (lever < .02f && above >= 0)
        {
            ctx.GetBonePoseFromBody(ragdollBones[above], out var pivot, out _, out _, out _);
            lever = Vector3.Distance(centre, pivot);
        }
        return mass * RagdollTuning.Gravity * lever;
    }

    private void StepFallResponse(float dt)
    {
        if (!(dt > 0)) return;
        if (bracing) StepBrace(dt);
        if (!float.IsFinite(sinceDeath)) return;
        sinceDeath += dt;
        // The standing hold owns the pose while it runs.
        if (standing.Active) return;
        var any = false;
        foreach (var joint in toneJoints)
        {
            var activation = MuscleTone.Activation(sinceDeath, joint.TimeConstant);
            if (activation < MuscleTone.Negligible) continue;
            any = true;
            var a = simulation!.Bodies.GetBodyReference(joint.Parent);
            var b = simulation.Bodies.GetBodyReference(joint.Child);
            if (!a.Awake || !b.Awake || a.Kinematic || b.Kinematic) continue;
            var target = a.Pose.Orientation * joint.HandoffRelative;
            var error = PassiveResistance.RotationVector(Quaternion.Normalize(b.Pose.Orientation * Quaternion.Conjugate(target)));
            var relative = b.Velocity.Angular - a.Velocity.Angular;
            var angle = error.Length();
            Vector3 axis;
            if (angle > 1e-5f) axis = error / angle;
            else
            {
                // At the pose: only the damping, against the relative turn.
                angle = 0;
                var spin = relative.Length();
                if (!(spin > 1e-5f)) continue;
                axis = relative / spin;
            }
            var inverse = InverseMoment(a, axis) + InverseMoment(b, axis);
            if (!(inverse > 0)) continue;
            var stiffness = MuscleTone.StiffnessPerGravityMoment * joint.GravityMoment;
            var impulse = MuscleTone.Impulse(angle, Vector3.Dot(relative, axis), activation * stiffness,
                activation * MuscleTone.CriticalDamping(stiffness, inverse),
                activation * MuscleTone.TorqueLimitPerGravityMoment * joint.GravityMoment, inverse, dt);
            if (!float.IsFinite(impulse) || impulse == 0) continue;
            b.ApplyAngularImpulse(-axis * impulse);
            a.ApplyAngularImpulse(axis * impulse);
        }
        if (!any) sinceDeath = float.PositiveInfinity;
    }

    // === Protective reaction: a conscious body reaches towards the side it is falling to =============================
    // Off for deaths (the host says whether the character is conscious, Conscious). The direction is the extrapolated centre of
    // mass x + v / omega0, omega0 = sqrt(g / l) (Hof et al. 2005), against the middle of the feet.
    // The thresholds and the reach strength are not from a measurement.

    private void BeginBrace()
    {
        bracing = false;
        if (!Conscious) return;
        var l = skeletonProfile.Landmarks;
        if (ctx.FindBodyHandle(l.Pelvis) is not { } hip || ctx.FindBodyHandle(l.Chest) is not { } chest ||
            ctx.FindBodyHandle(l.Foot.Left) is not { } left || ctx.FindBodyHandle(l.Foot.Right) is not { } right)
            return;
        var pelvis = simulation!.Bodies.GetBodyReference(hip);
        var torso = simulation.Bodies.GetBodyReference(chest);
        braceHeight = Vector3.Distance(torso.Pose.Position, pelvis.Pose.Position);
        // Only from an upright body.
        if (!(braceHeight > .08f) || torso.Pose.Position.Y - pelvis.Pose.Position.Y < .55f * braceHeight ||
            pelvis.Pose.Position.Y - groundY < braceHeight) return;
        braceChest = chest;
        leftSupport = left;
        rightSupport = right;
        leftPalm = ctx.FindBodyHandle(l.Hand.Left);
        rightPalm = ctx.FindBodyHandle(l.Hand.Right);
        braceForward = ctx.ResolveForwardDirection();
        braceAge = 0;
        bracing = true;
    }

    private float braceAge;

    private void StepBrace(float dt)
    {
        braceAge += dt;
        var chest = simulation!.Bodies.GetBodyReference(braceChest);
        if (braceAge >= .65f || !chest.Awake || grabSlots.Count > 0 || water.InWater || standing.Active ||
            chest.Pose.Position.Y - groundY < .55f * braceHeight)
        {
            bracing = false;
            return;
        }
        var centre = Vector3.Zero;
        var velocity = Vector3.Zero;
        var mass = 0f;
        foreach (var bone in ragdollBones)
        {
            if (bone.Mass <= 0f) continue;
            var body = simulation.Bodies.GetBodyReference(bone.BodyHandle);
            centre += bone.Mass * body.Pose.Position;
            velocity += bone.Mass * body.Velocity.Linear;
            mass += bone.Mass;
        }
        if (!(mass > 0)) return;
        centre /= mass;
        velocity /= mass;
        var omega0 = MathF.Sqrt(RagdollTuning.Gravity / MathF.Max(.1f, centre.Y - groundY));
        var left = simulation.Bodies.GetBodyReference(leftSupport);
        var right = simulation.Bodies.GetBodyReference(rightSupport);
        var drift = centre + velocity / omega0 - (left.Pose.Position + right.Pose.Position) * .5f;
        drift.Y = 0;
        if (!float.IsFinite(drift.LengthSquared())) return;
        if (drift.Length() < .24f * braceHeight || Vector3.Dot(drift, braceForward) < -.05f) return;
        var direction = Vector3.Normalize(drift);
        var stepWeight = mass * RagdollTuning.Gravity * dt;
        var fade = MathF.Min(1, braceAge / .12f) * (1 - braceAge / .65f);
        Reach(leftPalm);
        Reach(rightPalm);

        void Reach(BodyHandle? handle)
        {
            if (handle is not { } hand) return;
            var palm = simulation.Bodies.GetBodyReference(hand);
            var arm = palm.Pose.Position - chest.Pose.Position;
            // Stop driving the arm as the hand meets the floor so that the elbow can yield.
            if (palm.Pose.Position.Y < groundY + .12f || arm.LengthSquared() < .01f ||
                Vector3.Dot(arm, direction) < -.45f * braceHeight) return;
            var target = Vector3.Normalize(direction - .65f * Vector3.UnitY);
            var turn = Vector3.Cross(Vector3.Normalize(arm), target);
            var impulse = Vector3.Cross(turn, arm) * (stepWeight * .045f * fade);
            palm.ApplyLinearImpulse(impulse);
            chest.ApplyLinearImpulse(-impulse);
            chest.ApplyAngularImpulse(-Vector3.Cross(arm, impulse));
        }
    }
}
