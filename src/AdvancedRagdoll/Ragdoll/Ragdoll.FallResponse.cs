// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;
using BepuPhysics;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    private bool biomechanicsActive;
    private float responseAge, responseHeight;
    private BodyHandle responseHip, responseChest, leftSupport, rightSupport;
    private BodyHandle? leftPalm, rightPalm, responseHead;
    private Vector3 responseForward;

    private void ResetFallResponse()
    {
        biomechanicsActive = false;
        responseAge = float.PositiveInfinity;
    }

    private void BeginFallResponse()
    {
        biomechanicsActive = true;
        var l = skeletonProfile.Landmarks;
        if (ctx.FindBodyHandle(l.Pelvis) is not { } hip || ctx.FindBodyHandle(l.Chest) is not { } chest ||
            ctx.FindBodyHandle(l.Foot.Left) is not { } left || ctx.FindBodyHandle(l.Foot.Right) is not { } right)
            return;
        responseHip = hip;
        responseChest = chest;
        leftSupport = left;
        rightSupport = right;
        leftPalm = ctx.FindBodyHandle(l.Hand.Left);
        rightPalm = ctx.FindBodyHandle(l.Hand.Right);
        responseHead = ctx.FindBodyHandle(l.Head);
        responseForward = ctx.ResolveForwardDirection();
        var pelvis = simulation!.Bodies.GetBodyReference(hip);
        var torso = simulation.Bodies.GetBodyReference(chest);
        responseHeight = Vector3.Distance(torso.Pose.Position, pelvis.Pose.Position);
        // A late animation handoff must never revive a prone body.
        if (responseHeight > .08f && torso.Pose.Position.Y - pelvis.Pose.Position.Y > .55f * responseHeight &&
            pelvis.Pose.Position.Y - groundY > responseHeight && pelvis.Velocity.Linear.Y > -3f)
            // Count animation time against leg support. Restarting it after a
            // delayed handoff drives loaded knees straight a second time.
            responseAge = handoffSampleValid ? Math.Clamp(elapsed, 0f, .22f) : 0f;
        log.Info($"Biomechanics: actor=0x{targetCharacterAddress:X} balance={responseAge < .65f} age={responseAge:F2} height={responseHeight:F2}");
    }

    // Apply opposing impulses at body centres along the connecting line. This preserves
    // total linear and angular momentum. Only contacts with the world can support weight.
    private static void MusclePair(BodyReference a, BodyReference b, float impulse)
    {
        var delta = a.Pose.Position - b.Pose.Position;
        if (delta.LengthSquared() < 1e-6f || !float.IsFinite(delta.LengthSquared())) return;
        var j = Vector3.Normalize(delta) * impulse;
        a.ApplyLinearImpulse(j);
        b.ApplyLinearImpulse(-j);
    }

    private void StepFallResponse(float dt)
    {
        if (responseAge >= .65f) return;
        var hip = simulation!.Bodies.GetBodyReference(responseHip);
        var chest = simulation.Bodies.GetBodyReference(responseChest);
        if (!hip.Awake || grabSlots.Count > 0 || water.InWater || standing.Active ||
            chest.Pose.Position.Y - groundY < .55f * responseHeight)
        {
            responseAge = float.PositiveInfinity;
            return;
        }
        responseAge += dt;
        var left = simulation.Bodies.GetBodyReference(leftSupport);
        var right = simulation.Bodies.GetBodyReference(rightSupport);
        var stance = right.Pose.Position - left.Pose.Position;
        stance.Y = 0;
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
        var projected = (centre + velocity * .12f) / mass;
        var load = Math.Clamp(Vector3.Dot(projected - left.Pose.Position, stance) /
            MathF.Max(.001f, stance.LengthSquared()), 0f, 1f);
        var drift = projected - Vector3.Lerp(left.Pose.Position, right.Pose.Position, load);
        drift.Y = 0;
        if (!float.IsFinite(drift.LengthSquared())) return;
        var stepWeight = mass * RagdollTuning.Gravity * dt;
        var legTone = MathF.Max(0, 1f - responseAge / .22f);
        var support = stepWeight * legTone * .55f;
        var footCeiling = groundY + .38f * responseHeight;
        if (left.Pose.Position.Y < footCeiling) MusclePair(hip, left, support * (1 - load));
        if (right.Pose.Position.Y < footCeiling) MusclePair(hip, right, support * load);

        // Fading trunk and neck stabilization. No world-space pose target survives the fall.
        var tone = MathF.Max(0, 1f - responseAge / .48f);
        var torque = Vector3.Cross(chest.Pose.Position - hip.Pose.Position, Vector3.UnitY)
            * (stepWeight * .18f * tone);
        chest.ApplyAngularImpulse(torque);
        hip.ApplyAngularImpulse(-torque);
        if (responseHead is { } h)
        {
            var head = simulation.Bodies.GetBodyReference(h);
            var neck = Vector3.Cross(head.Pose.Position - chest.Pose.Position, Vector3.UnitY)
                * (stepWeight * .035f * tone);
            head.ApplyAngularImpulse(neck);
            chest.ApplyAngularImpulse(-neck);
        }
        // Reach only into an actual forward or sideways loss of balance. Stop driving
        // the arm as the hand meets the floor so that the elbow can yield.
        if (drift.Length() < .24f * responseHeight || Vector3.Dot(drift, responseForward) < -.05f) return;
        var direction = Vector3.Normalize(drift);
        var fade = MathF.Min(1, responseAge / .12f) * (1 - responseAge / .65f);
        Brace(leftPalm);
        Brace(rightPalm);

        void Brace(BodyHandle? handle)
        {
            if (handle is not { } hand) return;
            var palm = simulation.Bodies.GetBodyReference(hand);
            var arm = palm.Pose.Position - chest.Pose.Position;
            if (palm.Pose.Position.Y < groundY + .12f || arm.LengthSquared() < .01f ||
                Vector3.Dot(arm, direction) < -.45f * responseHeight) return;
            var target = Vector3.Normalize(direction - .65f * Vector3.UnitY);
            var turn = Vector3.Cross(Vector3.Normalize(arm), target);
            var impulse = Vector3.Cross(turn, arm) * (stepWeight * .045f * fade);
            palm.ApplyLinearImpulse(impulse);
            chest.ApplyLinearImpulse(-impulse);
            chest.ApplyAngularImpulse(-Vector3.Cross(arm, impulse));
        }
    }
}
