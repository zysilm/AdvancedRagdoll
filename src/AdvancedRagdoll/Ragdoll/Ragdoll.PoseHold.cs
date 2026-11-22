// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;

namespace AdvancedRagdoll;

// ============================================================================================================
// PROTOTYPE (death guidance, phase P0). Everything in this file is a prototype to measure whether "joint tension"
// (a higher torque budget on the joint velocity motors, with a time envelope) holds a pose the way friction does.
// It is to be reworked into the PoseHold component in P1 (groups, envelopes, release conditions, start-state
// measure, Auto). Not in the prototype: the release on a hit / kick / corpse traversal (decay to 0 within 0.3 s),
// the start-state measure and Auto, the standing gate of the knee buckle. With the default profile (None) nothing
// here runs: no tension is set, no log line is written, no body is woken.
// ============================================================================================================

/// <summary>PROTOTYPE. The numbers of the tension profiles; statics so the offline what-if tool can sweep them
/// without a rebuild. Tensions are in units of the limb's own gravity torque (the rig is built with 0.35, head and
/// neck 0.9).</summary>
internal static class PoseHoldPrototype
{
    /// <summary>Softness of a held joint's motor (BEPU MotorSettings: 0 = rigid up to the torque budget; the rig is
    /// built with 0.01). Negative = keep the built softness.</summary>
    public static float Softness = 0f;
    /// <summary>Multiplies every tension above the built one (1 = the design's numbers).</summary>
    public static float TensionScale = 1f;
    /// <summary>Multiplies every hold and decay time.</summary>
    public static float TimeScale = 1f;

    // "Hold the legs": hip, knee, ankle.
    public static float HoldLegsTension = 6f, HoldLegsHold = 2f, HoldLegsDecay = 1.5f, HoldLegsResidual = 1.5f;
    // "Hold the pose": every joint but head and neck.
    public static float HoldPoseTension = 3f, HoldPoseHold = 1.5f, HoldPoseDecay = 2f, HoldPoseResidual = 1f;
    // "Slow slump": the whole body starts at one tension and lets go in order, down to the built tension.
    public static float SlumpTension = 4f, SlumpArmsHead = 0.3f, SlumpTorso = 0.8f, SlumpLegs = 1.5f;
}

public unsafe partial class Ragdoll
{
    // PROTOTYPE: the pose hold (Ragdoll.PoseHold.cs).
    private readonly PoseHold poseHold;

    /// <summary>PROTOTYPE. Physics has just started: begins the tension profile the settings name (none by default).</summary>
    private void BeginConfiguredPoseHold()
    {
        var profile = settings.GuidedCollapse.TensionProfile;
        if (profile == RagdollTensionProfile.None) return;
        var held = poseHold.Begin(profile);
        log.Info($"Ragdoll: guidance {profile} (prototype) holds {held} joint(s)");
    }

    /// <summary>PROTOTYPE. Once a render frame, before the step.</summary>
    private void UpdatePoseHold(float dt)
    {
        if (!poseHold.Active) return;
        // An island BEPU put to sleep while it was held must feel its joints letting go.
        if (poseHold.Update(dt)) ctx.WakeBodies();
    }

    /// <summary>PROTOTYPE. A grab (or a standing support) takes the body over: nothing is held any more.</summary>
    private void StopPoseHold() => poseHold.Stop();

    /// <summary>PROTOTYPE. Joint tension with a time envelope per bone group. Handed the joint model, whose motors it
    /// scales.</summary>
    private sealed class PoseHold
    {
        private enum Group { Other, Legs, Torso, Arms, HeadNeck, Loose }

        /// <summary>One group's envelope: the tension at the start, how long it is kept, how long it takes to go
        /// down, and what stays.</summary>
        private readonly record struct Envelope(float Tension, float Hold, float Decay, float Residual);

        private readonly SimulationContext ctx;
        private readonly JointModel joints;
        private readonly List<(string Bone, Envelope Envelope, float Built)> held = new();
        private float time;

        internal PoseHold(SimulationContext ctx, JointModel joints)
        {
            this.ctx = ctx;
            this.joints = joints;
        }

        /// <summary>An envelope is still running (the tension of some joint will still change).</summary>
        internal bool Active { get; private set; }

        /// <summary>The tension of some joint changed in the last update, or will in the next: the rig must not rest.</summary>
        internal bool Changing { get; private set; }

        /// <summary>Starts a profile on the rig as built; the number of joints it holds.</summary>
        internal int Begin(RagdollTensionProfile profile)
        {
            Stop();
            foreach (var bone in joints.MotorBones)
            {
                var built = joints.BuildFrictionFraction(bone);
                var group = GroupOf(bone);
                if (group != Group.Loose && EnvelopeFor(profile, group, built) is { } envelope)
                    held.Add((bone, envelope, built));
            }
            // The same order every run (the motor table is a dictionary).
            held.Sort((a, b) => string.CompareOrdinal(a.Bone, b.Bone));
            time = 0f;
            Active = held.Count > 0;
            Changing = Active;
            Apply();
            return held.Count;
        }

        /// <summary>Advances the envelopes; true while a tension is changing (the bodies must be awake to feel it).</summary>
        internal bool Update(float dt)
        {
            if (!Active) return false;
            time += dt;
            var changed = Apply();
            var done = true;
            foreach (var (_, envelope, _) in held)
                if (time < (envelope.Hold + envelope.Decay) * PoseHoldPrototype.TimeScale) { done = false; break; }
            // At their final values the envelopes no longer keep the rig awake; a residual tension stays on the
            // joints (so a release after a landing returns to it) until the rig is torn down or taken over.
            if (done) Active = false;
            Changing = !done;
            return changed;
        }

        /// <summary>Nothing is held any more: every joint back to the motor it was built with, at once.</summary>
        internal void Stop()
        {
            joints.ClearMotorTension();
            held.Clear();
            Active = false;
            Changing = false;
        }

        /// <summary>The rig is gone (the joint model forgot its tensions with its motors).</summary>
        internal void Reset()
        {
            held.Clear();
            Active = false;
            Changing = false;
        }

        private bool Apply()
        {
            var changed = false;
            foreach (var (bone, envelope, built) in held)
            {
                var tension = TensionAt(envelope, time);
                // Back at the built tension the motor is the built one again, softness included.
                var softness = MathF.Abs(tension - built) < 1e-4f ? -1f : PoseHoldPrototype.Softness;
                var scale = tension / built;
                changed |= joints.SetMotorTensionChanged(bone, scale, softness);
            }
            return changed;
        }

        private static float TensionAt(Envelope e, float t)
        {
            var hold = e.Hold * PoseHoldPrototype.TimeScale;
            var decay = e.Decay * PoseHoldPrototype.TimeScale;
            if (t <= hold) return e.Tension;
            if (decay <= 1e-5f || t >= hold + decay) return e.Residual;
            return e.Tension + (e.Residual - e.Tension) * ((t - hold) / decay);
        }

        private static Envelope? EnvelopeFor(RagdollTensionProfile profile, Group group, float built)
        {
            // A tension is never below what the joint was built with.
            float Scaled(float tension) => MathF.Max(built, tension * PoseHoldPrototype.TensionScale);
            switch (profile)
            {
                case RagdollTensionProfile.HoldLegs:
                    return group == Group.Legs
                        ? new Envelope(Scaled(PoseHoldPrototype.HoldLegsTension), PoseHoldPrototype.HoldLegsHold,
                            PoseHoldPrototype.HoldLegsDecay, Scaled(PoseHoldPrototype.HoldLegsResidual))
                        : null;
                case RagdollTensionProfile.HoldPose:
                    return group == Group.HeadNeck
                        ? null
                        : new Envelope(Scaled(PoseHoldPrototype.HoldPoseTension), PoseHoldPrototype.HoldPoseHold,
                            PoseHoldPrototype.HoldPoseDecay, Scaled(PoseHoldPrototype.HoldPoseResidual));
                case RagdollTensionProfile.SlowSlump:
                    var over = group switch
                    {
                        Group.Arms or Group.HeadNeck => PoseHoldPrototype.SlumpArmsHead,
                        Group.Legs => PoseHoldPrototype.SlumpLegs,
                        _ => PoseHoldPrototype.SlumpTorso,
                    };
                    return new Envelope(Scaled(PoseHoldPrototype.SlumpTension), 0f, over, built);
                default:
                    return null;
            }
        }

        private Group GroupOf(string bone)
        {
            var profile = ctx.Profile;
            if (bone == profile.Landmarks.Neck || bone == profile.Landmarks.Head) return Group.HeadNeck;
            return InferAnatomicalRole(profile, bone, null, false) switch
            {
                SkeletonBoneRole.Hip or SkeletonBoneRole.Knee or SkeletonBoneRole.Ankle or SkeletonBoneRole.Foot => Group.Legs,
                SkeletonBoneRole.Pelvis or SkeletonBoneRole.Spine => Group.Torso,
                SkeletonBoneRole.Head => Group.HeadNeck,
                SkeletonBoneRole.Shoulder or SkeletonBoneRole.Elbow or SkeletonBoneRole.Hand => Group.Arms,
                // Garments, soft tissue and weapons hang as they did.
                SkeletonBoneRole.Cloth or SkeletonBoneRole.SoftBody or SkeletonBoneRole.Weapon => Group.Loose,
                _ => Group.Other,
            };
        }
    }
}
