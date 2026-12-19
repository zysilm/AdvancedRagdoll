// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuSimulation = BepuPhysics.Simulation;

namespace AdvancedRagdoll;

// Death guidance: what the body does in the first seconds after physics takes it over (docs/ARCHITECTURE.md §8).
//
// Two mechanisms, both friction-like (they hold what is there; they never pull back to a pose):
//  - joint tension: the torque budget of a joint's velocity motor is raised and its softness set to 0, so the joint
//    keeps the angle it has until something exceeds the budget, and stays where it ends up. The budget is in units of
//    the gravity torque of everything the joint carries. With the softness the rig is built with (0.01) the motor is
//    a damper and the budget is never reached: the softness is what makes it friction (tests/JointTension).
//  - ground hold: lower legs and feet that rest on the ground at hand-off are held where they are by a one-body
//    position servo and a one-body orientation servo with capped force. Pushed further than a few centimetres, the
//    hold moves its target to where the body is now.
// Both follow a time envelope (ramp in, hold, decay) and are released early: a held joint that starts to slip lets go
// faster; a hit, a kick or a walker fades everything within 0.3 s; a grab ends everything at once.
//
// With the default profile (None) nothing here runs: no tension is set, no constraint is added, no log line is
// written, no body is woken.

/// <summary>The numbers of the death guidance. Statics so the offline what-if tool (Tests/RagdollReplay --what-if)
/// can sweep them without a rebuild; nothing else writes them. Tensions are in units of the gravity torque of the
/// chain the joint carries.</summary>
internal static class PoseHoldTuning
{
    /// <summary>Softness of a held joint's motor (BEPU MotorSettings: 0 = rigid up to the budget).</summary>
    public static float Softness = 0f;
    /// <summary>Seconds over which the tension and the ground hold come in (the first contacts push the animated pose
    /// out of the ground; a body that is already rigid turns as a whole).</summary>
    public static float RampIn = 0.25f;
    /// <summary>A held joint turning faster than this (rad/s) is slipping: its envelope runs faster.</summary>
    public static float SlipSpeed = 0.6f;
    /// <summary>Seconds a hit, a kick or a walker takes to fade everything out.</summary>
    public static float FadeOut = 0.3f;
    /// <summary>A joint that slips for this long (seconds) lets go.</summary>
    public static float SlipSeconds = 0.15f;
    /// <summary>The pelvis moving faster than this (m/s) after the ramp: the body is falling as one piece, the joints let go.</summary>
    public static float FallSpeed = 0.6f;

    // "Hold the legs": hip, knee, ankle. A residual of 0 = back to the built motor.
    public static float HoldLegsTension = 1.5f, HoldLegsHold = 2.5f, HoldLegsDecay = 1.5f, HoldLegsResidual = 1.5f;
    /// <summary>"Hold the legs" lets a leg down whose foot is in the air at hand-off, instead of holding it up.</summary>
    public static bool LetDownRaisedLegs = true;
    // "Hold the pose": legs and spine (and the arms, see HoldPoseArms); never head and neck.
    public static float HoldPoseTension = 1.5f, HoldPoseHold = 2.5f, HoldPoseDecay = 1.5f, HoldPoseResidual = 1.5f;
    // "Slow slump": the whole body starts at one tension and lets go in order, down to the built motor.
    // "Slow slump": the whole body is damped, not held, and the damping goes in order (arms and head, torso, legs).
    // A friction that is taken away sticks and slips; a damper gives way smoothly. The softness starts at
    // SlumpSoftness (the built motor's is 0.01; smaller = thicker) and returns to the built value over the group's time.
    public static float SlumpTension = 3f, SlumpSoftness = 0.002f, SlumpArmsHead = 0.4f, SlumpTorso = 1.0f, SlumpLegs = 1.8f;

    // Ground hold of the grounded lower legs and feet ("hold the legs"): force in units of the whole body's weight,
    // torque in units of that weight times 0.2 m.
    public static bool GroundHold = true;
    // A hold time of 0 or less = the hold stays (until a hit, a kick, a walker or a grab): a hold that is taken away
    // lets a held body that was not really resting drop, a second movement long after the death.
    public static float GroundForce = 0.5f, GroundTorque = 0.5f, GroundHoldSeconds = 0f, GroundDecay = 1.5f;
    // "Hold the pose": whether the arms and the spine are held too (the legs always are). On the recordings the spine
    // halves the bodies that roll off their side; the arms only add chatter (35 of 83 lying runs with energy spikes).
    public static bool HoldPoseArms = false, HoldPoseSpine = true;
    /// <summary>A body counts as resting on the ground when its lowest point is within this of the rig's third
    /// lowest body (one sunken body does not lift the line).</summary>
    public static float GroundedBand = 0.08f;
    /// <summary>A joint whose distal chain stands on the ground while the rest of the body does not carries the
    /// heavier side (a kneeling body's hips carry the torso) instead of its distal chain.</summary>
    // Off: on the recordings a crouching body whose legs carry the torso stays standing like a statue, feet held.
    public static bool SupportingSideHeavier = false;
}

/// <summary>How the body is posed and moving when physics starts.</summary>
internal enum RagdollStartClass
{
    /// <summary>Torso upright, hips high, hardly moving.</summary>
    Standing,
    /// <summary>Torso upright, hips low: kneeling, crouching, sitting.</summary>
    Kneeling,
    /// <summary>On the way down: the pelvis moves fast, or the torso is down but the hips are still up.</summary>
    Falling,
    /// <summary>On the ground.</summary>
    Lying,
}

/// <summary>The start state, measured from three bone positions, the ground height and the pelvis's velocity.</summary>
internal readonly record struct RagdollStartState(bool Upright, float HipsHeight, float Scale, float PelvisSpeed, RagdollStartClass Class)
{
    // The thresholds of the plugin's death-shot pose classes (its PoseClassifier.Raw and DeathShotSolver): a torso
    // within acos(0.6) of vertical is upright; hips above 0.60 m times the body scale are high; the scale is the
    // spine's length (hips to chest to head) against 0.46 m.
    public const float UprightCos = 0.6f, StandingHips = 0.60f, ReferenceSpine = 0.46f;
    public const float FallingSpeed = 0.5f, FallingHips = 0.45f;

    /// <summary>Pure: the same inputs give the same state.</summary>
    public static RagdollStartState Measure(Vector3 hips, Vector3 chest, Vector3 head, float groundY, Vector3 pelvisVelocity)
    {
        var scale = Math.Clamp((Vector3.Distance(chest, hips) + Vector3.Distance(head, chest)) / ReferenceSpine, 0.4f, 4f);
        var axis = chest - hips;
        var upright = axis.LengthSquared() > 1e-8f && Vector3.Normalize(axis).Y >= UprightCos;
        var height = hips.Y - groundY;
        var speed = pelvisVelocity.Length();
        var c = speed > FallingSpeed || (!upright && height > FallingHips * scale) ? RagdollStartClass.Falling
            : upright ? (height >= StandingHips * scale ? RagdollStartClass.Standing : RagdollStartClass.Kneeling)
            : RagdollStartClass.Lying;
        return new RagdollStartState(upright, height, scale, speed, c);
    }

    /// <summary>What Auto begins from this state.</summary>
    public RagdollTensionProfile AutoProfile(bool generatedRig)
    {
        if (generatedRig) return RagdollTensionProfile.HoldPose;
        return Class switch
        {
            RagdollStartClass.Standing => RagdollTensionProfile.KneeBuckle,
            RagdollStartClass.Falling => RagdollTensionProfile.SlowSlump,
            _ => RagdollTensionProfile.HoldLegs,
        };
    }
}

public unsafe partial class Ragdoll
{
    // The pose hold: joint tension and ground hold with their envelopes and releases (Ragdoll.PoseHold.cs).
    private readonly PoseHold poseHold;

    /// <summary>Physics has just started: begins the guidance the settings name (none by default).</summary>
    private void BeginConfiguredPoseHold()
    {
        var setting = settings.GuidedCollapse.TensionProfile;
        if (setting == RagdollTensionProfile.None) return;

        var state = MeasureStartState();
        var profile = setting == RagdollTensionProfile.Auto ? state.AutoProfile(activeRagdollIsGeneric) : setting;
        // The knee buckle is for a body that stands; anything else falls as it is.
        if (profile == RagdollTensionProfile.KneeBuckle)
        {
            var buckle = !activeRagdollIsGeneric && state.Class == RagdollStartClass.Standing;
            log.Info($"Ragdoll: guidance {setting} -> {(buckle ? "KneeBuckle" : "None")} (start {state.Class}, hips {state.HipsHeight:F2} m, " +
                     $"scale {state.Scale:F2}, pelvis {state.PelvisSpeed:F2} m/s)");
            if (buckle && !BeginCollapseEntryConditioning(BeginKneePowerLossForwardPattern))
                BeginKneePowerLossForwardPattern();
            return;
        }
        // A body that stands is not held up: it would stay standing like a statue.
        if (state.Class == RagdollStartClass.Standing && !activeRagdollIsGeneric && profile is RagdollTensionProfile.HoldLegs or RagdollTensionProfile.HoldPose)
        {
            log.Info($"Ragdoll: guidance {setting} -> None (start {state.Class}, hips {state.HipsHeight:F2} m, scale {state.Scale:F2}, pelvis {state.PelvisSpeed:F2} m/s)");
            return;
        }
        var (joints, grounded, lowered) = poseHold.Begin(profile);
        log.Info($"Ragdoll: guidance {setting} -> {profile} (start {state.Class}, hips {state.HipsHeight:F2} m, scale {state.Scale:F2}, " +
                 $"pelvis {state.PelvisSpeed:F2} m/s): {joints} joint(s) held, {grounded} body(ies) held to the ground" +
                 (lowered > 0 ? $", {lowered} leg joint(s) in the air let down" : ""));
    }

    /// <summary>The start state of the rig as built: hips, chest and head are the bones' own places (as the plugin's
    /// camera reads them), the ground is the one under the skeleton root.</summary>
    private RagdollStartState MeasureStartState()
    {
        var landmarks = skeletonProfile.Landmarks;
        var skel = activeRagdollIsGeneric ? null : skeletons.TryGetSkeleton(targetCharacterAddress);
        if (skel == null || simulation == null) return default(RagdollStartState) with { Class = RagdollStartClass.Lying, Scale = 1f };
        Vector3? Bone(string name)
        {
            var i = string.IsNullOrEmpty(name) ? -1 : ResolveBoneIndex(skel, name);
            if (i < 0 || i >= skel.BoneCount) return null;
            var t = skel.ModelPose[i].Translation;
            return ModelToWorld(new Vector3(t.X, t.Y, t.Z));
        }
        if (Bone(landmarks.Pelvis) is not { } hips || Bone(landmarks.Chest) is not { } chest || Bone(landmarks.Head) is not { } head)
            return default(RagdollStartState) with { Class = RagdollStartClass.Lying, Scale = 1f };
        var velocity = FindBodyHandle(landmarks.Pelvis) is { } pelvis ? simulation.Bodies.GetBodyReference(pelvis).Velocity.Linear : Vector3.Zero;
        return RagdollStartState.Measure(hips, chest, head, realGroundY, velocity);
    }

    /// <summary>Once a render frame, before the step.</summary>
    private void UpdatePoseHold(float dt)
    {
        if (!poseHold.Active) return;
        // A walker on the body ends the hold as a hit does.
        if (corpseTraversal.StompedThisFrame) poseHold.FadeOut();
        // An island BEPU put to sleep while it was held must feel its joints letting go.
        if (poseHold.Update(dt)) ctx.WakeBodies();
    }

    /// <summary>A grab or a standing support takes the body over: nothing is held any more, at once.</summary>
    private void StopPoseHold() => poseHold.Stop();

    /// <summary>The body was hit, kicked or shaken: whatever is held lets go within 0.3 s.</summary>
    private void FadePoseHold() => poseHold.FadeOut();

    /// <summary>
    /// The pose hold, a component (docs/ARCHITECTURE.md §8): joint tension and ground hold with their envelopes and
    /// releases. It owns its state, is handed the joint model (whose motors it scales), adds and removes only its own
    /// ground-hold constraints, and makes no recorded call.
    /// </summary>
    private sealed class PoseHold
    {
        private enum Group { Other, Legs, Torso, Arms, HeadNeck, Loose }

        /// <summary>One group's envelope, in chain gravity torques: the tension, how long it is kept after the ramp,
        /// how long it takes to go down, and what stays (0 = the built motor).</summary>
        private readonly record struct Envelope(float Tension, float Ramp, float Hold, float Decay, float Residual, bool SlipReleases = true, bool Viscous = false);

        private sealed class Joint
        {
            public string Bone = "";
            public BodyHandle Child, Parent;
            public Envelope Envelope;
            public float Built;        // the built motor's budget
            public float Chain;        // gravity torque of the chain the joint carries
            public float Clock;        // the joint's own envelope time (a slipping joint's runs faster)
            public bool Done;
            public float SlipTime;     // how long the joint has been turning although held
            public bool Released;      // it slipped, or the body fell: it goes back to the built motor
            public float ReleaseClock;
        }

        private sealed class GroundBody
        {
            public BodyHandle Body;
            public ConstraintHandle Linear, Angular;
            public float Force, Torque;
        }

        private readonly SimulationContext ctx;
        private readonly JointModel joints;
        private readonly List<Joint> held = new();
        private const float BuiltSoftness = 0.01f; // the softness every joint motor is built with (JointModel)
        private readonly List<GroundBody> grounded = new();
        private float groundClock, groundStrength;
        private bool groundSettled;    // the ground hold has its final strength and stays
        private float fade = -1f;      // seconds left of a fade-out; negative = none
        private BodyHandle? pelvis;

        internal PoseHold(SimulationContext ctx, JointModel joints)
        {
            this.ctx = ctx;
            this.joints = joints;
        }

        /// <summary>Something is still held with a value that will change, or the ground hold is on.</summary>
        internal bool Active { get; private set; }

        /// <summary>The rig must not rest: a tension or the ground hold is still changing.</summary>
        internal bool Changing => Active;

        /// <summary>Starts a profile on the rig as built; how many joints it holds and how many bodies it holds to
        /// the ground.</summary>
        internal (int Joints, int Grounded, int Lowered) Begin(RagdollTensionProfile profile)
        {
            Stop();
            var simulation = ctx.Simulation;
            if (simulation == null) return (0, 0, 0);

            // The bodies, their weights and which of them rest on the ground.
            var bodies = ctx.Bodies;
            var index = new Dictionary<int, int>(bodies.Count);
            var position = new Vector3[bodies.Count];
            var bottom = new float[bodies.Count];
            var lowest = float.MaxValue;
            var totalMass = 0f;
            for (var i = 0; i < bodies.Count; i++)
            {
                var body = simulation.Bodies.GetBodyReference(bodies[i].BodyHandle);
                index[bodies[i].BodyHandle.Value] = i;
                position[i] = body.Pose.Position;
                bottom[i] = BodyBottom(bodies[i], body);
                if (IsSkeletonBody(bodies[i].Name))
                {
                    lowest = MathF.Min(lowest, bottom[i]);
                    totalMass += bodies[i].Mass;
                }
            }
            var reference = lowest;
            {
                var sorted = new List<float>();
                for (var i = 0; i < bodies.Count; i++)
                    if (IsSkeletonBody(bodies[i].Name)) sorted.Add(bottom[i]);
                sorted.Sort();
                if (sorted.Count >= 3) reference = sorted[2];
            }
            bool Grounded(int i) => bottom[i] <= reference + PoseHoldTuning.GroundedBand;

            // The joint tree: each motor's child body hangs on its parent body.
            var parentOf = new int[bodies.Count];
            Array.Fill(parentOf, -1);
            foreach (var bone in joints.MotorBones)
                if (joints.TryGetMotorJoint(bone, out var child, out var parent, out _) &&
                    index.TryGetValue(child.Value, out var c) && index.TryGetValue(parent.Value, out var p))
                    parentOf[c] = p;
            int Root(int body)
            {
                for (var guard = 0; parentOf[body] >= 0 && guard < 256; guard++) body = parentOf[body];
                return body;
            }
            bool Below(int body, int root)
            {
                for (var guard = 0; body >= 0 && guard < 256; guard++)
                {
                    if (body == root) return true;
                    body = parentOf[body];
                }
                return false;
            }

            // Whether a foot at the end of this body's chain rests on the ground (any part of a chain that has none).
            bool FootDown(int root)
            {
                bool foot = false, any = false;
                for (var i = 0; i < bodies.Count; i++)
                {
                    if (!Below(i, root) || !IsSkeletonBody(bodies[i].Name)) continue;
                    var isFoot = InferAnatomicalRole(ctx.Profile, bodies[i].Name, null, false) is SkeletonBoneRole.Ankle or SkeletonBoneRole.Foot;
                    if (isFoot && Grounded(i)) return true;
                    foot |= isFoot;
                    any |= Grounded(i);
                }
                return !foot && any;
            }

            var lowered = 0;
            var names = new List<string>(joints.MotorBones);
            names.Sort(string.CompareOrdinal); // the same order every run (the motor table is a dictionary)
            foreach (var bone in names)
            {
                var group = GroupOf(bone);
                if (group == Group.Loose || EnvelopeFor(profile, group) is not { } envelope) continue;
                if (!joints.TryGetMotorJoint(bone, out var child, out var parent, out var built) ||
                    !index.TryGetValue(child.Value, out var c) || !index.TryGetValue(parent.Value, out var p)) continue;

                // A leg is held only when its foot is down. The tension carries the leg's whole weight, so a leg that is
                // still in the air at hand-off would stay there for good: that one is let down, damped.
                if (group == Group.Legs && !ctx.IsGeneric && profile == RagdollTensionProfile.HoldLegs && PoseHoldTuning.LetDownRaisedLegs && !FootDown(c) &&
                    EnvelopeFor(RagdollTensionProfile.SlowSlump, group) is { } letDown)
                {
                    envelope = letDown;
                    lowered++;
                }

                // The joint sits at the child's end towards its parent.
                var towards = position[p] - position[c];
                var reach = MathF.Min(MathF.Max(0.04f, bodies[c].CapsuleHalfLength), towards.Length() * 0.5f);
                var anchor = towards.LengthSquared() > 1e-8f ? position[c] + Vector3.Normalize(towards) * reach : position[c];
                // Gravity torque of each side about the joint, and how much of each side rests on the ground.
                float distal = 0f, proximal = 0f, distalMass = 0f, proximalMass = 0f, distalGrounded = 0f, proximalGrounded = 0f;
                for (var i = 0; i < bodies.Count; i++)
                {
                    if (Root(i) != Root(p)) continue; // not jointed to this skeleton
                    var torque = bodies[i].Mass * RagdollTuning.Gravity * Vector3.Distance(position[i], anchor);
                    if (Below(i, c))
                    {
                        distal += torque; distalMass += bodies[i].Mass;
                        if (Grounded(i)) distalGrounded += bodies[i].Mass;
                    }
                    else
                    {
                        proximal += torque; proximalMass += bodies[i].Mass;
                        if (Grounded(i)) proximalGrounded += bodies[i].Mass;
                    }
                }
                // The joint carries its distal chain; when that chain stands on the ground and the rest does not,
                // it carries whichever side is heavier (a kneeling body's hips carry the torso).
                var supporting = PoseHoldTuning.SupportingSideHeavier && distalGrounded > 0f && proximalMass > 0f && proximalGrounded < 0.3f * proximalMass;
                var chain = supporting ? MathF.Max(distal, proximal) : distal;
                held.Add(new Joint { Bone = bone, Child = child, Parent = parent, Envelope = envelope, Built = built, Chain = MathF.Max(chain, 1e-3f) });
            }

            if (profile == RagdollTensionProfile.HoldLegs && PoseHoldTuning.GroundHold && !ctx.IsGeneric && totalMass > 0f)
            {
                var weight = totalMass * RagdollTuning.Gravity;
                for (var i = 0; i < bodies.Count; i++)
                {
                    if (!Grounded(i) || !IsLowerLeg(bodies[i].Name)) continue;
                    var body = simulation.Bodies.GetBodyReference(bodies[i].BodyHandle);
                    var g = new GroundBody
                    {
                        Body = bodies[i].BodyHandle,
                        Force = weight * PoseHoldTuning.GroundForce,
                        Torque = weight * 0.2f * PoseHoldTuning.GroundTorque,
                    };
                    g.Linear = simulation.Solver.Add(g.Body, LinearHold(g, 0f));
                    g.Angular = simulation.Solver.Add(g.Body, AngularHold(g, 0f));
                    grounded.Add(g);
                }
            }

            pelvis = ctx.IsGeneric ? null : ctx.FindBodyHandle(ctx.Profile.Landmarks.Pelvis);
            groundClock = 0f;
            groundStrength = 0f;
            groundSettled = false;
            fade = -1f;
            Active = held.Count > 0 || grounded.Count > 0;
            Apply(0f);
            return (held.Count - lowered, grounded.Count, lowered);
        }

        /// <summary>Advances the envelopes; true while something changed (the bodies must be awake to feel it).</summary>
        internal bool Update(float dt)
        {
            if (!Active) return false;
            var simulation = ctx.Simulation;
            if (simulation == null) { Reset(); return false; }
            if (fade >= 0f)
            {
                fade -= dt;
                if (fade <= 0f) { Stop(); return true; }
            }
            var changed = Apply(dt);
            var done = grounded.Count == 0 || groundSettled;
            foreach (var j in held)
                if (!j.Done) { done = false; break; }
            // At their final values nothing keeps the rig awake; a residual tension stays on the joints (a release
            // after a landing returns to it) until the rig is torn down or taken over.
            if (done) Active = false;
            return changed;
        }

        /// <summary>Nothing is held any more, at once: every joint back to the motor it was built with, the ground
        /// hold removed.</summary>
        internal void Stop()
        {
            joints.ClearMotorTension();
            RemoveGroundHold();
            held.Clear();
            Active = false;
            fade = -1f;
        }

        /// <summary>The rig is gone (the joint model forgot its tensions with its motors, the simulation its constraints).</summary>
        internal void Reset()
        {
            held.Clear();
            grounded.Clear();
            Active = false;
            fade = -1f;
        }

        /// <summary>A hit, a kick or a walker: everything fades out within <see cref="PoseHoldTuning.FadeOut"/>. Also
        /// ends a residual tension.</summary>
        internal void FadeOut()
        {
            if (held.Count == 0 && grounded.Count == 0) return;
            if (fade < 0f) fade = PoseHoldTuning.FadeOut;
            Active = true;
        }

        private void RemoveGroundHold()
        {
            var simulation = ctx.Simulation;
            if (simulation != null)
                foreach (var g in grounded)
                {
                    try { simulation.Solver.Remove(g.Linear); } catch { }
                    try { simulation.Solver.Remove(g.Angular); } catch { }
                }
            grounded.Clear();
        }

        // The ground hold is friction too: velocity motors with target 0 and a capped force. Below the cap the body
        // stays where it is, above it the body moves and stays where it ends up; nothing pulls it back.
        private static OneBodyLinearMotor LinearHold(GroundBody g, float strength) => new()
        {
            LocalOffset = Vector3.Zero,
            TargetVelocity = Vector3.Zero,
            Settings = new MotorSettings(MathF.Max(0f, g.Force * strength), PoseHoldTuning.Softness),
        };

        private static OneBodyAngularMotor AngularHold(GroundBody g, float strength) => new()
        {
            TargetVelocity = Vector3.Zero,
            Settings = new MotorSettings(MathF.Max(0f, g.Torque * strength), PoseHoldTuning.Softness),
        };

        private bool Apply(float dt)
        {
            var simulation = ctx.Simulation!;
            var changed = false;
            var fading = fade >= 0f ? Math.Clamp(fade / MathF.Max(1e-3f, PoseHoldTuning.FadeOut), 0f, 1f) : 1f;

            // The body falling as one piece (a pose that does not balance, held rigid, topples like a statue): the
            // joints let go and it folds where it is; the ground hold stays.
            var falling = false;
            if (dt > 0f && pelvis is { } pelvisHandle)
                falling = simulation.Bodies.GetBodyReference(pelvisHandle).Velocity.Linear.Length() > PoseHoldTuning.FallSpeed;

            foreach (var j in held)
            {
                if (j.Done && fade < 0f) continue;
                var e = j.Envelope;
                var end = e.Ramp + e.Hold + e.Decay;
                if (dt > 0f && !j.Done)
                {
                    j.Clock += dt;
                    // A joint that keeps turning although it is held is slipping: it lets go instead of sticking and
                    // slipping. The first moments are left alone (the contacts push the animated pose out of the ground).
                    // Nor is a joint a landing has released for its follow-through: it comes back to its tension.
                    if (joints.IsRelaxed(j.Bone)) j.SlipTime = 0f;
                    else if (e.SlipReleases && !j.Released && j.Clock > e.Ramp + 0.1f)
                    {
                        var child = simulation.Bodies.GetBodyReference(j.Child);
                        var parent = simulation.Bodies.GetBodyReference(j.Parent);
                        var slipping = (child.Velocity.Angular - parent.Velocity.Angular).Length() > PoseHoldTuning.SlipSpeed;
                        j.SlipTime = slipping ? j.SlipTime + dt : 0f;
                        if (j.SlipTime > PoseHoldTuning.SlipSeconds || falling) j.Released = true;
                    }
                    if (j.Released) j.ReleaseClock += dt;
                }
                var target = e.Tension * j.Chain;
                var residual = e.Residual > 0f ? MathF.Max(j.Built, e.Residual * j.Chain) : j.Built;
                float budget;
                if (j.Clock < e.Ramp) budget = j.Built + (target - j.Built) * (j.Clock / e.Ramp);
                else if (j.Clock <= e.Ramp + e.Hold) budget = target;
                else if (j.Clock < end && e.Decay > 1e-5f) budget = target + (residual - target) * ((j.Clock - e.Ramp - e.Hold) / e.Decay);
                else budget = residual;
                budget = MathF.Max(j.Built, budget);
                var finished = j.Clock >= end;
                if (j.Released)
                {
                    var left = Math.Clamp(1f - j.ReleaseClock / MathF.Max(1e-3f, PoseHoldTuning.FadeOut), 0f, 1f);
                    budget = j.Built + (budget - j.Built) * left;
                    finished = left <= 0f;
                }
                if (fade >= 0f) budget = j.Built + (budget - j.Built) * fading;
                var atBuilt = budget <= j.Built * 1.0001f;
                // Back at the built budget after the hold the motor is the built one again, softness included.
                if (finished && atBuilt) changed |= joints.SetMotorTensionChanged(j.Bone, 1f, -1f);
                else if (e.Viscous)
                {
                    // Damped, not held: the budget and the softness go back to the built ones together.
                    var t = e.Decay > 1e-5f ? Math.Clamp(j.Clock / e.Decay, 0f, 1f) : 1f;
                    var softness = PoseHoldTuning.SlumpSoftness + (BuiltSoftness - PoseHoldTuning.SlumpSoftness) * t;
                    changed |= joints.SetMotorTensionChanged(j.Bone, budget / j.Built, softness);
                }
                else changed |= joints.SetMotorTensionChanged(j.Bone, budget / j.Built, PoseHoldTuning.Softness);
                j.Done = finished;
            }

            if (grounded.Count > 0)
            {
                groundClock += dt;
                var ramp = PoseHoldTuning.RampIn;
                var hold = PoseHoldTuning.GroundHoldSeconds;
                var decay = PoseHoldTuning.GroundDecay;
                // Not during the ramp: the contacts are still pushing the animated pose out of the ground, and a hold
                // would fight them.
                var settling = groundClock < ramp;
                var strength = settling ? 0f
                    : groundClock < ramp + 0.15f ? (groundClock - ramp) / 0.15f
                    : hold <= 0f || groundClock <= ramp + hold ? 1f
                    : decay > 1e-5f ? MathF.Max(0f, 1f - (groundClock - ramp - hold) / decay)
                    : 0f;
                strength *= fading;
                groundSettled = hold <= 0f && groundClock >= ramp + 0.15f && fade < 0f;
                if (hold > 0f && groundClock >= ramp + hold + decay)
                {
                    RemoveGroundHold();
                    changed = true;
                }
                else
                {
                    if (strength != groundStrength)
                    {
                        foreach (var g in grounded)
                        {
                            try
                            {
                                simulation.Solver.ApplyDescription(g.Linear, LinearHold(g, strength));
                                simulation.Solver.ApplyDescription(g.Angular, AngularHold(g, strength));
                            }
                            catch { }
                        }
                        changed = true;
                    }
                }
            }
            return changed;
        }

        private static Envelope? EnvelopeFor(RagdollTensionProfile profile, Group group)
        {
            var ramp = PoseHoldTuning.RampIn;
            switch (profile)
            {
                case RagdollTensionProfile.HoldLegs:
                    return group == Group.Legs
                        ? new Envelope(PoseHoldTuning.HoldLegsTension, ramp, PoseHoldTuning.HoldLegsHold,
                            PoseHoldTuning.HoldLegsDecay, PoseHoldTuning.HoldLegsResidual)
                        : null;
                case RagdollTensionProfile.HoldPose:
                    return group == Group.HeadNeck || (group == Group.Arms && !PoseHoldTuning.HoldPoseArms) ||
                           (group is Group.Torso or Group.Other && !PoseHoldTuning.HoldPoseSpine)
                        ? null
                        : new Envelope(PoseHoldTuning.HoldPoseTension, ramp, PoseHoldTuning.HoldPoseHold,
                            PoseHoldTuning.HoldPoseDecay, PoseHoldTuning.HoldPoseResidual);
                case RagdollTensionProfile.SlowSlump:
                    var over = group switch
                    {
                        Group.Arms or Group.HeadNeck => PoseHoldTuning.SlumpArmsHead,
                        Group.Legs => PoseHoldTuning.SlumpLegs,
                        _ => PoseHoldTuning.SlumpTorso,
                    };
                    // No ramp: the body keeps the motion it is handed over with.
                    return new Envelope(PoseHoldTuning.SlumpTension, 0f, 0f, over, 0f, SlipReleases: false, Viscous: true);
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

        private bool IsSkeletonBody(string bone)
            => ctx.IsGeneric || InferAnatomicalRole(ctx.Profile, bone, null, false)
                is not (SkeletonBoneRole.Cloth or SkeletonBoneRole.SoftBody or SkeletonBoneRole.Weapon or SkeletonBoneRole.Generic);

        private bool IsLowerLeg(string bone)
            => InferAnatomicalRole(ctx.Profile, bone, null, false) is SkeletonBoneRole.Knee or SkeletonBoneRole.Ankle or SkeletonBoneRole.Foot;
    }
}
