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

namespace AdvancedRagdoll;

// The shape soft tissue has at rest, and its flattening under the body.
//
// Rest. The profile's soft tissue (SkeletonBoneClasses.SoftTissue) and what hangs from it rests in the skeleton's
// reference pose. The pose at the hand-off is no rest for it: the game's own bone physics has swung it by the fall, and a
// servo built on that pose kept it pressed aside for good. The target eases from the hand-off pose to the reference one,
// so nothing jumps. Other soft bodies (helper bones of any kind, fingers, tails, cloth) keep the pose they were handed
// over in: it may be authored.
//
// Flattening. The trunk's hull is fitted to the body with its soft tissue pressed flat (StructuralMeshFitter.PressOf), so
// a body face down comes to lie that much lower. What reaches past the hull into the ground is taken back by scaling the
// bones along the ground's normal: as much as the trunk has come down on the tissue, none while it is clear.
public unsafe partial class Ragdoll
{
    // How long the rest shape takes to change from the hand-off pose to the reference pose.
    private const float SoftRestEaseSeconds = 0.3f;
    // How far gravity may turn a soft body about its joint, at most (5 degrees). The servo is stiffened to hold it there.
    private const float SoftSagAngle = 0.0873f;
    // A soft body turns like a mass spread over at least this radius. Centimetre proxies far from their joint have almost
    // no inertia of their own: no spring can hold them still at the solver's rate.
    private const float SoftMinimumGyration = 0.02f;
    // The flattening follows the ground this closely.
    private const float SoftPressSeconds = 0.12f;
    // Less reach than this past the hull is not worth flattening.
    private const float SoftMinimumGive = 0.005f;

    /// <summary>Which way a soft body's mass hangs from its joint: forward, for soft tissue the skeleton gives no direction
    /// (no child bone apart from it). False for every other bone, or without a reference pose.</summary>
    private static bool TryGetSoftTissueForward(SkeletonProfile profile, in RagdollBoneDef def, JointModel joints,
        Quaternion boneWorldRotation, out Vector3 forward)
    {
        forward = default;
        if (!def.SoftBody || def.HasMeshFit || !profile.Classes.SoftTissue.Matches(def.Name) ||
            !joints.TryGetReferenceRotation(def.Name, out var reference))
            return false;
        forward = Vector3.Normalize(Vector3.Transform(NormalizeOrFallback(profile.Forward, Vector3.UnitZ),
            Quaternion.Normalize(boneWorldRotation * Quaternion.Inverse(reference))));
        return true;
    }

    private void StepSoftTissueRest(float dt) => softTissue.StepRest(dt);

    private sealed partial class SoftTissue
    {
        /// <summary>A soft body's joint: where it hangs and the shape it returns to.</summary>
        private sealed class Joint
        {
            public string Name = "";
            public BodyHandle Child, Parent;
            public Vector3 ChildAnchor, ParentAnchor;   // the socket, in each body's space
            public Quaternion Start, Rest;              // child orientation in the parent's space
            public float Elapsed;                       // of the ease from Start to Rest
            public float MaxDistance;
            public ConstraintHandle ServoHandle;
            public AngularServo Servo;
            public ConstraintHandle? ConeHandle;
            public SwingLimit Cone;

            public Quaternion Shape
            {
                get
                {
                    var t = Math.Clamp(Elapsed / SoftRestEaseSeconds, 0f, 1f);
                    return t >= 1f ? Rest : Quaternion.Normalize(Quaternion.Slerp(Start, Rest, t * t * (3f - 2f * t)));
                }
            }
        }

        private readonly List<Joint> softJoints = new();
        private readonly HashSet<string> restsOnReference = new(StringComparer.Ordinal);

        /// <summary>Raises a soft body's inertia to that of a mass spread over its lever.</summary>
        internal static void SpreadInertia(ref BodyInertia inertia, float lever)
        {
            if (!(inertia.InverseMass > 0f)) return;
            var radius = MathF.Max(lever, SoftMinimumGyration);
            var most = inertia.InverseMass / (radius * radius);
            ref var t = ref inertia.InverseInertiaTensor;
            t.XX = MathF.Min(t.XX, most);
            t.YY = MathF.Min(t.YY, most);
            t.ZZ = MathF.Min(t.ZZ, most);
        }

        /// <summary>The servo frequency that holds a body on this lever within <see cref="SoftSagAngle"/> of its rest
        /// shape, whichever way gravity pulls; never below the authored one.</summary>
        internal static float ServoFrequency(float authored, in BodyInertia inertia, Vector3 lever)
        {
            var length = lever.Length();
            if (length < 1e-4f || !(inertia.InverseMass > 0f)) return authored;
            // Gravity turns the body about an axis square to the lever; the body's own axis is Y.
            var y = lever.Y / length;
            ref readonly var t = ref inertia.InverseInertiaTensor;
            var across = MathF.Max(t.XX, t.ZZ);
            var inverse = across + MathF.Max(0f, t.YY - across) * (1f - y * y);
            var stiffness = RagdollTuning.Gravity * length / inertia.InverseMass * inverse / SoftSagAngle;
            return MathF.Max(authored, MathF.Sqrt(stiffness) / (2f * MathF.PI));
        }

        /// <summary>A soft body's joint is built: its servo, its cone (when it has one) and the shape it comes to rest in.
        /// The log budget of the leash starts again.</summary>
        internal void AddJoint(string name, string? parentName, BodyHandle childHandle, BodyHandle parentHandle,
            Vector3 childAnchor, Vector3 parentAnchor, in JointModel.JointFrame frame, in AngularServo servo,
            ConstraintHandle servoHandle, (ConstraintHandle Handle, SwingLimit Limit)? cone)
        {
            var simulation = ctx.Simulation!;
            var child = simulation.Bodies.GetBodyReference(childHandle).Pose;
            var parent = simulation.Bodies.GetBodyReference(parentHandle).Pose;
            var toParent = Quaternion.Inverse(parent.Orientation);
            var start = Quaternion.Normalize(toParent * child.Orientation);
            var joint = new Joint
            {
                Name = name, Child = childHandle, Parent = parentHandle, ChildAnchor = childAnchor, ParentAnchor = parentAnchor,
                Start = start, Rest = start, Elapsed = SoftRestEaseSeconds,
                MaxDistance = Vector3.Distance(child.Position, parent.Position) + 0.35f,
                ServoHandle = servoHandle, Servo = servo, ConeHandle = cone?.Handle, Cone = cone?.Limit ?? default,
            };
            if (frame.FromReferencePose &&
                (ctx.Profile.Classes.SoftTissue.Matches(name) || parentName != null && restsOnReference.Contains(parentName)))
            {
                restsOnReference.Add(name);
                joint.Rest = Quaternion.Normalize(toParent * Quaternion.Inverse(frame.RestToLive) * child.Orientation);
                joint.Elapsed = 0f;
            }
            softJoints.Add(joint);
            softLeashLogBudget = 6;
        }

        /// <summary>One physics step of the ease: the servo and the cone around it follow the shape. The cone is recorded anew: it
        /// is what a recoil widens and puts back.</summary>
        internal void StepRest(float dt)
        {
            var simulation = ctx.Simulation;
            if (simulation == null) return;
            foreach (var joint in softJoints)
            {
                if (joint.Elapsed >= SoftRestEaseSeconds) continue;
                joint.Elapsed += dt;
                var shape = joint.Shape;
                joint.Servo.TargetRelativeRotationLocalA = Quaternion.Inverse(shape);
                simulation.Solver.ApplyDescription(joint.ServoHandle, joint.Servo);
                if (joint.ConeHandle is not { } coneHandle) continue;
                joint.Cone.AxisLocalB = Vector3.Normalize(Vector3.Transform(joint.Cone.AxisLocalA, shape));
                simulation.Solver.ApplyDescription(coneHandle, joint.Cone);
                joints.RecordSwingLimit(joint.Name, coneHandle, joint.Cone);
            }
        }

        // ---- Flattening ----

        /// <summary>Soft tissue on a trunk body: the bone it hangs from and the bones that carry its skin.</summary>
        private sealed class Pad
        {
            public BodyHandle Trunk;
            public Vector3 Pivot, Front, Forward;   // trunk body space: the bone, the hull's front ahead of it, the way there
            public Vector3 Lateral, Center;         // trunk body space: across the body; the pivot moved to the midline
            public Vector3[] Hull = Array.Empty<Vector3>(); // trunk body space: the hull's corners in front on this side
            public float Give;                      // how far the skin reaches past Front
            public int[] Bones = Array.Empty<int>(); // the pivot bone first, then everything under it
            public float Target, Press;             // 0 free .. 1 pressed flat
            public Vector3 Normal = Vector3.UnitY;  // of the ground it lies on, world
        }

        private readonly List<Pad> pads = new();
        // Bones scaled last frame: as the pose had them, and as written over it.
        private readonly Dictionary<int, (BoneQs Before, BoneQs After)> pressed = new();

        /// <summary>The rig is built: which soft tissue lies in front of a fitted trunk hull.</summary>
        internal void BuildPads(IHostSkeleton skel, Dictionary<string, StructuralMeshFitter.Fit> fits)
        {
            pads.Clear();
            var simulation = ctx.Simulation!;
            foreach (var joint in softJoints)
            {
                if (!ctx.Profile.Classes.SoftTissue.Matches(joint.Name)) continue;
                var bone = ctx.Bodies.Find(b => b.BodyHandle.Value == joint.Child.Value);
                var trunk = ctx.Bodies.Find(b => b.BodyHandle.Value == joint.Parent.Value);
                if (trunk.HullCorners == null || trunk.Name == null || !fits.TryGetValue(trunk.Name, out var fit)) continue;
                var give = fit.SoftGive * CollisionScale(ctx.RootScale);
                if (give < SoftMinimumGive || !TrunkForward(trunk, simulation, out var forward)) continue;

                var front = float.MinValue;
                foreach (var corner in trunk.HullCorners) front = MathF.Max(front, Vector3.Dot(corner, forward));
                var bones = new List<int> { bone.BoneIndex };
                for (var i = 0; i < skel.BoneCount && i < skel.ParentCount; i++)
                    if (i != bone.BoneIndex && IsDescendantOrSelf(skel, i, bone.BoneIndex)) bones.Add(i);
                pads.Add(new Pad
                {
                    Trunk = joint.Parent, Pivot = joint.ParentAnchor, Forward = forward, Give = give,
                    Front = joint.ParentAnchor + forward * (front - Vector3.Dot(joint.ParentAnchor, forward)),
                    Lateral = Vector3.Normalize(Vector3.Cross(Vector3.UnitY, forward)),
                    Bones = bones.ToArray(),
                });
            }
            // The midline lies between the pads of one trunk; a single pad keeps its own place.
            foreach (var pad in pads)
            {
                float sum = 0f;
                var count = 0;
                foreach (var other in pads)
                    if (other.Trunk.Value == pad.Trunk.Value) { sum += Vector3.Dot(other.Pivot, pad.Lateral); count++; }
                pad.Center = pad.Pivot + pad.Lateral * (sum / count - Vector3.Dot(pad.Pivot, pad.Lateral));
                var side = pad.Pivot - pad.Center;
                var trunk = ctx.Bodies.Find(b => b.BodyHandle.Value == pad.Trunk.Value);
                pad.Hull = Array.FindAll(trunk.HullCorners!, corner =>
                    Vector3.Dot(corner - pad.Center, pad.Forward) > 0f && Vector3.Dot(corner - pad.Center, side) >= 0f);
            }
        }

        // The body's forward axis in the trunk body's space.
        private bool TrunkForward(in RagdollBone trunk, Simulation simulation, out Vector3 forward)
        {
            forward = default;
            if (!joints.TryGetReferenceRotation(trunk.Name, out var reference)) return false;
            // reference model space -> bone -> body (CapsuleToBoneOffset takes the bone to the body).
            forward = Vector3.Normalize(Vector3.Transform(NormalizeOrFallback(ctx.Profile.Forward, Vector3.UnitZ),
                Quaternion.Normalize(trunk.CapsuleToBoneOffset * Quaternion.Inverse(reference))));
            return true;
        }

        /// <summary>Takes last frame's flattening out of the pose, so it never adds up. A host that writes its own pose every
        /// frame has done so already: only a bone that still is as we left it is put back.</summary>
        internal void RestorePressed(IHostSkeleton skel)
        {
            if (pressed.Count == 0) return;
            var pose = skel.ModelPose;
            foreach (var (index, (before, after)) in pressed)
                if (index < skel.BoneCount && pose[index].Translation == after.Translation && pose[index].Scale == after.Scale &&
                    pose[index].Rotation == after.Rotation)
                {
                    pose[index].Translation = before.Translation;
                    pose[index].Rotation = before.Rotation;
                    pose[index].Scale = before.Scale;
                }
            pressed.Clear();
        }

        /// <summary>After the bones are written: flattens the soft tissue the trunk lies on, along the ground's normal.</summary>
        internal void Flatten(IHostSkeleton skel, float dt)
        {
            var simulation = ctx.Simulation;
            // The squash option scales the same bones: while it is on, it has them.
            if (simulation == null || pads.Count == 0 || ctx.Settings.RagdollSquashStretch) return;
            var blend = 1f - MathF.Exp(-MathF.Max(0f, dt) / SoftPressSeconds);
            var pose = skel.ModelPose;
            foreach (var pad in pads)
            {
                var trunk = simulation.Bodies.GetBodyReference(pad.Trunk);
                if (trunk.Awake) pad.Target = MeasurePress(simulation, trunk.Pose, pad);
                pad.Press += (pad.Target - pad.Press) * blend;
                if (pad.Press < 0.005f) continue;

                var normal = Vector3.Normalize(Vector3.Transform(pad.Normal, ctx.RootRotationInverse));
                var pivot = Position(pose[pad.Bones[0]]);
                var turn = trunk.Pose.Orientation;
                Vector3 ToModel(Vector3 fromPivot) => pivot + ctx.WorldToModel(ctx.RootPosition + Vector3.Transform(fromPivot, turn));
                var frame = SoftFlattening.Frame.Make(normal,
                    Vector3.Transform(Vector3.Transform(pad.Lateral, turn), ctx.RootRotationInverse),
                    ToModel(pad.Center - pad.Pivot), ToModel(pad.Front - pad.Pivot));
                foreach (var index in pad.Bones)
                {
                    ref var bone = ref pose[index];
                    var before = bone;
                    // Every bone of the pad takes the same flattening about the same point, so skin shared between them is
                    // not flattened twice.
                    var (position, rotation, scale) = SoftFlattening.Place(Position(bone), bone.Rotation, frame, pad.Press);
                    bone.Translation.X = position.X;
                    bone.Translation.Y = position.Y;
                    bone.Translation.Z = position.Z;
                    bone.Rotation = rotation;
                    bone.Scale.X *= scale.X;
                    bone.Scale.Y *= scale.Y;
                    bone.Scale.Z *= scale.Z;
                    pressed[index] = (before, bone);
                }
            }
        }

        private static Vector3 Position(in BoneQs bone) => new(bone.Translation.X, bone.Translation.Y, bone.Translation.Z);

        // How far the trunk has come down on the pad: 0 while the skin is clear of the ground, 1 with the hull on it. The
        // ground is the one the simulation already holds; asked only while the pad faces it and the body moves.
        private static float MeasurePress(Simulation simulation, in RigidPose trunk, Pad pad)
        {
            var forward = Vector3.Transform(pad.Forward, trunk.Orientation);
            if (forward.Y > -SoftFlattening.MinimumFacing) return 0f;
            var pivot = trunk.Position + Vector3.Transform(pad.Pivot, trunk.Orientation);
            var front = trunk.Position + Vector3.Transform(pad.Front, trunk.Orientation);
            const float above = 0.1f;
            var hit = new CorpseTraversal.StaticGroundHit { T = float.MaxValue };
            var reach = above + pivot.Y - front.Y + 2f * pad.Give + 0.1f;
            simulation.RayCast(pivot + Vector3.UnitY * above, -Vector3.UnitY, reach, ref hit);
            if (hit.T == float.MaxValue) return 0f;
            var normal = hit.Normal.LengthSquared() > 0.5f ? Vector3.Normalize(hit.Normal) : Vector3.UnitY;
            if (normal.Y < 0f) normal = -normal;
            var facing = -Vector3.Dot(forward, normal);
            if (facing <= SoftFlattening.MinimumFacing) return 0f;
            pad.Normal = normal;
            // The lowest of the hull on this side: rolled half over, the body lies on one side's tissue only.
            var ground = pivot + Vector3.UnitY * (above - hit.T) - trunk.Position;
            var clearance = float.MaxValue;
            foreach (var corner in pad.Hull)
                clearance = MathF.Min(clearance, Vector3.Dot(Vector3.Transform(corner, trunk.Orientation) - ground, normal));
            return SoftFlattening.Press(clearance, pad.Give, facing);
        }
    }
}
