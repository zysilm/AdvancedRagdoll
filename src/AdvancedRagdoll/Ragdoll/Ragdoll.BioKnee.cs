// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.SkeletonProfiles;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuSimulation = BepuPhysics.Simulation;

namespace AdvancedRagdoll;

// Biomechanics: the knee. A rig may split the shank into a short segment under the knee (the profile's Shin) and the
// long shin (its Calf); anatomically that is still one knee with one coordinate. So:
//   - Both hinges of the split turn about one axis n: the reference pose's knee axis (perpendicular to the thigh and
//     to the backward fold, BioKneeGeometry.KneeAxis), carried by the thigh.
//   - The anatomical bounds act directly between the thigh and the long shin: the knee angle theta within the
//     profile's range (the two hinges' flexion caps added up, the larger hyperextension), and the shin's lean off the
//     knee's plane within a small slack. Their stiffness comes from the body's mass (BioKneeGeometry.StopFrequency),
//     so the light short segment is no longer in the load path.
//   - The short segment moves freely between the two: each of its hinges only keeps it from bending backwards past the
//     hyperextension bound, so it stays between the thigh and the shin. The old per-hinge range, the fold stops and
//     the knee straightening servo are not built under Biomechanics (RigBuild).
//   - A start pose past any bound is admitted (pose + 0.05 rad), and that bound closes again only as the joint itself
//     comes back (BioKneeGeometry.Ratchet, every step). Nothing here depends on time.
// Inside the range the knee's passive tissue is Ragdoll.PassiveJoints.cs: the moment of Riener and Edrich (1999)
// between the thigh and the long shin about this knee's axis and angle, with its two-joint coupling to hip and ankle,
// the knee's viscosity and a hysteresis band; it resists extension progressively towards the hyperextension bound. The
// stops here stay the wall at the bounds.
public unsafe partial class Ragdoll
{
    private void ResetKnee() => joints.ResetBioKnee();
    private void StepKnee(float dt) => joints.StepBioKnee();

    private sealed partial class JointModel
    {
        // A bound: the angle between the child's capsule axis and a direction the parent carries stays under Current,
        // which ratchets from the start pose down to Anatomical.
        private struct BioKneeBound
        {
            public ConstraintHandle Handle;
            public BodyHandle Child, Parent;
            public Vector3 ParentDirection;
            public float Anatomical, Current;
            public SpringSettings Spring;
        }

        private readonly List<BioKneeBound> bioKneeBounds = new();

        internal void ResetBioKnee() => bioKneeBounds.Clear();

        internal void StepBioKnee()
        {
            if (simulation is not { } sim) return;
            for (var i = 0; i < bioKneeBounds.Count; i++)
            {
                var b = bioKneeBounds[i];
                if (!(b.Current > b.Anatomical) || !sim.Solver.ConstraintExists(b.Handle)) continue;
                var child = sim.Bodies.GetBodyReference(b.Child);
                var parent = sim.Bodies.GetBodyReference(b.Parent);
                var measured = BioKneeGeometry.Angle(Vector3.Transform(Vector3.UnitY, child.Pose.Orientation),
                    Vector3.Transform(b.ParentDirection, parent.Pose.Orientation));
                var next = BioKneeGeometry.Ratchet(b.Anatomical, b.Current, measured);
                if (!(next < b.Current - 1e-5f)) continue;
                b.Current = next;
                bioKneeBounds[i] = b;
                var limit = new SwingLimit
                {
                    AxisLocalA = Vector3.UnitY,
                    AxisLocalB = b.ParentDirection,
                    MaximumSwingAngle = next,
                    SpringSettings = b.Spring,
                };
                sim.Solver.ApplyDescription(b.Handle, limit);
            }
        }

        // The leg a knee hinge belongs to; false when Biomechanics does not build this knee.
        private bool TryBioKneeLeg(string bone, SkeletonBoneRole role, out bool left, out bool calf)
        {
            left = calf = false;
            if (!settings.Biomechanics || ctx.IsGeneric || role != SkeletonBoneRole.Knee) return false;
            var lm = skeletonProfile.Landmarks;
            if (bone == lm.Calf.Left || bone == lm.Calf.Right) calf = true;
            else if (bone != lm.Shin.Left && bone != lm.Shin.Right) return false;
            left = calf ? bone == lm.Calf.Left : bone == lm.Shin.Left;
            // The thigh and the long shin must both be bodies with a reference pose.
            return TryModelToBody(lm.Thigh.For(left), out _, out _) && TryModelToBody(lm.Calf.For(left), out _, out _);
        }

        // Reference model space -> the body's own frame (CapsuleToBoneOffset takes the bone to the body), and the
        // body's capsule axis in the reference pose.
        private bool TryModelToBody(string bone, out Quaternion modelToBody, out Vector3 referenceAxis)
        {
            modelToBody = Quaternion.Identity;
            referenceAxis = Vector3.UnitY;
            var index = ctx.Bodies.FindIndex(b => b.Name == bone);
            if (index < 0 || !TryGetReferenceRotation(bone, out var reference)) return false;
            modelToBody = Quaternion.Normalize(ctx.Bodies[index].CapsuleToBoneOffset * Quaternion.Inverse(reference));
            referenceAxis = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, Quaternion.Inverse(modelToBody)));
            return true;
        }

        private static float Deg(float radians) => radians * (180f / MathF.PI);

        private Vector3 ModelForward => NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ);

        /// <summary>
        /// The knee axis for a hinge of the knee in world space as the thigh carries it now, when Biomechanics builds
        /// this knee (both hinges of a split knee turn about it); false otherwise.
        /// </summary>
        internal bool TryBioKneeAxis(string bone, SkeletonBoneRole role, out Vector3 axisWorld)
        {
            axisWorld = default;
            if (!TryBioKneeLeg(bone, role, out var left, out _) || simulation is not { } sim) return false;
            var thigh = skeletonProfile.Landmarks.Thigh.For(left);
            TryModelToBody(thigh, out var thighToBody, out var thighAxis);
            var n = BioKneeGeometry.KneeAxis(thighAxis, ModelForward);
            if (n == Vector3.Zero || ctx.FindBodyHandle(thigh) is not { } thighHandle) return false;
            axisWorld = Vector3.Normalize(Vector3.Transform(Vector3.Transform(n, thighToBody),
                sim.Bodies.GetBodyReference(thighHandle).Pose.Orientation));
            return true;
        }

        /// <summary>
        /// The bounds of a knee hinge under Biomechanics, in place of its per-hinge range: on the short segment's
        /// hinges, the hyperextension bound only; on the long shin, also the bounds of the whole knee to the thigh.
        /// </summary>
        internal void AddBioKneeBounds(string bone, SkeletonBoneRole role, BodyHandle child, BodyHandle parent,
            SpringSettings hingeSpring)
        {
            if (!TryBioKneeLeg(bone, role, out var left, out var calf) || simulation is not { } sim) return;
            var lm = skeletonProfile.Landmarks;
            var thighName = lm.Thigh.For(left);
            var shinName = lm.Shin.For(left);
            var calfName = lm.Calf.For(left);
            var parentIndex = ctx.Bodies.FindIndex(b => b.BodyHandle.Value == parent.Value);
            if (parentIndex < 0) return;
            var parentName = ctx.Bodies[parentIndex].Name;
            TryModelToBody(thighName, out var thighToBody, out var thighAxis);
            TryModelToBody(bone, out _, out var childAxis);
            if (!TryModelToBody(parentName, out var parentToBody, out var parentAxis)) return;
            var n = BioKneeGeometry.KneeAxis(thighAxis, ModelForward);
            if (n == Vector3.Zero) return;

            // The range: the profile's knee hinges' flexion caps added up and the larger hyperextension, else -5..145.
            float flexion = 0, hyperextension = 0;
            foreach (var name in new[] { shinName, calfName })
                if (ctx.FindBodyHandle(name) != null && TryGetAnatomicalRom(skeletonProfile, name, out var rom))
                {
                    flexion += rom.FlexionMax;
                    hyperextension = MathF.Max(hyperextension, rom.ExtensionMax);
                }
            if (!(flexion > 0)) { flexion = DegreesToRadians(145f); hyperextension = DegreesToRadians(5f); }
            var lo = -hyperextension;
            var hi = flexion;

            // This hinge: the child may not bend backwards past the hyperextension bound on its own parent, so a short
            // segment stays between the thigh and the shin. A single-hinge knee (the long shin on the thigh) leaves
            // that to the whole knee's bounds below.
            var opened = 0;
            if (parentName != thighName || !calf)
            {
                if (!BioKneeGeometry.Frame(n, parentAxis, out var t0, out var f0)) return;
                opened += AddBioKneeBound(sim, child, parent, parentToBody, BioKneeGeometry.Fold(t0, f0, lo + MathF.PI / 2),
                    MathF.PI / 2, hingeSpring);
            }
            if (!calf) return;

            // The whole knee: thigh to long shin.
            if (ctx.FindBodyHandle(thighName) is not { } thigh) return;
            if (!BioKneeGeometry.Frame(n, thighAxis, out var kt0, out var kf0)) return;
            var thighBody = sim.Bodies.GetBodyReference(thigh);
            var shinBody = sim.Bodies.GetBodyReference(child);
            var nWorld = Vector3.Transform(Vector3.Transform(n, thighToBody), thighBody.Pose.Orientation);
            var inverseMoment = InverseMoment(thighBody, nWorld) + InverseMoment(shinBody, nWorld);
            var mass = ctx.TotalMass > 0 ? ctx.TotalMass : RagdollTuning.BodyMass;
            var substepRate = Math.Max(1, sim.Solver.SubstepCount) / FixedTimestep;
            var frequency = BioKneeGeometry.StopFrequency(mass, inverseMoment, substepRate);
            var spring = new SpringSettings(frequency, BioKneeGeometry.StopDamping);
            var lean = BioKneeGeometry.Lean(childAxis, n);
            opened += AddBioKneeBound(sim, child, thigh, thighToBody, BioKneeGeometry.Fold(kt0, kf0, lo + MathF.PI / 2), MathF.PI / 2, spring);
            opened += AddBioKneeBound(sim, child, thigh, thighToBody, BioKneeGeometry.Fold(kt0, kf0, hi - MathF.PI / 2), MathF.PI / 2, spring);
            opened += AddBioKneeBound(sim, child, thigh, thighToBody, n, MathF.PI / 2 - lean + BioKneeGeometry.SidewaysSlack, spring);
            opened += AddBioKneeBound(sim, child, thigh, thighToBody, -n, MathF.PI / 2 + lean + BioKneeGeometry.SidewaysSlack, spring);

            // What the knee was handed over in, in the thigh's frame.
            var toWorld = Quaternion.Normalize(thighBody.Pose.Orientation * thighToBody);
            var shinNow = Vector3.Transform(Vector3.UnitY, shinBody.Pose.Orientation);
            var theta = BioKneeGeometry.Theta(shinNow, Vector3.Transform(kt0, toWorld), Vector3.Transform(kf0, toWorld));
            var leanNow = BioKneeGeometry.Lean(shinNow, nWorld) - lean;
            var ownBend = Vector3.Cross(thighAxis, childAxis);
            var ownAxisOff = ownBend.LengthSquared() > 1e-8f
                ? Deg(BioKneeGeometry.Angle(Vector3.Normalize(ownBend), n)) : float.NaN;
            var k = (2 * MathF.PI * frequency) * (2 * MathF.PI * frequency) / inverseMoment;
            var thetaRef = BioKneeGeometry.Theta(childAxis, kt0, kf0);
            var segment = ctx.FindBodyHandle(shinName) is { } s && s.Value != thigh.Value
                ? 1 / (InverseMoment(sim.Bodies.GetBodyReference(s), nWorld) + InverseMoment(thighBody, nWorld)) : float.NaN;
            log.Info($"Biomechanics knee {calfName}: range {Deg(lo):F0}..{Deg(hi):F0} deg, " +
                     $"start {Deg(theta):F1} deg lean {Deg(leanNow):F1} deg, {opened} bound(s) opened; " +
                     $"reference bend {Deg(thetaRef):F1} lean {Deg(lean):F1} deg, own bend axis {ownAxisOff:F0} deg off n; " +
                     $"stops {frequency:F0} Hz on I={1 / inverseMoment:F4} kg m2 (k {k:F0} N m/rad, mass {mass:F1} kg; short segment on the thigh I={segment:F5} kg m2)");
        }

        // One bound; 1 when the start pose was past it and it was opened.
        private int AddBioKneeBound(BepuSimulation sim, BodyHandle child, BodyHandle parent, Quaternion parentModelToBody,
            Vector3 directionModel, float anatomical, SpringSettings spring)
        {
            var direction = Vector3.Normalize(Vector3.Transform(directionModel, parentModelToBody));
            var measured = BioKneeGeometry.Angle(
                Vector3.Transform(Vector3.UnitY, sim.Bodies.GetBodyReference(child).Pose.Orientation),
                Vector3.Transform(direction, sim.Bodies.GetBodyReference(parent).Pose.Orientation));
            anatomical = Math.Clamp(anatomical, 0, MathF.PI);
            var current = BioKneeGeometry.Admit(anatomical, measured);
            var handle = sim.Solver.Add(child, parent, new SwingLimit
            {
                AxisLocalA = Vector3.UnitY,
                AxisLocalB = direction,
                MaximumSwingAngle = current,
                SpringSettings = spring,
            });
            bioKneeBounds.Add(new BioKneeBound
            {
                Handle = handle, Child = child, Parent = parent, ParentDirection = direction,
                Anatomical = anatomical, Current = current, Spring = spring,
            });
            return current > anatomical ? 1 : 0;
        }
    }
}
