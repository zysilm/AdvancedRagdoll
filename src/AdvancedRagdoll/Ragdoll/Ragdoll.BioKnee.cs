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
//   - The long shin turns about its own axis (the screw-home): its hinge on the short segment is a swivel hinge (flexion
//     and the shank's own axis), and its axial rotation on the thigh, measured from the reference pose at the knee's
//     present flexion, has a range that opens with flexion (BioKneeGeometry.AxialRange). The range is a hard stop that,
//     as the knee extends and the range narrows, follows only as far as the shank has come back (the ratchet: the stop
//     never pushes); the passive tissue's wall at the range (PassiveTissue.Wall, a few N m at the bound) turns it back,
//     and the wall's pull on the knee angle (the range is a function of it) makes the pair one potential.
// Inside the range the knee's passive tissue is Ragdoll.PassiveJoints.cs: the moment of Riener and Edrich (1999)
// between the thigh and the long shin about this knee's axis and angle, with its two-joint coupling to hip and ankle,
// the knee's viscosity and a hysteresis band; it resists extension progressively towards the hyperextension bound. The
// stops here stay the wall at the bounds.
public unsafe partial class Ragdoll
{
    private void ResetKnee() => joints.ResetBioKnee();
    private void StepKnee(float dt) => joints.StepBioKnee(dt);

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

        internal void ResetBioKnee()
        {
            bioKneeBounds.Clear();
            bioKneeTwists.Clear();
        }

        internal void StepBioKnee(float dt)
        {
            if (simulation is not { } sim) return;
            StepBioKneeTwists(sim, dt);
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
            TryModelToBody(bone, out var childToBody, out var childAxis);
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
            var twistLine = AddBioKneeTwist(sim, child, thigh, thighToBody, childToBody, n, kt0, kf0, childAxis, left, hingeSpring);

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
                     $"stops {frequency:F0} Hz on I={1 / inverseMoment:F4} kg m2 (k {k:F0} N m/rad, mass {mass:F1} kg; short segment on the thigh I={segment:F5} kg m2); {twistLine}");
        }

        // === The shank's axial rotation =============================================================================

        // One knee's: the stop (a TwistLimit between the long shin and the thigh, its parent basis laid every step on the
        // reference basis turned about the knee axis by the knee's flexion from the reference pose, then on the shin's axis)
        // and the passive wall. Angles are external rotation positive (x = Sign * the solver's twist).
        private sealed class BioKneeTwist
        {
            public ConstraintHandle Handle;
            public TwistLimit Limit;
            public BodyHandle Shin, Thigh;
            public Quaternion ThighToBody;      // reference model space -> the thigh body
            public Vector3 Axis, T0, F0;        // the knee axis and the theta frame, model space
            public Quaternion Zero;             // the shin's reference basis, model space
            public float ThetaRef, Sign, AtLimit;
            public float HardExternal, HardInternal;  // the stop in force (radians, positive), ratcheted
            public float WallExternal, WallInternal;  // what the start pose opened the wall to (0: nothing)
            // The passive moments in the solver (as the leg's, Ragdoll.PassiveJoints.cs): the wall about the shank's axis
            // (the stop's bases), and its pull on the knee angle about the knee axis.
            public readonly LegServo Wall = new(), Pull = new();
        }

        private readonly List<BioKneeTwist> bioKneeTwists = new();

        /// <summary>
        /// Whether the long shin of this knee hinge turns about its own axis under Biomechanics: the rig build then joins it
        /// to its parent with a swivel hinge instead of a hinge, and AddBioKneeBounds adds its axial stop.
        /// </summary>
        internal bool BioKneeSwivels(string bone, SkeletonBoneRole role) =>
            TryBioKneeLeg(bone, role, out _, out var calf) && calf && ctx.FindBodyHandle(skeletonProfile.Landmarks.Pelvis) != null;

        // The stop and the wall of the long shin's axial rotation; returns the build line's part.
        private string AddBioKneeTwist(BepuSimulation sim, BodyHandle shin, BodyHandle thigh, Quaternion thighToBody,
            Quaternion shinToBody, Vector3 n, Vector3 t0, Vector3 f0, Vector3 shinAxis, bool left, SpringSettings spring)
        {
            if (ctx.FindBodyHandle(skeletonProfile.Landmarks.Pelvis) is not { } pelvis) return "no axial stop (no pelvis)";
            var across = n - shinAxis * Vector3.Dot(n, shinAxis);
            if (across.LengthSquared() < 1e-4f) return "no axial stop (shin along the knee axis)";
            var zero = CreateTwistBasis(shinAxis, Vector3.Normalize(across));
            var thighBody = sim.Bodies.GetBodyReference(thigh);
            var shinBody = sim.Bodies.GetBodyReference(shin);
            var toWorld = Quaternion.Normalize(thighBody.Pose.Orientation * thighToBody);
            var nWorld = Vector3.Transform(n, toWorld);
            // External rotation turns the toes outwards: a turn about the shank's axis (knee to ankle) by +phi moves the toes
            // (t0 x n, forwards) towards -n, so it is external where the leg's outside is -n. The solver's twist is -phi.
            var outside = Vector3.Dot(thighBody.Pose.Position - sim.Bodies.GetBodyReference(pelvis).Pose.Position, nWorld);
            var k = new BioKneeTwist
            {
                Shin = shin, Thigh = thigh, ThighToBody = thighToBody, Axis = n, T0 = t0, F0 = f0, Zero = zero,
                ThetaRef = BioKneeGeometry.Theta(shinAxis, t0, f0),
                Sign = outside >= 0 ? 1f : -1f,
                AtLimit = BioKneeGeometry.AxialMomentAtBound * (ctx.TotalMass > 0 ? ctx.TotalMass : RagdollTuning.BodyMass) /
                          BioKneeGeometry.AxialReferenceMass,
            };
            var localA = Quaternion.Normalize(shinToBody * zero);
            var (theta, a, b, x) = MeasureKneeTwist(k, thighBody, shinBody, localA);
            if (!float.IsFinite(x)) return "no axial stop (twist undefined)";
            var (external, internalRange) = BioKneeGeometry.AxialRange(MathF.Max(0f, theta));
            k.HardExternal = MathF.Max(external, x + BioKneeGeometry.StartMargin);
            k.HardInternal = MathF.Max(internalRange, -x + BioKneeGeometry.StartMargin);
            k.WallExternal = x > external ? x + BioKneeGeometry.StartMargin : 0f;
            k.WallInternal = -x > internalRange ? -x + BioKneeGeometry.StartMargin : 0f;
            k.Limit = new TwistLimit
            {
                LocalBasisA = localA,
                LocalBasisB = Quaternion.Normalize(Quaternion.Inverse(thighBody.Pose.Orientation) * b),
                SpringSettings = spring,
            };
            SetKneeTwistBounds(k);
            k.Handle = sim.Solver.Add(shin, thigh, k.Limit);
            AddKneeServo(sim, k.Wall, shin, thigh, k.Limit.LocalBasisA, k.Limit.LocalBasisB);
            var kneeBasis = CreateTwistBasis(n, t0);
            AddKneeServo(sim, k.Pull, shin, thigh, Quaternion.Normalize(shinToBody * kneeBasis),
                Quaternion.Normalize(thighToBody * kneeBasis));
            bioKneeTwists.Add(k);
            return $"shank axial {Deg(x):F1} deg external at {Deg(theta):F0} deg flexion, range -{Deg(internalRange):F0}..{Deg(external):F0}" +
                   (x > external || -x > internalRange ? " (opened)" : "") + $", wall {k.AtLimit:F1} N m";
        }

        // The knee angle, the two world bases and the external rotation x.
        private static (float Theta, Quaternion A, Quaternion B, float X) MeasureKneeTwist(BioKneeTwist k, BodyReference thigh,
            BodyReference shin, Quaternion localA)
        {
            var toWorld = Quaternion.Normalize(thigh.Pose.Orientation * k.ThighToBody);
            var s = Vector3.Transform(Vector3.UnitY, shin.Pose.Orientation);
            var theta = BioKneeGeometry.Theta(s, Vector3.Transform(k.T0, toWorld), Vector3.Transform(k.F0, toWorld));
            var a = Quaternion.Normalize(shin.Pose.Orientation * localA);
            var b = LayOn(a, Quaternion.Normalize(toWorld * Quaternion.CreateFromAxisAngle(k.Axis, theta - k.ThetaRef) * k.Zero));
            return (theta, a, b, k.Sign * MeasureTwist(a, b));
        }

        private static void SetKneeTwistBounds(BioKneeTwist k)
        {
            k.Limit.MinimumAngle = k.Sign > 0 ? -k.HardInternal : -k.HardExternal;
            k.Limit.MaximumAngle = k.Sign > 0 ? k.HardExternal : k.HardInternal;
        }

        private void StepBioKneeTwists(BepuSimulation sim, float dt)
        {
            for (var i = bioKneeTwists.Count - 1; i >= 0; --i)
            {
                var k = bioKneeTwists[i];
                if (!sim.Solver.ConstraintExists(k.Handle)) { bioKneeTwists.RemoveAt(i); continue; }
                var thigh = sim.Bodies.GetBodyReference(k.Thigh);
                var shin = sim.Bodies.GetBodyReference(k.Shin);
                if (!thigh.Awake && !shin.Awake) continue;
                var (theta, a, b, x) = MeasureKneeTwist(k, thigh, shin, k.Limit.LocalBasisA);
                if (!float.IsFinite(x)) continue;
                var flexion = MathF.Max(0f, theta);
                var (external, internalRange) = BioKneeGeometry.AxialRange(flexion);
                const float m = BioKneeGeometry.StartMargin;

                // The stop: the range, or as far as the shank has come back if the range narrowed past it (never pushes).
                k.HardExternal = MathF.Max(external, MathF.Min(k.HardExternal, x + m));
                k.HardInternal = MathF.Max(internalRange, MathF.Min(k.HardInternal, -x + m));
                k.Limit.LocalBasisB = Quaternion.Normalize(Quaternion.Inverse(thigh.Pose.Orientation) * b);
                SetKneeTwistBounds(k);
                sim.Solver.ApplyDescription(k.Handle, k.Limit);

                // The wall at the range (or at what the start pose opened, closing as a ratchet), about the shank's axis (x
                // grows with a turn about -Sign * the shin's axis).
                k.WallExternal = MathF.Min(k.WallExternal, MathF.Max(0f, x + m));
                k.WallInternal = MathF.Min(k.WallInternal, MathF.Max(0f, -x + m));
                var limitExternal = MathF.Max(external, k.WallExternal);
                var limitInternal = MathF.Max(internalRange, k.WallInternal);
                var rate = PassiveTissue.EndRangeRate;
                // The moment at the bound grows with the range (BioKneeGeometry.MomentAtBound; AtLimit at 90 degrees of flexion,
                // the literature's torque for the full rotation there): a fixed moment at the 3 degrees of a straight knee would be a
                // stiffness of some 130 N m/rad on the shank's small axial inertia, which kept lying legs from coming to rest
                // (replay, time to rest); the straight knee's lock is the stop's.
                var outward = PassiveTissue.Wall(x, limitExternal,
                    BioKneeGeometry.MomentAtBound(k.AtLimit, limitExternal, BioKneeGeometry.ExternalAt90), rate);
                var inward = PassiveTissue.Wall(-x, limitInternal,
                    BioKneeGeometry.MomentAtBound(k.AtLimit, limitInternal, BioKneeGeometry.InternalAt90), rate);
                var moment = inward.Moment - outward.Moment;
                // The elastic moment in the solver, as the leg's passive moments: the wall's servo shares the stop's bases, so
                // its twist is Sign * x and its coordinate (Drive's, the negated twist) -Sign * x; the moment on it is
                // -Sign * moment. (As an impulse before the solve, the ground's friction on a lying shank took the moment out
                // again each step and the contact went from sticking to slipping and back with a fixed period: the shank
                // twitched at rest.) The tissue's viscosity (the relaxed knee's from the pendulum test, LegViscosity,
                // Ragdoll.PassiveJoints.cs; measured in flexion, taken for the knee's axial rotation too: a guess of the order)
                // stays an implicit impulse before the solve, on the motion there is: it only ever takes speed out. In the
                // solver it also resisted the stop's own correction on the same coordinate, and the straight knee's lock gave
                // twice as far for a step under a sudden twist (tests/BioKnee).
                Apply(thigh, shin, -k.Sign * Vector3.Transform(Vector3.UnitZ, a), 0, 0, LegViscosity, 1, dt);
                var wall = k.Wall.Description;
                wall.LocalBasisB = k.Limit.LocalBasisB;
                k.Wall.Description = wall;
                Drive(sim, k.Wall, thigh, shin, -k.Sign * moment, outward.Stiffness + inward.Stiffness, 0, 1);

                // The range is a function of the knee angle: the wall's pull on it, -dE/dlimit dlimit/dtheta (towards
                // flexion, which widens the range), where the range itself is the wall's limit.
                var pull = 0f;
                if (external >= k.WallExternal)
                    pull -= BioKneeGeometry.WallEnergySlope(x, external, k.AtLimit, rate, BioKneeGeometry.ExternalAt90) * BioKneeGeometry.AxialRangeSlope(flexion, true);
                if (internalRange >= k.WallInternal)
                    pull -= BioKneeGeometry.WallEnergySlope(-x, internalRange, k.AtLimit, rate, BioKneeGeometry.InternalAt90) * BioKneeGeometry.AxialRangeSlope(flexion, false);
                // A constant moment about the knee axis (the servo's coordinate is the shin's turn about it, flexion).
                Drive(sim, k.Pull, thigh, shin, pull > 1e-4f ? pull : 0f, 0, 0, 1);
            }
        }

        // A servo between the long shin (A) and the thigh (B) about the bases' Z, open until a step sets it.
        private static void AddKneeServo(BepuSimulation sim, LegServo servo, BodyHandle shin, BodyHandle thigh,
            Quaternion basisA, Quaternion basisB)
        {
            servo.Description = new TwistServo
            {
                LocalBasisA = basisA,
                LocalBasisB = basisB,
                TargetAngle = 0,
                SpringSettings = new SpringSettings(1, 1),
                ServoSettings = new ServoSettings(float.MaxValue, 0, 0),
            };
            servo.Handle = sim.Solver.Add(shin, thigh, servo.Description);
            servo.Open = true;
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
