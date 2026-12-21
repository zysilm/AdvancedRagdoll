// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.SkeletonProfiles;
using System.Collections.Immutable;
using BepuPhysics;
using BepuPhysics.Constraints;
using AdvancedRagdoll.Hosting;
using BepuSimulation = BepuPhysics.Simulation;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    // The joint model: the hinge and ball frames, the limits, motors and ranges of motion the rig build adds to each
    // joint, the joint-limit stress monitors, and the brief joint release after a recoil or a landing
    // (Ragdoll.Joints.cs).
    private readonly JointModel joints;

    /// <summary>
    /// Per-bone worst swing-limit utilisation (current angle / limit angle; ≈1 = the joint
    /// is pinned on its range edge). Covers ball cones and the Tier-C directional limits.
    /// Overlay diagnostic for "spread-eagle" poses: pinned joints light up.
    /// </summary>
    internal void CollectJointLimitStress(List<JointLimitStress> output) => joints.CollectJointLimitStress(output);

    private void TickRecoilRelaxers(float dt) => joints.TickRecoilRelaxers(dt);

    private struct RecoilRelax { public string Bone; public float Remaining; }

    /// <summary>
    /// Compute the shortest rotation that takes Vector3.UnitY to the given direction.
    /// BEPU capsules have their length along local Y, so this orients a capsule along a limb segment.
    /// </summary>
    private static Quaternion RotationFromYToDirection(Vector3 dir)
    {
        var dirN = Vector3.Normalize(dir);
        var dot = Vector3.Dot(Vector3.UnitY, dirN);

        // Already along Y
        if (dot > 0.9999f) return Quaternion.Identity;
        // Opposite to Y — rotate 180° around X
        if (dot < -0.9999f) return Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI);

        var axis = Vector3.Normalize(Vector3.Cross(Vector3.UnitY, dirN));
        var angle = MathF.Acos(Math.Clamp(dot, -1f, 1f));
        return Quaternion.CreateFromAxisAngle(axis, angle);
    }

    // One definition, shared with the mesh fit: what is measured in this frame in the reference
    // pose must be in the same frame when the body is built in the death pose.
    private static Quaternion CreateCapsuleRotation(Vector3 segmentDir, Quaternion boneWorldRot)
        => StructuralMeshFitter.SectionRotation(segmentDir, boneWorldRot);

    private static Quaternion CreateCapsuleRotation(Vector3 segmentDir, Quaternion boneWorldRot, Vector3? sectionAxis)
        => StructuralMeshFitter.SectionRotation(segmentDir, boneWorldRot, sectionAxis);

    /// <summary>
    /// Build a quaternion encoding an orthonormal basis for TwistLimit.
    /// Z axis = twist measurement axis, X axis = 0° reference direction (orthogonalized).
    /// Pattern from BEPU RagdollDemo's CreateBasis().
    /// </summary>
    private static Quaternion CreateTwistBasis(Vector3 twistAxis, Vector3 referenceDir)
    {
        var z = Vector3.Normalize(twistAxis);
        var y = Vector3.Normalize(Vector3.Cross(z, referenceDir));
        var x = Vector3.Cross(y, z);

        // Pack the basis as a rotation matrix whose local X/Y/Z axes map to x/y/z in world.
        // System.Numerics uses the ROW-vector convention (Vector3.Transform(v, m) = v·M, so
        // the image of UnitX is row 1), therefore the basis axes go in the ROWS, not the
        // columns. Placing them in columns yields the transpose = the conjugate rotation,
        // which made every TwistLimit measure twist about the wrong axis.
        var m = new Matrix4x4(
            x.X, x.Y, x.Z, 0,
            y.X, y.Y, y.Z, 0,
            z.X, z.Y, z.Z, 0,
            0, 0, 0, 1);
        return Quaternion.CreateFromRotationMatrix(m);
    }


    internal static Vector3 NormalizeOrFallback(Vector3 value, Vector3 fallback)
    {
        if (value.LengthSquared() > 1e-6f)
            return Vector3.Normalize(value);

        return fallback.LengthSquared() > 1e-6f ? Vector3.Normalize(fallback) : Vector3.UnitY;
    }

    private static Vector3 ProjectOntoPlane(Vector3 value, Vector3 planeNormal)
    {
        var normal = NormalizeOrFallback(planeNormal, Vector3.UnitY);
        return value - Vector3.Dot(value, normal) * normal;
    }

    private static float DegreesToRadians(float degrees) => degrees * (MathF.PI / 180f);

    private static float ResolveBodyHalfLength(RagdollBoneDef def)
    {
        if (def.ColliderShape == RagdollColliderShape.Box && def.BoxHalfExtents.Y > 0)
            return def.BoxHalfExtents.Y;

        return MathF.Max(0f, def.CapsuleHalfLength);
    }

    private static Vector3 ResolveBoxHalfExtents(RagdollBoneDef def, float bodyHalfLength)
    {
        var x = def.BoxHalfExtents.X > 0 ? def.BoxHalfExtents.X : MathF.Max(0.01f, def.CapsuleRadius);
        var y = def.BoxHalfExtents.Y > 0 ? def.BoxHalfExtents.Y : MathF.Max(0.01f, bodyHalfLength);
        var z = def.BoxHalfExtents.Z > 0 ? def.BoxHalfExtents.Z : MathF.Max(0.01f, def.CapsuleRadius);
        return new Vector3(x, y, z);
    }

    private static float ComputeConfiguredVerticalExtent(
        RagdollBoneDef def,
        Quaternion bodyWorldRot,
        float bodyHalfLength,
        float shapeScale)
    {
        var yAxis = Vector3.Transform(Vector3.UnitY, bodyWorldRot);
        if (def.ColliderShape != RagdollColliderShape.Box)
            return MathF.Abs(yAxis.Y) * bodyHalfLength + def.CapsuleRadius * shapeScale;

        var extents = ResolveBoxHalfExtents(def, ResolveBodyHalfLength(def)) * shapeScale;
        var xAxis = Vector3.Transform(Vector3.UnitX, bodyWorldRot);
        var zAxis = Vector3.Transform(Vector3.UnitZ, bodyWorldRot);
        return MathF.Abs(xAxis.Y) * extents.X +
               MathF.Abs(yAxis.Y) * extents.Y +
               MathF.Abs(zAxis.Y) * extents.Z;
    }

    // The source skeleton's bone roll (the rotation around a bone's own segment axis) is an
    // animation/skinning convention, not a physics one: nothing guarantees "local X = flex
    // axis", and the convention differs per bone and per race. Deriving the knee/ankle hinge
    // axis from the LIVE (death-instant) pose is numerically degenerate for a near-straight
    // limb (Cross of two nearly-parallel vectors) — the repeated source of asymmetric L/R knee
    // bugs in this codebase. bepuphysics2's own RagdollDemo sidesteps the whole problem: it
    // never imports bone orientation from an external skeleton, it builds its own capsule
    // frames purely from segment geometry (GetCapsuleForLineSegment), so "local X = hinge axis"
    // is true by construction. We can't discard the source skeleton (the host drives skinning with it),
    // but we can take the same axis once from the REFERENCE (bind) pose — which is not
    // perfectly straight, unlike a death pose — and cache it as a bone-local vector reapplied
    // through the bone's live rotation every frame. Bind pose is fixed per skeleton
    // (race/gender), so this is computed once at activation and is immune to death-pose noise
    // and independent of character facing.
    private readonly struct BindPoseHingeFrame
    {
        public readonly Vector3 AxisBoneLocal;
        public readonly Vector3 FlexionBoneLocal;

        public BindPoseHingeFrame(Vector3 axisBoneLocal, Vector3 flexionBoneLocal)
        {
            AxisBoneLocal = axisBoneLocal;
            FlexionBoneLocal = flexionBoneLocal;
        }
    }

    // === Tier C (swing) debug: joint-vs-limit stress for the overlay =====================
    internal readonly record struct JointLimitStress(string BoneName, Vector3 WorldPosition, float Stress);

    private struct SwingStressMonitor
    {
        public string Bone;
        public BodyHandle Child;
        public BodyHandle Parent;
        public Vector3 AxisLocalChild;
        public Vector3 AxisLocalParent;
        public float LimitAngle;
    }

    /// <summary>
    /// The joint model: the frames a joint is measured in (hinge axes from the bind pose or from anatomy, ball twist
    /// references), the limits, motors and ranges of motion added to a joint, the joint friction, the joint-limit stress
    /// monitors, and the brief release of a joint's motor and swing limit after a recoil or a landing. The rig build
    /// creates each joint's own constraints and calls this for the anatomical additions, in the same order. A component
    /// (docs/ARCHITECTURE.md §8).
    /// </summary>
    private sealed partial class JointModel
    {
        private readonly SimulationContext ctx;

        internal JointModel(SimulationContext ctx)
        {
            this.ctx = ctx;
        }

        private BepuSimulation? simulation => ctx.Simulation;
        private HostSettings settings => ctx.Settings;
        private IRagdollLog log => ctx.Log;
        private SkeletonProfile skeletonProfile => ctx.Profile;

        // === Joint frames: anatomy as the parent bone carries it ==========================================
        //
        // A joint's range of motion is a fact about two bones: how far the child may lean forward, backward,
        // outward or inward OF ITS PARENT, and how far it may turn about itself against it. "Forward" here is
        // the parent's forward, not the world's and not the character's facing: a pelvis lying on its side has
        // its forward along the ground, a chest hanging head-down has its up pointing at the floor.
        //
        // The reference (bind) pose says what those axes are. In it the character stands facing the profile's
        // forward axis with its up along +Y, and every bone has a known orientation. However the body lies at
        // the hand-off, the rotation that takes the parent bone's reference orientation to its live one carries
        // the skeleton's forward / up / lateral axes along with the bone: that is the joint's anatomical frame.
        // The same rotation carries the child's reference orientation, which gives the joint its rest: the
        // direction the child segment has when the joint is neutral, and the zero of its axial twist.
        //
        // The frame is baked into the parent body's local space when the limits are built, so it tumbles with
        // the body from then on. Nothing here reads the character's facing or the world's up, so a ragdoll that
        // starts lying down or mid-fall gets the same limits as one that starts standing.
        private readonly Dictionary<string, (Quaternion Rotation, Vector3 Position)> referenceBones = new(StringComparer.Ordinal);

        // What the last rig build did with the frames, for one log line per activation.
        private int framesFromReference, framesFromRoot, limitsWidened;
        private float largestWidening;
        private string largestWideningLimit = "";

        /// <summary>A joint's anatomical frame at the hand-off, in world space (see above).</summary>
        internal readonly struct JointFrame
        {
            /// <summary>The skeleton's forward, up and lateral axes as the parent bone carries them.</summary>
            public readonly Vector3 Forward, Up, Lateral;
            /// <summary>The child segment's direction when the joint is in its reference pose, on the parent as it is now.</summary>
            public readonly Vector3 RestSegment;
            /// <summary>The rotation that takes the child bone from its reference orientation on the parent to its live one.</summary>
            public readonly Quaternion RestToLive;
            /// <summary>Which side of the midline the joint is on along <see cref="Lateral"/> (+1 / -1; 0 on the midline).</summary>
            public readonly float Side;
            /// <summary>False when the skeleton has no reference pose for the two bones: the frame is then the
            /// skeleton root's and the rest is the live pose.</summary>
            public readonly bool FromReferencePose;

            public JointFrame(Vector3 forward, Vector3 up, Vector3 lateral, Vector3 restSegment, Quaternion restToLive, float side, bool fromReferencePose)
            {
                Forward = forward; Up = up; Lateral = lateral; RestSegment = restSegment; RestToLive = restToLive;
                Side = side; FromReferencePose = fromReferencePose;
            }

            /// <summary>The lateral axis pointing away from the midline on the joint's own side.</summary>
            public Vector3 LateralOut => Side < 0f ? -Lateral : Lateral;
        }

        /// <summary>The distance between two bones in the reference pose (unscaled); 0 when it is not known. Unlike the
        /// live pose it is a fact of the skeleton: no animation shortens it.</summary>
        internal float ReferenceDistance(string from, string to)
            => referenceBones.TryGetValue(from, out var a) && referenceBones.TryGetValue(to, out var b)
                ? Vector3.Distance(a.Position, b.Position)
                : 0f;

        /// <summary>Reads the reference pose of the skeleton's bones (model space), for the joint frames of the rig
        /// about to be built. Null, or a skeleton without a reference pose: the frames fall back to the root's.</summary>
        internal void CaptureReferencePose(IHostSkeleton? skel)
        {
            referenceBones.Clear();
            if (skel == null || !TryBuildReferenceModelTransforms(skel, out var referenceModel))
                return;

            var count = Math.Min(referenceModel.Length, skel.BoneNameCount);
            for (var i = 0; i < count; i++)
            {
                var name = skel.BoneName(i);
                if (string.IsNullOrEmpty(name) || referenceBones.ContainsKey(name))
                    continue;
                if (!Matrix4x4.Decompose(referenceModel[i], out _, out var rotation, out var position))
                    continue;
                referenceBones[name] = (Quaternion.Normalize(rotation), position);
            }
        }

        /// <summary>A bone's orientation in the reference pose (model space); false when the skeleton gives none.</summary>
        internal bool TryGetReferenceRotation(string bone, out Quaternion rotation)
        {
            var found = referenceBones.TryGetValue(bone, out var reference);
            rotation = reference.Rotation;
            return found;
        }

        /// <summary>The anatomical frame of the joint between <paramref name="bone"/> and its parent body's bone.</summary>
        internal JointFrame ResolveJointFrame(
            string bone,
            string? parentBone,
            Dictionary<string, Quaternion> liveRotations,
            Vector3 segDirWorld,
            Vector3 anchorWorld)
        {
            var modelForward = NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ);
            var modelUp = Vector3.UnitY;
            var modelLateral = NormalizeOrFallback(Vector3.Cross(modelUp, modelForward), Vector3.UnitX);
            var segment = NormalizeOrFallback(segDirWorld, Vector3.UnitY);

            if (parentBone != null &&
                referenceBones.TryGetValue(parentBone, out var parentReference) &&
                referenceBones.TryGetValue(bone, out var boneReference) &&
                liveRotations.TryGetValue(parentBone, out var parentLive) &&
                liveRotations.TryGetValue(bone, out var boneLive))
            {
                // Reference model space -> world, as the parent bone carries it now.
                var carry = Quaternion.Normalize(parentLive * Quaternion.Inverse(parentReference.Rotation));
                var restBone = Quaternion.Normalize(carry * boneReference.Rotation);
                var restToLive = Quaternion.Normalize(boneLive * Quaternion.Inverse(restBone));
                var lateralCoordinate = Vector3.Dot(boneReference.Position, modelLateral);
                framesFromReference++;
                return new JointFrame(
                    Vector3.Normalize(Vector3.Transform(modelForward, carry)),
                    Vector3.Normalize(Vector3.Transform(modelUp, carry)),
                    Vector3.Normalize(Vector3.Transform(modelLateral, carry)),
                    NormalizeOrFallback(Vector3.Transform(segment, Quaternion.Inverse(restToLive)), segment),
                    restToLive,
                    MathF.Abs(lateralCoordinate) < 1e-3f ? 0f : MathF.Sign(lateralCoordinate),
                    fromReferencePose: true);
            }

            // No reference pose for this pair: the skeleton root's own axes (all three, not a flattened facing),
            // and the live pose as the rest.
            var forward = NormalizeOrFallback(Vector3.Transform(modelForward, ctx.RootRotation), modelForward);
            var up = NormalizeOrFallback(Vector3.Transform(modelUp, ctx.RootRotation), modelUp);
            var lateral = NormalizeOrFallback(Vector3.Transform(modelLateral, ctx.RootRotation), modelLateral);
            var rootSide = Vector3.Dot(anchorWorld - ctx.RootPosition, lateral);
            framesFromRoot++;
            return new JointFrame(forward, up, lateral, segment, Quaternion.Identity,
                MathF.Abs(rootSide) < 1e-3f ? 0f : MathF.Sign(rootSide), fromReferencePose: false);
        }

        // A limit must hold the pose the body is handed over in: an animation may pose a joint past its
        // anatomical range, and a limit that starts violated is a spring released on the first step. The limit
        // is opened on that one side by just enough to contain the start (never tightened), so the joint may
        // come back into its range but is not thrown there.
        private const float StartMargin = 0.05f; // ~3 degrees

        /// <summary>A swing limit's angle, opened if the start pose is outside it.</summary>
        internal float ContainStart(string limit, float limitAngle, Vector3 axisA, Vector3 axisB)
        {
            var start = MathF.Acos(Math.Clamp(Vector3.Dot(
                NormalizeOrFallback(axisA, Vector3.UnitY), NormalizeOrFallback(axisB, Vector3.UnitY)), -1f, 1f));
            var needed = MathF.Min(start + StartMargin, MathF.PI - 0.05f);
            if (needed <= limitAngle)
                return limitAngle;
            NoteWidening(limit, needed - limitAngle);
            return needed;
        }

        /// <summary>A twist range, opened if the start twist is outside it.</summary>
        internal void ContainStartTwist(string limit, float startTwist, ref float minimum, ref float maximum)
        {
            if (startTwist - StartMargin < minimum)
            {
                NoteWidening(limit, minimum - (startTwist - StartMargin));
                minimum = startTwist - StartMargin;
            }
            if (startTwist + StartMargin > maximum)
            {
                NoteWidening(limit, startTwist + StartMargin - maximum);
                maximum = startTwist + StartMargin;
            }
        }

        private void NoteWidening(string limit, float by)
        {
            limitsWidened++;
            if (by <= largestWidening) return;
            largestWidening = by;
            largestWideningLimit = limit;
        }

        /// <summary>
        /// The twist a TwistLimit measures between two world-space bases (Z = twist axis, X = zero reference):
        /// basis B is turned by the shortest rotation that lays its Z on A's, and the angle is that of B's X in
        /// A's X/Y plane. The same measurement the solver makes, so a range built around it holds the start pose.
        /// </summary>
        internal static float MeasureTwist(Quaternion basisAWorld, Quaternion basisBWorld)
        {
            var aX = Vector3.Transform(Vector3.UnitX, basisAWorld);
            var aY = Vector3.Transform(Vector3.UnitY, basisAWorld);
            var aZ = Vector3.Transform(Vector3.UnitZ, basisAWorld);
            var bX = Vector3.Transform(Vector3.UnitX, basisBWorld);
            var bZ = Vector3.Transform(Vector3.UnitZ, basisBWorld);

            var alignedBX = bX;
            var axis = Vector3.Cross(bZ, aZ);
            var dot = Math.Clamp(Vector3.Dot(bZ, aZ), -1f, 1f);
            if (axis.LengthSquared() > 1e-12f)
                alignedBX = Vector3.Transform(bX, Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), MathF.Acos(dot)));
            return MathF.Atan2(Vector3.Dot(alignedBX, aY), Vector3.Dot(alignedBX, aX));
        }

        /// <summary>One line per activation: where the joints' frames came from and which limits the start pose
        /// opened.</summary>
        internal void LogJointFrames()
        {
            if (framesFromReference + framesFromRoot == 0)
                return;
            var widened = !settings.RagdollAnatomicalRom
                ? "limits are centred on the start pose"
                : limitsWidened == 0
                ? "the start pose is inside every anatomical limit"
                : $"{limitsWidened} limit(s) opened to hold the start pose, most {largestWidening * 180f / MathF.PI:F0} deg ({largestWideningLimit})";
            log.Info($"[Ragdoll Init] Joint frames: {framesFromReference} from the reference pose, {framesFromRoot} from the skeleton root; " +
                     $"anatomical range of motion {(settings.RagdollAnatomicalRom ? "on" : "off")}; {widened}");
        }

        // Relaxed passive hip axial rotation. Clinical standing values are ~35°/45°
        // (int/ext); deep flexion winds the capsular ligaments and shrinks them further,
        // which the kneecap-facing construction below approximates by making combined
        // flexion+rotation spend the same budget as pure rotation.
        private static readonly float HipInternalRotationCap = D2R(30f);
        private static readonly float HipExternalRotationCap = D2R(45f);

        private readonly List<SwingStressMonitor> swingStressMonitors = new();
        private readonly Dictionary<string, JointLimitStress> stressWorstByBone = new();

        // Each joint's angular motor drives the parent/child relative angular velocity to zero with
        // unlimited force, and a SwingLimit caps the cone the child may swing into — together they make
        // a recoil kick invisible. For a brief window we drop the motor force AND widen the swing limit
        // (keyed by child bone), so the stump actually swings up, then restore both.
        private readonly Dictionary<string, (ConstraintHandle Handle, AngularMotor Original)> angularMotorByBone = new();
        private readonly Dictionary<string, (ConstraintHandle Handle, SwingLimit Original)> swingLimitByBone = new();
        private readonly List<RecoilRelax> recoilRelaxers = new();

        private const float RecoilSwingAngle = 1.7f; // ~97° — wide arc during the recoil window

        /// <summary>
        /// Compute a hinge axis perpendicular to the parent→child segment direction.
        /// For knees: perpendicular to the leg in the horizontal plane (lateral axis).
        /// For elbows: perpendicular to the arm segment.
        /// </summary>
        private Vector3 ComputeHingeAxis(Vector3 segmentDir)
        {
            var segN = Vector3.Normalize(segmentDir);

            // Cross with world up to get a horizontal perpendicular axis
            var hingeAxis = Vector3.Cross(segN, Vector3.UnitY);
            if (hingeAxis.LengthSquared() < 0.001f)
            {
                // Segment is near-vertical — use character's forward direction instead
                var forward = Vector3.Transform(Vector3.UnitZ, ctx.RootRotation);
                hingeAxis = Vector3.Cross(segN, forward);
            }
            // Both crosses can still degenerate (near-vertical segment AND a pitched skeleton
            // transform whose forward is also near-vertical, e.g. a mounted/flying death). Fall
            // back to a fixed horizontal axis rather than normalizing a zero vector into NaN,
            // which would otherwise propagate into the Hinge constraint and trip the NaN guard.
            return NormalizeOrFallback(hingeAxis, Vector3.UnitX);
        }

        internal Vector3 ComputeFallbackBallTwistReference(Vector3 segmentDir)
        {
            var segN = NormalizeOrFallback(segmentDir, Vector3.UnitY);
            var refDir = Vector3.Cross(segN, Vector3.UnitY);
            if (refDir.LengthSquared() < 0.001f)
                refDir = Vector3.Cross(segN, Vector3.UnitX);

            return NormalizeOrFallback(refDir, Vector3.UnitX);
        }

        internal Vector3 ComputeAnatomicalBallTwistReference(Vector3 segmentDir, Vector3 parentSegmentDir)
        {
            var segN = NormalizeOrFallback(segmentDir, Vector3.UnitY);
            var parentN = NormalizeOrFallback(parentSegmentDir, Vector3.UnitY);

            // Prefer the parent's segment projected into the child's twist plane. This makes
            // ball-joint twist limits use an anatomical parent/child frame instead of world up.
            var refDir = ProjectOntoPlane(parentN, segN);
            if (refDir.LengthSquared() < 0.001f)
                return ComputeFallbackBallTwistReference(segN);

            return NormalizeOrFallback(refDir, ComputeFallbackBallTwistReference(segN));
        }

        private Vector3 ComputeAnatomicalHingeAxis(Vector3 parentSegmentDir, Vector3 childSegmentDir)
        {
            var parentN = NormalizeOrFallback(parentSegmentDir, Vector3.UnitY);
            var childN = NormalizeOrFallback(childSegmentDir, Vector3.UnitY);
            var hingeAxis = Vector3.Cross(parentN, childN);

            // Anatomical hinge axes are undefined for near-straight limbs. Keep main's
            // world-up/character-forward fallback in that case.
            if (hingeAxis.LengthSquared() < 0.001f)
                return ComputeHingeAxis(childN);

            var fallbackAxis = ComputeHingeAxis(childN);
            hingeAxis = Vector3.Normalize(hingeAxis);
            if (Vector3.Dot(hingeAxis, fallbackAxis) < 0)
                hingeAxis = -hingeAxis;

            return hingeAxis;
        }

        // The hinges whose frame comes from the reference pose (thigh -> shin -> calf for the upper knee,
        // shin -> calf -> ankle for the lower): profile data.
        private ImmutableArray<HingeFrameTarget> BindPoseHingeTargets => skeletonProfile.HingeFrameTargets;

        internal Dictionary<string, BindPoseHingeFrame> BuildBindPoseHingeFrames(IHostSkeleton skel)
        {
            var result = new Dictionary<string, BindPoseHingeFrame>(StringComparer.Ordinal);
            if (!TryBuildReferenceModelTransforms(skel, out var referenceModel))
                return result;

            foreach (var target in BindPoseHingeTargets)
            {
                var parentIdx = ResolveBoneIndex(skel, target.Parent);
                var boneIdx = ResolveBoneIndex(skel, target.Bone);
                var childIdx = ResolveBoneIndex(skel, target.Child);
                if (parentIdx < 0 || boneIdx < 0 || childIdx < 0 ||
                    parentIdx >= referenceModel.Length || boneIdx >= referenceModel.Length ||
                    childIdx >= referenceModel.Length)
                    continue;

                var parentDirRaw = referenceModel[boneIdx].Translation - referenceModel[parentIdx].Translation;
                var childDirRaw = referenceModel[childIdx].Translation - referenceModel[boneIdx].Translation;
                if (parentDirRaw.LengthSquared() < 1e-8f || childDirRaw.LengthSquared() < 1e-8f)
                    continue;
                var parentDir = Vector3.Normalize(parentDirRaw);
                var childDir = Vector3.Normalize(childDirRaw);

                // Fold direction: the component of the child segment perpendicular to the parent
                // segment, IN THE BIND POSE. Even a near-straight bind pose carries a small natural
                // bend (unlike a death pose, which can be exactly straight), so this is far less
                // prone to the degeneracy that plagued the live-pose Cross(parent,child) attempt.
                var flexionRaw = childDir - parentDir * Vector3.Dot(childDir, parentDir);
                if (flexionRaw.LengthSquared() < 1e-8f)
                    continue; // bind pose is degenerate too (shouldn't happen for knee/ankle)
                var flexion = Vector3.Normalize(flexionRaw);

                var axisRaw = Vector3.Cross(parentDir, flexion);
                if (axisRaw.LengthSquared() < 1e-8f)
                    continue;
                var axis = Vector3.Normalize(axisRaw);

                if (!Matrix4x4.Decompose(referenceModel[boneIdx], out _, out var boneBindRot, out _))
                    continue;
                var inverseBoneBindRot = Quaternion.Inverse(boneBindRot);

                result[target.Bone] = new BindPoseHingeFrame(
                    Vector3.Normalize(Vector3.Transform(axis, inverseBoneBindRot)),
                    Vector3.Normalize(Vector3.Transform(flexion, inverseBoneBindRot)));
            }

            return result;
        }

        /// <summary>
        /// One-time diagnostic (always logs, once per activation): tests whether the profile's shin bone is
        /// really a full knee-to-ankle bone in the skeleton's own bind pose, or a short proximal segment with
        /// most of the visual shin length carried by the calf bone; whether the calf rotates independently of
        /// the shin in the live (death) pose; and — the deciding question — whether that independent
        /// rotation is just axial roll (harmless to a single straight capsule) or a genuine kink (c's
        /// live position departs from the straight line between b and d, i.e. the leg visibly bends
        /// AT c, someplace our single b-to-d capsule can never represent).
        /// </summary>
        internal void LogLegBoneStructureDiagnostics(
            IHostSkeleton skel,
            Dictionary<string, Vector3> boneWorldPositions,
            Dictionary<string, Quaternion> boneWorldRotations)
        {
            if (!TryBuildReferenceModelTransforms(skel, out var referenceModel))
                return;

            var pose = skel.ModelPose;

            foreach (var left in new[] { true, false })
            {
                var side = left ? "l" : "r"; // log text only
                var aIdx = ResolveBoneIndex(skel, skeletonProfile.Landmarks.Thigh.For(left));
                var bIdx = ResolveBoneIndex(skel, skeletonProfile.Landmarks.Shin.For(left));
                var cIdx = ResolveBoneIndex(skel, skeletonProfile.Landmarks.Calf.For(left));
                var dIdx = ResolveBoneIndex(skel, skeletonProfile.Landmarks.Foot.For(left));
                if (aIdx < 0 || bIdx < 0 || cIdx < 0 || dIdx < 0 ||
                    aIdx >= referenceModel.Length || bIdx >= referenceModel.Length ||
                    cIdx >= referenceModel.Length || dIdx >= referenceModel.Length ||
                    cIdx >= skel.BoneCount)
                {
                    log.Info($"[Ragdoll LegDiag] side={side}: one or more of the thigh, shin, calf and foot bones did not resolve.");
                    continue;
                }

                // --- BIND pose: segment lengths ---
                var aBindPos = referenceModel[aIdx].Translation;
                var bBindPos = referenceModel[bIdx].Translation;
                var cBindPos = referenceModel[cIdx].Translation;
                var dBindPos = referenceModel[dIdx].Translation;
                var abLen = Vector3.Distance(aBindPos, bBindPos);
                var bcLen = Vector3.Distance(bBindPos, cBindPos);
                var cdLen = Vector3.Distance(cBindPos, dBindPos);
                var bdLen = Vector3.Distance(bBindPos, dBindPos);

                log.Info($"[Ragdoll LegDiag] side={side} BIND lengths: thigh(a->b)={abLen:F3}m " +
                         $"b->c={bcLen:F3}m c->d={cdLen:F3}m (b->c is {(bcLen / MathF.Max(0.0001f, bcLen + cdLen)) * 100f:F0}% of the b..d span) " +
                         $"b->d(direct)={bdLen:F3}m");

                // --- Live (death-pose) rotation drift of c relative to b ---
                if (!Matrix4x4.Decompose(referenceModel[bIdx], out _, out var bBindRot, out _) ||
                    !Matrix4x4.Decompose(referenceModel[cIdx], out _, out var cBindRot, out _))
                {
                    log.Info($"[Ragdoll LegDiag] side={side}: could not decompose bind rotation for b/c.");
                    continue;
                }
                var bindRelative = Quaternion.Normalize(Quaternion.Inverse(bBindRot) * cBindRot);

                if (!boneWorldPositions.TryGetValue(skeletonProfile.Landmarks.Thigh.For(left), out var aLivePos) ||
                    !boneWorldPositions.TryGetValue(skeletonProfile.Landmarks.Shin.For(left), out var bLivePos) ||
                    !boneWorldPositions.TryGetValue(skeletonProfile.Landmarks.Foot.For(left), out var dLivePos) ||
                    !boneWorldRotations.TryGetValue(skeletonProfile.Landmarks.Shin.For(left), out var bLiveWorldRot))
                {
                    log.Info($"[Ragdoll LegDiag] side={side}: a/b/d not in live pose maps (unexpected).");
                    continue;
                }
                ref var cMt = ref pose[cIdx];
                var cLiveModelPos = new Vector3(cMt.Translation.X, cMt.Translation.Y, cMt.Translation.Z);
                var cLivePos = ctx.ModelToWorld(cLiveModelPos);
                var cLiveModelRot = new Quaternion(cMt.Rotation.X, cMt.Rotation.Y, cMt.Rotation.Z, cMt.Rotation.W);
                var cLiveWorldRot = ctx.ModelRotToWorld(cLiveModelRot);

                var liveRelative = Quaternion.Normalize(Quaternion.Inverse(bLiveWorldRot) * cLiveWorldRot);
                var drift = Quaternion.Normalize(Quaternion.Inverse(bindRelative) * liveRelative);
                var driftAngle = 2f * MathF.Acos(Math.Clamp(MathF.Abs(drift.W), -1f, 1f)) * (180f / MathF.PI);

                // --- The deciding measurement: does c's LIVE position sit on the straight line from
                // b to d (a roll-only difference — our single capsule is still fine), or does it
                // bulge off that line (a real kink — the leg visibly bends at c) ---
                var vecAB = Vector3.Normalize(bLivePos - aLivePos);
                var vecBC = cLivePos - bLivePos;
                var vecBD = dLivePos - bLivePos;
                var vecCD = dLivePos - cLivePos;
                var bcLenLive = vecBC.Length();
                var cdLenLive = vecCD.Length();
                var bendAtB = bcLenLive > 1e-5f
                    ? MathF.Acos(Math.Clamp(Vector3.Dot(vecAB, vecBC / bcLenLive), -1f, 1f)) * (180f / MathF.PI)
                    : float.NaN;
                var bendAtC = bcLenLive > 1e-5f && cdLenLive > 1e-5f
                    ? MathF.Acos(Math.Clamp(Vector3.Dot(vecBC / bcLenLive, vecCD / cdLenLive), -1f, 1f)) * (180f / MathF.PI)
                    : float.NaN;

                // Perpendicular distance from c to the line through b and d.
                float kinkOffset;
                if (vecBD.LengthSquared() > 1e-8f)
                {
                    var bdDir = Vector3.Normalize(vecBD);
                    var along = Vector3.Dot(vecBC, bdDir);
                    var closest = bLivePos + bdDir * along;
                    kinkOffset = Vector3.Distance(cLivePos, closest);
                }
                else
                {
                    kinkOffset = float.NaN;
                }

                log.Info($"[Ragdoll LegDiag] side={side} LIVE: rotation drift of c vs rigidly-following b " +
                         $"= {driftAngle:F1}°; bend AT b (thigh vs b->c) = {bendAtB:F1}°; " +
                         $"bend AT c (b->c vs c->d) = {bendAtC:F1}°; c's offset from the straight b-d line = {kinkOffset * 100f:F1}cm " +
                         $"(b->c={bcLenLive:F3}m, c->d={cdLenLive:F3}m live)");
            }
        }

        // The hand-off bend from which an elbow's hinge axis starts to turn towards the plane the arm is bent
        // in, and the bend from which it is that plane's. Over 970 hand-off elbows of 97 recordings the two
        // axes agree within 2 degrees from a bend of 10 degrees on (within 4 from 6 to 10) wherever the pose is
        // a plain flexion; under 6 degrees the bend plane is noise (up to 14 degrees off, and which side of
        // straight the pose is on is the reference's to say).
        private const float ElbowBendPlaneFrom = 6f * MathF.PI / 180f;
        private const float ElbowBendPlaneFull = 15f * MathF.PI / 180f;

        /// <summary>
        /// The elbow's hinge axis: the normal of the plane the arm is bent in at hand-off,
        /// Cross(upper arm, forearm), so the bend the body is handed over with is flexion about the axis and
        /// the forearm can swing all the way to straight. <paramref name="referenceAxis"/> (from the reference
        /// pose's hinge frame, or from the profile) is used for a nearly straight arm, whose bend has no
        /// plane; between ElbowBendPlaneFrom and ElbowBendPlaneFull the axis turns from one to the other
        /// about the forearm, so it is perpendicular to the forearm throughout and nothing snaps on the first
        /// step.
        ///
        /// Neither bone's own frame can say where the axis is. An animation turns the forearm bone about
        /// more than the hinge (pronation; a roll that belongs to the shoulder), so a reference axis carried
        /// by the forearm is still perpendicular to the forearm but no longer to the upper arm: at 42 degrees
        /// from it the forearm could only circle the upper arm, 48 degrees away, and never came closer. The
        /// same axis carried by the upper arm left that forearm 45 degrees out of the hinge plane, to be
        /// thrown into it on the first step.
        /// </summary>
        internal Vector3 ResolveElbowHingeAxis(Vector3 referenceAxis, Vector3 parentSegmentDir, Vector3 childSegmentDir)
        {
            var forearm = NormalizeOrFallback(childSegmentDir, Vector3.UnitY);
            var upperArm = NormalizeOrFallback(parentSegmentDir, Vector3.UnitY);
            var reference = NormalizeOrFallback(ProjectOntoPlane(referenceAxis, forearm), referenceAxis);

            var planeNormal = Vector3.Cross(upperArm, forearm);
            var bend = MathF.Atan2(planeNormal.Length(), Vector3.Dot(upperArm, forearm));
            if (bend <= ElbowBendPlaneFrom || planeNormal.LengthSquared() < 1e-10f)
                return reference;
            var bendPlaneAxis = Vector3.Normalize(planeNormal);
            if (bend >= ElbowBendPlaneFull)
                return bendPlaneAxis;

            // Both axes are perpendicular to the forearm: turn the reference towards the bend plane's about it.
            var t = (bend - ElbowBendPlaneFrom) / (ElbowBendPlaneFull - ElbowBendPlaneFrom);
            var weight = t * t * (3f - 2f * t);
            var turn = MathF.Atan2(
                Vector3.Dot(Vector3.Cross(reference, bendPlaneAxis), forearm), Vector3.Dot(reference, bendPlaneAxis));
            return NormalizeOrFallback(
                Vector3.Transform(reference, Quaternion.CreateFromAxisAngle(forearm, turn * weight)), reference);
        }

        internal Vector3 ComputeProfileHingeAxis(SkeletonBoneRole role, Vector3 parentSegmentDir, Vector3 childSegmentDir, Quaternion childBodyRot, Vector3 anatomicalForward)
        {
            var childN = NormalizeOrFallback(childSegmentDir, Vector3.UnitY);
            var parentN = NormalizeOrFallback(parentSegmentDir, Vector3.UnitY);

            // Tier B — anatomy fixes the hinge axis AND its sign.
            //
            // Cross(parentSegment, foldDirection) is perpendicular to both: it is the medial-lateral axis a
            // knee actually turns about. And by construction Cross(axis, parentSegment) comes straight back
            // out as the fold direction — which is precisely the vector ComputeHingeForward hands to the
            // SwingLimit. So the axis and the limit's reference cannot disagree with each other, whatever
            // pose the body died in.
            //
            // This is the piece the previous anatomical axis was missing. It got the LINE right — a stable
            // character left-right axis, instead of Cross(parent, child), which is degenerate for a limb
            // that happens to be straight — and then deliberately took its SIGN from the legacy axis. For a
            // straight leg the legacy axis falls back to Cross(vertical shin, character forward), whose fold
            // direction points FORWARD. The axis was right and it was wired to the wrong sign, which is
            // exactly why switching it on bent every knee the wrong way. It was never the wrong idea.
            var flexion = ComputeAnatomicalFlexionDirection(role, parentN, anatomicalForward);
            if (flexion.HasValue)
            {
                var axis = Vector3.Cross(parentN, flexion.Value);
                if (axis.LengthSquared() > 0.001f)
                    return Vector3.Normalize(axis);
            }

            if (role == SkeletonBoneRole.Knee || role == SkeletonBoneRole.Elbow)
            {
                var frameAxis = ProjectOntoPlane(Vector3.Transform(Vector3.UnitX, childBodyRot), childN);
                if (frameAxis.LengthSquared() > 0.001f)
                {
                    var axis = Vector3.Normalize(frameAxis);
                    var anatomical = ComputeAnatomicalHingeAxis(parentSegmentDir, childN);
                    if (Vector3.Dot(axis, anatomical) < 0)
                        axis = -axis;
                    return axis;
                }
            }

            return ComputeAnatomicalHingeAxis(parentSegmentDir, childN);
        }

        /// <summary>
        /// Which way this joint folds — read off the body, not off the pose it died in.
        ///
        /// A knee folds the shin BACKWARD. An elbow folds the forearm FORWARD. Relative to the character
        /// those are simply facts, and they have nothing whatever to do with whether the corpse was
        /// standing, kneeling or mid-stride at the moment physics took over.
        ///
        /// The rig was reading them off the pose regardless. ComputeHingeForward decided its sign with
        ///
        ///     if (Dot(forward, childSegment) &lt; 0) forward = -forward;
        ///
        /// which points the fold wherever the limb HAPPENED to be leaning. On a straight leg the shin is
        /// perpendicular to that vector, the dot product is ~0, and the sign falls out of floating-point
        /// noise — independently for each leg, which is why one knee would bend sideways and the other
        /// forward. Whichever leg lost the coin toss had its swing limit treat normal flexion as
        /// hyperextension and locked. Activate from a kneel instead and the fold direction came out right,
        /// because the shin really was leaning back. That is the whole of "the stiffness depends on the
        /// death pose".
        ///
        /// "Backward" and "forward" are the parent bone's own (<paramref name="anatomicalForward"/>: the joint
        /// frame's forward, JointFrame.Forward), not the character's facing. A facing is a direction on the
        /// ground: it says nothing about which way a thigh's front points once the body is lying or falling.
        ///
        /// Null when the limb happens to lie along the fold direction and the projection is degenerate, so
        /// the caller can fall back.
        /// </summary>
        private Vector3? ComputeAnatomicalFlexionDirection(SkeletonBoneRole role, Vector3 parentSegmentDir, Vector3 anatomicalForward)
        {
            if (role != SkeletonBoneRole.Knee && role != SkeletonBoneRole.Elbow) return null;

            var forward = NormalizeOrFallback(anatomicalForward, Vector3.UnitZ);
            var fold = role == SkeletonBoneRole.Knee ? -forward : forward;

            // Perpendicular to the parent segment, because that is the frame the SwingLimit measures in.
            var projected = ProjectOntoPlane(fold, NormalizeOrFallback(parentSegmentDir, Vector3.UnitY));
            if (projected.LengthSquared() < 0.001f)
                return null;

            return Vector3.Normalize(projected);
        }

        /// <summary>The direction the child limb swings toward as the joint flexes — the SwingLimit's
        /// reference on the parent body.</summary>
        internal Vector3 ComputeHingeForward(SkeletonBoneRole role, Vector3 hingeAxis, Vector3 parentSegmentDir, Vector3 childSegmentDir, Vector3 anatomicalForward)
        {
            var parentN = NormalizeOrFallback(parentSegmentDir, Vector3.UnitY);

            // Anatomy first. Which way a knee folds is a fact about the body.
            var flexion = ComputeAnatomicalFlexionDirection(role, parentN, anatomicalForward);
            if (flexion.HasValue)
                return flexion.Value;

            var childN = NormalizeOrFallback(childSegmentDir, Vector3.UnitY);
            var forward = Vector3.Cross(hingeAxis, parentN);
            if (forward.LengthSquared() < 0.001f)
                forward = ProjectOntoPlane(childN, hingeAxis);

            forward = NormalizeOrFallback(forward, childN);

            // The legacy sign: point the fold wherever the limb is leaning. This IS the pose dependence,
            // kept only for joints anatomy has nothing to say about.
            if (Vector3.Dot(forward, childN) < 0)
                forward = -forward;

            return forward;
        }

        internal void AddAnatomicalHingeFoldStop(
            BodyHandle childHandle,
            BodyHandle parentHandle,
            BodyReference childBodyRef,
            BodyReference parentBodyRef,
            RagdollBoneDef boneDef,
            Vector3 hingeAxisWorld,
            Vector3 parentSegDir,
            Vector3 segDirWorld,
            SpringSettings limitSpring,
            float? foldCapOverride = null)
        {
            if (simulation == null)
                return;
            // foldCapOverride (Tier C) lets the anatomical ROM drive the max-fold cap; when it is
            // supplied we honour it even if SwingMinLimit was 0/disabled for this bone.
            if (foldCapOverride == null && (boneDef.SwingMinLimit <= 0 || boneDef.SwingMinLimit >= MathF.PI))
                return;

            // Measure the true anatomical bend angle (angle between child and parent segment dirs).
            // This is pose-independent: 0° = straight, 90° = ORZ-bent, up to 180° = folded back.
            var initBendAngle = MathF.Acos(Math.Clamp(
                Vector3.Dot(Vector3.Normalize(segDirWorld), Vector3.Normalize(parentSegDir)), -1f, 1f));

            // Set the fold stop limit to max(SwingMinLimit, initBend + buffer) so it never fires
            // at the initial pose — even from ORZ (90°) — but still protects against hyper-flexion.
            // Straight init: max(43°, 0°+15°) = 43°   — normal anatomical protection.
            // ORZ init:      max(43°, 90°+15°) = 105°  — fires only at extreme over-bending.
            const float foldBuffer = 0.26f; // ~15°
            var foldFloor = foldCapOverride ?? boneDef.SwingMinLimit;
            var foldStopMaxAngle = MathF.Max(foldFloor, initBendAngle + foldBuffer);
            foldStopMaxAngle = MathF.Min(foldStopMaxAngle, MathF.PI - 0.05f);

            // Both axes use segment directions so the constraint measures the actual anatomical
            // bend angle, not a pose-derived reference that can flip between init poses.
            var shinAxisLocalChild = Vector3.Normalize(Vector3.Transform(
                segDirWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)));
            var thighAxisLocalParent = Vector3.Normalize(Vector3.Transform(
                parentSegDir, Quaternion.Inverse(parentBodyRef.Pose.Orientation)));

            simulation.Solver.Add(childHandle, parentHandle,
                new SwingLimit
                {
                    AxisLocalA = shinAxisLocalChild,
                    AxisLocalB = thighAxisLocalParent,
                    MaximumSwingAngle = foldStopMaxAngle,
                    SpringSettings = limitSpring,
                });

            if (settings.RagdollVerboseLog)
                log.Info($"[Ragdoll Constraint] '{boneDef.Name}' fold stop: initBend={initBendAngle * 180f / MathF.PI:F1}° limit={foldStopMaxAngle * 180f / MathF.PI:F1}°");
        }

        /// <summary>
        /// The knee's passive rest: a servo about the hinge axis that pulls the joint towards its rest
        /// angle (straight). A no-op for every other joint, the elbow included (HasPassiveHingeRest).
        /// </summary>
        internal void AddAnatomicalHingeRestBias(
            BodyHandle childHandle,
            BodyHandle parentHandle,
            BodyReference childBodyRef,
            BodyReference parentBodyRef,
            RagdollBoneDef boneDef,
            Vector3 hingeAxisWorld,
            Vector3 parentSegDir,
            Vector3 segDirWorld)
        {
            if (!HasPassiveHingeRest(skeletonProfile, boneDef.AnatomicalRole, boneDef.Name) ||
                boneDef.HingeRestSpringFreq <= 0 ||
                boneDef.HingeRestMaxForce <= 0 ||
                simulation == null)
                return;

            var childBasis = CreateTwistBasis(hingeAxisWorld, segDirWorld);
            var parentBasis = CreateTwistBasis(hingeAxisWorld, parentSegDir);

            var initBendCos = Vector3.Dot(Vector3.Normalize(segDirWorld), Vector3.Normalize(parentSegDir));
            var initBendDeg = MathF.Acos(Math.Clamp(initBendCos, -1f, 1f)) * (180f / MathF.PI);
            if (settings.RagdollVerboseLog)
                log.Info($"[Ragdoll Constraint] '{boneDef.Name}' hinge rest init bend={initBendDeg:F1}° (0=straight, 90=ORZ)");

            simulation.Solver.Add(childHandle, parentHandle,
                new TwistServo
                {
                    LocalBasisA = Quaternion.Normalize(Quaternion.Inverse(childBodyRef.Pose.Orientation) * childBasis),
                    LocalBasisB = Quaternion.Normalize(Quaternion.Inverse(parentBodyRef.Pose.Orientation) * parentBasis),
                    TargetAngle = boneDef.HingeRestAngle,
                    SpringSettings = new SpringSettings(boneDef.HingeRestSpringFreq, 0.8f),
                    ServoSettings = new ServoSettings(10.0f, 0f, boneDef.HingeRestMaxForce),
                });

            if (settings.RagdollVerboseLog)
                log.Info($"[Ragdoll Constraint] '{boneDef.Name}' passive hinge rest: angle={boneDef.HingeRestAngle:F2} freq={boneDef.HingeRestSpringFreq:F2} force={boneDef.HingeRestMaxForce:F2}");
        }

        /// <summary>A range of motion whose four swing caps are (nearly) equal: a cone, not a shape.</summary>
        internal static bool IsSymmetricSwing(in JointRom rom)
        {
            var maxCap = MathF.Max(MathF.Max(rom.FlexionMax, rom.ExtensionMax),
                                   MathF.Max(rom.AbductionMax, rom.AdductionMax));
            var minCap = MathF.Min(MathF.Min(rom.FlexionMax, rom.ExtensionMax),
                                   MathF.Min(rom.AbductionMax, rom.AdductionMax));
            return maxCap - minCap < 0.12f;
        }

        /// <summary>
        /// Tier C (swing) — directional anatomical limits for ball joints (hips, shoulders, the
        /// spine chain). Expresses per-direction tilt caps a symmetric cone cannot: each
        /// direction d with cap θ becomes one SwingLimit between the child segment axis and
        /// −d with MaximumSwingAngle = 90° + θ ("stay at least 90°−θ away from d").
        /// Near-unbounded directions (90°+θ ≈ 180°) are skipped — the widened bounding cone
        /// owns those. The directions are the joint frame's (the parent bone's own forward and
        /// lateral axes, see JointFrame), baked into the parent body's local frame; lateral-out is
        /// the side of the midline the joint sits on in the reference pose. A cap the start pose is
        /// already past is opened to hold it (ContainStart).
        /// </summary>
        internal void AddDirectionalSwingLimits(
            string boneName,
            BodyHandle childHandle,
            BodyHandle parentHandle,
            BodyReference childBodyRef,
            BodyReference parentBodyRef,
            Vector3 segDirWorld,
            in JointFrame frame,
            JointRom rom,
            SpringSettings coneSpring,
            SpringSettings capSpring)
        {
            if (simulation == null)
                return;

            var forward = frame.Forward;
            var lateralOut = frame.LateralOut;

            var axisChildLocal = Vector3.Normalize(Vector3.Transform(
                segDirWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)));

            // Symmetric ROM (the spine chain: 15/15/15/15, neck ~45): the intersection of the
            // four directional caps IS a cone around the segment's rest direction on its parent —
            // emit ONE constraint instead of four.
            if (IsSymmetricSwing(rom))
            {
                var maxCap = MathF.Max(MathF.Max(rom.FlexionMax, rom.ExtensionMax),
                                       MathF.Max(rom.AbductionMax, rom.AdductionMax));
                var neutralCap = maxCap;
                maxCap = ContainStart($"{boneName} cone", maxCap, segDirWorld, frame.RestSegment);
                var neutralLocalParent = Vector3.Normalize(Vector3.Transform(
                    frame.RestSegment, Quaternion.Inverse(parentBodyRef.Pose.Orientation)));

                AddRecoverableSwing(boneName, childHandle, parentHandle, neutralCap, new SwingLimit
                {
                    AxisLocalA = axisChildLocal,
                    AxisLocalB = neutralLocalParent,
                    MaximumSwingAngle = maxCap,
                    SpringSettings = coneSpring,
                });

                swingStressMonitors.Add(new SwingStressMonitor
                {
                    Bone = boneName,
                    Child = childHandle,
                    Parent = parentHandle,
                    AxisLocalChild = axisChildLocal,
                    AxisLocalParent = neutralLocalParent,
                    LimitAngle = maxCap,
                });

                if (settings.RagdollVerboseLog)
                    log.Info($"[Ragdoll ROM] '{boneName}' symmetric anatomical cone: {maxCap * 180f / MathF.PI:F0}°");
                return;
            }

            AddCap(forward, rom.FlexionMax, "flex");
            AddCap(-forward, rom.ExtensionMax, "ext");
            AddCap(lateralOut, rom.AbductionMax, "abd");
            AddCap(-lateralOut, rom.AdductionMax, "add");

            // Diagonal caps: four cardinal caps alone leave the 45°-azimuth corners
            // inflated — round the box toward the real elliptical envelope.
            var diag = 1f / MathF.Sqrt(2f);
            AddCap((forward + lateralOut) * diag, (rom.FlexionMax + rom.AbductionMax) * 0.5f, "flex-abd");
            AddCap((forward - lateralOut) * diag, (rom.FlexionMax + rom.AdductionMax) * 0.5f, "flex-add");
            AddCap((-forward + lateralOut) * diag, (rom.ExtensionMax + rom.AbductionMax) * 0.5f, "ext-abd");
            AddCap((-forward - lateralOut) * diag, (rom.ExtensionMax + rom.AdductionMax) * 0.5f, "ext-add");

            void AddCap(Vector3 dir, float tilt, string label)
            {
                var max = MathF.PI / 2f + tilt;
                if (max >= MathF.PI - 0.15f)
                    return; // effectively unbounded — the cone backstop covers it
                max = ContainStart($"{boneName} {label}", max, segDirWorld, -dir);

                var oppositeLocalParent = Vector3.Normalize(Vector3.Transform(
                    -dir, Quaternion.Inverse(parentBodyRef.Pose.Orientation)));

                AddRecoverableSwing(boneName, childHandle, parentHandle, MathF.PI / 2f + tilt, new SwingLimit
                {
                    AxisLocalA = axisChildLocal,
                    AxisLocalB = oppositeLocalParent,
                    MaximumSwingAngle = max,
                    SpringSettings = capSpring,
                });

                swingStressMonitors.Add(new SwingStressMonitor
                {
                    Bone = boneName,
                    Child = childHandle,
                    Parent = parentHandle,
                    AxisLocalChild = axisChildLocal,
                    AxisLocalParent = oppositeLocalParent,
                    LimitAngle = max,
                });

                if (settings.RagdollVerboseLog)
                    log.Info($"[Ragdoll ROM] '{boneName}' directional swing '{label}': tilt cap={tilt * 180f / MathF.PI:F0}° (swing max={max * 180f / MathF.PI:F0}°)");
            }
        }

        /// <summary>
        /// Tier C (swing) — hip axial-rotation caps that survive any flexion angle.
        /// Constrain the KNEECAP-FACING axis (⊥ femur, anterior at rest) instead: internal
        /// rotation sweeps it medially and external laterally, while pure flexion rotates
        /// it inside the sagittal plane and never touches these caps.
        /// </summary>
        internal void AddKneecapFacingLimits(
            string boneName,
            BodyHandle childHandle,
            BodyHandle parentHandle,
            BodyReference childBodyRef,
            BodyReference parentBodyRef,
            in JointFrame frame,
            SpringSettings spring)
        {
            if (simulation == null)
                return;

            // The kneecap axis is a fact about the femur: in the joint's rest pose it is the frame's forward
            // made perpendicular to the femur's rest direction, and it turns with the femur from there. So a
            // thigh the hand-off pose has already rotated has used that much of its budget (a pose past the
            // budget opens the cap to hold it, ContainStart).
            var femurRest = frame.RestSegment;
            var kneecapRest = frame.Forward - femurRest * Vector3.Dot(frame.Forward, femurRest);
            if (kneecapRest.LengthSquared() < 0.01f)
                return; // a femur that rests along the body's forward axis has no kneecap direction
            var kneecapFwd = Vector3.Normalize(Vector3.Transform(Vector3.Normalize(kneecapRest), frame.RestToLive));

            var lateralOut = frame.LateralOut;

            var kneecapLocalChild = Vector3.Normalize(Vector3.Transform(
                kneecapFwd, Quaternion.Inverse(childBodyRef.Pose.Orientation)));

            AddCap(-lateralOut, HipInternalRotationCap, "int-rot");
            AddCap(lateralOut, HipExternalRotationCap, "ext-rot");

            void AddCap(Vector3 dir, float tilt, string label)
            {
                var max = ContainStart($"{boneName} {label}", MathF.PI / 2f + tilt, kneecapFwd, -dir);
                var oppositeLocalParent = Vector3.Normalize(Vector3.Transform(
                    -dir, Quaternion.Inverse(parentBodyRef.Pose.Orientation)));

                AddRecoverableSwing(boneName, childHandle, parentHandle, MathF.PI / 2f + tilt, new SwingLimit
                {
                    AxisLocalA = kneecapLocalChild,
                    AxisLocalB = oppositeLocalParent,
                    MaximumSwingAngle = max,
                    SpringSettings = spring,
                });

                swingStressMonitors.Add(new SwingStressMonitor
                {
                    Bone = boneName,
                    Child = childHandle,
                    Parent = parentHandle,
                    AxisLocalChild = kneecapLocalChild,
                    AxisLocalParent = oppositeLocalParent,
                    LimitAngle = max,
                });

                if (settings.RagdollVerboseLog)
                    log.Info($"[Ragdoll ROM] '{boneName}' kneecap-facing '{label}': cap={tilt * 180f / MathF.PI:F0}°");
            }
        }


        // === Biomechanics: the elbow ===================================================================================
        //
        // The elbow as the knee is built (Ragdoll.BioKnee.cs): its flexion is the angle about the reference pose's elbow
        // axis as the upper arm carries it (perpendicular to the upper arm and to the forward fold), within the profile's
        // range (else -5..145 degrees), and the forearm's lean off that plane stays at the reference pose's carrying angle
        // within a small slack. All four are bounds on the forearm's direction (SwingLimit half-spaces, so the flexion
        // bounds read the in-plane angle alone, whatever the lean), admitted at the start pose and closing as a ratchet
        // (StepBioKnee). There is no hinge constraint: an animation hands the forearm over out of the reference plane
        // (its roll split between the two bones' frames: 45 degrees in one recording), and a hinge about the reference
        // axis would throw it in on the first step; the lean bounds admit it and close as the forearm comes back.
        // Pronation and supination: the stop about the reference pose (TryAddForearmTwist). The stops' stiffness comes from
        // the load (BioKneeGeometry.StopFrequency: the body's weight at 0.1 m, held to 3 degrees, the load of a body held
        // by the wrist with the elbow bent).

        /// <summary>
        /// Biomechanics: the elbow's bounds about the reference pose in place of the hinge, its walls and fold stop. False
        /// (nothing added) without Biomechanics or a reference pose for both bones; the caller then builds its own elbow.
        /// </summary>
        internal bool AddBioElbow(string bone, BodyHandle child, BodyHandle parent)
        {
            if (!settings.Biomechanics || ctx.IsGeneric || simulation is not { } sim) return false;
            var parentIndex = ctx.Bodies.FindIndex(b => b.BodyHandle.Value == parent.Value);
            if (parentIndex < 0 ||
                !TryModelToBody(ctx.Bodies[parentIndex].Name, out var upperToBody, out var upperAxis) ||
                !TryModelToBody(bone, out _, out var forearmAxis))
                return false;
            // The axis: perpendicular to the upper arm and to the forward fold (the knee's construction with the fold
            // forward instead of backward).
            var n = BioKneeGeometry.KneeAxis(upperAxis, -ModelForward);
            if (n == Vector3.Zero || !BioKneeGeometry.Frame(n, upperAxis, out var t0, out var f0)) return false;

            // The range: the profile's elbow, else -5..145 degrees.
            float flexion = DegreesToRadians(145f), hyperextension = DegreesToRadians(5f);
            if (TryGetAnatomicalRom(skeletonProfile, bone, out var rom) && rom.FlexionMax > 0)
                (flexion, hyperextension) = (rom.FlexionMax, rom.ExtensionMax);
            var lo = -hyperextension;
            var hi = flexion;

            var upperBody = sim.Bodies.GetBodyReference(parent);
            var forearmBody = sim.Bodies.GetBodyReference(child);
            var toWorld = Quaternion.Normalize(upperBody.Pose.Orientation * upperToBody);
            var nWorld = Vector3.Transform(n, toWorld);
            var inverseMoment = InverseMoment(upperBody, nWorld) + InverseMoment(forearmBody, nWorld);
            var mass = ctx.TotalMass > 0 ? ctx.TotalMass : RagdollTuning.BodyMass;
            var substepRate = Math.Max(1, sim.Solver.SubstepCount) / FixedTimestep;
            var frequency = BioKneeGeometry.StopFrequency(mass, inverseMoment, substepRate);
            var spring = new SpringSettings(frequency, BioKneeGeometry.StopDamping);

            // The carrying angle: the reference forearm's lean off the elbow's plane.
            var lean = BioKneeGeometry.Lean(forearmAxis, n);
            var opened = 0;
            opened += AddBioKneeBound(sim, child, parent, upperToBody, BioKneeGeometry.Fold(t0, f0, lo + MathF.PI / 2), MathF.PI / 2, spring);
            opened += AddBioKneeBound(sim, child, parent, upperToBody, BioKneeGeometry.Fold(t0, f0, hi - MathF.PI / 2), MathF.PI / 2, spring);
            opened += AddBioKneeBound(sim, child, parent, upperToBody, n, MathF.PI / 2 - lean + BioKneeGeometry.SidewaysSlack, spring);
            opened += AddBioKneeBound(sim, child, parent, upperToBody, -n, MathF.PI / 2 + lean + BioKneeGeometry.SidewaysSlack, spring);

            var forearmNow = Vector3.Transform(Vector3.UnitY, forearmBody.Pose.Orientation);
            var theta = BioKneeGeometry.Theta(forearmNow, Vector3.Transform(t0, toWorld), Vector3.Transform(f0, toWorld));
            var leanNow = BioKneeGeometry.Lean(forearmNow, nWorld) - lean;
            var k = (2 * MathF.PI * frequency) * (2 * MathF.PI * frequency) / inverseMoment;
            log.Info($"Biomechanics elbow {bone}: range {Deg(lo):F0}..{Deg(hi):F0} deg, carrying angle {Deg(lean):F1} deg, " +
                     $"reference bend {Deg(BioKneeGeometry.Theta(forearmAxis, t0, f0)):F1} deg; start {Deg(theta):F1} deg lean {Deg(leanNow):F1} deg, " +
                     $"{opened} bound(s) opened; stops {frequency:F0} Hz on I={1 / inverseMoment:F4} kg m2 (k {k:F0} N m/rad)");
            return true;
        }
        // === Biomechanics: axial rotation stops measured from the reference pose ======================================
        //
        // A TwistLimit measures the twist of its parent basis B against its child basis A after laying B's Z on A's by the
        // shortest rotation (MeasureTwist): with B the child's basis as it sits on the parent in the reference pose, that is
        // the swing-twist split of the joint's rotation from the reference pose, the twist about the child's axis, singular
        // only at a swing of 180 degrees. Its correction acts about the bisector of the two Z axes, though (BepuPhysics' twist
        // jacobian), which leaves the child's axis as the swing grows (at the elbow's 140 degrees of flexion it is 70 degrees
        // off the forearm): that is why a twist limit "degenerates" at large swing. So every step B is laid on A's Z (the same
        // shortest rotation, which does not change the measured twist) and the limit acts about the child's own axis at any
        // swing.
        //
        // The zero is the reference pose in the model space of both bodies (TryModelToBody, the frames the passive walls
        // measure in: Ragdoll.Shoulder.cs StepForearm, Ragdoll.PassiveJoints.cs StepHipRotation), so the stop and the wall
        // measure one coordinate. They count it with opposite signs (MeasureTwist is the parent's turn on the child, the walls
        // the child's on the parent), hence a wall range [lo, hi] is the stop's [-hi, -lo]. A start pose past the range opens
        // it (ContainStartTwist), and the opened side closes as a ratchet as the joint comes back (PassiveTissue.Tighten*).
        private sealed class ReferenceTwist
        {
            public ConstraintHandle Handle;
            public TwistLimit Limit;
            public BodyHandle Child, Parent;
            public Quaternion ZeroLocalB;          // the child's reference basis on the parent, in the parent body's frame
            public float Min, Max, OpenedMin, OpenedMax;
        }

        private readonly List<ReferenceTwist> referenceTwists = new();

        /// <summary>
        /// Biomechanics: the forearm's pronation and supination as a hard stop about the forearm, from the reference pose,
        /// over the profile's axial range of the elbow (else 80 degrees each way), agreeing with the passive wall of
        /// Ragdoll.Shoulder.cs. Its stiffness comes from the load, as the elbow's bounds' (the body's weight at 0.1 m held
        /// to 3 degrees, capped at half the substep rate). False (nothing added) without Biomechanics or a reference pose
        /// for both bones; the caller then builds its own limit.
        /// </summary>
        internal bool TryAddForearmTwist(string bone, BodyHandle child, BodyHandle parent, Vector3 hingeAxisWorld)
        {
            if (!settings.Biomechanics || ctx.IsGeneric) return false;
            float lo = -DefaultForearmAxial * MathF.PI / 180f, hi = DefaultForearmAxial * MathF.PI / 180f;
            if (TryGetAnatomicalRom(skeletonProfile, bone, out var rom) && rom.AxialMax > rom.AxialMin)
                (lo, hi) = (rom.AxialMin, rom.AxialMax);
            return TryAddReferenceTwist($"{bone} pronation", child, parent, hingeAxisWorld, -hi, -lo, null);
        }

        /// <summary>
        /// Biomechanics: the hip's axial rotation as a hard stop about the femur, from the reference pose, over the profile's
        /// axial range of the hip (else 45 degrees each way), the range of the passive wall of Ragdoll.PassiveJoints.cs
        /// (StepHipRotation). The kneecap-facing caps bound only the kneecap's sideways lean and admit a kneecap turned to
        /// face backwards; this stops the turn itself, at any flexion.
        /// </summary>
        internal void AddHipRotationStop(string bone, BodyHandle child, BodyHandle parent, in JointFrame frame, SpringSettings spring)
        {
            if (!settings.Biomechanics || ctx.IsGeneric || !frame.FromReferencePose) return;
            float lo = -DefaultHipRotation * MathF.PI / 180f, hi = DefaultHipRotation * MathF.PI / 180f;
            if (TryGetAnatomicalRom(skeletonProfile, bone, out var rom) && rom.AxialMax > rom.AxialMin)
                (lo, hi) = (rom.AxialMin, rom.AxialMax);
            TryAddReferenceTwist($"{bone} rotation", child, parent, frame.Forward, -hi, -lo, spring);
        }

        // The stop of one joint: the child's basis (Z its capsule axis, X a reference direction across it) and the same
        // model-space basis on the parent are equal in the reference pose. Without a spring, its stiffness comes from the
        // load (BioKneeGeometry.StopFrequency, the elbow's: the body's weight at 0.1 m held to 3 degrees) on the two
        // bodies' moment about the child's axis.
        private bool TryAddReferenceTwist(string name, BodyHandle child, BodyHandle parent, Vector3 referenceWorld,
            float min, float max, SpringSettings? given)
        {
            if (simulation is not { } sim) return false;
            int ci = ctx.Bodies.FindIndex(b => b.BodyHandle.Value == child.Value);
            int pi = ctx.Bodies.FindIndex(b => b.BodyHandle.Value == parent.Value);
            if (ci < 0 || pi < 0 ||
                !TryModelToBody(ctx.Bodies[ci].Name, out var childToBody, out var axis) ||
                !TryModelToBody(ctx.Bodies[pi].Name, out var parentToBody, out _))
                return false;
            var childBody = sim.Bodies.GetBodyReference(child);
            var parentBody = sim.Bodies.GetBodyReference(parent);
            // The reference direction in the child's model space, made perpendicular to its axis.
            var reference = Vector3.Transform(Vector3.Transform(referenceWorld, Quaternion.Inverse(childBody.Pose.Orientation)),
                Quaternion.Inverse(childToBody));
            reference -= axis * Vector3.Dot(reference, axis);
            if (reference.LengthSquared() < 1e-4f)
            {
                reference = Vector3.Cross(axis, MathF.Abs(axis.X) < 0.9f ? Vector3.UnitX : Vector3.UnitZ);
                if (reference.LengthSquared() < 1e-8f) return false;
            }
            var basis = CreateTwistBasis(axis, Vector3.Normalize(reference));
            var twist = new ReferenceTwist
            {
                Child = child, Parent = parent,
                ZeroLocalB = Quaternion.Normalize(parentToBody * basis),
                Min = min, Max = max,
            };
            var localA = Quaternion.Normalize(childToBody * basis);
            var a = Quaternion.Normalize(childBody.Pose.Orientation * localA);
            var spring = given ?? new SpringSettings(BioKneeGeometry.StopFrequency(ctx.TotalMass > 0 ? ctx.TotalMass : RagdollTuning.BodyMass,
                InverseMoment(childBody, Vector3.Transform(Vector3.UnitZ, a)) + InverseMoment(parentBody, Vector3.Transform(Vector3.UnitZ, a)),
                Math.Max(1, sim.Solver.SubstepCount) / FixedTimestep), BioKneeGeometry.StopDamping);
            var b = LayOn(a, Quaternion.Normalize(parentBody.Pose.Orientation * twist.ZeroLocalB));
            var start = MeasureTwist(a, b);
            if (!float.IsFinite(start)) return false;
            float opened = min, openedMax = max;
            ContainStartTwist(name, start, ref opened, ref openedMax);
            twist.OpenedMin = opened;
            twist.OpenedMax = openedMax;
            twist.Limit = new TwistLimit
            {
                LocalBasisA = localA,
                LocalBasisB = Quaternion.Normalize(Quaternion.Inverse(parentBody.Pose.Orientation) * b),
                MinimumAngle = opened,
                MaximumAngle = openedMax,
                SpringSettings = spring,
            };
            twist.Handle = sim.Solver.Add(child, parent, twist.Limit);
            referenceTwists.Add(twist);
            return true;
        }

        /// <summary>Every step: lay each stop's parent basis on the child's axis, and close what the start pose opened.</summary>
        internal void StepReferenceTwists()
        {
            if (simulation is not { } sim) return;
            for (var i = referenceTwists.Count - 1; i >= 0; --i)
            {
                var t = referenceTwists[i];
                if (!sim.Solver.ConstraintExists(t.Handle)) { referenceTwists.RemoveAt(i); continue; }
                var child = sim.Bodies.GetBodyReference(t.Child);
                var parent = sim.Bodies.GetBodyReference(t.Parent);
                if (!child.Awake && !parent.Awake) continue;
                var a = Quaternion.Normalize(child.Pose.Orientation * t.Limit.LocalBasisA);
                var b = LayOn(a, Quaternion.Normalize(parent.Pose.Orientation * t.ZeroLocalB));
                var twist = MeasureTwist(a, b);
                if (!float.IsFinite(twist)) continue;
                t.OpenedMin = PassiveTissue.TightenLower(t.OpenedMin, twist, StartMargin);
                t.OpenedMax = PassiveTissue.TightenUpper(t.OpenedMax, twist, StartMargin);
                t.Limit.LocalBasisB = Quaternion.Normalize(Quaternion.Inverse(parent.Pose.Orientation) * b);
                t.Limit.MinimumAngle = MathF.Min(t.Min, t.OpenedMin);
                t.Limit.MaximumAngle = MathF.Max(t.Max, t.OpenedMax);
                sim.Solver.ApplyDescription(t.Handle, t.Limit);
            }
        }

        /// <summary>
        /// Basis <paramref name="b"/> turned by the shortest rotation that lays its Z on the Z of <paramref name="a"/>; the
        /// twist MeasureTwist(a, ·) reads is unchanged. Near antiparallel axes (a swing of 180 degrees, where the twist is
        /// undefined) <paramref name="b"/> is returned as it is.
        /// </summary>
        internal static Quaternion LayOn(Quaternion a, Quaternion b)
        {
            var to = Vector3.Transform(Vector3.UnitZ, a);
            var from = Vector3.Transform(Vector3.UnitZ, b);
            var dot = Vector3.Dot(from, to);
            if (!(dot > -0.999f)) return b;
            var axis = Vector3.Cross(from, to);
            var arc = Quaternion.Normalize(new Quaternion(axis, 1 + dot));
            return Quaternion.Normalize(arc * b);
        }


        /// <summary>
        /// Per-bone worst swing-limit utilisation (current angle / limit angle; ≈1 = the joint
        /// is pinned on its range edge). Covers ball cones and the Tier-C directional limits.
        /// Overlay diagnostic for "spread-eagle" poses: pinned joints light up.
        /// </summary>
        internal void CollectJointLimitStress(List<JointLimitStress> output)
        {
            output.Clear();
            if (simulation == null || !ctx.IsActive || swingStressMonitors.Count == 0)
                return;

            stressWorstByBone.Clear();
            foreach (var m in swingStressMonitors)
            {
                var child = simulation.Bodies.GetBodyReference(m.Child);
                var parent = simulation.Bodies.GetBodyReference(m.Parent);
                var a = Vector3.Transform(m.AxisLocalChild, child.Pose.Orientation);
                var b = Vector3.Transform(m.AxisLocalParent, parent.Pose.Orientation);
                var angle = MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)), -1f, 1f));
                var stress = m.LimitAngle > 0.01f ? angle / m.LimitAngle : 0f;

                if (!stressWorstByBone.TryGetValue(m.Bone, out var worst) || stress > worst.Stress)
                    stressWorstByBone[m.Bone] = new JointLimitStress(m.Bone, child.Pose.Position, stress);
            }

            foreach (var entry in stressWorstByBone.Values)
                output.Add(entry);
        }


        private const float JointMotorDamping = 0.01f;

        /// <summary>
        /// The joint motor's torque budget, as a fraction of the torque gravity puts on the limb it holds.
        ///
        /// That motor is a damper: it drives the relative angular velocity between a bone and its parent to
        /// zero. At rest it does nothing at all — but hand it an UNLIMITED force ceiling, which is what this
        /// rig did, and any relative rotation is annihilated the instant it appears. Gravity turns a thigh
        /// about the hip, the thigh begins to turn, the motor erases the turn. An unlimited velocity damper
        /// is not a joint. It is a weld, and it is the whole reason the corpse reads stiff.
        ///
        /// The rig had already caught itself at this: to make a severed limb actually swing, the recoil pass
        /// drops this motor's force to ZERO for a moment and puts it back afterwards. Zero and infinity were
        /// the only two settings it had. Every other motor in the file — the ones on garments and external
        /// limbs — was given a finite force from the outset.
        ///
        /// Give it a budget and it stops being a weld and becomes the thing it was always meant to be:
        /// friction. Sized against the limb's own weight, it damps the jitter a light body picks up while
        /// leaving gravity and an impact the authority to genuinely throw the limb around. Below 1 the limb
        /// always wins in the end, which is exactly what a dead limb does.
        /// </summary>
        private const float JointFrictionFraction = 0.35f;
        // The head and neck form a short two-link chain and receive continuous small impulses while
        // swarm colliders walk on the corpse.  The general limp-joint budget is intentionally too weak
        // to dissipate that input, producing the known persistent head nod.  A local finite budget keeps
        // common whole-body rotation intact (the motor damps relative velocity only) without stiffening
        // the rest of the ragdoll or tightening its joint limits.
        private const float HeadNeckJointFrictionFraction = 0.9f;

        /// <summary>
        /// How much torque a bone's joint may spend resisting rotation, taken from the weight it carries. A
        /// heavier limb on a longer lever gets a proportionally firmer joint, so a neck and a thigh both
        /// behave like joints instead of one being a hinge and the other a rag.
        /// </summary>
        internal float ResolveJointFriction(in RagdollBone bone)
        {
            var lever = MathF.Max(0.04f, bone.CapsuleHalfLength);
            var gravityTorque = MathF.Max(0.01f, bone.Mass) * RagdollTuning.Gravity * lever;
            var fraction = bone.Name == skeletonProfile.Landmarks.Neck || bone.Name == skeletonProfile.Landmarks.Head
                ? HeadNeckJointFrictionFraction
                : JointFrictionFraction;
            return MathF.Max(0.05f, gravityTorque * fraction);
        }

        // Temporarily free a joint so its child can swing: zero the angular motor force and, for a recoil, widen the
        // swing-limit cone. Both are restored by TickRecoilRelaxers after the window.
        internal void RelaxJoint(string boneName, float duration, bool widenSwing)
        {
            if (simulation == null) return;
            var relaxed = false;
            if (angularMotorByBone.TryGetValue(boneName, out var motor))
            {
                try
                {
                    simulation.Solver.ApplyDescription(motor.Handle,
                        new AngularMotor { TargetVelocityLocalA = Vector3.Zero, Settings = new MotorSettings(0f, 0f) });
                    relaxed = true;
                }
                catch { }
            }
            if (widenSwing && swingLimitByBone.TryGetValue(boneName, out var swing))
            {
                var wide = swing.Original;
                wide.MaximumSwingAngle = MathF.Max(swing.Original.MaximumSwingAngle, RecoilSwingAngle);
                try { simulation.Solver.ApplyDescription(swing.Handle, wide); relaxed = true; }
                catch { }
            }
            if (relaxed)
                recoilRelaxers.Add(new RecoilRelax { Bone = boneName, Remaining = duration });
        }

        internal void TickRecoilRelaxers(float dt)
        {
            if (recoilRelaxers.Count == 0 || simulation == null) return;
            for (int i = recoilRelaxers.Count - 1; i >= 0; i--)
            {
                var r = recoilRelaxers[i];
                r.Remaining -= dt;
                if (r.Remaining > 0f) { recoilRelaxers[i] = r; continue; }
                recoilRelaxers.RemoveAt(i);
                // Restore the motor the joint was BUILT with, rather than re-inventing one. This used to put
                // an unlimited force back — so any joint the recoil had freed came back welded.
                // (Joint tension: the built motor times the bone's tension; without a tension entry
                // TensionedMotor returns the built motor itself.)
                if (angularMotorByBone.TryGetValue(r.Bone, out var motor))
                    try { simulation.Solver.ApplyDescription(motor.Handle, TensionedMotor(r.Bone, motor.Original)); }
                    catch { /* constraint gone (sim torn down) */ }
                if (swingLimitByBone.TryGetValue(r.Bone, out var swing))
                    try { simulation.Solver.ApplyDescription(swing.Handle, swing.Original); }
                    catch { }
            }
        }

        // ---- Joint tension (death guidance; used by the pose hold, Ragdoll.PoseHold.cs) ----
        //
        // A bone's tension scales the torque budget of its joint motor (and may replace its softness). The motor
        // stays what it is: a velocity motor with target 0, so with a higher budget the joint holds whatever angle
        // it has (friction); it does not pull back to a pose (no spring). A bone without an entry has the motor it
        // was built with; nothing here runs unless a tension was set.
        private readonly Dictionary<string, (float Scale, float Softness)> motorTension = new();

        // The two bodies of each joint motor (child, parent), for the pose hold.
        private readonly Dictionary<string, (BodyHandle Child, BodyHandle Parent)> motorBodies = new();

        /// <summary>A joint motor as built: its bodies and its torque budget. False when the bone has none.</summary>
        internal bool TryGetMotorJoint(string boneName, out BodyHandle child, out BodyHandle parent, out float builtBudget)
        {
            child = default; parent = default; builtBudget = 0f;
            if (!angularMotorByBone.TryGetValue(boneName, out var motor) || !motorBodies.TryGetValue(boneName, out var bodies)) return false;
            child = bodies.Child; parent = bodies.Parent; builtBudget = motor.Original.Settings.MaximumForce;
            return true;
        }

        /// <summary>The child bones that have a joint motor.</summary>
        internal IEnumerable<string> MotorBones => angularMotorByBone.Keys;

        /// <summary>The fraction of the limb's own gravity torque the bone's motor was built with.</summary>
        internal float BuildFrictionFraction(string boneName)
            => boneName == skeletonProfile.Landmarks.Neck || boneName == skeletonProfile.Landmarks.Head
                ? HeadNeckJointFrictionFraction
                : JointFrictionFraction;

        /// <summary>The joint is released right now (a recoil or a landing).</summary>
        internal bool IsRelaxed(string boneName)
        {
            for (var i = 0; i < recoilRelaxers.Count; i++)
                if (recoilRelaxers[i].Bone == boneName) return true;
            return false;
        }

        private AngularMotor TensionedMotor(string boneName, AngularMotor built)
        {
            if (!motorTension.TryGetValue(boneName, out var tension)) return built;
            return new AngularMotor
            {
                TargetVelocityLocalA = built.TargetVelocityLocalA,
                Settings = new MotorSettings(built.Settings.MaximumForce * tension.Scale,
                    tension.Softness >= 0f ? tension.Softness : built.Settings.Softness),
            };
        }

        /// <summary>Sets a bone's tension: its motor's torque budget becomes the built one times
        /// <paramref name="scale"/>, its softness <paramref name="softness"/> (negative = as built). A joint that is
        /// released right now (recoil, landing) keeps its release; it comes back with the tension. True when the tension
        /// is a new one.</summary>
        internal bool SetMotorTensionChanged(string boneName, float scale, float softness)
        {
            if (!angularMotorByBone.TryGetValue(boneName, out var motor)) return false;
            if (motorTension.TryGetValue(boneName, out var now) && now.Scale == scale && now.Softness == softness) return false;
            motorTension[boneName] = (scale, softness);
            if (simulation == null || IsRelaxed(boneName)) return true;
            try { simulation.Solver.ApplyDescription(motor.Handle, TensionedMotor(boneName, motor.Original)); }
            catch { }
            return true;
        }

        /// <summary>Every bone back to the motor it was built with (a released joint at the end of its
        /// release).</summary>
        internal void ClearMotorTension()
        {
            if (motorTension.Count == 0) return;
            var bones = new List<string>(motorTension.Keys);
            motorTension.Clear();
            if (simulation == null) return;
            foreach (var bone in bones)
            {
                if (IsRelaxed(bone) || !angularMotorByBone.TryGetValue(bone, out var motor)) continue;
                try { simulation.Solver.ApplyDescription(motor.Handle, motor.Original); }
                catch { }
            }
        }

        // a6-10: what the rig build (RigBuilder) fills in, at the same points as before.
        /// <summary>A new rig's joints: no stress monitors yet, and nothing counted about its joint frames.</summary>
        internal void BeginRig()
        {
            swingStressMonitors.Clear();
            referenceTwists.Clear();
            framesFromReference = framesFromRoot = limitsWidened = 0;
            largestWidening = 0f;
            largestWideningLimit = "";
        }

        internal void AddSwingStressMonitor(SwingStressMonitor monitor) => swingStressMonitors.Add(monitor);

        /// <summary>A joint's swing limit as built, for the release after a recoil or a landing.</summary>
        internal void RecordSwingLimit(string bone, ConstraintHandle handle, SwingLimit limit)
            => swingLimitByBone[bone] = (handle, limit);

        /// <summary>A joint's motor as built, for the release after a recoil or a landing.</summary>
        internal void RecordMotor(string bone, ConstraintHandle handle, AngularMotor motor, BodyHandle child, BodyHandle parent)
        {
            angularMotorByBone[bone] = (handle, motor);
            motorBodies[bone] = (child, parent);
        }

        // a6-12
        /// <summary>Simulation teardown: the motors and swing limits as built and the running releases.</summary>
        internal void Teardown()
        {
            angularMotorByBone.Clear();
            swingLimitByBone.Clear();
            recoilRelaxers.Clear();
            motorTension.Clear();
            motorBodies.Clear();
        }
    }
}
