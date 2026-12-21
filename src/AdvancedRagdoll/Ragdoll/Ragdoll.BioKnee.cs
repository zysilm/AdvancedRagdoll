// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System.Numerics;
using AdvancedRagdoll.SkeletonProfiles;
using BepuPhysics;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

// Biomechanics: the knee.
public unsafe partial class Ragdoll
{
    // Nothing to forget or to step yet: the knee is constraints made by the rig build.
    private void ResetKnee() { }
    private void StepKnee(float dt) { }

    private sealed partial class JointModel
    {
        /// <summary>
        /// Called by the rig build for every hinge, right after its alignment springs are set up and before the
        /// elbow's own constraints: <paramref name="hingeAxisWorld"/> and <paramref name="flexionDirectionWorld"/>
        /// are the hinge's resolved axis and fold direction, <paramref name="segDirWorld"/> the child segment.
        /// </summary>
        internal void AddBioKnee(string bone, BodyHandle body, SkeletonBoneRole role, string? parentBone,
            Vector3 segDirWorld, Vector3 hingeAxisWorld, Vector3 flexionDirectionWorld)
        {
            // A split knee has two local hinges but only one anatomical bend.
            // Bound the visible calf against the thigh across the short helper.
            var lm = skeletonProfile.Landmarks;
            var leftCalf = bone == lm.Calf.Left;
            if (settings.Biomechanics && role == SkeletonBoneRole.Knee &&
                (leftCalf || bone == lm.Calf.Right) && parentBone == lm.Shin.For(leftCalf) &&
                ctx.FindBodyHandle(lm.Thigh.For(leftCalf)) is { } femurHandle)
            {
                var simulation = this.simulation!;
                var femur = simulation.Bodies.GetBodyReference(femurHandle);
                var down = Vector3.Transform(Vector3.UnitY, femur.Pose.Orientation);
                var axis = Vector3.Cross(down, segDirWorld);
                if (axis.LengthSquared() < .015f || Vector3.Dot(axis, hingeAxisWorld) < 0)
                    axis = ProjectOntoPlane(hingeAxisWorld, down);
                axis = NormalizeOrFallback(axis, hingeAxisWorld);
                var back = NormalizeOrFallback(Vector3.Cross(axis, down), flexionDirectionWorld);
                var inv = Quaternion.Inverse(femur.Pose.Orientation);
                var spring = new SpringSettings(12f, 1.5f);
                simulation.Solver.Add(body, femurHandle, new AngularSwivelHinge
                {
                    LocalSwivelAxisA = Vector3.UnitY,
                    LocalHingeAxisB = Vector3.Transform(axis, inv),
                    SpringSettings = spring,
                });
                simulation.Solver.Add(body, femurHandle, new SwingLimit
                {
                    AxisLocalA = Vector3.UnitY,
                    AxisLocalB = Vector3.Transform(back, inv),
                    MaximumSwingAngle = DegreesToRadians(95f),
                    SpringSettings = spring,
                });
                simulation.Solver.Add(body, femurHandle, new SwingLimit
                {
                    AxisLocalA = Vector3.UnitY,
                    AxisLocalB = Vector3.UnitY,
                    MaximumSwingAngle = DegreesToRadians(145f),
                    SpringSettings = spring,
                });
            }
        }
    }
}
