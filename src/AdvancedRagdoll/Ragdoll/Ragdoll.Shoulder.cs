// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;

namespace AdvancedRagdoll;

// Biomechanics: the shoulder girdle and the forearm. The clavicles follow the upper arms, the wrist yields about the
// forearm, and the upper arm's twist range narrows as it swings away from rest.
public unsafe partial class Ragdoll
{
    // Clavicle: chest to clavicle, steered by the upper arm (Arm). Otherwise a wrist: forearm to hand.
    private readonly record struct ShoulderLink(bool Clavicle, BodyHandle Parent, BodyHandle Child,
        Quaternion ParentToModel, Quaternion ChildToModel, BodyHandle? Arm);
    private readonly List<ShoulderLink> shoulderLinks = new(4);
    private bool shoulderReady;

    private void ResetShoulder()
    {
        shoulderLinks.Clear();
        shoulderReady = false;
    }

    private void BuildShoulderLinks()
    {
        shoulderReady = true;
        var l = skeletonProfile.Landmarks;
        var chest = FindBodyHandle(l.Chest).HasValue ? l.Chest : l.MidSpine;
        Add(true, chest, l.Clavicle.Left, FindBodyHandle(l.UpperArm.Left));
        Add(true, chest, l.Clavicle.Right, FindBodyHandle(l.UpperArm.Right));
        Add(false, l.Forearm.Left, l.Hand.Left);
        Add(false, l.Forearm.Right, l.Hand.Right);

        void Add(bool clavicle, string parent, string child, BodyHandle? arm = null)
        {
            if (clavicle && !arm.HasValue) return;
            if (TryReferenceLink(parent, child, out var p, out var c, out var parentToModel, out var childToModel))
                shoulderLinks.Add(new(clavicle, p, c, parentToModel, childToModel, arm));
        }
    }

    // Only velocity impulses. Each reaction stays inside the body, even when held.
    private void StepShoulder(float dt)
    {
        if (simulation == null || ctx.IsGeneric || !(dt > 0)) return;
        if (!shoulderReady) BuildShoulderLinks();
        foreach (var link in shoulderLinks)
        {
            var a = simulation.Bodies.GetBodyReference(link.Parent);
            var b = simulation.Bodies.GetBodyReference(link.Child);
            if (!a.Awake || !b.Awake || a.Kinematic || b.Kinematic) continue;
            var frame = Quaternion.Normalize(a.Pose.Orientation * link.ParentToModel);
            var delta = Quaternion.Normalize(b.Pose.Orientation * link.ChildToModel * Quaternion.Conjugate(frame));
            var rotation = PassiveResistance.RotationVector(delta);
            var up = Vector3.Transform(Vector3.UnitY, frame);
            var forward = Vector3.Transform(skeletonProfile.Forward, frame);
            var relative = b.Velocity.Angular - a.Velocity.Angular;
            if (link.Clavicle)
            {
                var arm = simulation.Bodies.GetBodyReference(link.Arm!.Value);
                var direction = Vector3.Transform(Vector3.UnitY, arm.Pose.Orientation);
                var lateral = Vector3.Cross(up, forward);
                var outward = Vector3.Transform(Vector3.UnitY, b.Pose.Orientation);
                if (Vector3.Dot(outward, lateral) < 0) lateral = -lateral;
                var error = rotation - ShoulderRhythm.Girdle(direction, up, forward, lateral);
                Resist(a, b, error - lateral * Vector3.Dot(error, lateral), relative, .045f, 35, .9f, dt);
            }
            else
            {
                // Yield about the existing forearm pronation DOF before twisting the wrist.
                var axis = Vector3.Transform(Vector3.UnitY, a.Pose.Orientation);
                Resist(a, b, axis * Vector3.Dot(rotation, axis), relative, .08f, 55, .65f, dt);
            }
        }
    }

    private sealed partial class JointModel
    {
        // The upper arms' twist limits stay with the twist recovery (Ragdoll.PassiveJoints.cs) for the whole fall,
        // trimmed here every step.
        private bool IsShoulderTwist(string bone)
        {
            var upper = skeletonProfile.Landmarks.UpperArm;
            return bone == upper.Left || bone == upper.Right;
        }

        // How far to narrow the shoulder's twist range at each end. False while the arm or its parent sleeps: the
        // limit is left as it is.
        private bool TryShoulderTwistTrim(in Twist c, out float trim)
        {
            trim = 0;
            var arm = simulation!.Bodies.GetBodyReference(c.Child);
            var parent = simulation.Bodies.GetBodyReference(c.Parent);
            if (!arm.Awake || !parent.Awake) return false;
            // Trim axial travel progressively when the arm swings far from rest.
            var a = Vector3.Transform(Vector3.UnitZ, arm.Pose.Orientation * c.Initial.LocalBasisA);
            var b = Vector3.Transform(Vector3.UnitZ, parent.Pose.Orientation * c.Initial.LocalBasisB);
            trim = MathF.Min(.18f, .15f * (c.Max - c.Min)) * Math.Clamp(.5f - Vector3.Dot(a, b), 0, 1);
            return true;
        }
    }
}
