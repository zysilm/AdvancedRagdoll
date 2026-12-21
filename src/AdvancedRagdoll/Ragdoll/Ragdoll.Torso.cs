// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    private enum TorsoRole { Spine, Neck, Skull, Clavicle, Wrist }
    private readonly record struct TorsoLink(TorsoRole Role, BodyHandle Parent, BodyHandle Child,
        Quaternion ParentToModel, Quaternion ChildToModel, BodyHandle? Arm);
    private readonly List<TorsoLink> torsoLinks = new(7);
    private bool torsoReady;

    private void ResetTorso()
    {
        torsoLinks.Clear();
        torsoReady = false;
    }

    private void BuildTorsoLinks()
    {
        torsoReady = true;
        var l = skeletonProfile.Landmarks;
        var chest = FindBodyHandle(l.Chest).HasValue ? l.Chest : l.MidSpine;
        Add(TorsoRole.Spine, l.Pelvis, chest);
        Add(TorsoRole.Neck, chest, l.Neck);
        Add(TorsoRole.Skull, l.Neck, l.Head);
        Add(TorsoRole.Clavicle, chest, l.Clavicle.Left, FindBodyHandle(l.UpperArm.Left));
        Add(TorsoRole.Clavicle, chest, l.Clavicle.Right, FindBodyHandle(l.UpperArm.Right));
        Add(TorsoRole.Wrist, l.Forearm.Left, l.Hand.Left);
        Add(TorsoRole.Wrist, l.Forearm.Right, l.Hand.Right);

        void Add(TorsoRole role, string parent, string child, BodyHandle? arm = null)
        {
            if (role == TorsoRole.Clavicle && !arm.HasValue) return;
            if (!joints.TryGetReferenceRotation(parent, out var a) ||
                !joints.TryGetReferenceRotation(child, out var b)) return;
            var pa = ragdollBones.FindIndex(x => x.Name == parent);
            var pb = ragdollBones.FindIndex(x => x.Name == child);
            if (pa < 0 || pb < 0 || pa == pb) return;
            var p = ragdollBones[pa];
            var c = ragdollBones[pb];
            torsoLinks.Add(new(role, p.BodyHandle, c.BodyHandle,
                p.CapsuleToBoneOffset * Quaternion.Inverse(a),
                c.CapsuleToBoneOffset * Quaternion.Inverse(b), arm));
        }
    }

    // Only velocity impulses. Each reaction stays inside the body, even when held.
    private void StepTorso(float dt)
    {
        if (simulation == null || ctx.IsGeneric || !(dt > 0)) return;
        if (!torsoReady) BuildTorsoLinks();
        foreach (var link in torsoLinks)
        {
            var a = simulation.Bodies.GetBodyReference(link.Parent);
            var b = simulation.Bodies.GetBodyReference(link.Child);
            if (!a.Awake || !b.Awake || a.Kinematic || b.Kinematic) continue;
            var frame = Quaternion.Normalize(a.Pose.Orientation * link.ParentToModel);
            var delta = Quaternion.Normalize(b.Pose.Orientation * link.ChildToModel * Quaternion.Conjugate(frame));
            var rotation = TorsoResponse.RotationVector(delta);
            var up = Vector3.Transform(Vector3.UnitY, frame);
            var forward = Vector3.Transform(skeletonProfile.Forward, frame);
            var relative = b.Velocity.Angular - a.Velocity.Angular;
            if (link.Role == TorsoRole.Clavicle)
            {
                var arm = simulation.Bodies.GetBodyReference(link.Arm!.Value);
                var direction = Vector3.Transform(Vector3.UnitY, arm.Pose.Orientation);
                var lateral = Vector3.Cross(up, forward);
                var outward = Vector3.Transform(Vector3.UnitY, b.Pose.Orientation);
                if (Vector3.Dot(outward, lateral) < 0) lateral = -lateral;
                var error = rotation - TorsoResponse.Girdle(direction, up, forward, lateral);
                Resist(a, b, error - lateral * Vector3.Dot(error, lateral), relative, .045f, 35, .9f, dt);
            }
            else if (link.Role == TorsoRole.Wrist)
            {
                // Yield about the existing forearm pronation DOF before twisting the wrist.
                var axis = Vector3.Transform(Vector3.UnitY, a.Pose.Orientation);
                Resist(a, b, axis * Vector3.Dot(rotation, axis), relative, .08f, 55, .65f, dt);
            }
            else
            {
                var axial = up * Vector3.Dot(rotation, up);
                var trunk = link.Role == TorsoRole.Spine;
                // The trunk link spans every vertebra, limiting cumulative motion.
                Resist(a, b, axial, relative, trunk ? .48f : .28f, 50, trunk ? 18 : 2, dt);
                Resist(a, b, rotation - axial, relative, trunk ? .72f : .22f, 55, trunk ? 22 : 3, dt);
            }
        }
    }

    private static void Resist(BodyReference a, BodyReference b, Vector3 error, Vector3 relative,
        float slack, float stiffness, float torqueLimit, float dt)
    {
        var angle = error.Length();
        if (!(angle > slack)) return;
        var axis = error / angle;
        var inverse = InverseMoment(a, axis) + InverseMoment(b, axis);
        if (!(inverse > 0)) return;
        var impulse = TorsoResponse.Impulse(angle - slack, Vector3.Dot(relative, axis),
            stiffness, torqueLimit, inverse, dt);
        if (!float.IsFinite(impulse) || impulse <= 0) return;
        a.ApplyAngularImpulse(axis * impulse);
        b.ApplyAngularImpulse(-axis * impulse);
    }

    private static float InverseMoment(BodyReference body, Vector3 axis)
    {
        var v = Vector3.Transform(axis, Quaternion.Conjugate(body.Pose.Orientation));
        var m = body.LocalInertia.InverseInertiaTensor;
        return m.XX * v.X * v.X + m.YY * v.Y * v.Y + m.ZZ * v.Z * v.Z
            + 2 * (m.YX * v.X * v.Y + m.ZX * v.X * v.Z + m.ZY * v.Y * v.Z);
    }
}
