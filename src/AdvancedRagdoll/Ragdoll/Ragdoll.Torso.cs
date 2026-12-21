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
    private enum TorsoRole { Spine, Neck, Skull }
    private readonly record struct TorsoLink(TorsoRole Role, BodyHandle Parent, BodyHandle Child,
        Quaternion ParentToModel, Quaternion ChildToModel);
    private readonly List<TorsoLink> torsoLinks = new(3);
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

        void Add(TorsoRole role, string parent, string child)
        {
            if (TryReferenceLink(parent, child, out var p, out var c, out var parentToModel, out var childToModel))
                torsoLinks.Add(new(role, p, c, parentToModel, childToModel));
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
            var rotation = PassiveResistance.RotationVector(delta);
            var up = Vector3.Transform(Vector3.UnitY, frame);
            var relative = b.Velocity.Angular - a.Velocity.Angular;
            var axial = up * Vector3.Dot(rotation, up);
            var trunk = link.Role == TorsoRole.Spine;
            // The trunk link spans every vertebra, limiting cumulative motion.
            Resist(a, b, axial, relative, trunk ? .48f : .28f, 50, trunk ? 18 : 2, dt);
            Resist(a, b, rotation - axial, relative, trunk ? .72f : .22f, 55, trunk ? 22 : 3, dt);
        }
    }
}
