// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.CollisionDetection;

namespace AdvancedRagdoll;

/// <summary>
/// Lets a limb touch the body it hangs from over a short link: the upper arm and the chest, with the clavicle between
/// them. The two overlap by nature at the shoulder, where a contact would only fight the joints; further out the arm
/// must not go into the chest. So the contacts near the limb's root are dropped, those beyond its middle count in full,
/// and in between the contact comes on gradually: one that slides along the limb does not switch on or off.
/// </summary>
internal sealed class LimbRootRelief
{
    // Along the limb, 0 at its root and 1 at its far end.
    private const float FreeUntil = 0.3f;
    private const float FullFrom = 0.5f;
    // How deep a contact may be at the root end of the ramp before it resists (m): about an arm's thickness.
    private const float RampDepth = 0.08f;

    // By pair (lower handle first): which of the two is the limb, and half its length. Filled by the rig build, only
    // read afterwards (the contact callbacks run on worker threads).
    private readonly Dictionary<(int, int), (int Limb, float HalfLength)> pairs = new();
    private Simulation? simulation;

    internal void Attach(Simulation owner) => simulation = owner;

    internal void Add(int limb, int trunk, float halfLength)
        => pairs[(Math.Min(limb, trunk), Math.Max(limb, trunk))] = (limb, halfLength);

    /// <summary>Takes the relief off the pair's contacts; false when none of them is left to resist anything.</summary>
    internal bool Apply<TManifold>(int bodyA, int bodyB, ref TManifold manifold)
        where TManifold : unmanaged, IContactManifold<TManifold>
    {
        if (simulation == null || !pairs.TryGetValue((Math.Min(bodyA, bodyB), Math.Max(bodyA, bodyB)), out var entry))
            return true;
        var origin = simulation.Bodies.GetBodyReference(new BodyHandle(bodyA)).Pose.Position;
        var limb = simulation.Bodies.GetBodyReference(new BodyHandle(entry.Limb)).Pose;
        var axis = Vector3.Transform(Vector3.UnitY, limb.Orientation);
        var any = false;
        for (var i = 0; i < manifold.Count; i++)
        {
            var contact = origin + manifold.GetOffset(i);
            var along = 0.5f + 0.5f * Vector3.Dot(contact - limb.Position, axis) / MathF.Max(0.01f, entry.HalfLength);
            ref var depth = ref TManifold.GetDepthReference(ref manifold, i);
            if (along <= FreeUntil)
            {
                // Far apart: it carries nothing.
                depth = -1f;
                continue;
            }
            any = true;
            if (along < FullFrom)
                depth -= RampDepth * (FullFrom - along) / (FullFrom - FreeUntil);
        }
        return any;
    }
}
