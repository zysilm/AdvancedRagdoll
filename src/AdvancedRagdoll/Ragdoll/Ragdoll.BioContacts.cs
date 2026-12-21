// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

// Biomechanics: contact materials. Each hook runs at the end of its branch of ConfigureContactManifold, after the
// branch has set its own material, and changes it only when the setting is on.
partial struct RagdollNarrowPhaseCallbacks
{
    private bool IsBodyPart(int handle) => !IsExternalDynamic(handle) && !IsExternalRigDynamic(handle)
        && !IsNpcTraversalDynamic(handle) && WeaponContactBodies?.Contains(handle) != true
        && SoftBodyBodies?.Contains(handle) != true;

    // Another character's rendered surface (IsMeshPieceContact).
    private void BioMeshPieceContact<TManifold>(CollidablePair pair, ref TManifold manifold,
        ref PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        if (Config?.Biomechanics == true && IsBodyPart(pair.A.BodyHandle.Value) && IsBodyPart(pair.B.BodyHandle.Value))
        {
            // Yield at first touch, firm up over the next centimetre of compression.
            float depth = 0;
            for (int i = 0; i < manifold.Count; i++)
                depth = MathF.Max(depth, manifold.GetDepth(i));
            var load = Math.Clamp(depth / .01f, 0f, 1f);
            pairMaterial.SpringSettings = new SpringSettings(10f + 16f * load, 3f - load);
            pairMaterial.MaximumRecoveryVelocity = .09f + .11f * load;
            pairMaterial.FrictionCoefficient *= .58f + .22f * load;
        }
    }

    // Two dynamic bodies of the same simulation: the ragdoll touching itself.
    private void BioSelfContact<TManifold>(CollidablePair pair, ref TManifold manifold,
        ref PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
    {
    }

    // The world's static geometry and everything else that keeps the firm default material.
    private void BioGroundContact<TManifold>(CollidablePair pair, ref TManifold manifold,
        ref PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        if (Config?.Biomechanics == true && contactWorld != null && manifold.Count > 0 &&
            pair.A.Mobility == CollidableMobility.Dynamic && pair.B.Mobility == CollidableMobility.Static &&
            IsBodyPart(pair.A.BodyHandle.Value))
        {
            // Only sliding should reduce friction. A rolling limb can have a fast centre
            // and still be stationary at the point touching the ground.
            var velocity = contactWorld.Bodies.GetBodyReference(pair.A.BodyHandle).Velocity;
            var speed = velocity.Linear + Vector3.Cross(velocity.Angular, manifold.GetOffset(0));
            var normal = manifold.GetNormal(0);
            var slip = (speed - normal * Vector3.Dot(speed, normal)).Length();
            if (float.IsFinite(slip))
                pairMaterial.FrictionCoefficient *= 1f - .35f * Math.Clamp((slip - .04f) / .4f, 0f, 1f);
        }
    }
}
