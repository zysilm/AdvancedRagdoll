// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

// Biomechanics: contact materials (Rig/BodyContactTissue.cs has the numbers and their sources). Each hook runs at the
// end of its branch of ConfigureContactManifold, after the branch has set its own material, and changes it only for
// bodies the table below lists: the table is filled when Biomechanics starts on a humanoid rig and empty otherwise, so
// every other choice keeps its materials.
//
//   self contact    two bodies of the ragdoll: the tissue between them gives as a Hertz contact, stiffening with depth,
//                   up to the depth of the two layers, then bone meets bone (the default self-contact spring).
//   ground          the friction of each part on the ground falls from static to kinetic with the slip speed at its
//                   contact points (Stribeck); a part resting on the ground resists rolling (and a single-point one
//                   turning on the spot) by the moment its contact patch can carry (StepContacts).
public unsafe partial class Ragdoll
{
    private readonly BioContactParts bioContactParts = new();

    private void ResetContacts() => bioContactParts.Clear();

    // Every substep, before the solver: the rolling resistance of the parts the last step found on the ground. A part
    // resting on its patch holds a moment up to RollingLever N a against rolling, and one with a single contact point
    // (a capsule or a head) up to 3 pi / 16 mu N a against turning about the normal (the solver's friction already
    // resists that for a manifold of several points). Like static friction it takes out at most the turn there is: it
    // stops a part rocking on the ground in place and slows a rolling one, never pushes. Nothing in the air feels it.
    private void StepContacts(float dt)
    {
        if (simulation is not { } sim || !(dt > 0)) return;
        for (var slot = 0; slot < bioContactParts.SlotCount; slot++)
        {
            var g = bioContactParts.TakeGround(slot);
            if (!g.Touching || !(g.Force > 0) || !(g.PatchRadius > 0)) continue;
            var body = sim.Bodies.GetBodyReference(new BodyHandle(bioContactParts.BodyAt(slot)));
            if (!body.Awake || body.Kinematic) continue;
            var n = g.Normal;
            var w = body.Velocity.Angular;
            var spin = Vector3.Dot(w, n);
            var roll = w - n * spin;
            Stop(body, roll, BodyContactTissue.RollingMoment(g.Force, g.PatchRadius) * dt);
            if (g.Points == 1) Stop(body, n * spin, BodyContactTissue.SpinMoment(g.Friction, g.Force, g.PatchRadius) * dt);
        }

        static void Stop(BodyReference body, Vector3 turn, float limit)
        {
            var rate = turn.Length();
            if (!(rate > 1e-6f) || !(limit > 0)) return;
            var axis = turn / rate;
            var inverse = InverseMoment(body, axis);
            if (!(inverse > 0)) return;
            var impulse = MathF.Min(rate / inverse, limit);
            if (float.IsFinite(impulse)) body.ApplyAngularImpulse(-axis * impulse);
        }
    }

    // The rig is built: list the skeleton's own bodies with their tissue and friction.
    private void BeginContacts()
    {
        bioContactParts.Clear();
        if (simulation is not { } sim) return;
        var forward = NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ);
        foreach (var rb in ragdollBones)
        {
            if (!TryContactRegion(skeletonProfile, rb.Name, out var region)) continue;
            var body = sim.Bodies.GetBodyReference(rb.BodyHandle);
            var axis = Vector3.Transform(Vector3.UnitY, body.Pose.Orientation);
            // The capsule's +Y towards the far end of the limb: away from the parent body.
            var parent = ragdollBones.FindIndex(b => b.BoneIndex == rb.ParentBoneIndex);
            var sign = 1f;
            if (parent >= 0 && Vector3.Dot(sim.Bodies.GetBodyReference(ragdollBones[parent].BodyHandle).Pose.Position
                    - body.Pose.Position, axis) > 0) sign = -1f;
            // The front of the shin in the body's own frame, from the reference pose (the character faces forward there).
            var front = Vector3.Zero;
            if (region.BonyFront && joints.TryGetReferenceRotation(rb.Name, out var reference))
            {
                var modelToBody = Quaternion.Normalize(rb.CapsuleToBoneOffset * Quaternion.Inverse(reference));
                var f = Vector3.Transform(forward, modelToBody);
                f -= Vector3.UnitY * f.Y;
                if (f.LengthSquared() > 1e-6f) front = Vector3.Normalize(f);
            }
            bioContactParts.Add(rb.BodyHandle.Value, new BioContactParts.Part(region.Tissue, region.Friction,
                MathF.Max(0.01f, rb.CapsuleRadius), MathF.Max(0.01f, rb.CapsuleHalfLength), sign,
                region.ProximalBony, region.DistalBony, front));
        }
    }

    private readonly record struct ContactRegion(BodyContactTissue.Tissue Tissue, BodyContactTissue.Friction Friction,
        float ProximalBony = -1f, float DistalBony = 2f, bool BonyFront = false);

    // The tissue and ground friction of one of the skeleton's landmark bones. The bony ends of a soft limb are given
    // along it (0 at the joint it hangs from, 1 at its far end): the elbow, the olecranon, the knee, the ankle. Their
    // extents are guesses (about the joint's own size on the segment).
    private static bool TryContactRegion(SkeletonProfiles.SkeletonProfile profile, string name, out ContactRegion region)
    {
        var lm = profile.Landmarks;
        static BodyContactTissue.Tissue Soft(float layer) => new(BodyContactTissue.SoftModulus, layer);
        var bony = new BodyContactTissue.Tissue(BodyContactTissue.BonyModulus, BodyContactTissue.BonyLayer);
        static bool Is(SkeletonProfiles.SidedBone bone, string n) => n == bone.Left || n == bone.Right;
        region = default;
        if (string.IsNullOrEmpty(name)) return false;
        if (name == lm.Pelvis) region = new(Soft(BodyContactTissue.PelvisLayer), BodyContactTissue.Cloth);
        else if (name == lm.LowerSpine || name == lm.MidSpine) region = new(Soft(BodyContactTissue.BellyLayer), BodyContactTissue.Cloth);
        else if (name == lm.Chest) region = new(Soft(BodyContactTissue.ChestLayer), BodyContactTissue.Cloth);
        else if (name == lm.Neck) region = new(Soft(BodyContactTissue.NeckLayer), BodyContactTissue.Skin);
        else if (name == lm.Head) region = new(bony, BodyContactTissue.Hair);
        else if (Is(lm.Clavicle, name)) region = new(bony, BodyContactTissue.Cloth);
        else if (Is(lm.UpperArm, name)) region = new(Soft(BodyContactTissue.UpperArmLayer), BodyContactTissue.Cloth, DistalBony: 0.85f);
        else if (Is(lm.Forearm, name)) region = new(Soft(BodyContactTissue.ForearmLayer), BodyContactTissue.Skin, ProximalBony: 0.2f, DistalBony: 0.9f);
        else if (Is(lm.Hand, name)) region = new(bony, BodyContactTissue.Skin);
        else if (profile.MassBudget.ProximalFingers.Any(f => Is(f, name))) region = new(bony, BodyContactTissue.Skin);
        else if (Is(lm.Thigh, name)) region = new(Soft(BodyContactTissue.ThighLayer), BodyContactTissue.Cloth, DistalBony: 0.88f);
        else if (Is(lm.Shin, name)) region = new(bony, BodyContactTissue.Cloth);
        else if (Is(lm.Calf, name)) region = new(Soft(BodyContactTissue.CalfLayer), BodyContactTissue.Cloth, DistalBony: 0.9f, BonyFront: true);
        else if (Is(lm.Foot, name) || Is(lm.Toes, name)) region = new(bony, BodyContactTissue.Sole);
        else return false;
        return true;
    }
}

/// <summary>The skeleton's own bodies under Biomechanics, by body handle: filled between steps, read by the contact
/// callbacks on worker threads (read only there).</summary>
internal sealed class BioContactParts
{
    /// <summary>One body: its tissue (and where along it the bone comes to the surface), its ground friction, and the
    /// numbers to place a contact on it: radius, half length, the sign that turns its +Y towards its far end, and the
    /// front of a shin (zero for the others).</summary>
    internal readonly record struct Part(BodyContactTissue.Tissue Tissue, BodyContactTissue.Friction Friction,
        float Radius, float HalfLength, float AxisSign, float ProximalBony, float DistalBony, Vector3 BonyFront)
    {
        /// <summary>The tissue at a contact point <paramref name="point"/> whose surface normal out of this body is
        /// <paramref name="outward"/>.</summary>
        internal BodyContactTissue.Tissue At(in RigidPose pose, Vector3 point, Vector3 outward)
        {
            var bony = new BodyContactTissue.Tissue(BodyContactTissue.BonyModulus, BodyContactTissue.BonyLayer);
            if (ProximalBony >= 0 || DistalBony <= 1)
            {
                var axis = Vector3.Transform(Vector3.UnitY, pose.Orientation) * AxisSign;
                var along = 0.5f + 0.5f * Vector3.Dot(point - pose.Position, axis) / HalfLength;
                if (along < ProximalBony || along > DistalBony) return bony;
            }
            // Half-angle 60 degrees: the shin's front face (guess).
            if (BonyFront != Vector3.Zero && Vector3.Dot(Vector3.Transform(BonyFront, pose.Orientation), outward) > 0.5f)
                return bony;
            return Tissue;
        }
    }

    private readonly Dictionary<int, int> slots = new();
    private readonly List<(int Body, Part Part)> list = new();
    // The ground contact each body had in the last step (written by the contact callbacks, read and cleared between
    // steps): the deepest point's depth, the normal, the normal force the tissue carries there, and the point count.
    private readonly Ground[] ground = new Ground[64];
    private readonly object gate = new();

    internal readonly record struct Ground(bool Touching, float Depth, Vector3 Normal, float Force, float PatchRadius,
        float Friction, int Points);

    internal int Count => list.Count;
    internal void Clear()
    {
        slots.Clear();
        list.Clear();
        Array.Clear(ground);
    }
    internal void Add(int body, Part part)
    {
        if (slots.ContainsKey(body) || list.Count >= ground.Length) return;
        slots[body] = list.Count;
        list.Add((body, part));
    }
    internal bool TryGet(int body, out Part part)
    {
        if (slots.TryGetValue(body, out var slot)) { part = list[slot].Part; return true; }
        part = default;
        return false;
    }
    internal int SlotCount => list.Count;
    internal int BodyAt(int slot) => list[slot].Body;

    /// <summary>A ground contact of a listed body (worker threads): the deepest of the step's is kept.</summary>
    internal void RecordGround(int body, in Ground contact)
    {
        if (!slots.TryGetValue(body, out var slot)) return;
        lock (gate)
            if (!ground[slot].Touching || contact.Depth > ground[slot].Depth) ground[slot] = contact;
    }

    /// <summary>The ground contact the slot's body had in the last step; cleared for the next one.</summary>
    internal Ground TakeGround(int slot)
    {
        var g = ground[slot];
        ground[slot] = default;
        return g;
    }
}

partial struct RagdollNarrowPhaseCallbacks
{
    // The default self contact's spring (Ragdoll.cs, the Dynamic-Dynamic branch): what bone on bone keeps.
    private const float BoneOnBoneFrequency = 20f;
    // The default ground contact's spring (Ragdoll.cs, the last branch): what bone on the ground keeps.
    private const float GroundFrequency = 30f;
    // A contact just touching: the solver's spring may not vanish (numerical floor, Hz).
    private const float TouchFrequency = 1f;
    // The least damping of a tissue contact: the damping ratio of a linear spring-damper with the restitution of a soft
    // tissue impact, e about 0.3 (guess for the order: limbs do not bounce off the body), zeta = -ln e / sqrt(pi^2 + ln^2 e).
    private static readonly float TissueDamping = -MathF.Log(0.3f) / MathF.Sqrt(MathF.PI * MathF.PI + MathF.Log(0.3f) * MathF.Log(0.3f));

    // Another character's rendered surface (IsMeshPieceContact): the branch's own material stands.
    private void BioMeshPieceContact<TManifold>(CollidablePair pair, ref TManifold manifold,
        ref PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
    {
    }

    // Two dynamic bodies of the same simulation: the ragdoll touching itself. The tissue between them gives as a Hertz
    // contact up to the depth of both layers, then bone meets bone.
    private void BioSelfContact<TManifold>(CollidablePair pair, ref TManifold manifold,
        ref PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        if (BioParts is not { Count: > 0 } parts || contactWorld == null || manifold.Count == 0) return;
        if (!parts.TryGet(pair.A.BodyHandle.Value, out var a) || !parts.TryGet(pair.B.BodyHandle.Value, out var b)) return;
        var deepest = 0;
        for (var i = 1; i < manifold.Count; i++)
            if (manifold.GetDepth(i) > manifold.GetDepth(deepest)) deepest = i;
        var depth = manifold.GetDepth(deepest);
        var bodyA = contactWorld.Bodies.GetBodyReference(pair.A.BodyHandle);
        var bodyB = contactWorld.Bodies.GetBodyReference(pair.B.BodyHandle);
        var poseA = bodyA.Pose;
        var poseB = bodyB.Pose;
        var point = poseA.Position + manifold.GetOffset(deepest);
        // The normal points from B to A.
        var normal = manifold.GetNormal(deepest);
        var tissueA = a.At(poseA, point, -normal);
        var tissueB = b.At(poseB, point, normal);
        // The mass the solver gives the contact along its normal (the spring's frequency is per that mass): both bodies'
        // inverse masses and the turn the push makes about each centre,
        // 1/m = 1/mA + 1/mB + (rA x n) IA^-1 (rA x n) + (rB x n) IB^-1 (rB x n).
        var inverseMass = bodyA.LocalInertia.InverseMass + bodyB.LocalInertia.InverseMass
            + TurnInverseMass(bodyA, point - poseA.Position, normal) + TurnInverseMass(bodyB, point - poseB.Position, normal);
        if (!(inverseMass > 0)) return;
        var mass = 1f / inverseMass;
        var stiffness = BodyContactTissue.HertzStiffness(tissueA, tissueB, BodyContactTissue.EffectiveRadius(a.Radius, b.Radius));
        var hard = mass * MathF.Pow(2 * MathF.PI * BoneOnBoneFrequency, 2);
        var (frequency, damping) = BodyContactTissue.Spring(depth, stiffness, tissueA.Layer + tissueB.Layer, hard, mass,
            TouchFrequency, BoneOnBoneFrequency, TissueDamping);
        if (float.IsFinite(frequency) && float.IsFinite(damping))
            pairMaterial.SpringSettings = new SpringSettings(frequency, damping);
    }

    // How much a push along n at offset r turns the body, as an inverse mass: (r x n) I^-1 (r x n), I^-1 in world space.
    private static float TurnInverseMass(BodyReference body, Vector3 offset, Vector3 normal)
    {
        var arm = Vector3.Cross(offset, normal);
        var length = arm.Length();
        if (!(length > 1e-6f)) return 0;
        var v = Vector3.Transform(arm / length, Quaternion.Conjugate(body.Pose.Orientation));
        var m = body.LocalInertia.InverseInertiaTensor;
        var inverse = m.XX * v.X * v.X + m.YY * v.Y * v.Y + m.ZZ * v.Z * v.Z
            + 2 * (m.YX * v.X * v.Y + m.ZX * v.X * v.Z + m.ZY * v.Y * v.Z);
        return float.IsFinite(inverse) ? inverse * length * length : 0;
    }

    // The world's static geometry and everything else that keeps the firm default material. The friction is mu(v) at the
    // slip speed of each contact point, averaged over the points by their depth. The load and the patch of the deepest
    // point are kept for the rolling resistance of the next step (Ragdoll.StepContacts).
    private void BioGroundContact<TManifold>(CollidablePair pair, ref TManifold manifold,
        ref PairMaterialProperties pairMaterial) where TManifold : unmanaged, IContactManifold<TManifold>
    {
        if (BioParts is not { Count: > 0 } parts || contactWorld == null || manifold.Count == 0 ||
            pair.A.Mobility != CollidableMobility.Dynamic || pair.B.Mobility != CollidableMobility.Static ||
            !parts.TryGet(pair.A.BodyHandle.Value, out var part)) return;
        var body = contactWorld.Bodies.GetBodyReference(pair.A.BodyHandle);
        var velocity = body.Velocity;
        float sum = 0, weights = 0;
        var deepest = 0;
        for (var i = 0; i < manifold.Count; i++)
        {
            var speed = velocity.Linear + Vector3.Cross(velocity.Angular, manifold.GetOffset(i));
            var normal = manifold.GetNormal(i);
            var slip = (speed - normal * Vector3.Dot(speed, normal)).Length();
            // A point still ahead of touching carries little: a small weight keeps a manifold of such points defined.
            var weight = MathF.Max(0f, manifold.GetDepth(i)) + 1e-4f;
            sum += weight * BodyContactTissue.Coefficient(part.Friction, slip);
            weights += weight;
            if (manifold.GetDepth(i) > manifold.GetDepth(deepest)) deepest = i;
        }
        var mu = sum / weights;
        if (float.IsFinite(mu)) pairMaterial.FrictionCoefficient = mu;

        var depth = manifold.GetDepth(deepest);
        var inverseMass = body.LocalInertia.InverseMass;
        if (!(depth > 0) || !(inverseMass > 0)) return;
        var n = manifold.GetNormal(deepest);
        var pose = body.Pose;
        var tissue = part.At(pose, pose.Position + manifold.GetOffset(deepest), -n);
        var stiffness = BodyContactTissue.HertzStiffnessOnRigid(tissue, part.Radius);
        // The contact's mass along its normal, as for two parts (BioSelfContact).
        var hard = MathF.Pow(2 * MathF.PI * GroundFrequency, 2)
            / (inverseMass + TurnInverseMass(body, manifold.GetOffset(deepest), n));
        // The load: the ground keeps its firm spring (30 Hz on the contact's mass), which pushes k d at depth d. (Letting the
        // tissue give on the ground as well, Hertz as between two parts, was tried: bodies did not come to rest.) The
        // patch: how far that load presses the part's tissue on the ground (Hertz, up to its layer).
        var force = hard * depth;
        var pressed = stiffness > 0 ? MathF.Min(tissue.Layer, MathF.Pow(force / stiffness, 2f / 3f)) : 0;
        if (float.IsFinite(force) && float.IsFinite(pressed))
            parts.RecordGround(pair.A.BodyHandle.Value, new BioContactParts.Ground(true, depth, n, force,
                BodyContactTissue.PatchRadius(part.Radius, pressed), part.Friction.Kinetic, manifold.Count));
    }
}
