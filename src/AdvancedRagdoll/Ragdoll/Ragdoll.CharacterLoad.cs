// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The weight a ragdoll puts on an animated character it lies on, and the pose correction that shows it (tests/BodyOnCharacter).
// Generic: the load is measured per collider from the contact impulses, whatever the character's shape.
using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.Recording;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuPhysics.Constraints.Contact;
using BepuUtilities;

namespace AdvancedRagdoll;

/// <summary>
/// A rigid correction the host applies to one bone of a character, in that character's model space (unscaled, the
/// space of its skeleton's model pose): the bone's model position p becomes <c>Rotate(p, ModelRotation) +
/// ModelOffset</c> and its model rotation r becomes <c>ModelRotation * r</c>. A bone not listed takes the correction of
/// its nearest listed ancestor (it is carried rigidly); bones with no listed ancestor are left alone.
/// </summary>
internal readonly record struct CharacterBoneOffset(int Bone, Vector3 ModelOffset, Quaternion ModelRotation)
{
    /// <summary>The bone's corrected model position.</summary>
    public Vector3 Apply(Vector3 position) => Vector3.Transform(position, ModelRotation) + ModelOffset;
}

public unsafe partial class Ragdoll
{
    // The hold only damps the bones' idle motion: they are not lowered under the load. Measured offline, lowering the
    // surface a ragdoll rests on, even by 5 mm at 3 cm/s, tipped bodies that rested marginally (draped over a narrow
    // back, lying on a steep one) into slipping (tests/BodyOnCharacter).
    private const float LoadFilterTime = 2.0f;            // s: the measured load is smoothed this much (contact impulses are noisy)
    // A bone carrying at least this load (N) is held fully toward its slow pose; less, proportionally.
    private const float LoadFullHold = 150f;
    private const float LoadMinimum = 20f;                // N: less on a bone is noise
    private const float LoadHoldFilterTime = 3f;          // s: the held pose follows the animation this slowly
    private const float LoadWeightTime = 0.3f;            // s: holds blend in and out this fast
    // The character moving: the correction fades out above these (root speed m/s, yaw rate rad/s).
    private const float LoadFadeSpeed = 0.3f;
    private const float LoadFadeYawRate = 0.35f;
    private const float LoadFadeTime = 0.2f;
    private static readonly float[] LoadParentShare = { 0.6f, 0.3f };

    private sealed class CharacterLoadState
    {
        public float[] Load = Array.Empty<float>();
        public float[] Hold = Array.Empty<float>();
        public Vector3[] Filtered = Array.Empty<Vector3>();
        public Quaternion[] FilteredRotation = Array.Empty<Quaternion>();
        public Vector3[] Given = Array.Empty<Vector3>();
        public Quaternion[] GivenRotation = Array.Empty<Quaternion>();
        public bool[] HasFiltered = Array.Empty<bool>();
        public float Fade = 1f;
        public Vector3 LastRoot;
        public Quaternion LastRotation;
        public bool HasRoot;
        public long LastQueryFrame = -10;
    }

    private readonly Dictionary<nint, CharacterLoadState> characterLoads = new();
    private float lastFrameDt = 1f / 60f;
    // Render frames seen (every OnRenderFrame call, whether or not it stepped): whether the host applied last frame's
    // correction is whether it asked for it on the previous render frame.
    private long characterLoadFrame;

    private struct BodyRefs : IForEach<int>
    {
        public int A, B, Count;
        public void LoopBody(int i) { if (Count == 0) A = i; else if (Count == 1) B = i; Count++; }
    }

    private struct FloatList : IForEach<float>
    {
        public float[] Values;
        public int Count;
        public void LoopBody(float v) { if (Count < Values.Length) Values[Count] = v; Count++; }
    }

    private static int TypeIdOf<T>() where T : unmanaged, IConstraintDescription<T> => T.ConstraintTypeId;
    private static readonly int LoadC1 = TypeIdOf<Contact1>(), LoadC2 = TypeIdOf<Contact2>(), LoadC3 = TypeIdOf<Contact3>(),
        LoadC4 = TypeIdOf<Contact4>(), LoadN2 = TypeIdOf<Contact2Nonconvex>(), LoadN3 = TypeIdOf<Contact3Nonconvex>(),
        LoadN4 = TypeIdOf<Contact4Nonconvex>();

    /// <summary>
    /// The upward force (N) the ragdoll rests on each of a character's colliders with, from the last step's contact
    /// impulses: per contact, its normal impulse over the substep, times how much its normal points up into the ragdoll.
    /// A capsule's load is shared between its two bones; a mesh piece's goes to its bone.
    /// </summary>
    private void MeasureCharacterLoads(in NpcCollisionState state, float[] perBone)
    {
        Array.Clear(perBone);
        if (simulation == null || state.IsFallback) return;
        var pieces = new Dictionary<int, (int Bone, int Parent)>(state.BoneStatics.Count);
        foreach (var piece in state.BoneStatics) pieces[piece.Handle.Value] = (piece.BoneIndex, piece.ParentBoneIndex);
        var substep = FixedTimestep / Math.Max(1, simulation.Solver.SubstepCount);
        var bodies = simulation.Bodies;
        var impulseBuffer = new float[16];
        var solver = simulation.Solver;
        var grounded = corpseTraversal.GroundedBodies;
        foreach (var rb in ragdollBones)
        {
            if (!bodies.BodyExists(rb.BodyHandle)) continue;
            // A body lying on the ground is not carried, whatever pokes under it (a walker's foot or shin).
            if (grounded.Contains(rb.BodyHandle.Value)) continue;
            ref var location = ref bodies.HandleToLocation[rb.BodyHandle.Value];
            ref var constraints = ref bodies.Sets[location.SetIndex].Constraints[location.Index];
            for (var c = 0; c < constraints.Count; c++)
            {
                var handle = constraints[c].ConnectingConstraintHandle;
                ref var where = ref solver.HandleToConstraint[handle.Value];
                var type = where.TypeId;
                if (type != LoadC1 && type != LoadC2 && type != LoadC3 && type != LoadC4 && type != LoadN2 && type != LoadN3 && type != LoadN4)
                    continue;
                var refs = new BodyRefs();
                solver.EnumerateConnectedBodyReferences(handle, ref refs);
                if (refs.Count < 2) continue;
                int a = where.SetIndex == 0 ? bodies.ActiveSet.IndexToHandle[refs.A].Value : refs.A;
                int b = where.SetIndex == 0 ? bodies.ActiveSet.IndexToHandle[refs.B].Value : refs.B;
                var ragdollIsA = a == rb.BodyHandle.Value;
                if (!pieces.TryGetValue(ragdollIsA ? b : a, out var piece)) continue;
                var impulses = new FloatList { Values = impulseBuffer };
                Array.Clear(impulseBuffer);
                solver.EnumerateAccumulatedImpulses(handle, ref impulses);
                // Normals point from B to A: into the ragdoll when it is A.
                var sign = ragdollIsA ? 1f : -1f;
                var load = 0f;
                if (type == LoadN2 || type == LoadN3 || type == LoadN4)
                {
                    // Per contact: tangent (2), penetration.
                    if (type == LoadN2) { solver.GetDescription(handle, out Contact2Nonconvex d); load = N(d.Contact0.Normal, 0) + N(d.Contact1.Normal, 1); }
                    else if (type == LoadN3) { solver.GetDescription(handle, out Contact3Nonconvex d); load = N(d.Contact0.Normal, 0) + N(d.Contact1.Normal, 1) + N(d.Contact2.Normal, 2); }
                    else { solver.GetDescription(handle, out Contact4Nonconvex d); load = N(d.Contact0.Normal, 0) + N(d.Contact1.Normal, 1) + N(d.Contact2.Normal, 2) + N(d.Contact3.Normal, 3); }
                    float N(Vector3 normal, int i) => 3 * i + 2 < 16 ? MathF.Max(0f, impulses.Values[3 * i + 2]) * MathF.Max(0f, sign * normal.Y) : 0f;
                }
                else
                {
                    // Tangent (2), one penetration impulse per contact, twist; one normal for all.
                    Vector3 normal;
                    int count;
                    if (type == LoadC1) { solver.GetDescription(handle, out Contact1 d); normal = d.Normal; count = 1; }
                    else if (type == LoadC2) { solver.GetDescription(handle, out Contact2 d); normal = d.Normal; count = 2; }
                    else if (type == LoadC3) { solver.GetDescription(handle, out Contact3 d); normal = d.Normal; count = 3; }
                    else { solver.GetDescription(handle, out Contact4 d); normal = d.Normal; count = 4; }
                    var sum = 0f;
                    for (var i = 0; i < count; i++) sum += MathF.Max(0f, impulses.Values[2 + i]);
                    load = sum * MathF.Max(0f, sign * normal.Y);
                }
                load /= substep;
                if (!(load > 0f) || !float.IsFinite(load)) continue;
                if (piece.Parent >= 0 && piece.Parent < perBone.Length)
                {
                    perBone[piece.Parent] += 0.5f * load;
                    load *= 0.5f;
                }
                if (piece.Bone >= 0 && piece.Bone < perBone.Length) perBone[piece.Bone] += load;
            }
        }
    }

    /// <summary>
    /// The characters a load correction can be asked for this frame (see <see cref="GetCharacterLoadCorrection"/>): those
    /// whose colliders this ragdoll tracks on their skeleton (bone capsules or exact mesh pieces; not a single fallback
    /// capsule, not posed by a ragdoll of their own). Returns the number of addresses written.
    /// </summary>
    internal int GetCharacterLoadCandidates(Span<nint> destination)
    {
        if (simulation == null || !isActive) return 0;
        var written = 0;
        foreach (var state in npcCollisionStates)
        {
            if (written >= destination.Length) break;
            if (state.IsFallback || state.RagdollDriven || state.NpcAddress == nint.Zero) continue;
            destination[written++] = state.NpcAddress;
        }
        return written;
    }

    /// <summary>
    /// The pose correction that shows a ragdoll's weight on an animated character (tests/BodyOnCharacter). Call it once per
    /// rendered frame, after <see cref="OnRenderFrame"/>, for each character the ragdoll collides with that the host
    /// can pose and will apply the result to; apply the result to that character's skeleton before this ragdoll's next
    /// <see cref="OnRenderFrame"/> reads it (see <see cref="CharacterBoneOffset"/> for how). Returns the number of offsets
    /// written (0: leave the character alone). The bones loaded by the ragdoll (by the contact impulses), and one and two
    /// parent levels above them less, are held toward a slowly following pose, which damps their idle motion under the
    /// ragdoll. The correction fades out while the character moves or turns, and when the ragdoll leaves it. The ragdoll
    /// assumes the host applied what it returned on the previous render frame when it reads the pose back (a render
    /// frame without a call starts the correction over).
    /// </summary>
    internal int GetCharacterLoadCorrection(nint address, Span<CharacterBoneOffset> destination)
    {
        if (simulation == null || !isActive || address == nint.Zero) return 0;
        var index = -1;
        for (var i = 0; i < npcCollisionStates.Count; i++)
            if (npcCollisionStates[i].NpcAddress == address) { index = i; break; }
        if (index < 0) return 0;
        var state = npcCollisionStates[index];
        if (state.IsFallback || state.RagdollDriven) return 0;
        var ns = skeletons.TryGetSkeleton(address, PosePurpose.ColliderFrame);
        if (ns == null || !ns.HasRoot) return 0;
        var count = Math.Min(ns.BoneCount, ns.ParentCount);
        if (count <= 0) return 0;

        if (!characterLoads.TryGetValue(address, out var load) || load.Load.Length != count)
        {
            load = new CharacterLoadState
            {
                Load = new float[count], Hold = new float[count], Filtered = new Vector3[count],
                FilteredRotation = new Quaternion[count], Given = new Vector3[count], GivenRotation = new Quaternion[count],
                HasFiltered = new bool[count],
            };
            Array.Fill(load.GivenRotation, Quaternion.Identity);
            characterLoads[address] = load;
        }
        // What was given last frame was applied (the host called last frame); otherwise the pose read is the animation.
        var applied = load.LastQueryFrame == characterLoadFrame - 1;
        load.LastQueryFrame = characterLoadFrame;

        var dt = Math.Clamp(lastFrameDt, 1e-4f, 0.1f);
        var root = ns.Root;

        // Fade: the character's root moving or turning.
        var moving = 0f;
        if (load.HasRoot)
        {
            var travel = root.Position - load.LastRoot;
            var speed = new Vector2(travel.X, travel.Z).Length() / dt;
            var turn = 2f * MathF.Acos(Math.Clamp(MathF.Abs(Quaternion.Dot(Quaternion.Normalize(root.Rotation), load.LastRotation)), 0f, 1f)) / dt;
            moving = speed > LoadFadeSpeed || turn > LoadFadeYawRate ? 1f : 0f;
        }
        load.LastRoot = root.Position;
        load.LastRotation = Quaternion.Normalize(root.Rotation);
        load.HasRoot = true;
        load.Fade += ((1f - moving) - load.Fade) * (1f - MathF.Exp(-dt / LoadFadeTime));

        // Load per bone, then the hold targets (loaded bones and, less, their parents).
        var perBone = new float[count];
        // While the ragdoll is grabbed it hangs from the grab, not on the character: no load (a held arm moving the ragdoll
        // about was frozen by the hold).
        if (grabSlots.Count == 0) MeasureCharacterLoads(state, perBone);
        var loadBlend = 1f - MathF.Exp(-dt / LoadFilterTime);
        for (var b = 0; b < count; b++) { load.Load[b] += (perBone[b] - load.Load[b]) * loadBlend; perBone[b] = load.Load[b]; }
        var holdTarget = new float[count];
        for (var b = 0; b < count; b++)
        {
            var l = perBone[b];
            if (l < LoadMinimum) continue;
            var hold = MathF.Min(1f, l / LoadFullHold);
            holdTarget[b] = MathF.Max(holdTarget[b], hold);
            var p = (int)ns.Parent(b);
            for (var level = 0; level < LoadParentShare.Length && p >= 0 && p < count; level++, p = ns.Parent(p))
                holdTarget[p] = MathF.Max(holdTarget[p], hold * LoadParentShare[level]);
        }

        // Each held bone goes toward its slowly following pose, position and rotation alike: a collider posed by the
        // bone's whole transform (a mesh piece) moves with the bone's rotation as much as with its position, so holding
        // the position alone left the surface a ragdoll rests on rocking (tests/BodyOnCharacter, exact collision).
        var weightBlend = 1f - MathF.Exp(-dt / LoadWeightTime);
        var filterBlend = 1f - MathF.Exp(-dt / LoadHoldFilterTime);
        var written = 0;
        for (var b = 0; b < count; b++)
        {
            var bone = ns.ModelPose[b];
            var read = new Vector3(bone.Translation.X, bone.Translation.Y, bone.Translation.Z);
            var readRotation = Quaternion.Normalize(bone.Rotation);
            // The animation: what was read, with last frame's correction undone.
            var inverse = applied ? Quaternion.Inverse(load.GivenRotation[b]) : Quaternion.Identity;
            var animated = applied ? Vector3.Transform(read - load.Given[b], inverse) : read;
            var animatedRotation = applied ? Quaternion.Normalize(inverse * readRotation) : readRotation;
            load.Hold[b] += (holdTarget[b] - load.Hold[b]) * weightBlend;
            if (!load.HasFiltered[b] || load.Hold[b] < 1e-3f)
            {
                load.Filtered[b] = animated;
                load.FilteredRotation[b] = animatedRotation;
                load.HasFiltered[b] = true;
            }
            else
            {
                load.Filtered[b] += (animated - load.Filtered[b]) * filterBlend;
                load.FilteredRotation[b] = Quaternion.Normalize(Quaternion.Slerp(load.FilteredRotation[b], animatedRotation, filterBlend));
            }
            var own = load.Hold[b] >= 1e-3f;
            var parent = (int)ns.Parent(b);
            Vector3 offset;
            Quaternion rotation;
            if (own)
            {
                // The held pose, then the rigid correction that takes the animated bone there.
                var w = load.Fade * load.Hold[b];
                var heldPosition = animated + w * (load.Filtered[b] - animated);
                var heldRotation = Quaternion.Normalize(Quaternion.Slerp(animatedRotation, load.FilteredRotation[b], w));
                rotation = Quaternion.Normalize(heldRotation * Quaternion.Inverse(animatedRotation));
                offset = heldPosition - Vector3.Transform(animated, rotation);
            }
            else if (parent >= 0 && parent < b)
            {
                // What the host ends up applying to this bone: its nearest listed ancestor's.
                offset = load.Given[parent];
                rotation = load.GivenRotation[parent];
            }
            else
            {
                offset = Vector3.Zero;
                rotation = Quaternion.Identity;
            }
            load.Given[b] = offset;
            load.GivenRotation[b] = rotation;
            if (!own || written >= destination.Length) continue;
            destination[written++] = new CharacterBoneOffset(b, offset, rotation);
        }
        return written;
    }
}
