// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;

namespace AdvancedRagdoll.Hosting;

/// <summary>A character's body pose as one ragdoll wrote it: the skeleton root it was written against and the
/// model-space pose of the body skeleton (part 0).</summary>
internal sealed class BoardPose
{
    public RootTransform Root;
    public BoneQs[] Pose = Array.Empty<BoneQs>();
    public int Count;

    private bool boundsKnown;
    private Vector3 boundsCenter;
    private float boundsRadius;

    internal void Changed() => boundsKnown = false;

    /// <summary>A sphere around the bones in model space (unscaled). Computed once per published pose, and only when
    /// somebody asks.</summary>
    public void ModelBounds(out Vector3 center, out float radius)
    {
        if (!boundsKnown)
        {
            var min = new Vector3(float.MaxValue);
            var max = new Vector3(float.MinValue);
            for (var i = 0; i < Count; i++)
            {
                var t = Pose[i].Translation;
                var p = new Vector3(t.X, t.Y, t.Z);
                min = Vector3.Min(min, p);
                max = Vector3.Max(max, p);
            }
            boundsCenter = Count > 0 ? (min + max) * 0.5f : Vector3.Zero;
            boundsRadius = Count > 0 ? (max - min).Length() * 0.5f : 0f;
            boundsKnown = true;
        }
        center = boundsCenter;
        radius = boundsRadius;
    }
}

/// <summary>A character with a ragdoll, armed or already moved by physics, and the entity it was armed for.</summary>
internal readonly record struct BoardActor(nint Actor, uint Entity);

/// <summary>
/// Where the ragdolls of one host tell each other what they wrote (docs/MESH_COLLIDERS.md §3.3). A character that is
/// itself driven by a ragdoll must be seen by the other ragdolls in the pose that ragdoll gave it, not in the
/// animation the game evaluates before the write-back: which of the two a collider reads would otherwise depend on the
/// order the controllers run in. Each ragdoll publishes its body pose after its write-back and withdraws it when it
/// stops; a reader gets the last published pose (at most one frame old).
/// </summary>
internal interface IHostPoseBoard
{
    /// <summary>After a ragdoll's write-back: the pose it wrote to <paramref name="actor"/>.</summary>
    void Publish(nint actor, RootTransform root, ReadOnlySpan<BoneQs> pose);

    /// <summary>The ragdoll of <paramref name="actor"/> stopped.</summary>
    void Withdraw(nint actor);

    /// <summary>The last published pose of <paramref name="actor"/>; false when no ragdoll drives it.</summary>
    bool TryRead(nint actor, out BoardPose pose);

    /// <summary>The ragdoll of <paramref name="actor"/> was armed (its death animation still plays).</summary>
    void Join(nint actor, uint entity) { }

    /// <summary>Every character with a ragdoll, armed or moving. False when the board cannot tell: a waiting ragdoll
    /// then never starts on another body (Ragdoll.BodyHandoff.cs).</summary>
    bool ListActors(List<BoardActor> into) => false;

    /// <summary>The capsule colliders of <paramref name="actor"/> in other ragdolls must follow its published pose
    /// from now on: a body handoff froze its animation in the middle of the fall (or it is what another body landed
    /// on), so the pose the game evaluates is not where the character lies.</summary>
    void FollowColliders(nint actor) { }

    /// <summary>Whether <see cref="FollowColliders"/> was asked for this character's ragdoll.</summary>
    bool CollidersFollow(nint actor) => false;
}

/// <summary>The board a host shares between all its controllers (render thread only).</summary>
internal sealed class RagdollPoseBoard : IHostPoseBoard
{
    private readonly Dictionary<nint, BoardPose> poses = new();
    private readonly Dictionary<nint, uint> members = new();
    private readonly HashSet<nint> followed = new();

    /// <summary>False: the board does not say who is on it, which switches the body handoff off (tests, comparisons).</summary>
    public bool ListsActors { get; init; } = true;

    public void Publish(nint actor, RootTransform root, ReadOnlySpan<BoneQs> pose)
    {
        if (actor == 0) return;
        if (!poses.TryGetValue(actor, out var entry)) poses[actor] = entry = new BoardPose();
        if (entry.Pose.Length < pose.Length) entry.Pose = new BoneQs[pose.Length];
        pose.CopyTo(entry.Pose);
        entry.Count = pose.Length;
        entry.Root = root;
        entry.Changed();
    }

    public void Withdraw(nint actor)
    {
        poses.Remove(actor);
        members.Remove(actor);
        followed.Remove(actor);
    }

    public bool TryRead(nint actor, out BoardPose pose) => poses.TryGetValue(actor, out pose!);

    public void Join(nint actor, uint entity)
    {
        if (actor != 0) members[actor] = entity;
    }

    public bool ListActors(List<BoardActor> into)
    {
        if (!ListsActors) return false;
        foreach (var (actor, entity) in members) into.Add(new BoardActor(actor, entity));
        return true;
    }

    public void FollowColliders(nint actor)
    {
        if (members.ContainsKey(actor)) followed.Add(actor);
    }

    public bool CollidersFollow(nint actor) => followed.Contains(actor);
}
