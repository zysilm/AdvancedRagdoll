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
}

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
}

/// <summary>The board a host shares between all its controllers (render thread only).</summary>
internal sealed class RagdollPoseBoard : IHostPoseBoard
{
    private readonly Dictionary<nint, BoardPose> poses = new();

    public void Publish(nint actor, RootTransform root, ReadOnlySpan<BoneQs> pose)
    {
        if (actor == 0) return;
        if (!poses.TryGetValue(actor, out var entry)) poses[actor] = entry = new BoardPose();
        if (entry.Pose.Length < pose.Length) entry.Pose = new BoneQs[pose.Length];
        pose.CopyTo(entry.Pose);
        entry.Count = pose.Length;
        entry.Root = root;
    }

    public void Withdraw(nint actor) => poses.Remove(actor);

    public bool TryRead(nint actor, out BoardPose pose) => poses.TryGetValue(actor, out pose!);
}
