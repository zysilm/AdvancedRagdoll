// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.Hosting;

namespace AdvancedRagdoll;

/// <summary>Warns about unusable poses: at once for an actor's first, then at most every ten seconds.</summary>
internal sealed class InvalidPoseLog(IRagdollLog log, string owner)
{
    private const long IntervalMs = 10_000;
    private readonly Dictionary<nint, (long At, int Skipped)> last = new();

    /// <param name="bone">The body bone to blame, or -1 for the skeleton root.</param>
    internal void Skeleton(nint actor, IHostSkeleton skeleton, int bone, string consequence)
    {
        if (!Due(actor, out var skipped)) return;
        var root = skeleton.Root;
        var what = "skeleton root";
        if (bone >= 0 && bone < skeleton.BoneCount)
        {
            ref var pose = ref skeleton.ModelPose[bone];
            what = $"bone '{(bone < skeleton.BoneNameCount ? skeleton.BoneName(bone) : null)}' (#{bone}) " +
                   $"translation {pose.Translation} rotation {pose.Rotation}, skeleton root";
        }
        Warn(actor, $"{what} position {root.Position} rotation {root.Rotation}", consequence, skipped);
    }

    internal void Value(nint actor, string what, Vector3 position, Quaternion rotation, string consequence)
    {
        if (Due(actor, out var skipped))
            Warn(actor, $"{what} position {position} rotation {rotation}", consequence, skipped);
    }

    private void Warn(nint actor, string what, string consequence, int skipped)
        => log.Warning($"{owner}: unusable pose for 0x{actor:X}: {what}; {consequence}" +
                       (skipped > 0 ? $" ({skipped} more since the last warning)" : ""));

    // Not the host's clock: its readings are recorded for replays.
    private bool Due(nint actor, out int skipped)
    {
        var now = Environment.TickCount64;
        var known = last.TryGetValue(actor, out var state);
        skipped = state.Skipped;
        var due = !known || now - state.At >= IntervalMs;
        last[actor] = due ? (now, 0) : (state.At, skipped + 1);
        return due;
    }
}
