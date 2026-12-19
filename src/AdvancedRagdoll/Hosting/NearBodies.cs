// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.Recording;

namespace AdvancedRagdoll.Hosting;

/// <summary>One capsule of a character's volume, in world space: the same capsules a ragdoll collides with.</summary>
internal struct BodyCapsule
{
    public Vector3 A, B;
    public float Radius;
    /// <summary>Skeleton index of the bone at the end of the segment (for the log).</summary>
    public int Bone;
}

/// <summary>Another character close to a falling body: its volume this frame.</summary>
internal sealed class NearBody
{
    public nint Actor;
    /// <summary>Moved by its own ragdoll (the capsules are where physics has it); false: by its animation.</summary>
    public bool Ragdoll;
    public int Count;
    public BodyCapsule[] Capsules = Array.Empty<BodyCapsule>();

    internal void Reserve(int count)
    {
        if (Capsules.Length < count) Array.Resize(ref Capsules, Math.Max(count, 24));
    }
}

/// <summary>The characters near a body whose death animation still plays. The ragdoll reads them itself
/// (Ragdoll.NearBodies.cs); a replay hands back what was recorded (<see cref="RecordType.NearBodies"/>).</summary>
internal interface IHostNearBodies
{
    /// <summary>The characters whose volume reaches into the sphere. Fills the first entries of <paramref name="into"/>,
    /// which keeps and reuses its objects from frame to frame, and returns how many.</summary>
    int Read(Vector3 center, float radius, List<NearBody> into);

    /// <summary>Reads a <see cref="RecordType.NearBodies"/> record back, as <see cref="Read"/> answers.</summary>
    static int ReadRecord(RagdollRecord record, List<NearBody> into)
    {
        var count = record[0].AsInt;
        for (var i = 0; i < count; i++)
        {
            if (into.Count <= i) into.Add(new NearBody());
            var body = into[i];
            var at = 1 + 5 * i;
            body.Actor = (nint)record[at].AsULong;
            body.Ragdoll = record[at + 1].AsBool;
            body.Count = record[at + 2].Data.Length / 4;
            body.Reserve(body.Count);
            for (var k = 0; k < body.Count; k++)
                body.Capsules[k] = new BodyCapsule
                {
                    Bone = record[at + 2].IntAt(k),
                    A = End(record[at + 3], 2 * k),
                    B = End(record[at + 3], 2 * k + 1),
                    Radius = record[at + 4].FloatAt(k),
                };
        }
        return count;

        static Vector3 End(in RecValue ends, int i) => new(ends.FloatAt(3 * i), ends.FloatAt(3 * i + 1), ends.FloatAt(3 * i + 2));
    }

    /// <summary>Name of a bone of a character <see cref="Read"/> returned, when known.</summary>
    string? BoneName(nint actor, int bone) => null;
}
