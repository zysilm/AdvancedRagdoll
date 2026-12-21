// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;

namespace AdvancedRagdoll;

/// <summary>Soft tissue between a trunk hull and the ground: how hard it is pressed, and what that does to its bones.
/// <c>press</c> runs from 0 (free) to 1 (the hull itself is down).</summary>
internal static class SoftFlattening
{
    // Pressed flat the tissue gives way sideways, less along the body: 0.7 x 1.28 x 1.11 keeps the volume.
    private const float AcrossGrowth = 0.28f;
    private const float LengthGrowth = 0.11f;

    /// <param name="clearance">Height of the hull above the ground on the tissue's side of the body, along the ground's normal.</param>
    /// <param name="give">How far the skin reaches past the hull.</param>
    /// <param name="facing">Cosine between the body's front and the way into the ground: on its side or back, nothing is
    /// pressed; between, it comes in smoothly.</param>
    public static float Press(float clearance, float give, float facing)
        => Math.Clamp(1f - clearance / give, 0f, 1f) * Facing(facing);

    /// <summary>How much of the flattening applies with the body's front turned this far to the ground (cosine). The trunk
    /// hull is drawn in by the same share on each of its facets, so its sides and back are the body's own.</summary>
    public static float Facing(float facing)
    {
        var turned = Math.Clamp((facing - MinimumFacing) / 0.4f, 0f, 1f);
        return turned * turned * (3f - 2f * turned);
    }

    public const float MinimumFacing = 0.3f;

    /// <summary>The space the tissue is flattened in, all in one space with its bones: the ground's normal; the way
    /// across the body in the ground's plane; the fixed point, at the tissue's root but on the body's midline, so the two
    /// sides part instead of running into each other; and the point that meets the ground.</summary>
    public readonly record struct Frame(Vector3 Normal, Vector3 Across, Vector3 Center, Vector3 Tip)
    {
        /// <param name="lateral">The body's own sideways axis; the ground need not lie along it.</param>
        public static Frame Make(Vector3 normal, Vector3 lateral, Vector3 center, Vector3 tip)
            => new(normal, Vector3.Normalize(lateral - normal * Vector3.Dot(lateral, normal)), center, tip);
    }

    /// <summary>Where a bone of the tissue goes, how it is turned and how it is scaled. A bone scales along its own axes
    /// only, and they are not the ground's: each takes its share. The turn (a few degrees) keeps the pressed side level
    /// with the ground, and the bone is placed so that the tissue is right where it meets the ground.</summary>
    public static (Vector3 Position, Quaternion Rotation, Vector3 Scale) Place(Vector3 position, Quaternion rotation,
        in Frame frame, float press)
    {
        var along = 1f - StructuralMeshFitter.SoftPress * press;
        var across = 1f + AcrossGrowth * press;
        var rest = 1f + LengthGrowth * press;

        var inverse = Quaternion.Inverse(rotation);
        var n = Vector3.Transform(frame.Normal, inverse);
        var a = Vector3.Transform(frame.Across, inverse);
        // Shared out as powers the three factors multiply to the same volume whatever the bone's axes.
        float Share(float normal, float sideways)
        {
            float toNormal = normal * normal, toSide = sideways * sideways;
            return MathF.Pow(along, toNormal) * MathF.Pow(across, toSide) * MathF.Pow(rest, MathF.Max(0f, 1f - toNormal - toSide));
        }
        var scale = new Vector3(Share(n.X, a.X), Share(n.Y, a.Y), Share(n.Z, a.Z));

        var level = Vector3.Normalize(n / scale);
        var axis = Vector3.Cross(level, n);
        var turned = Quaternion.Normalize(rotation * Quaternion.Normalize(new Quaternion(axis, 1f + Vector3.Dot(level, n))));

        var tip = frame.Tip - frame.Center;
        var moved = frame.Center + tip * rest + frame.Normal * (Vector3.Dot(tip, frame.Normal) * (along - rest)) +
                    frame.Across * (Vector3.Dot(tip, frame.Across) * (across - rest));
        return (moved - Vector3.Transform(scale * Vector3.Transform(frame.Tip - position, inverse), turned), turned, scale);
    }
}
