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
    // Sideways growth for each unit of flattening (a half keeps the volume to a few percent).
    private const float Spread = 0.5f;

    /// <param name="clearance">Height of the hull's front above the ground, along the ground's normal.</param>
    /// <param name="give">How far the skin reaches past the hull's front.</param>
    /// <param name="facing">Cosine between the body's front and the way into the ground: on its side or back, nothing is
    /// pressed; between, it comes in smoothly.</param>
    public static float Press(float clearance, float give, float facing)
    {
        var turned = Math.Clamp((facing - MinimumFacing) / 0.4f, 0f, 1f);
        return Math.Clamp(1f - clearance / give, 0f, 1f) * turned * turned * (3f - 2f * turned);
    }

    public const float MinimumFacing = 0.3f;

    /// <summary>A point of the tissue relative to its root, flattened along <paramref name="normal"/>.</summary>
    public static Vector3 Offset(Vector3 offset, Vector3 normal, float press)
    {
        var (along, across) = Factors(press);
        return offset * across + normal * (Vector3.Dot(offset, normal) * (along - across));
    }

    /// <summary>The scale of a bone in the tissue. A bone scales along its own axes only: each takes its share of the
    /// normal, which changes smoothly as the body turns and is exact when an axis points at the ground.</summary>
    public static Vector3 Scale(Quaternion boneRotation, Vector3 normal, float press)
    {
        var (along, across) = Factors(press);
        var n = Vector3.Transform(normal, Quaternion.Inverse(boneRotation));
        return new Vector3(across) + (along - across) * n * n;
    }

    private static (float Along, float Across) Factors(float press)
    {
        var flat = StructuralMeshFitter.SoftPress * press;
        return (1f - flat, 1f + Spread * flat);
    }
}
