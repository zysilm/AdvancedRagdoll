// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;

namespace AdvancedRagdoll;

/// <summary>
/// The geometry of the Biomechanics shoulder (Ragdoll.Shoulder.cs), all of it measured on the thorax: the arm's direction
/// u in the chest's model space (as the chest carries it from the reference pose), its elevation from the thorax's
/// down and its plane of elevation (0 abduction, the arm out to the side; +90 degrees flexion, forward; -90 extension,
/// backward; 180 across the chest). Angles in radians.
/// <list type="bullet">
/// <item>The reach envelope: the largest elevation in each plane, through the clinical limits (flexion, abduction,
/// extension, adduction) and the horizontal ones at shoulder height (horizontal adduction across the chest, horizontal
/// abduction behind the coronal plane), linear in the plane between them. Its signed distance on the sphere (the angle
/// to the nearest point of its boundary; positive outside) is what the passive wall reads, so near the overhead pole,
/// where every plane meets, it stays a true distance.</item>
/// <item>The axial range of the upper arm narrows as the arm nears the edge of its envelope: Wang et al. 1998
/// (J Biomech 31:899) found the total axial range of the humerus to vary with its position in the shoulder's cone from
/// 157 down to 94 degrees on average (the abstract; the surfaces themselves were not at hand), so the range is scaled
/// from the profile's by 1 at the centre down to 94/157 at the envelope's edge, by the elevation's progress towards its
/// plane's limit. The shape in between (linear) is a guess.</item>
/// <item>The shoulder girdle: the scapulohumeral rhythm, about 2:1 glenohumeral to scapulothoracic after a setting
/// phase of the first 30 degrees (Inman, Saunders and Abbott 1944, J Bone Joint Surg 26:1, from memory; later
/// three-dimensional work finds 0.43 degrees of scapular upward rotation per degree of glenohumeral elevation, about
/// 2.3:1). The rig has no scapula; the clavicle stands for the girdle and turns by a third of the elevation past the
/// setting phase, and by a third of the arm's forward reach (protraction; retraction when the arm points backward: the
/// same ratio, a guess), within the clavicle's own cone.</item>
/// </list>
/// </summary>
internal static class ShoulderRhythm
{
    /// <summary>The setting phase of the rhythm: elevation before the girdle follows (Inman et al. 1944, from memory).</summary>
    internal const float SettingPhase = 30f * MathF.PI / 180f;
    /// <summary>The girdle's share of the elevation past the setting phase: 1 of 3 (2:1 rhythm).</summary>
    internal const float GirdleShare = 1f / 3f;
    /// <summary>Wang et al. 1998: the smallest over the largest total axial range of the humerus, 94 / 157.</summary>
    internal const float AxialNarrowing = 94f / 157f;
    /// <summary>Horizontal adduction (from the abducted arm at shoulder height across the chest) and horizontal abduction
    /// (behind the coronal plane), the profile has neither: AAOS normal values about 135 and 45 degrees (Greene and
    /// Heckman 1994, from memory).</summary>
    internal const float DefaultHorizontalAdduction = 135f * MathF.PI / 180f;
    internal const float DefaultHorizontalAbduction = 45f * MathF.PI / 180f;

    /// <summary>Elevation from the thorax's down and plane of elevation of a unit direction.</summary>
    internal static (float Elevation, float Plane) Angles(Vector3 u, Vector3 down, Vector3 forward, Vector3 outward)
    {
        var elevation = MathF.Acos(Math.Clamp(Vector3.Dot(u, down), -1f, 1f));
        var plane = MathF.Atan2(Vector3.Dot(u, forward), Vector3.Dot(u, outward));
        return (elevation, plane);
    }

    /// <summary>The reach envelope: the largest elevation as a function of the plane, linear between its knots.</summary>
    internal sealed class Envelope
    {
        private readonly float[] planes;
        private readonly float[] limits;

        /// <param name="flexion">Elevation in the forward plane.</param>
        /// <param name="extension">Elevation in the backward plane.</param>
        /// <param name="abduction">Elevation in the outward plane.</param>
        /// <param name="adduction">Elevation in the plane across the body (the arm past the trunk's midline).</param>
        /// <param name="horizontalAdduction">The plane the arm reaches across the chest at shoulder height (from the
        /// outward plane, more than 90 degrees).</param>
        /// <param name="horizontalAbduction">The angle the arm reaches behind the coronal plane at shoulder height.</param>
        internal Envelope(float flexion, float extension, float abduction, float adduction,
            float horizontalAdduction, float horizontalAbduction)
        {
            var half = MathF.PI / 2;
            horizontalAdduction = Math.Clamp(horizontalAdduction, half + 0.05f, MathF.PI - 0.05f);
            horizontalAbduction = Math.Clamp(horizontalAbduction, 0.05f, half - 0.05f);
            planes = new[] { -MathF.PI, -half, -horizontalAbduction, 0f, half, horizontalAdduction, MathF.PI };
            // The horizontal limits are measured at shoulder height: elevation 90 degrees in their planes.
            limits = new[] { adduction, extension, half, abduction, flexion, half, adduction };
        }

        /// <summary>The largest elevation in a plane.</summary>
        internal float Limit(float plane)
        {
            if (!float.IsFinite(plane)) return limits[3];
            while (plane > MathF.PI) plane -= 2 * MathF.PI;
            while (plane < -MathF.PI) plane += 2 * MathF.PI;
            for (var i = 1; i < planes.Length; i++)
                if (plane <= planes[i])
                {
                    var t = (plane - planes[i - 1]) / (planes[i] - planes[i - 1]);
                    return limits[i - 1] + t * (limits[i] - limits[i - 1]);
                }
            return limits[^1];
        }

        /// <summary>The boundary point in a plane.</summary>
        internal Vector3 Boundary(float plane, Vector3 down, Vector3 forward, Vector3 outward)
        {
            var limit = Limit(plane);
            return down * MathF.Cos(limit) + (outward * MathF.Cos(plane) + forward * MathF.Sin(plane)) * MathF.Sin(limit);
        }

        /// <summary>Whether a direction is inside: its elevation within its own plane's limit.</summary>
        internal bool Inside(Vector3 u, Vector3 down, Vector3 forward, Vector3 outward)
        {
            var (elevation, plane) = Angles(u, down, forward, outward);
            var flat = MathF.Sqrt(MathF.Pow(Vector3.Dot(u, forward), 2) + MathF.Pow(Vector3.Dot(u, outward), 2));
            if (flat < 1e-5f) return elevation < MathF.PI / 2;
            return elevation <= Limit(plane);
        }

        /// <summary>
        /// The signed distance on the sphere from a unit direction to the envelope's boundary (positive outside) and the
        /// nearest boundary point: a scan of the boundary every 2 degrees of plane, refined twice around the best.
        /// </summary>
        internal float SignedDistance(Vector3 u, Vector3 down, Vector3 forward, Vector3 outward, out Vector3 nearest)
        {
            var best = float.MaxValue;
            var bestPlane = 0f;
            var step = 2f * MathF.PI / 180f;
            for (var i = 0; i < 180; i++) Try(-MathF.PI + i * step);
            for (var refine = 0; refine < 2; refine++)
            {
                var centre = bestPlane;
                var fine = step / 10f;
                for (var i = -10; i <= 10; i++) Try(centre + i * fine);
                step = fine;
            }
            nearest = Boundary(bestPlane, down, forward, outward);
            var distance = MathF.Acos(Math.Clamp(-best, -1f, 1f));
            return Inside(u, down, forward, outward) ? -distance : distance;

            void Try(float plane)
            {
                // The largest cosine is the smallest angle.
                var c = -Vector3.Dot(u, Boundary(plane, down, forward, outward));
                if (c < best) { best = c; bestPlane = plane; }
            }
        }
    }

    /// <summary>How far the arm's elevation has gone towards its plane's limit, 0 hanging to 1 at the limit.</summary>
    internal static float Progress(Envelope envelope, Vector3 u, Vector3 down, Vector3 forward, Vector3 outward)
    {
        var (elevation, plane) = Angles(u, down, forward, outward);
        var flat = MathF.Sqrt(MathF.Pow(Vector3.Dot(u, forward), 2) + MathF.Pow(Vector3.Dot(u, outward), 2));
        if (flat < 1e-5f) return elevation < MathF.PI / 2 ? 0f : 1f;
        var limit = envelope.Limit(plane);
        return limit > 1e-4f ? Math.Clamp(elevation / limit, 0f, 1f) : 1f;
    }

    /// <summary>The factor on the profile's axial range at a progress: 1 down to <see cref="AxialNarrowing"/>.</summary>
    internal static float AxialScale(float progress) => 1f - (1f - AxialNarrowing) * Math.Clamp(progress, 0f, 1f);

    /// <summary>
    /// The girdle's target: the clavicle's lift (its outer end up) and protraction (its outer end forward), radians, for
    /// an arm at <paramref name="elevation"/> whose direction has the forward component <paramref name="forwardness"/>;
    /// a third of the elevation past the setting phase and a third of the reach angle asin(forwardness), together kept
    /// within <paramref name="cone"/>.
    /// </summary>
    internal static Vector2 GirdleTarget(float elevation, float forwardness, float cone)
    {
        var lift = MathF.Max(0f, elevation - SettingPhase) * GirdleShare;
        var protraction = MathF.Asin(Math.Clamp(forwardness, -1f, 1f)) * GirdleShare;
        var target = new Vector2(lift, protraction);
        var length = target.Length();
        var room = MathF.Max(0f, cone);
        return length > room && length > 0 ? target * (room / length) : target;
    }

    /// <summary>
    /// The passive tissue's moment, returned positive (it pushes x back), and its stiffness dM/dx, as a function of the
    /// overstep x alone (x = angle - bound: negative inside): the end-range exponential of PassiveTissue.EndRange over
    /// the last <paramref name="span"/> before the bound (zero short of it), atLimit at the bound, and past it a wall
    /// rising on with the slope it has there (PassiveTissue.Wall). A function of x only, so it is the derivative of a
    /// potential: the moment returns what it took.
    /// </summary>
    internal static (float Moment, float Stiffness) Resistance(float x, float span, float atLimit, float rate)
    {
        if (!(atLimit > 0) || !(span > 0) || !float.IsFinite(x) || !(x > -span)) return default;
        var floor = MathF.Exp(-rate * span);
        var scale = atLimit / (1 - floor);
        if (x <= 0)
        {
            var e = MathF.Exp(rate * x);
            return ((e - floor) * scale, rate * e * scale);
        }
        var slope = rate * scale;
        return (atLimit + slope * x, slope);
    }

    /// <summary>The bound a hand-off pose past it opens, as a ratchet: the opening (at least 0) is the overstep plus the
    /// margin at the start and afterwards only shrinks, as far as the joint itself has come back.</summary>
    internal static float Ratchet(float opened, float overstep, float margin)
        => float.IsFinite(overstep) ? MathF.Max(0f, MathF.Min(opened, overstep + margin)) : opened;
}
