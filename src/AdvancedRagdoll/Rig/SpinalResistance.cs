// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;

namespace AdvancedRagdoll;

/// <summary>The ranges of one spinal joint in radians: forward bend, backward bend, side bend and axial twist (each
/// to one side).</summary>
internal readonly record struct SpinalRange(float Flexion, float Extension, float Lateral, float Axial)
{
    public static SpinalRange operator +(SpinalRange a, SpinalRange b) =>
        new(a.Flexion + b.Flexion, a.Extension + b.Extension, a.Lateral + b.Lateral, a.Axial + b.Axial);
}

/// <summary>One direction of a passive joint: no moment up to <see cref="Start"/> (radians), then a moment that grows
/// exponentially and reaches <see cref="EndMoment"/> (N m) at Start + Span.</summary>
internal readonly record struct PassiveCurve(float Start, float Span, float EndMoment, float Growth);

// Passive resistance of the spine, the neck and the head (Ragdoll.Torso.cs).
//
// Segment ranges. White & Panjabi, Clinical Biomechanics of the Spine (2nd ed. 1990), "representative" angles per motion
// segment: flexion plus extension, lateral bend to one side, axial rotation to one side. The thoracic and L1-L2 flexion-
// extension values were checked against secondary sources (T1-T5 4, T6-T7 5, T7-T9 6, T10 9, T11-T12 12; L1-L2 12);
// the cervical, lumbar, lateral and axial values are from memory. In vitro segment ranges overstate what a whole body
// does, so the table only says how a region's range is SHARED between the game's joints; the region's total is the
// clinical normal range (AAOS, from memory, the same numbers the replay tool measures against): thoracolumbar flexion
// 80, extension 25, lateral 35, rotation 45 degrees; cervical 45, 45, 45, 60.
//
// The game's spine has five joints from the pelvis to the head. Mapped by height along the reference pose (pelvis origin
// = the lumbosacral joint, head origin = the skull base; the ragdoll's sebo_a starts at the pelvis origin, sebo_b sits
// at 27 %, sebo_c at 50 %, kubi at 76 % of that span; a real S1-C0 spine has T12-L1 at 31 %, C7-T1 at 79 %), every
// motion segment goes to the nearest joint (the vertebrae between two joints are one rigid body in the ragdoll):
//   pelvis -> sebo_a  lower lumbar       L3-S1    (L3-L4, L4-L5, L5-S1)
//   sebo_a -> sebo_b  thoracolumbar      T10-L3   (T10-T11 .. L2-L3)
//   sebo_b -> sebo_c  mid thoracic       T5-T10   (T5-T6 .. T9-T10, rib cage)
//   sebo_c -> kubi    lower neck         T1-T5 and C4-T1
//   kubi   -> kao     upper neck         C0-C4    (incl. the atlanto-axial joint, half of all neck rotation)
// So the lumbar joints take most of the bend and little twist, the thoracic joint most of the trunk's twist.
//
// Moment. Each direction is a curve in its own joint's range: a neutral zone without resistance (Slack of the range;
// Panjabi 1992's neutral zone, from memory, about a fifth of a segment's range), then
//   M(u) = EndMoment * (exp(B u) - 1) / (exp(B) - 1),  u = (angle - slack) / (range - slack)
// reaching EndMoment at the end of the range and rising further beyond it (linear from 1.5 ranges on, so the stiffness
// stays finite). B from the passive stiffness of the lumbar torso by quarter of its range (McGill, Seguin & Bennett 1994,
// Spine 19:696, as tabulated in the 2022 meta-analysis of trunk passive stiffness, PMC9293810): flexion 0.36 -> 2.78
// N m/deg (x7.7), lateral bend 0.45 -> 4.79 (x10.6; pooled x16), axial 0.17 -> 1.33 (x7.8). For an exponential the
// ratio of the last to the first quarter is exp(0.75 B): B = 2.7, 3.2, 2.7. Extension: not tabulated, taken as flexion.
// The end moments: the quarter stiffnesses average 1.34 N m/deg in flexion, 2.16 in lateral bend, 0.64 in
// axial rotation; over the ranges those subjects reached (about 40, 25 and 30 degrees; Lee & McGill report 36 degrees
// of flexion at the full moment; the others from memory) that is about 55-60, 55 and 20 N m, extension taken as half
// of flexion (a guess). For the neck, McGill, Jones, Bennett & Bishop 1994 (Clin Biomech
// 9:193) found tolerable passive moments under 10 N m, more in flexion than in extension or lateral bend; the end
// moments below (in the head and neck's own gravity moment, about 5.6 N m for a 70 kg adult) are guesses inside that.
//
// Flexion is anchored higher than those subjects went: in the flexion-relaxation phenomenon (Floyd & Silver 1955;
// McGill & Kippers 1994: the back muscles fall silent at about 80-90 % of full lumbar flexion, from memory) the passive
// tissues alone carry the whole upper body. So at 0.9 of the range the flexion moment is one gravity moment G of the
// trunk: with B = 2.7, f(0.9) = 0.746, EndMoment = 1.34 G (McGill's tolerable 0.62 G is reached at about 0.75).
//
// Mass and size scaling. Every end moment is a multiple of the gravity moment G of what the region carries (mass beyond
// its lowest joint times g times the distance to that mass's centre, measured on the ragdoll): for a 70 kg adult G is
// about 96 N m for the trunk (half the body mass, the upper body above L3, at 0.28 m: an estimate) and 5.6 N m for the
// head and neck (5.7 kg at 0.1 m). A smaller or lighter body gets proportionally weaker tissue, so it moves the same.
//
// The joints of a region are springs in series. A joint's moment is the region's curve in that joint's own share of
// the range, so under one moment every joint is at the same fraction of its range: the bend is shared in proportion to
// the ranges, and no joint takes it all. A second, cumulative curve on the whole region (pelvis to chest, chest to head)
// starts only at the region's end of range: the end stop of the rib cage and the ligaments.
internal static class SpinalResistance
{
    internal enum Joint { LowerLumbar, Thoracolumbar, MidThoracic, LowerNeck, UpperNeck }
    internal const int JointCount = 5;

    private const float Deg = MathF.PI / 180f;

    // White & Panjabi per segment: flexion + extension, lateral to one side, axial to one side (degrees), and the
    // flexion share of the first (lumbar 0.75: Pearcy 1984, L1-S1 about 52 flexion to 16 extension, from memory;
    // thoracic 0.6 and cervical 0.5, upper cervical 0.4, guesses following the clinical totals).
    private readonly record struct Segment(float FlexExt, float Lateral, float Axial, float FlexShare);

    private static readonly Segment[][] Segments =
    {
        // L3-L4, L4-L5, L5-S1
        new Segment[] { new(15, 8, 2, .75f), new(16, 6, 2, .75f), new(17, 3, 1, .75f) },
        // T10-T11, T11-T12, T12-L1, L1-L2, L2-L3
        new Segment[] { new(9, 7, 2, .6f), new(12, 9, 2, .6f), new(12, 8, 2, .75f), new(12, 6, 2, .75f), new(14, 6, 2, .75f) },
        // T5-T6 .. T9-T10
        new Segment[] { new(4, 6, 8, .6f), new(5, 6, 8, .6f), new(6, 6, 8, .6f), new(6, 6, 7, .6f), new(6, 6, 4, .6f) },
        // T1-T2 .. T4-T5, C4-C5 .. C7-T1
        new Segment[] { new(4, 6, 9, .6f), new(4, 6, 8, .6f), new(4, 6, 8, .6f), new(4, 6, 8, .6f),
                        new(20, 11, 7, .5f), new(20, 8, 7, .5f), new(17, 7, 6, .5f), new(9, 4, 2, .5f) },
        // C0-C1, C1-C2, C2-C3, C3-C4
        new Segment[] { new(25, 5, 5, .4f), new(20, 5, 40, .4f), new(10, 10, 3, .5f), new(15, 11, 7, .5f) },
    };

    /// <summary>The clinical range of the trunk (pelvis to chest) and of the neck (chest to head), radians.</summary>
    internal static readonly SpinalRange TrunkRange = new(80 * Deg, 25 * Deg, 35 * Deg, 45 * Deg);
    internal static readonly SpinalRange NeckRange = new(45 * Deg, 45 * Deg, 45 * Deg, 60 * Deg);

    internal static bool IsNeck(Joint joint) => joint >= Joint.LowerNeck;

    // The segment sums of one joint, degrees.
    private static SpinalRange Sum(Joint joint)
    {
        float f = 0, e = 0, l = 0, a = 0;
        foreach (var s in Segments[(int)joint])
        {
            f += s.FlexExt * s.FlexShare;
            e += s.FlexExt * (1 - s.FlexShare);
            l += s.Lateral;
            a += s.Axial;
        }
        return new(f, e, l, a);
    }

    /// <summary>A joint's share of its region's clinical range, per direction (radians).</summary>
    internal static SpinalRange Range(Joint joint)
    {
        var neck = IsNeck(joint);
        var region = neck ? NeckRange : TrunkRange;
        var total = default(SpinalRange);
        for (var j = neck ? Joint.LowerNeck : Joint.LowerLumbar; j <= (neck ? Joint.UpperNeck : Joint.MidThoracic); j++)
            total += Sum(j);
        var own = Sum(joint);
        return new(region.Flexion * own.Flexion / total.Flexion, region.Extension * own.Extension / total.Extension,
            region.Lateral * own.Lateral / total.Lateral, region.Axial * own.Axial / total.Axial);
    }

    /// <summary>The neutral zone as a share of a joint's range (Panjabi 1992, from memory).</summary>
    internal const float Slack = .2f;

    /// <summary>The cumulative end stop: from the region's end of range, reaching the end moment once more over this
    /// share of the range (a guess: steep, an end stop, not a range).</summary>
    internal const float StopSpan = .25f;

    // End moments in gravity moments of the region, and the growth B (see above).
    internal static readonly SpinalRange TrunkEndMoment = new(1.34f, .31f, .57f, .21f);
    internal static readonly SpinalRange TrunkGrowth = new(2.7f, 2.7f, 3.2f, 2.7f);
    internal static readonly SpinalRange NeckEndMoment = new(1.5f, 1.0f, 1.0f, .8f);
    internal static readonly SpinalRange NeckGrowth = new(3f, 3f, 3f, 3f);

    /// <summary>Tissue damping as a share of critical damping (the limit spring's damping ratio), beyond the neutral zone
    /// (a guess; passive soft tissue is lightly damped, so a head keeps swinging after the trunk stops).</summary>
    internal const float DampingRatio = .3f;

    /// <summary>Viscous damping of the neck's tissue over its whole range, in gravity moments of the head and neck times
    /// seconds: 1.5 N m s/rad, the order of the joint damping head-neck multibody models use (from memory, not verified;
    /// treat it as a guess), over the 5.6 N m of a 70 kg adult.
    /// Applied to each of the two neck joints.</summary>
    internal const float NeckViscosityPerG = 1.5f / 5.6f;

    /// <summary>The curve beyond 1.5 ranges continues with the slope it has there.</summary>
    private const float LinearFrom = 1.5f;

    /// <summary>A joint's curve in one direction, for a region whose gravity moment is <paramref name="gravityMoment"/>.</summary>
    internal static PassiveCurve JointCurve(float range, float endMomentPerG, float growth, float gravityMoment) =>
        new(Slack * range, (1 - Slack) * range, endMomentPerG * gravityMoment, growth);

    /// <summary>The region's cumulative end stop in one direction.</summary>
    internal static PassiveCurve StopCurve(float range, float endMomentPerG, float growth, float gravityMoment) =>
        new(range, StopSpan * range, endMomentPerG * gravityMoment, growth);

    /// <summary>The moment (N m, against the angle) and the local stiffness (N m/rad) at <paramref name="angle"/>.</summary>
    internal static (float Moment, float Stiffness) Evaluate(in PassiveCurve c, float angle)
    {
        if (!(c.Span > 0) || !(c.EndMoment > 0) || !(angle > c.Start)) return (0f, 0f);
        var u = (angle - c.Start) / c.Span;
        var b = MathF.Max(1e-3f, c.Growth);
        var norm = c.EndMoment / (MathF.Exp(b) - 1);
        if (u <= LinearFrom)
        {
            var e = MathF.Exp(b * u);
            return (norm * (e - 1), norm * b * e / c.Span);
        }
        var ec = MathF.Exp(b * LinearFrom);
        var slope = norm * b * ec;
        return (norm * (ec - 1) + slope * (u - LinearFrom), slope / c.Span);
    }

    /// <summary>
    /// The curve as a one-sided linear spring for the next step (Ragdoll.Torso.cs): at the joint's <paramref
    /// name="angle"/> (>= 0, in the curve's direction), less the ratchet's <paramref name="allowance"/>, the spring of
    /// the curve's local stiffness whose zero lies on the curve's tangent, so it pushes back with the curve's moment now.
    /// Stiffness 0: the joint is in its neutral zone and the limit is open.
    /// </summary>
    internal static (float Limit, float Stiffness) Linearise(in PassiveCurve curve, float angle, float allowance)
    {
        var (moment, stiffness) = Evaluate(curve, angle - allowance);
        if (!(stiffness > 0) || !(moment > 0) || !float.IsFinite(moment)) return (0f, 0f);
        return (MathF.Max(0f, angle - moment / stiffness), stiffness);
    }

    /// <summary>The potential energy stored by a curve at <paramref name="angle"/> (J), for the tests.</summary>
    internal static float Energy(in PassiveCurve c, float angle)
    {
        if (!(angle > c.Start)) return 0f;
        // Trapezoids over the moment; fine enough for a check.
        const int n = 400;
        var h = (angle - c.Start) / n;
        var sum = 0f;
        for (var i = 0; i < n; i++)
            sum += .5f * h * (Evaluate(c, c.Start + i * h).Moment + Evaluate(c, c.Start + (i + 1) * h).Moment);
        return sum;
    }
}
