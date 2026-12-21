// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
namespace AdvancedRagdoll;

// The passive elastic moments of the hip, knee and ankle of a relaxed leg, after Riener R, Edrich T (1999),
// "Identification of passive elastic joint moments in the lower extremities", J Biomech 32:539-544: each joint's moment
// is a double exponential of its own angle and of the neighbouring joints' angles, which is how the two-joint muscles
// (hamstrings and rectus femoris across hip and knee, gastrocnemius across knee and ankle) couple the joints.
//
// Angles in degrees: hip flexion positive (thigh against pelvis), knee flexion positive (0 = straight), ankle
// plantarflexion positive (0 = sole square to the shank). Moments in N*m for the paper's "generic subject", positive
// towards a positive angle. The three balance at about 37 degrees of hip flexion, 16 of knee flexion and 15 of
// plantarflexion (an unloaded relaxed leg is slightly bent), and a straight leg raised to 90 degrees has about
// -51 N*m at the hip and +47 N*m flexing the knee: the hamstrings bend the knee and pull the pelvis.
//
// Of the coefficients below only the hip's 1.4655, 1.3403, 8.072 and 0.0750 could be matched against excerpts of the
// paper; the rest were not checked against the original text and are kept as they are. Their signs were checked for
// consistency with the anatomy (each two-joint term slackens when the neighbouring joint moves the muscle's ends
// together) and the curves for the behaviour above (tests/PassiveLegMoments). The moment is not zero in the middle of
// the range (a straight knee has about +10 N*m of flexion): that is a property of the fit, not of the code. Stiffness
// is -dM/dangle of a joint's own angle, in N*m per radian: always positive, every term falls with its own angle.
internal static class PassiveLegMoments
{
    internal readonly record struct Result(float Hip, float Knee, float Ankle,
        float HipStiffness, float KneeStiffness, float AnkleStiffness);

    /// <summary>The range the curves are used on, in degrees: outside it a joint's moment stays at its value on the
    /// border (no stiffness), and the joint's own hard limit is the wall. The exponentials are a fit on the measured
    /// range; extrapolated far past an anatomical limit (a pose handed over beyond it) they grow without bound.</summary>
    internal readonly record struct Range(float HipMin, float HipMax, float KneeMin, float KneeMax, float AnkleMin, float AnkleMax);

    private const float PerRadian = 180f / MathF.PI;

    internal static Result Evaluate(float hip, float knee, float ankle, in Range range)
    {
        var h = Math.Clamp(hip, range.HipMin, range.HipMax);
        var k = Math.Clamp(knee, range.KneeMin, range.KneeMax);
        var a = Math.Clamp(ankle, range.AnkleMin, range.AnkleMax);

        var h1 = MathF.Exp(1.4655f - 0.0034f * k - 0.0750f * h);
        var h2 = MathF.Exp(1.3403f - 0.0226f * k + 0.0305f * h);
        var hipMoment = h1 - h2 + 8.072f;
        var hipStiffness = (0.0750f * h1 + 0.0305f * h2) * PerRadian;

        var k1 = MathF.Exp(1.800f - 0.0460f * a - 0.0352f * k + 0.0217f * h);
        var k2 = MathF.Exp(-3.971f - 0.0004f * a + 0.0495f * k - 0.0128f * h);
        var k3 = MathF.Exp(2.220f - 0.150f * k);
        var kneeMoment = k1 - k2 - 4.820f + k3;
        var kneeStiffness = (0.0352f * k1 + 0.0495f * k2 + 0.150f * k3) * PerRadian;

        var a1 = MathF.Exp(2.1016f - 0.0843f * a - 0.0176f * k);
        var a2 = MathF.Exp(-7.9763f + 0.1949f * a + 0.0008f * k);
        var ankleMoment = a1 - a2 - 1.792f;
        var ankleStiffness = (0.0843f * a1 + 0.1949f * a2) * PerRadian;

        return new(hipMoment, kneeMoment, ankleMoment,
            hip == h ? hipStiffness : 0, knee == k ? kneeStiffness : 0, ankle == a ? ankleStiffness : 0);
    }

    // The paper's moments belong to its subjects. Passive moments scale like the leg's own gravity moment (mass times
    // length), so the ratio of the two, which decides what the leg does, is kept. Reference leg: Winter (2009),
    // Biomechanics and Motor Control of Human Movement, 4th ed., table 4.1: thigh + leg + foot 0.161 of body mass,
    // hip to ankle 0.245 + 0.246 of body height; for a 75 kg, 1.75 m adult (assumed; the paper's subjects' size was
    // not available here).
    internal const float ReferenceLegMass = 0.161f * 75f;
    internal const float ReferenceLegLength = 0.491f * 1.75f;

    internal static float Scale(float legMass, float legLength)
        => legMass > 0 && legLength > 0 ? legMass / ReferenceLegMass * (legLength / ReferenceLegLength) : 0;
}
