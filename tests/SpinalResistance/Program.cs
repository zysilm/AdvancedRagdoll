// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The passive spine (src/AdvancedRagdoll/Rig/SpinalResistance.cs):
//   1. ranges: each region's joints add up to its clinical range; lumbar bends, thoracic twists; no joint takes more
//      than 75 % of its region in any direction;
//   2. the curve: nothing in the neutral zone, continuous, monotone, the end moment at the end of the range, the
//      measured growth from the first to the last quarter;
//   3. the impulse on one joint: only pushes back, never past the neutral zone in a step, never adds energy, the same
//      motion at 30 to 1000 steps a second;
//   4. a chain of joints (the trunk: pelvis fixed, three bodies, a moment on the chest): the bend is shared in
//      proportion to the ranges; a free chain keeps its angular momentum (the impulses come in equal, opposite pairs).
using System;
using AdvancedRagdoll;
using J = AdvancedRagdoll.SpinalResistance.Joint;

// The runtime hands each curve to the solver as a one-sided soft limit, linearised where the joint is
// (SpinalResistance.Linearise). This is that limit on one axis as an implicit spring-damper (backward Euler, the
// damping ratio relative to the effective inertia 1 / inverseMoment, as BEPU's springs are): the impulse, positive =
// against the angle; never pulling.
static float Impulse(in PassiveCurve curve, float angle, float speed, float allowance, float inverseMoment, float dt)
{
    var (limit, k) = SpinalResistance.Linearise(curve, angle, allowance);
    if (!(k > 0)) return 0f;
    var c = 2 * SpinalResistance.DampingRatio * MathF.Sqrt(k / inverseMoment);
    var kd = c + dt * k;
    var j = dt * (k * (angle - limit) + kd * speed) / (1 + dt * kd * inverseMoment);
    return MathF.Max(0f, j);
}

const float Deg = 180f / MathF.PI;
var failures = 0;
void Check(bool ok, string line)
{
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {line}");
    if (!ok) failures++;
}

// 1. Ranges.
{
    SpinalRange trunk = default, neck = default;
    for (var j = J.LowerLumbar; j <= J.MidThoracic; j++) trunk += SpinalResistance.Range(j);
    for (var j = J.LowerNeck; j <= J.UpperNeck; j++) neck += SpinalResistance.Range(j);
    bool Same(SpinalRange a, SpinalRange b) => MathF.Abs(a.Flexion - b.Flexion) + MathF.Abs(a.Extension - b.Extension) +
        MathF.Abs(a.Lateral - b.Lateral) + MathF.Abs(a.Axial - b.Axial) < 1e-4f;
    Check(Same(trunk, SpinalResistance.TrunkRange), "trunk joints add up to the thoracolumbar range");
    Check(Same(neck, SpinalResistance.NeckRange), "neck joints add up to the cervical range");
    var worst = 0f;
    foreach (var j in Enum.GetValues<J>())
    {
        var r = SpinalResistance.Range(j);
        var region = SpinalResistance.IsNeck(j) ? SpinalResistance.NeckRange : SpinalResistance.TrunkRange;
        var share = MathF.Max(MathF.Max(r.Flexion / region.Flexion, r.Extension / region.Extension),
            MathF.Max(r.Lateral / region.Lateral, r.Axial / region.Axial));
        worst = MathF.Max(worst, share);
        Console.WriteLine($"     {j,-14} flex {r.Flexion * Deg,5:F1} ext {r.Extension * Deg,5:F1} lat {r.Lateral * Deg,5:F1} axial {r.Axial * Deg,5:F1} deg");
    }
    Check(worst <= .75f, $"no joint has more than 75 % of its region in any direction (worst {worst:P0})");
    var lumbar = SpinalResistance.Range(J.LowerLumbar) + SpinalResistance.Range(J.Thoracolumbar);
    var thoracic = SpinalResistance.Range(J.MidThoracic);
    Check(lumbar.Flexion > 2 * thoracic.Flexion && thoracic.Axial > lumbar.Axial, "lumbar bends, thoracic twists");
    Check(SpinalResistance.Range(J.LowerLumbar).Axial < 6 / Deg, "the low lumbar spine twists a few degrees only");
}

// 2. The curve.
{
    const float G = 100f, range = .5f;
    var c = SpinalResistance.JointCurve(range, .6f, 2.7f, G);
    Check(SpinalResistance.Evaluate(c, .05f).Moment == 0 && SpinalResistance.Evaluate(c, c.Start).Moment == 0, "no moment in the neutral zone");
    Check(MathF.Abs(SpinalResistance.Evaluate(c, range).Moment - 60f) < .01f, "the end moment at the end of the range");
    float lastM = 0, lastK = 0;
    var monotone = true;
    for (var a = 0f; a < 3 * range; a += .001f)
    {
        var (m, k) = SpinalResistance.Evaluate(c, a);
        if (m < lastM - 1e-4f || k < lastK - 1e-3f || MathF.Abs(m - lastM) > .002f * k + .05f) monotone = false;
        lastM = m; lastK = k;
    }
    Check(monotone, "moment and stiffness continuous and rising, also past the range");
    float Quarter(float from) => (SpinalResistance.Evaluate(c, c.Start + c.Span * (from + .25f)).Moment -
        SpinalResistance.Evaluate(c, c.Start + c.Span * from).Moment) / (.25f * c.Span);
    var ratio = Quarter(.75f) / Quarter(0);
    Check(MathF.Abs(ratio - MathF.Exp(.75f * 2.7f)) < .3f, $"last to first quarter stiffness {ratio:F1} (McGill flexion 7.7)");
}

// 3. One joint: a body of inertia I on a fixed parent, handed over past the neutral zone.
{
    const float I = .8f, G = 100f;
    var c = SpinalResistance.JointCurve(.5f, .6f, 2.7f, G);
    // The ratchet: handed over past the neutral zone, the start angle is not pushed on; resistance starts from there.
    {
        var start = .45f;
        var allowance = start - c.Start;
        Check(SpinalResistance.Linearise(c, start, allowance).Stiffness == 0, "the start pose past the neutral zone is not pushed on");
        var (limit, k) = SpinalResistance.Linearise(c, start + .05f, allowance);
        Check(k > 0 && limit >= start - 1e-5f && limit < start + .05f, "moving on from it, it resists from there");
    }
    // The linear spring pushes with the curve's moment where the joint is.
    {
        var ok = true;
        for (var a = c.Start + .01f; a < 1.5f; a += .01f)
        {
            var (limit, k) = SpinalResistance.Linearise(c, a, 0);
            if (MathF.Abs(k * (a - limit) - SpinalResistance.Evaluate(c, a).Moment) > 1e-3f * (1 + SpinalResistance.Evaluate(c, a).Moment) || limit < c.Start - 1e-6f) ok = false;
        }
        Check(ok, "the linearised spring pushes with the curve's moment, its zero never inside the neutral zone");
    }
    var ends = new System.Collections.Generic.List<float>();
    foreach (var fps in new[] { 30, 60, 120, 240, 1000 })
    {
        var dt = 1f / fps;
        // Bounded, only back, never past the start in one step.
        var ok = true;
        foreach (var a in new[] { 0f, .1f, .3f, .5f, .9f, 2f })
        foreach (var w in new[] { -40f, -2f, 0f, 2f, 40f })
        {
            var j = Impulse(c, a, w, 0, 1 / I, dt);
            if (!(j >= 0) || !float.IsFinite(j)) ok = false;
            if (a > c.Start && a + dt * w >= c.Start && a + dt * (w - j / I) < c.Start - 1e-4f) ok = false;
        }
        Check(ok, $"{fps,4}/s impulse only back, never past the neutral zone in a step");
        // Released at rest 1.2 ranges out: total energy never rises; then it settles inside the range.
        float q = .6f, v = 0;
        var e0 = SpinalResistance.Energy(c, q);
        var maxE = e0;
        for (var n = 0; n < 3 * fps; n++)
        {
            v -= Impulse(c, q, v, 0, 1 / I, dt) / I;
            q += v * dt;
            maxE = MathF.Max(maxE, .5f * I * v * v + SpinalResistance.Energy(c, q));
            if (q < 0) { q = 0; v = 0; } // the parent's other side: a wall for this check
        }
        Check(maxE <= e0 * 1.001f + 1e-4f, $"{fps,4}/s never adds energy (start {e0:F2} J, most {maxE:F2} J)");
        // A constant outward moment of half the end moment: the joint settles where the curve carries it.
        q = 0; v = 0;
        for (var n = 0; n < 4 * fps; n++)
        {
            v += 30f / I * dt;
            v -= Impulse(c, q, v, 0, 1 / I, dt) / I;
            q += v * dt;
        }
        ends.Add(q);
        Check(MathF.Abs(SpinalResistance.Evaluate(c, q).Moment - 30f) < .6f, $"{fps,4}/s statics: holds 30 N m at {q * Deg:F2} deg");
    }
    var spread = 0f;
    foreach (var e in ends) spread = MathF.Max(spread, MathF.Abs(e - ends[0]));
    Check(spread < .2f / Deg, $"the same rest angle at every step rate (spread {spread * Deg:F3} deg)");
}

// 4. The trunk as a chain: pelvis (fixed or free), lower spine, mid spine, chest; flexion curves of the three joints.
{
    var joints = new[] { J.LowerLumbar, J.Thoracolumbar, J.MidThoracic };
    const float G = 100f;
    var curves = new PassiveCurve[3];
    var back = new PassiveCurve[3];
    for (var i = 0; i < 3; i++)
    {
        var r = SpinalResistance.Range(joints[i]);
        curves[i] = SpinalResistance.JointCurve(r.Flexion, SpinalResistance.TrunkEndMoment.Flexion, SpinalResistance.TrunkGrowth.Flexion, G);
        back[i] = SpinalResistance.JointCurve(r.Extension, SpinalResistance.TrunkEndMoment.Extension, SpinalResistance.TrunkGrowth.Extension, G);
    }
    var inertia = new[] { 1.2f, .9f, .7f, .6f };
    void Step(float[] th, float[] w, bool fixedBase, float moment, float dt)
    {
        w[3] += moment / inertia[3] * dt;
        for (var i = 0; i < 3; i++)
        {
            var p = i; var c = i + 1;
            var q = th[c] - th[p];
            var rel = w[c] - w[p];
            var invP = fixedBase && p == 0 ? 0f : 1 / inertia[p];
            var inv = invP + 1 / inertia[c];
            var curve = q >= 0 ? curves[i] : back[i];
            var s = q >= 0 ? 1f : -1f;
            var j = Impulse(curve, MathF.Abs(q), s * rel, 0, inv, dt) * s;
            w[c] -= j / inertia[c];
            w[p] += j * invP;
        }
        for (var i = 0; i < 4; i++) th[i] += w[i] * dt;
    }
    // The library applies it once per 1/60 s step and BEPU's ball joints carry it along the chain in 16 substeps. This
    // harness has no joint solver, only one sequential pass of the impulses per step: at 60/s that pass lags behind the
    // chain (the share of each range then agrees within 0.12), at 240/s and more it agrees within 0.03.
    foreach (var fps in new[] { 60, 240, 480 })
    {
        var dt = 1f / fps;
        var th = new float[4]; var w = new float[4];
        for (var n = 0; n < 6 * fps; n++) Step(th, w, true, 45f, dt);
        var u = new float[3]; float sum = 0, max = 0;
        for (var i = 0; i < 3; i++)
        {
            var q = th[i + 1] - th[i];
            u[i] = (q - curves[i].Start) / curves[i].Span;
            sum += q; max = MathF.Max(max, q);
        }
        Console.WriteLine($"     {fps}/s chain under 45 N m: joint bends {(th[1] - th[0]) * Deg:F1} {(th[2] - th[1]) * Deg:F1} {(th[3] - th[2]) * Deg:F1} deg, total {sum * Deg:F1}");
        var tol = fps < 240 ? .12f : .03f;
        Check(MathF.Abs(u[0] - u[1]) < tol && MathF.Abs(u[1] - u[2]) < tol && MathF.Abs(u[0] - u[2]) < tol, $"{fps,4}/s every joint at the same share of its range");
        Check(max / sum < .5f, $"{fps,4}/s no joint takes most of the bend (largest {max / sum:P0})");

        // Free chain, joints wound up: equal and opposite impulses keep the angular momentum at zero.
        var th2 = new[] { 0f, .5f, 1.1f, 1.4f }; var w2 = new float[4];
        var worst = 0f;
        for (var n = 0; n < 3 * fps; n++)
        {
            Step(th2, w2, false, 0f, dt);
            var l = 0f;
            for (var i = 0; i < 4; i++) l += inertia[i] * w2[i];
            worst = MathF.Max(worst, MathF.Abs(l));
        }
        Check(worst < 1e-4f, $"{fps,4}/s free chain angular momentum stays zero ({worst:E1})");
    }
}

Console.WriteLine(failures == 0 ? "ALL PASSED" : $"{failures} FAILED");
return failures == 0 ? 0 : 1;
