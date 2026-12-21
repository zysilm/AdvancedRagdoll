using System;
using AdvancedRagdoll;

// Passive leg curves (Riener and Edrich 1999), the implicit moment step, the two-joint tendon, end-of-range resistance
// and the limit ratchet. Prints the numbers it checks.
var failures = 0;
void Require(bool ok, string what)
{
    Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {what}");
    if (!ok) failures++;
}

var wide = new PassiveLegMoments.Range(-90, 180, -90, 180, -90, 90);
var rig = new PassiveLegMoments.Range(-20, 95, -5, 145, -20, 45);
PassiveLegMoments.Result M(float h, float k, float a) => PassiveLegMoments.Evaluate(h, k, a, wide);

Console.WriteLine("Curves (degrees, N*m, the paper's generic subject):");
var slr = M(90, 0, 0);
Console.WriteLine($"  straight leg raised to 90: hip {slr.Hip:F1}, knee {slr.Knee:F1}, ankle {slr.Ankle:F1}");
// A straight leg's gravity moment, horizontal, for 75 kg (Winter: thigh 0.100 at 0.433 of 0.43 m, shank + foot 0.061
// at about 0.6 m from the hip): 75 * 9.81 * (0.100 * 0.186 + 0.061 * 0.6) = 40 N*m.
Require(slr.Hip < -30 && slr.Hip > -80, "straight leg raise: hip resists with the order of the leg's gravity moment (40 N*m)");
Require(slr.Knee > 20, "straight leg raise: the hamstrings flex the knee");
var stand = M(0, 0, 0);
Console.WriteLine($"  standing straight: hip {stand.Hip:F1}, knee {stand.Knee:F1}, ankle {stand.Ankle:F1}");
Require(stand.Hip > 0 && stand.Knee > 0 && stand.Ankle > 0, "standing straight: every joint pulled towards the relaxed posture");

// The relaxed equilibrium: Gauss-Seidel on the three, each by bisection on its own (monotone) curve.
float h0 = 0, k0 = 0, a0 = 0;
for (var it = 0; it < 60; it++)
{
    h0 = Root(x => M(x, k0, a0).Hip, -30, 130);
    k0 = Root(x => M(h0, x, a0).Knee, -10, 150);
    a0 = Root(x => M(h0, k0, x).Ankle, -40, 60);
}
Console.WriteLine($"  relaxed equilibrium: hip {h0:F1}, knee {k0:F1}, ankle {a0:F1} plantar");
Require(h0 > 15 && h0 < 70 && k0 > 0 && k0 < 60 && a0 > 0 && a0 < 30, "equilibrium mid range: hip and knee flexed, foot plantarflexed");
var midRange = M(40, 60, 10);
Console.WriteLine($"  mid range (40, 60, 10): hip {midRange.Hip:F1}, knee {midRange.Knee:F1}, ankle {midRange.Ankle:F1}");
Require(MathF.Abs(midRange.Hip) < 10 && MathF.Abs(midRange.Knee) < 10 && MathF.Abs(midRange.Ankle) < 10, "mid range: a few N*m");
var hyper = M(0, -5, 0);
var dorsi = M(0, 0, -20);
var plantar = M(0, 0, 45);
var deepKnee = M(0, 140, 0);
Console.WriteLine($"  ends: knee -5 {hyper.Knee:F1}, knee 140 {deepKnee.Knee:F1}, ankle -20 (dorsi) {dorsi.Ankle:F1}, ankle 45 {plantar.Ankle:F1}");
var plantarEnd = M(0, 0, 55).Ankle;
Console.WriteLine($"  ankle 55 (plantar) {plantarEnd:F1}");
Require(hyper.Knee > 15 && deepKnee.Knee < -15 && dorsi.Ankle > 20 && plantar.Ankle < 0 && plantarEnd < -10, "ends: tens of N*m, towards the range");

Console.WriteLine("Two-joint coupling:");
Require(M(90, 0, 0).Knee > M(0, 0, 0).Knee, "hamstrings: a flexed hip flexes the knee more");
Require(M(80, 0, 0).Hip < M(80, 90, 0).Hip, "hamstrings: a bent knee lets the hip flex further");
Require(M(-15, 100, 0).Knee < M(30, 100, 0).Knee, "rectus femoris: an extended hip extends a bent knee more");
Require(M(0, 0, -15).Ankle > M(0, 90, -15).Ankle, "gastrocnemius: a bent knee slackens it at the ankle");
Require(M(0, 30, -15).Knee > M(0, 30, 20).Knee, "gastrocnemius: a dorsiflexed ankle flexes the knee more");

Console.WriteLine("Stiffness is -dM/dangle (per radian):");
var worst = 0f;
foreach (var (h, k, a) in new[] { (0f, 0f, 0f), (90f, 0f, 0f), (60f, 45f, 10f), (-15f, 120f, -15f), (30f, -3f, 30f) })
{
    const float e = 0.01f;
    var c = M(h, k, a);
    var dh = -(M(h + e, k, a).Hip - M(h - e, k, a).Hip) / (2 * e) * 180f / MathF.PI;
    var dk = -(M(h, k + e, a).Knee - M(h, k - e, a).Knee) / (2 * e) * 180f / MathF.PI;
    var da = -(M(h, k, a + e).Ankle - M(h, k, a - e).Ankle) / (2 * e) * 180f / MathF.PI;
    worst = MathF.Max(worst, MathF.Max(Rel(c.HipStiffness, dh), MathF.Max(Rel(c.KneeStiffness, dk), Rel(c.AnkleStiffness, da))));
}
Require(worst < 0.02f, $"analytic against finite differences (worst {worst:P2})");
var past = PassiveLegMoments.Evaluate(120, 0, 0, rig);
var edge = PassiveLegMoments.Evaluate(95, 0, 0, rig);
Require(past.Hip == edge.Hip && past.HipStiffness == 0 && edge.HipStiffness > 0, "past the range: the moment stays at the border, no stiffness");
Require(PassiveLegMoments.Scale(PassiveLegMoments.ReferenceLegMass, PassiveLegMoments.ReferenceLegLength) == 1 &&
        MathF.Abs(PassiveLegMoments.Scale(PassiveLegMoments.ReferenceLegMass / 2, PassiveLegMoments.ReferenceLegLength * 0.8f) - 0.4f) < 1e-5f,
    "scale: mass times length");

Console.WriteLine("Implicit step on a knee (shank and foot, 0.25 kg*m^2 about the knee, hip and ankle at 0):");
const float inertia = 0.25f;
// The knee curve on its own coordinate has a potential; the energy of the step below may only fall.
var potentialTable = new double[3001]; // every 0.1 degree from -50 to 250
for (var i = 1; i < potentialTable.Length; i++)
{
    var x = -50 + (i - 0.5) * 0.1;
    potentialTable[i] = potentialTable[i - 1] - M(0, (float)x, 0).Knee * 0.1 * Math.PI / 180;
}
double Potential(double kneeDeg)
{
    var f = (kneeDeg + 50) / 0.1;
    var i = Math.Clamp((int)f, 0, potentialTable.Length - 2);
    return potentialTable[i] + (potentialTable[i + 1] - potentialTable[i]) * (f - i);
}
// Runs at fps (a multiple of 60) and samples every 1/60 s, with viscosity d (N*m*s/rad).
(double Angle, double MaxRise, double End, double Start, double[] Track) Run(int fps, float seconds, float startDeg, float d)
{
    var dt = 1f / fps;
    float q = startDeg * MathF.PI / 180f, w = 0;
    // The energy at each turning point (w changes sign): there it is all potential, and symplectic Euler's O(w dt)
    // offset from the energy it keeps exactly vanishes.
    double rise = 0, start = Potential(startDeg), energy = start, e = start;
    var lastW = 0f;
    var n = (int)MathF.Round(seconds * fps);
    var track = new double[n / (fps / 60) + 1];
    track[0] = startDeg;
    for (var i = 0; i < n; i++)
    {
        var m = M(0, q * 180f / MathF.PI, 0);
        var j = PassiveTissue.Impulse(m.Knee, m.KneeStiffness, d, w, 1 / inertia, dt);
        w += j / inertia;
        q += w * dt;
        e = 0.5 * inertia * w * w + Potential(q * 180.0 / Math.PI);
        if (w * lastW < 0 || (w == 0 && lastW != 0))
        {
            rise = Math.Max(rise, e - energy);
            energy = Math.Min(energy, e);
        }
        lastW = w;
        if ((i + 1) % (fps / 60) == 0) track[(i + 1) / (fps / 60)] = q * 180.0 / Math.PI;
    }
    return (q * 180.0 / Math.PI, rise, e, start, track);
}
// The leg's viscosity at the curves' reference (Ragdoll.PassiveJoints.cs, LegViscosity).
const float viscosity = 0.014f * 1.75f * 1.75f * 1.75f * 1.75f * 1.75f;
foreach (var fps in new[] { 60, 120, 240, 480 })
{
    var r = Run(fps, 2f, 130, viscosity);
    Console.WriteLine($"  {fps,3} Hz from 130 degrees, d {viscosity:F2}: after 2 s {r.Angle:F1}, energy {r.Start:F3} -> {r.End:F3} J, " +
        $"largest rise between turning points {r.MaxRise * 1000:F4} mJ");
    Require(r.End < r.Start && r.MaxRise < 0.05e-3, $"{fps} Hz: no energy gained from one turning point to the next (tolerance 0.05 mJ: the float step)");
}
var reference = Run(3840, 1f, 130, viscosity).Track;
double Deviation(int fps)
{
    var t = Run(fps, 1f, 130, viscosity).Track;
    double dev = 0;
    for (var i = 0; i < t.Length; i++) dev = Math.Max(dev, Math.Abs(t[i] - reference[i]));
    return dev;
}
var d60 = Deviation(60);
var d120 = Deviation(120);
var d240 = Deviation(240);
Console.WriteLine($"  largest deviation from 3840 Hz over 1 s: 60 Hz {d60:F2} deg, 120 Hz {d120:F2}, 240 Hz {d240:F2}");
Require(d120 < d60 * 0.65 && d240 < d120 * 0.65, "converges with the step");
Require(d60 < 10, "little numerical damping: at 60 Hz within 10 degrees of the fine step");
Require(PassiveTissue.Impulse(5, 1e6f, 0, 0, 1e4f, 1f / 60) * 1e4f < 1, "very stiff joint on a light body: bounded");
{
    // A spring far too stiff for the step (a = K dt^2 / I = 1000) on its own: it must not grow.
    float k = 1000 * 3600 * 0.01f, iv = 100, q = 0.1f, w = 0, peak = 0;
    for (var s = 0; s < 600; s++)
    {
        w += PassiveTissue.Impulse(-k * q, k, 0, w, iv, 1f / 60) * iv;
        q += w / 60;
        if (s > 300) peak = MathF.Max(peak, MathF.Abs(q));
    }
    Require(peak < 0.1f, $"a spring the step cannot resolve decays (amplitude {peak:E1} after 5 s, from 0.1)");
}
{
    // A spring the step resolves (a = 1) without viscosity: symplectic Euler, no numerical damping.
    float k = 3600 * 0.01f, iv = 100, q = 0.1f, w = 0, peak = 0;
    for (var s = 0; s < 600; s++)
    {
        w += PassiveTissue.Impulse(-k * q, k, 0, w, iv, 1f / 60) * iv;
        q += w / 60;
        if (s > 300) peak = MathF.Max(peak, MathF.Abs(q));
    }
    Require(peak > 0.095f && peak < 0.12f, $"a resolved spring keeps its amplitude (0.1 -> {peak:F3} after 5 s)");
}


Console.WriteLine("The moment as a spring in the solver (PassiveTissue.Linearise):");
{
    // Knee at 30 degrees on 0.25 kg*m^2 with the leg's viscosity.
    var q = 30 * MathF.PI / 180;
    var c = M(0, 30, 0);
    var s = PassiveTissue.Linearise(q, c.Knee, c.KneeStiffness, viscosity, 1 / inertia, PassiveTissue.MaxFrequency);
    var k = MathF.Pow(2 * MathF.PI * s.Frequency, 2) * inertia;
    var moment = k * (s.Target - q);
    var damping = 2 * s.DampingRatio * (2 * MathF.PI * s.Frequency) * inertia;
    Console.WriteLine($"  knee 30: curve {c.Knee:F2} N*m, K {c.KneeStiffness:F1}; spring {moment:F2} N*m, K {k:F1}, d {damping:F3} ({s.Frequency:F1} Hz, zeta {s.DampingRatio:F3})");
    Require(MathF.Abs(moment - c.Knee) < 1e-3f * MathF.Max(1, MathF.Abs(c.Knee)) && Rel(k, c.KneeStiffness) < 1e-3f && Rel(damping, viscosity) < 1e-3f,
        "the spring gives the curve's moment now, its slope and the tissue's viscosity");
    Require(s.MaximumForce == float.MaxValue && !s.Open, "a linear spring, uncapped");
    // The spring's zero is where the linearised curve is zero: a Newton step towards the curve's root.
    var root = Root(x => M(0, x, 0).Knee, -10, 150) * MathF.PI / 180;
    Require(MathF.Abs(s.Target - root) < MathF.Abs(q - root), $"its zero ({s.Target * 180 / MathF.PI:F1}) lies nearer the curve's rest ({root * 180 / MathF.PI:F1}) than the joint");
    // Too stiff for the frequency cap: the stiffness is cut, the moment now kept.
    var stiff = PassiveTissue.Linearise(0.1f, -50, 1e6f, 0, 1000, PassiveTissue.MaxFrequency);
    var kc = MathF.Pow(2 * MathF.PI * stiff.Frequency, 2) / 1000;
    Require(MathF.Abs(stiff.Frequency - PassiveTissue.MaxFrequency) < 1e-2f && MathF.Abs(kc * (stiff.Target - 0.1f) + 50) < 0.05f,
        $"above {PassiveTissue.MaxFrequency} Hz: capped, the moment kept ({kc * (stiff.Target - 0.1f):F2} N*m)");
    // No slope (past the fitted range): the constant moment, capped at its size, the zero a radian away.
    var flat = PassiveTissue.Linearise(0.2f, -12, 0, 0.3f, 4, PassiveTissue.MaxFrequency);
    Require(flat.MaximumForce == 12 && flat.Target < 0.2f - 0.9f && !flat.Open, "no stiffness: a constant moment, saturated");
    Require(PassiveTissue.Linearise(0.2f, 0, 0, 0.3f, 4, PassiveTissue.MaxFrequency).Open, "no moment and no stiffness: open");
    Require(PassiveTissue.Linearise(0.2f, 3, 10, 0.3f, 0, PassiveTissue.MaxFrequency).Open, "no inertia: open");
}

Console.WriteLine("Pairing:");
{
    // Two bodies, equal and opposite impulses: the pair's angular momentum is conserved (to float rounding).
    // A stiff spring between a heavy and a light body (the thigh and the knee helper), started stretched and spinning.
    float i1 = 0.8f, i2 = 0.05f, w1 = 0.3f, w2 = -2f, q = 0.6f;
    var before = i1 * w1 + i2 * w2;
    for (var s = 0; s < 120; s++)
    {
        var j = PassiveTissue.Impulse(-200 * q, 200, 0.5f, w2 - w1, 1 / i1 + 1 / i2, 1f / 60);
        w1 -= j / i1;
        w2 += j / i2;
        q += (w2 - w1) / 60;
    }
    var drift = MathF.Abs(i1 * w1 + i2 * w2 - before);
    Console.WriteLine($"  angular momentum drift after 120 steps: {drift:E1} (of {MathF.Abs(before):F2})");
    Require(drift < 1e-4f * MathF.Abs(before) + 1e-6f, "pair keeps the angular momentum");
}

Console.WriteLine("Two-joint tendon (biceps long head, arms 2 cm):");
{
    var shoulderEnd = 50f * MathF.PI / 180;
    var t = PassiveTissue.Tendon.Through(0.02f, -0.02f, shoulderEnd, 0, 2.4f);
    var end = t.Evaluate(shoulderEnd, 0);
    Console.WriteLine($"  at 50 deg extension, straight elbow: shoulder {end.MomentA:F2}, elbow {end.MomentB:F2} N*m");
    Require(MathF.Abs(end.MomentB - 2.4f) < 1e-4f && end.MomentA < 0, "fitted: holds the forearm's weight, flexes the shoulder");
    Require(t.Evaluate(0, 0).MomentB == 0 && t.Evaluate(shoulderEnd, shoulderEnd + 0.01f).MomentB == 0, "slack: hanging arm, or elbow bent as far as the shoulder extends");
    var half = t.Evaluate(shoulderEnd / 2, 0);
    Require(MathF.Abs(half.MomentB - end.MomentB / 4) < 1e-4f, "force grows with the square of the stretch");
    const float e = 1e-3f;
    var dA = -(t.Evaluate(shoulderEnd + e, 0.2f).MomentA - t.Evaluate(shoulderEnd - e, 0.2f).MomentA) / (2 * e);
    var dB = -(t.Evaluate(shoulderEnd, 0.2f + e).MomentB - t.Evaluate(shoulderEnd, 0.2f - e).MomentB) / (2 * e);
    var at = t.Evaluate(shoulderEnd, 0.2f);
    Require(Rel(at.StiffnessA, dA) < 0.01f && Rel(at.StiffnessB, dB) < 0.01f, "stiffness is -dM/dq");
}

Console.WriteLine("End of range:");
{
    var rate = PassiveTissue.EndRangeRate;
    var limit = 1.2f;
    var atLimit = PassiveTissue.EndRange(limit, limit, 0, 10, rate);
    var before = PassiveTissue.EndRange(limit - 30 * MathF.PI / 180, limit, 0, 10, rate);
    var beyond = PassiveTissue.EndRange(limit + 0.4f, limit, 0, 10, rate);
    var middle = PassiveTissue.EndRange(limit - 1.2f, limit, 0, 10, rate);
    Console.WriteLine($"  rate {rate:F2}/rad; at the limit {atLimit.Moment:F2}, 30 deg before {before.Moment:F2}, at neutral {middle.Moment:F3}, past {beyond.Moment:F2}");
    Require(atLimit.Moment == 10 && before.Moment < 1.2f && middle.Moment < 0.1f, "progressive: nothing mid range, the limb's weight at the limit");
    Require(beyond.Moment == 10 && beyond.Stiffness == 0, "past the limit: no more, the wall owns it");
    var fd = (PassiveTissue.EndRange(limit - 0.2f + 1e-3f, limit, 0, 10, rate).Moment - PassiveTissue.EndRange(limit - 0.2f - 1e-3f, limit, 0, 10, rate).Moment) / 2e-3f;
    Require(Rel(PassiveTissue.EndRange(limit - 0.2f, limit, 0, 10, rate).Stiffness, fd) < 0.01f, "stiffness is dM/dangle");
    Require(PassiveTissue.EndRange(0.3f, limit, 0.4f, 10, rate) == default && PassiveTissue.EndRange(1.3f, limit, 1.25f, 10, rate) == default,
        "slack: nothing short of the reference pose's angle, nothing for a cap the reference pose already presses");
    Require(middle.Moment == 0 && MathF.Abs(PassiveTissue.EndRange(0.5f, limit, 0.4f, 10, rate).Moment) < 0.2f, "zero at the slack, continuous from it");
    // Axial rotation (no constraint behind it): the same inside, then rising on with the slope at the limit.
    var wallIn = PassiveTissue.Wall(limit - 0.1f, limit, 10, rate);
    var wallAt = PassiveTissue.Wall(limit + 1e-4f, limit, 10, rate);
    var wallPast = PassiveTissue.Wall(limit + 1f, limit, 10, rate);
    Console.WriteLine($"  wall: 0.1 rad inside {wallIn.Moment:F2}, at the limit {wallAt.Moment:F2}, 1 rad past {wallPast.Moment:F1} N*m (slope {wallPast.Stiffness:F1})");
    Require(wallIn == PassiveTissue.EndRange(limit - 0.1f, limit, 0, 10, rate) && MathF.Abs(wallAt.Moment - 10) < 0.01f &&
            MathF.Abs(wallPast.Moment - (10 + wallPast.Stiffness)) < 1e-3f && MathF.Abs(wallPast.Stiffness - wallIn.Stiffness * MathF.Exp(rate * 0.1f)) < 0.01f * wallPast.Stiffness,
        "wall: continuous at the limit, rising past it with the limit's slope");
    Require(PassiveTissue.Wall(-0.2f, limit, 10, rate) == default, "wall: nothing on the other side of the reference");
}

Console.WriteLine("Limit ratchet:");
{
    const float anatomical = 1.0f, margin = 0.05f;
    var opened = 1.6f; // the hand-off pose at 1.55
    var path = new[] { 1.55f, 1.58f, 1.5f, 1.52f, 1.3f, 1.45f, 1.2f, 0.9f, 1.1f, 0.4f, 1.5f };
    var lowest = opened;
    var ok = true;
    foreach (var current in path)
    {
        var next = PassiveTissue.TightenUpper(opened, current, margin);
        lowest = MathF.Min(lowest, current + margin);
        ok &= next <= opened && next == lowest;
        opened = next;
    }
    Require(ok, "upper: only tightens, to the joint plus the margin");
    Require(MathF.Max(anatomical, opened) == anatomical, "upper: anatomical once the joint came inside");
    var lower = -1.4f;
    foreach (var current in new[] { -1.35f, -1.38f, -1.0f, -1.2f, -0.2f })
    {
        var next = PassiveTissue.TightenLower(lower, current, margin);
        Require(next >= lower, $"lower: {lower:F2} -> {next:F2} at {current:F2}");
        lower = next;
    }
    Require(MathF.Min(-0.8f, lower) == -0.8f, "lower: anatomical once the joint came inside");
    Require(PassiveTissue.TightenUpper(1.2f, float.NaN, margin) == 1.2f, "a broken reading leaves the limit");
}

Console.WriteLine(failures == 0 ? "PassiveLegMoments: all checks passed." : $"PassiveLegMoments: {failures} checks FAILED.");
return failures == 0 ? 0 : 1;

static float Rel(float a, float b) => MathF.Abs(a - b) / MathF.Max(1e-3f, MathF.Abs(b));

static float Root(Func<float, float> f, float lo, float hi)
{
    // f falls with x.
    for (var i = 0; i < 60; i++)
    {
        var m = (lo + hi) / 2;
        if (f(m) > 0) lo = m; else hi = m;
    }
    return (lo + hi) / 2;
}
