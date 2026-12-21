using System;
using AdvancedRagdoll;

// The residual tone law (src/AdvancedRagdoll/Rig/MuscleTone.cs) on one joint axis: a rotor of inertia I about the
// joint, q the angle away from the hand-off pose.
static void Require(bool ok, string name)
{
    if (!ok) throw new Exception(name);
}

const float G = 40f;        // gravity moment, N m (a leg: 12 kg at 0.34 m)
const float I = 1.6f;       // effective inertia, kg m^2
const float T = MuscleTone.LegTimeConstant;
var k = MuscleTone.StiffnessPerGravityMoment * G;

// One step of the law; returns the impulse (positive = towards the pose).
float Step(float t, float q, float w, float dt)
{
    var a = MuscleTone.Activation(t, T);
    return MuscleTone.Impulse(q, w, a * k, a * MuscleTone.CriticalDamping(k, 1 / I),
        a * MuscleTone.TorqueLimitPerGravityMoment * G, 1 / I, dt);
}

// Decays from death: 1 at death, monotone, gone after a few time constants; no tone before death or without a time.
Require(MathF.Abs(MuscleTone.Activation(0, T) - 1) < 1e-6f, "full at death");
Require(MuscleTone.Activation(-1, T) == 0 && MuscleTone.Activation(1, 0) == 0, "no tone without a time");
var last = 2f;
for (var t = 0f; t < 1; t += .01f)
{
    var a = MuscleTone.Activation(t, T);
    Require(a <= last && a >= 0, "monotone");
    last = a;
}
Require(MuscleTone.Activation(.6f, MuscleTone.NeckTimeConstant) < MuscleTone.Negligible, "a 0.6 s hand-off restarts nothing");
Require(MuscleTone.LegTimeConstant < MuscleTone.TrunkTimeConstant && MuscleTone.TrunkTimeConstant < MuscleTone.NeckTimeConstant,
    "legs first, head and neck last");

foreach (var fps in new[] { 30, 60, 120, 240, 1000 })
{
    var dt = 1f / fps;
    // Bounded: never more than the activated torque limit, whatever the error and speed.
    foreach (var q in new[] { 0f, .01f, .5f, 3f })
    foreach (var w in new[] { -50f, -1f, 0f, 1f, 50f })
    foreach (var t in new[] { 0f, .02f, .1f })
    {
        var j = Step(t, q, w, dt);
        Require(float.IsFinite(j) && MathF.Abs(j) <= MuscleTone.Activation(t, T) * G * dt * 1.0001f, $"bounded {fps} {q} {w} {t}");
        // Resists only: away from the pose, or moving away, it pulls back; never past the pose this step.
        if (q > 0 && w >= 0) Require(j >= 0, "resists");
        // A joint that would cross the pose by its own speed is only braked.
        if (q + dt * w >= 0) Require(q + dt * (w - j / I) >= -1e-5f, $"not past the pose {fps} {q} {w}");
        else Require(j <= 0, $"brakes only {fps} {q} {w}");
    }

    // Free joint displaced from the pose: the tone alone never overshoots and never adds energy.
    {
        float q = .4f, w = 0, t = 0;
        var energy = .5f * k * q * q;
        for (var n = 0; n < fps; n++, t += dt)
        {
            var j = Step(t, q, w, dt);
            w -= j / I;
            q += w * dt;
            Require(q >= -1e-5f, $"overshoot {fps}");
            var e = .5f * I * w * w + .5f * MuscleTone.Activation(t + dt, T) * k * q * q;
            Require(e <= energy * 1.0001f + 1e-6f, $"energy {fps}");
            energy = e;
        }
    }
}

// Time-step independent: a joint loaded by its own weight from rest at the pose, 0.3 s. Every step converges to the
// same motion (backward Euler: the error falls roughly with dt).
float Fall(int fps)
{
    var dt = 1f / fps;
    float q = 0, w = 0, t = 0;
    for (var n = 0; n < (int)MathF.Round(.3f * fps); n++, t += dt)
    {
        w += .7f * G / I * dt;          // gravity moment at 70 %, explicit
        w -= Step(t, q, w, dt) / I;     // tone, implicit
        q += w * dt;
    }
    return q;
}
var reference = Fall(4800);
foreach (var fps in new[] { 30, 60, 120, 240 })
{
    var q = Fall(fps);
    var error = MathF.Abs(q - reference);
    Console.WriteLine($"  {fps} Hz: q(0.3 s) = {q:F4} rad, reference {reference:F4}, difference {error:F4}");
    Require(error < .1f * reference + 30f / fps * .002f, $"dt independence {fps}");
}
Require(MathF.Abs(Fall(60) - reference) < .05f * reference, "60 Hz within 5 %");
// The tone delays the fall but cannot hold the weight (k < m g h).
var free = .5f * .7f * G / I * .3f * .3f;
Require(reference < free && reference > .5f * free, "delays, does not hold");
Console.WriteLine("MuscleTone passed");
