// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The Biomechanics shoulder's geometry (src/AdvancedRagdoll/Rig/ShoulderRhythm.cs): the reach envelope on the thorax and
// its signed distance on the sphere, the passive resistance and its ratchet, the axial narrowing and the girdle rhythm.
// Run: dotnet run -c Release
using System;
using System.Numerics;
using AdvancedRagdoll;

const float Deg = MathF.PI / 180f;
var failures = 0;
void Check(bool ok, string line)
{
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {line}");
    if (!ok) failures++;
}

var down = -Vector3.UnitY;
var forward = Vector3.UnitZ;
var outward = Vector3.UnitX;
// The plugin's profile: flexion 170, extension 50, abduction 170, adduction 40.
var envelope = new ShoulderRhythm.Envelope(170 * Deg, 50 * Deg, 170 * Deg, 40 * Deg,
    ShoulderRhythm.DefaultHorizontalAdduction, ShoulderRhythm.DefaultHorizontalAbduction);
Vector3 Arm(float elevation, float plane) =>
    down * MathF.Cos(elevation * Deg) + (outward * MathF.Cos(plane * Deg) + forward * MathF.Sin(plane * Deg)) * MathF.Sin(elevation * Deg);
float Distance(float elevation, float plane) => envelope.SignedDistance(Arm(elevation, plane), down, forward, outward, out _) / Deg;

// 1. Envelope knots and distances.
Check(MathF.Abs(envelope.Limit(90 * Deg) / Deg - 170) < 1e-3f && MathF.Abs(envelope.Limit(-90 * Deg) / Deg - 50) < 1e-3f &&
      MathF.Abs(envelope.Limit(0) / Deg - 170) < 1e-3f && MathF.Abs(envelope.Limit(MathF.PI) / Deg - 40) < 1e-3f,
    "the envelope passes through flexion 170, extension 50, abduction 170, adduction 40");
Check(MathF.Abs(envelope.Limit(135 * Deg) / Deg - 90) < 1e-3f && MathF.Abs(envelope.Limit(-45 * Deg) / Deg - 90) < 1e-3f,
    "at shoulder height it reaches 135 across the chest and 45 behind the coronal plane");
var hanging = Distance(0, 0);
Check(hanging < -30, $"a hanging arm is well inside ({hanging:F1} deg)");
var overheadFront = Distance(175, 90);
Check(MathF.Abs(overheadFront - 5) < 0.5f, $"flexed to 175 it is 5 deg past ({overheadFront:F2})");
var behind = Distance(130, -90);
Check(behind > 40, $"an arm 50 deg behind overhead (elevation 130 in the backward plane) is far outside ({behind:F1} deg)");
var nearPole = Distance(172, -60);
Check(nearPole > 0 && nearPole < 10, $"near the overhead pole the distance is a true distance on the sphere ({nearPole:F1} deg, " +
                                     "not the 95 deg of elevation minus the plane's limit)");
var across = Distance(100, 170);
Check(across > 30, $"reaching straight across the chest at elevation 100 is outside ({across:F1} deg)");
var flexed = Distance(120, 90);
Check(flexed < -15, $"flexed to 120 it is inside ({flexed:F1} deg: the nearest edge is the reach across the chest)");
// Continuity: sweeping the arm over the sphere, the distance never jumps more than the sweep step (2 deg) plus the scan's
// resolution.
var worstJump = 0f;
for (var plane = -180f; plane < 180f; plane += 15f)
{
    var last = Distance(0, plane);
    for (var elevation = 2f; elevation <= 180f; elevation += 2f)
    {
        var d = Distance(elevation, plane);
        worstJump = MathF.Max(worstJump, MathF.Abs(d - last));
        last = d;
    }
}
Check(worstJump < 2.2f, $"the signed distance is continuous over the sphere (largest change per 2 deg step: {worstJump:F2})");
{
    var u = Arm(175, 90);
    envelope.SignedDistance(u, down, forward, outward, out var nearest);
    var turn = Vector3.Cross(u, nearest);
    Check(Vector3.Dot(turn, outward) > 0.9f * turn.Length(), "past full flexion the nearest edge point turns the arm back down to the front (about the outward axis)");
}

// 2. Resistance: zero short of the span, the arm's gravity moment at the bound, a wall beyond; stiffness its derivative.
{
    const float w = 10f, span = 0.8f, rate = 0.075f * 180f / MathF.PI;
    Check(ShoulderRhythm.Resistance(-span - 0.01f, span, w, rate).Moment == 0, "no moment short of the slack");
    Check(MathF.Abs(ShoulderRhythm.Resistance(0, span, w, rate).Moment - w) < 1e-4f, "the gravity moment at the bound");
    var worst = 0f;
    for (var x = -0.79f; x < 0.5f; x += 0.01f)
    {
        var (m, k) = ShoulderRhythm.Resistance(x, span, w, rate);
        var numeric = (ShoulderRhythm.Resistance(x + 1e-3f, span, w, rate).Moment - ShoulderRhythm.Resistance(x - 1e-3f, span, w, rate).Moment) / 2e-3f;
        worst = MathF.Max(worst, MathF.Abs(numeric - k) / MathF.Max(1f, k));
    }
    Check(worst < 0.01f, $"the stiffness is the moment's derivative (worst relative error {worst:F4})");
    var past = ShoulderRhythm.Resistance(0.3f, span, w, rate);
    Check(past.Moment > w * 1.5f && past.Stiffness > 0, $"past the bound it goes on rising ({past.Moment:F1} N m at 0.3 rad)");
}

// 3. Ratchet.
{
    var opened = MathF.Max(0f, 0.4f + 0.05f);
    var ok = true;
    foreach (var overstep in new[] { 0.4f, 0.42f, 0.3f, 0.35f, 0.1f, 0.2f, -0.2f, 0.3f })
    {
        var next = ShoulderRhythm.Ratchet(opened, overstep, 0.05f);
        ok &= next <= opened && next >= 0 && next >= MathF.Min(opened, overstep + 0.05f) - 1e-6f;
        opened = next;
    }
    Check(ok && opened == 0, $"the opening follows the joint back, never reopens and ends at the anatomical bound ({opened:F3})");
}

// 4. Axial narrowing (Wang et al. 1998: 157 down to 94 degrees).
Check(ShoulderRhythm.AxialScale(0) == 1 && MathF.Abs(ShoulderRhythm.AxialScale(1) - 94f / 157f) < 1e-6f &&
      ShoulderRhythm.AxialScale(2) == ShoulderRhythm.AxialScale(1), "the axial range scales from 1 to 94/157");
var progress = ShoulderRhythm.Progress(envelope, Arm(85, 90), down, forward, outward);
Check(MathF.Abs(progress - 0.5f) < 1e-3f, $"flexed to 85 the arm is half way to its plane's limit ({progress:F3})");

// 5. Girdle rhythm.
{
    const float cone = 0.30f;
    Check(ShoulderRhythm.GirdleTarget(20 * Deg, 0, cone) == Vector2.Zero, "no girdle motion in the setting phase");
    var lift = ShoulderRhythm.GirdleTarget(60 * Deg, 0, cone);
    Check(MathF.Abs(lift.X / Deg - 10) < 1e-3f && lift.Y == 0, $"abducted to 60 the clavicle lifts a third of 30: {lift.X / Deg:F2} deg");
    var full = ShoulderRhythm.GirdleTarget(170 * Deg, 0, cone);
    Check(MathF.Abs(full.Length() - cone) < 1e-5f, $"overhead it is kept inside the clavicle's cone ({full.X / Deg:F1} deg)");
    Check(ShoulderRhythm.GirdleTarget(90 * Deg, 0.8f, cone).Y > 0, "reaching forward protracts");
    Check(ShoulderRhythm.GirdleTarget(40 * Deg, -0.6f, cone).Y < 0, "reaching backward retracts");
}

Console.WriteLine(failures == 0 ? "ShoulderRhythm passed" : $"ShoulderRhythm FAILED ({failures})");
return failures == 0 ? 0 : 1;
