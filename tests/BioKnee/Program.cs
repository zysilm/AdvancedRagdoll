// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The Biomechanics knee (src/AdvancedRagdoll/Ragdoll/Ragdoll.BioKnee.cs, Rig/BioKneeGeometry.cs).
//   1. Geometry: the knee axis, the knee angle, the ratchet (opens a bound to the start pose plus 0.05 rad, closes only
//      as the joint comes back, never below the anatomical value, never reopens).
//   2. Solver stiffness, in a bare BEPU simulation: a constant torque pushes a body into a SwingLimit; the static
//      deflection gives the stiffness the solver really applies. (a) The old per-hinge stop (90 Hz, damping 1.5) on the
//      light short segment, inertia 0.00046 kg m2 (the game's j_asi_b on the thigh, from the replay's knee log line).
//      (b) The new stop on the whole knee, frequency from BioKneeGeometry.StopFrequency for a 75.9 kg body and an
//      effective inertia of 0.0205 kg m2 (the game's thigh and long shin): under the body-weight moment m g 0.1 m it must
//      give less than 3 degrees at 16, 8 and 4 substeps and at a 1/120 s step.
//   3. The knee of a full rig (the synthetic humanoid of the contact golden test, Biomechanics on, knee hinge frames
//      from the reference pose), hung from a grab on the chest, a torque pair of m g 0.1 m on the thigh and the long shin:
//      - range: pushed straight, theta stays above -5 - 3 degrees; pushed into flexion, below 135 + 3;
//      - perpendicularity: pushed sideways, the shank leans less than 2 + 3 degrees;
//      - ratchet: handed over 20 degrees hyperextended, or leaning 15 degrees, the first frame moves the knee less
//        than 1 degree; bent and pushed straight again, it then stops at -5 (plus the deflection);
//      - frame-rate independence: the hyperextension push at 30, 60 and 144 frames a second ends within 0.5 degrees.
// Run: dotnet run -c Release
using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuUtilities.Memory;

const float Deg = 180f / MathF.PI;
var failures = 0;
void Check(bool ok, string line)
{
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {line}");
    if (!ok) failures++;
}

// === 1. Geometry =====================================================================================================
{
    var n = BioKneeGeometry.KneeAxis(-Vector3.UnitY, Vector3.UnitZ);
    Check(Vector3.Distance(n, Vector3.UnitX) < 1e-5f, $"knee axis of a leg hanging down, facing +Z: {n} (must be +X)");
    BioKneeGeometry.Frame(n, -Vector3.UnitY, out var t0, out var f0);
    var bentBack = Vector3.Normalize(new Vector3(0, -1, -1));
    Check(MathF.Abs(BioKneeGeometry.Theta(bentBack, t0, f0) * Deg - 45f) < 1e-3f, "a shin swung 45 degrees backwards is +45 (flexion)");
    Check(MathF.Abs(BioKneeGeometry.Theta(BioKneeGeometry.Fold(t0, f0, 1.2f), t0, f0) - 1.2f) < 1e-5f, "Fold and Theta agree");
    Check(MathF.Abs(BioKneeGeometry.Lean(Vector3.Normalize(new Vector3(.1f, -1, 0)), n) * Deg - 5.71f) < .01f, "lean towards +n is positive");

    const float anatomical = MathF.PI / 2;
    Check(BioKneeGeometry.Admit(anatomical, 1.4f) == anatomical, "a start inside a bound leaves it anatomical");
    var open = BioKneeGeometry.Admit(anatomical, 1.9f);
    Check(MathF.Abs(open - 1.95f) < 1e-6f, $"a start past a bound opens it to the pose plus 0.05 rad ({open:F3})");
    var current = open;
    var ratchetOk = true;
    foreach (var measured in new[] { 1.9f, 1.95f, 1.8f, 1.85f, 1.7f, 1.9f, 1.6f, 1.5f, 1.9f })
    {
        var next = BioKneeGeometry.Ratchet(anatomical, current, measured);
        ratchetOk &= next <= current && next >= anatomical && next >= MathF.Min(current, measured + .05f) - 1e-6f;
        current = next;
    }
    Check(ratchetOk && current == anatomical, $"the ratchet follows the joint back, never reopens, stops at the anatomical bound ({current:F3})");
    var k = 75.9f * RagdollTuning.Gravity * .1f / (3f / Deg);
    var f = BioKneeGeometry.StopFrequency(75.9f, 1 / .0205f, 960f);
    Check(MathF.Abs(2 * MathF.PI * f * 2 * MathF.PI * f * .0205f - k) < 1f, $"stop frequency {f:F1} Hz gives k = m g 0.1 / 3 deg = {k:F0} N m/rad on I = 0.0205");
    Check(BioKneeGeometry.StopFrequency(75.9f, 1 / .0001f, 240f) <= 120f, "the frequency is capped at half the substep rate");
}

// === 2. Solver stiffness =============================================================================================
{
    const float oldI = .00046f;
    var oldTorque = 1f;
    var oldDeflection = StaticDeflection(oldI, 90f, 1.5f, oldTorque, 16, 1 / 60f);
    var oldK = oldTorque / oldDeflection;
    var nominal = MathF.Pow(2 * MathF.PI * 90f, 2) * oldI;
    Console.WriteLine($"     old per-hinge stop on the short segment (I = {oldI} kg m2, 90 Hz): {oldDeflection * Deg:F3} deg under {oldTorque} N m " +
                      $"-> k = {oldK:F0} N m/rad (nominal w^2 I = {nominal:F0}); the body-weight moment 74 N m would push it {74f / oldK * Deg:F0} deg");
    Check(float.IsFinite(oldK) && oldK > 0, "the old stop's stiffness was measured");

    const float mass = 75.9f, newI = .0205f;
    var torque = mass * RagdollTuning.Gravity * BioKneeGeometry.LoadLever;
    foreach (var (substeps, dt) in new[] { (16, 1 / 60f), (8, 1 / 60f), (4, 1 / 60f), (8, 1 / 120f) })
    {
        var frequency = BioKneeGeometry.StopFrequency(mass, 1 / newI, substeps / dt);
        var deflection = StaticDeflection(newI, frequency, BioKneeGeometry.StopDamping, torque, substeps, dt);
        Check(deflection * Deg < 3f, $"new knee stop, {substeps} substeps of a {1 / dt:F0} Hz step, {frequency:F0} Hz: " +
                                     $"{deflection * Deg:F2} deg under {torque:F0} N m (k = {torque / deflection:F0} N m/rad; nominal w^2 I = {MathF.Pow(2 * MathF.PI * frequency, 2) * newI:F0}), must be under 3");
    }
}

// === 3. The knee of a full rig =======================================================================================
const nint Actor = 0x1001;
var profile = WithKneeHingeFrames(GoldenHumanoid.Profile);
var flexionRange = (GoldenHumanoid.Profile.RangeOfMotion["leg_b"].FlexionMax + GoldenHumanoid.Profile.RangeOfMotion["leg_c"].FlexionMax) * Deg;

{
    var r = RunRig("hyperextension push", startTheta: 0f, startLean: 0f, phases: new[] { (-1f, 0f, 120) });
    Check(r.MinTheta > -5f - 3f, $"range: pushed straight with {r.Torque:F0} N m, theta reached {r.MinTheta:F1} deg (must stay above -8)");
    Check(r.FirstMove < 1f, $"range: the first frame moved the knee {r.FirstMove:F2} deg");
    Console.WriteLine("     " + r.Log);
}
{
    var r = RunRig("flexion push", startTheta: 120f, startLean: 0f, phases: new[] { (1f, 0f, 120) });
    Check(r.MaxTheta < flexionRange + 3f, $"range: pushed into flexion from 120, theta reached {r.MaxTheta:F1} deg (the profile's range ends at {flexionRange:F0}; must stay under it + 3)");
    Check(r.FirstMove < 1f, $"range: the first frame moved the knee {r.FirstMove:F2} deg");
}
{
    var r = RunRig("sideways push", startTheta: 60f, startLean: 0f, phases: new[] { (0f, 1f, 120), (0f, -1f, 120) });
    Check(r.MaxLean < 2f + 3f, $"perpendicular: pushed sideways both ways at 60 deg, the shank leaned {r.MaxLean:F2} deg at most (must stay under 5)");
}
{
    var r = RunRig("hyperextended start", startTheta: -20f, startLean: 0f, phases: new[] { (0f, 0f, 30), (1f, 0f, 60), (-1f, 0f, 120) });
    Check(r.FirstMove < 1f, $"ratchet: handed over at {r.StartTheta:F1} deg, the first frame moved the knee {r.FirstMove:F2} deg");
    Check(r.PhaseMin[0] < -14f, $"ratchet: unloaded for half a second it is not pushed in: theta stayed at {r.PhaseMin[0]:F1} deg or lower");
    Check(r.PhaseMax[1] > 0f, $"ratchet: bent by the flexion push to {r.PhaseMax[1]:F1} deg");
    Check(r.PhaseMin[2] > -5f - 3f, $"ratchet: pushed straight again, it stops at {r.PhaseMin[2]:F1} deg (must stay above -8)");
}
{
    var r = RunRig("leaning start", startTheta: 40f, startLean: 15f, phases: new[] { (0f, 0f, 30), (0f, -1f, 90), (0f, 1f, 120) });
    Check(r.FirstMove < 1f, $"ratchet: handed over leaning {r.StartLean:F1} deg, the first frame moved the knee {r.FirstMove:F2} deg");
    Check(r.PhaseMaxLean[2] < 2f + 3f, $"ratchet: pushed back and out again, the lean stops at {r.PhaseMaxLean[2]:F1} deg (must stay under 5)");
}
{
    // With the passive moments on, a knee handed over past its hyperextension bound is carried back into its range by
    // the curves' extension resistance (Rig/PassiveLegMoments.cs; about 16 to 20 N m at the bound on this rig). It
    // swings in as a damped pendulum (the hanging leg, the knee's viscosity and its joint friction): every swing of a
    // degree or more smaller than the one before (it decays, it does not ring), still within 1 degree over the last half
    // second, and at the pace of a limb, not a projectile: the swing stays in the first third of the range (under 60 degrees), far from the flexion stop.
    var r = RunRig("hyperextended start, passive moments", startTheta: -20f, startLean: 0f, phases: new[] { (0f, 0f, 120) }, passive: true);
    float maxStep = 0, peakTheta = float.NegativeInfinity, worstRatio = 0;
    var extremes = new List<float> { r.Thetas[0] };
    for (var i = 1; i < r.Thetas.Count; i++)
    {
        maxStep = MathF.Max(maxStep, MathF.Abs(r.Thetas[i] - r.Thetas[i - 1]));
        peakTheta = MathF.Max(peakTheta, r.Thetas[i]);
        // A turning point by more than 0.5 degrees from the last one.
        if (i + 1 < r.Thetas.Count && (r.Thetas[i] - r.Thetas[i - 1]) * (r.Thetas[i + 1] - r.Thetas[i]) < 0 &&
            MathF.Abs(r.Thetas[i] - extremes[^1]) > .5f)
            extremes.Add(r.Thetas[i]);
    }
    for (var i = 2; i < extremes.Count; i++)
        if (MathF.Abs(extremes[i] - extremes[i - 1]) >= 1f)
            worstRatio = MathF.Max(worstRatio, MathF.Abs(extremes[i] - extremes[i - 1]) / MathF.Max(1e-3f, MathF.Abs(extremes[i - 1] - extremes[i - 2])));
    var tail = r.Thetas.GetRange(Math.Max(0, r.Thetas.Count - 30), Math.Min(30, r.Thetas.Count));
    var tailSpread = tail.Count > 0 ? tail.Max() - tail.Min() : float.NaN;
    Console.WriteLine($"     passive: {r.StartTheta:F1} -> peak {peakTheta:F1} -> {r.EndTheta:F1} deg in 2 s, swings " +
        string.Join(" / ", extremes.ConvertAll(x => x.ToString("F1"))) + $", largest frame step {maxStep:F2} deg ({maxStep * 60:F0} deg/s)");
    Check(r.EndTheta > r.StartTheta + 5f && peakTheta > -5f, $"passive: handed over at {r.StartTheta:F1} deg, it came into the range (peak {peakTheta:F1}, end {r.EndTheta:F1} deg)");
    Check(worstRatio < 1f, $"passive: a damped swing, each smaller than the one before (largest ratio {worstRatio:F2})");
    Check(tailSpread < 1f, $"passive: still over the last half second (within {tailSpread:F2} deg)");
    Check(peakTheta < 60f, $"passive: the swing stays far from the flexion stop (peak {peakTheta:F1} deg, under 60)");
}
{
    var ends = new List<float>();
    foreach (var fps in new[] { 30, 60, 144 })
        ends.Add(RunRig($"hyperextension push at {fps} fps", 0f, 0f, new[] { (-1f, 0f, 120) }, fps).EndTheta);
    var spread = MathF.Max(MathF.Abs(ends[0] - ends[1]), MathF.Abs(ends[2] - ends[1]));
    Check(spread < .5f, $"frame rate: the pushed knee ends at {ends[0]:F2} / {ends[1]:F2} / {ends[2]:F2} deg at 30 / 60 / 144 fps");
}


// === 4. The shank's axial rotation (screw-home) ======================================================================
// The knee pushed into flexion (to its stop, past 90 degrees: the full axial range) or straight, with an axial torque of
// 20 N m (about three times the wall's moment at the bound) outwards, then inwards. Measured by the test on the written
// pose (ShankTwist); external = the toes turned away from the pelvis.
{
    float ext90 = BioKneeGeometry.ExternalAt90 * Deg, int90 = BioKneeGeometry.InternalAt90 * Deg, floor = BioKneeGeometry.AxialFloor * Deg;
    var bent = RunRig("axial, bent", 100f, 0f, new[] { (1f, 0f, 90), (1f, 0f, 90) }, twists: new[] { 1f, -1f });
    Console.WriteLine($"     axial, bent: theta {bent.PhaseMin[0]:F0}..{bent.PhaseMax[0]:F0} deg; external {bent.PhaseMaxTwist[0]:F1}, internal {-bent.PhaseMinTwist[1]:F1} deg; lean {bent.MaxLean:F1}");
    Check(MathF.Abs(bent.PhaseMaxTwist[0] - ext90) < 3f, $"axial: bent, pushed outwards, the shank turned {bent.PhaseMaxTwist[0]:F1} deg (range {ext90:F0}, within 3)");
    Check(MathF.Abs(-bent.PhaseMinTwist[1] - int90) < 3f, $"axial: bent, pushed inwards, the shank turned {-bent.PhaseMinTwist[1]:F1} deg (range {int90:F0}, within 3)");
    Check(bent.PhaseMaxTwist[0] > -bent.PhaseMinTwist[1], "axial: external rotation exceeds internal");
    Check(bent.MaxLean < 2f + 3f, $"axial: twisting does not lean the shank sideways ({bent.MaxLean:F2} deg, under 5)");
    Check(bent.FirstTwistMove < 1f && bent.FirstMove < 1f, $"axial: the first frame moved the shank {bent.FirstTwistMove:F2} deg about itself, the knee {bent.FirstMove:F2}");

    var straight = RunRig("axial, straight", 0f, 0f, new[] { (-1f, 0f, 90), (-1f, 0f, 90) }, twists: new[] { 1f, -1f });
    Console.WriteLine($"     axial, straight: theta {straight.PhaseMin[0]:F1}..{straight.PhaseMax[0]:F1} deg; external {straight.PhaseMaxTwist[0]:F1}, internal {-straight.PhaseMinTwist[1]:F1} deg");
    // Locked: the floor, plus the stop's give under 20 N m on the light shank (4 degrees; about three times the 1 degree it
    // gives bent, where the thigh's inertia about the shank's axis takes part).
    Check(straight.PhaseMaxTwist[0] < floor + 4f && -straight.PhaseMinTwist[1] < floor + 4f,
        $"axial: straight, the shank turns {straight.PhaseMaxTwist[0]:F1} out / {-straight.PhaseMinTwist[1]:F1} in (locked: under {floor + 4f:F0})");

    // Every frame of the bent pushes: never past the range of the knee angle it is at (3 degrees of deflection).
    var worst = 0f;
    foreach (var (theta, twist) in bent.Samples)
    {
        var (e, i) = BioKneeGeometry.AxialRange(MathF.Max(0f, theta / Deg));
        worst = MathF.Max(worst, MathF.Max(twist - e * Deg, -twist - i * Deg));
    }
    Check(worst < 3f, $"axial: never past the range of the knee angle it is at ({worst:F2} deg over)");

    // Screw-home: turned out at the stop, then pushed straight with no axial torque: the shank turns back as the knee
    // extends (the wall), and the stop never throws it (the knee's largest frame step stays a limb's).
    var home = RunRig("screw-home", 100f, 0f, new[] { (1f, 0f, 60), (-1f, 0f, 120) }, twists: new[] { 1f, 0f });
    Console.WriteLine($"     screw-home: {home.PhaseMaxTwist[0]:F1} deg out at {home.PhaseMax[0]:F0} deg flexion -> {home.EndTwist:F1} deg at {home.EndTheta:F1}");
    Check(home.EndTheta < 10f && home.EndTwist < floor + 3f, $"screw-home: straightened ({home.EndTheta:F1} deg), the shank came back to {home.EndTwist:F1} deg (under {floor + 3f:F0})");

    // A start pose turned past the range: the stop opens to hold it (nothing turns it further out), the wall turns it back
    // into the range (no axial torque for half a second), and the stop closes as a ratchet.
    var start = RunRig("axial start", 100f, 0f, new[] { (1f, 0f, 30), (1f, 0f, 90), (1f, 0f, 120) }, startTwist: 35f,
        twists: new[] { 0f, -1f, 1f });
    Console.WriteLine($"     axial start: {start.StartTwist:F1} deg, inwards to {start.PhaseMinTwist[1]:F1}, outwards again to {start.PhaseMaxTwist[2]:F1}");
    var settled = start.Samples[Math.Min(29, start.Samples.Count - 1)].Twist;
    Check(start.PhaseMaxTwist[0] <= 35f + 3f && settled < ext90 + 3f,
        $"axial ratchet: handed over 35 deg out, never further out (at most {start.PhaseMaxTwist[0]:F1}), back in the range after half a second ({settled:F1})");
    Check(start.PhaseMaxTwist[2] < ext90 + 3f, $"axial ratchet: turned back and pushed out again, it stops at {start.PhaseMaxTwist[2]:F1} deg (range {ext90:F0})");
}

Console.WriteLine(failures == 0 ? "PASS" : $"FAILED ({failures})");
return failures == 0 ? 0 : 1;

// A body of moment of inertia I about every axis, free in space, pushed by a constant torque about -X into a SwingLimit
// (on a kinematic parent) that starts exactly at its bound; the static deflection past the bound after 3 s.
static float StaticDeflection(float inertia, float frequency, float damping, float torque, int substeps, float dt)
{
    using var pool = new BufferPool();
    var sim = Simulation.Create(pool, new NoContacts(), new TorqueIntegrator(),
        new SolveDescription(RagdollTuning.SolverIterations, substeps));
    try
    {
        var parent = sim.Bodies.Add(BodyDescription.CreateKinematic(new RigidPose(Vector3.Zero), new CollidableDescription(),
            new BodyActivityDescription(-1f)));
        var bodyInertia = new BodyInertia { InverseMass = 1f, InverseInertiaTensor = new BepuUtilities.Symmetric3x3 { XX = 1 / inertia, YY = 1 / inertia, ZZ = 1 / inertia } };
        var child = sim.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(Vector3.Zero), bodyInertia, new CollidableDescription(),
            new BodyActivityDescription(-1f)));
        // The child's +Y may not turn more than 90 degrees from the parent's +Z: at rest it is exactly 90; a torque about
        // -X turns +Y towards -Z, past the bound.
        sim.Solver.Add(child, parent, new SwingLimit
        {
            AxisLocalA = Vector3.UnitY,
            AxisLocalB = Vector3.UnitZ,
            MaximumSwingAngle = MathF.PI / 2,
            SpringSettings = new SpringSettings(frequency, damping),
        });
        // The torque acts as gravity does, on every substep (an impulse once a step makes a light body bounce off the
        // bound instead of resting on it).
        TorqueIntegrator.AngularAcceleration = -torque / inertia;
        var steps = (int)MathF.Round(3f / dt);
        for (var i = 0; i < steps; i++)
        {
            sim.Timestep(dt);
        }
        var y = Vector3.Transform(Vector3.UnitY, sim.Bodies.GetBodyReference(child).Pose.Orientation);
        return MathF.Acos(Math.Clamp(Vector3.Dot(y, Vector3.UnitZ), -1f, 1f)) - MathF.PI / 2;
    }
    finally { sim.Dispose(); }
}

// The rig hung from the chest, its left knee handed over at startTheta (and leaning startLean towards +n); each phase
// pushes the knee for its number of 60 Hz frames' worth of time with a torque pair of (flex, side) x m g 0.1 m.
RigResult RunRig(string name, float startTheta, float startLean, (float Flex, float Side, int Frames)[] phases, int fps = 60,
    bool passive = false, float startTwist = 0f, float[]? twists = null)
{
    var output = new Output();
    var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    skeleton.Reference = ParentRelative(skeleton);
    var shankReference = Vector3.Normalize(skeleton.ModelPosition(skeleton.Index("leg_d_l")) - skeleton.ModelPosition(skeleton.Index("leg_c_l")));
    var n0 = PoseKnee(skeleton, "_l", startTheta, startLean, startTwist, out var externalSign);
    skeleton.RootTransform = new RootTransform(new Vector3(0f, 2f, 0f), Quaternion.Identity, Vector3.One);
    var skeletons = new SyntheticSkeletons();
    skeletons.ByActor[Actor] = skeleton;
    var clock = new ManualClock();
    using var ragdoll = new Ragdoll(new RagdollHostServices
    {
        Skeletons = skeletons,
        World = new SyntheticWorld((_, _) => 0f),
        Actors = new SyntheticActors(skeletons),
        Colliders = new SyntheticColliders(output),
        Settings = new BiomechanicsSettings(),
        Log = new OutputLog(output),
        Clock = clock,
        Random = new SeededRandom(output, 5),
        Scheduler = new InlineScheduler(),
        Build = new RagdollBuildInfo(false, true, "bio-knee"),
    }, NoCollapseProfiles.Instance, profile);
    // The constraint alone unless asked: the passive moments of the legs (Ragdoll.PassiveJoints.cs) off.
    ragdoll.PassiveTissueOff = !passive;
    ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);

    var result = new RigResult
    {
        PhaseMin = new float[phases.Length], PhaseMax = new float[phases.Length], PhaseMaxLean = new float[phases.Length],
        PhaseMinTwist = new float[phases.Length], PhaseMaxTwist = new float[phases.Length],
    };
    Array.Fill(result.PhaseMinTwist, float.PositiveInfinity);
    Array.Fill(result.PhaseMaxTwist, float.NegativeInfinity);
    Array.Fill(result.PhaseMin, float.PositiveInfinity);
    Array.Fill(result.PhaseMax, float.NegativeInfinity);
    // The torque is applied once per fixed step by a step extension, so it does not depend on the frame rate.
    var push = new KneePush(phases, n0, twists, externalSign);
    ragdoll.AddExtension(push);
    int? grab = null;
    var frameDt = 1f / fps;
    for (var frame = 0; frame < 4000 && push.Phase < phases.Length; frame++)
    {
        clock.Now += (long)MathF.Round(clock.Frequency * frameDt);
        if (ragdoll.IsSimulationReady && grab == null && ragdoll.GetBodyWorldPosition("spine_c") is { } chest)
            grab = ragdoll.CreateGrabConstraint("spine_c", chest);
        var phase = Math.Min(push.Phase, phases.Length - 1);
        ragdoll.OnRenderFrame();
        if (!ragdoll.IsSimulationReady || grab == null || Sim(ragdoll) is not { } s2)
            continue;
        if (!push.Active)
        {
            push.Thigh = Handle(ragdoll, "leg_a_l")!.Value;
            push.Shin = Handle(ragdoll, "leg_c_l")!.Value;
            push.Thigh0 = s2.Bodies.GetBodyReference(push.Thigh).Pose.Orientation;
            push.Torque = result.Torque = TotalMass(ragdoll) * RagdollTuning.Gravity * BioKneeGeometry.LoadLever;
            push.Active = true;
        }
        var (theta, lean) = Measure(ragdoll, s2, n0, push.Thigh0);
        var twist = externalSign * ShankTwist(skeleton, n0, shankReference);
        if (float.IsNaN(result.StartTheta))
        {
            result.StartTheta = theta;
            result.StartTwist = twist;
            result.FirstTwistMove = MathF.Abs(twist - startTwist);
            result.StartLean = lean;
            result.FirstMove = MathF.Max(MathF.Abs(theta - startTheta), MathF.Abs(lean - startLean));
        }
        result.MinTheta = MathF.Min(result.MinTheta, theta);
        result.MaxTheta = MathF.Max(result.MaxTheta, theta);
        result.MaxLean = MathF.Max(result.MaxLean, MathF.Abs(lean));
        result.PhaseMaxTwist[phase] = MathF.Max(result.PhaseMaxTwist[phase], twist);
        result.PhaseMinTwist[phase] = MathF.Min(result.PhaseMinTwist[phase], twist);
        result.Samples.Add((theta, twist));
        result.EndTwist = twist;
        result.PhaseMin[phase] = MathF.Min(result.PhaseMin[phase], theta);
        result.PhaseMax[phase] = MathF.Max(result.PhaseMax[phase], theta);
        result.PhaseMaxLean[phase] = MathF.Max(result.PhaseMaxLean[phase], MathF.Abs(lean));
        result.EndTheta = theta;
        result.Thetas.Add(theta);
    }
    var finished = push.Phase >= phases.Length;
    foreach (var line in output.Problems) Console.WriteLine($"     {name}: {line}");
    result.Log = string.Join(" | ", output.KneeLines);
    if (!finished) Console.WriteLine($"     {name}: the rig did not run all its phases");
    return result;
}

// The knee angle (thigh to long shin about the knee axis, from straight) and the shank's lean off the knee's plane.
static (float Theta, float Lean) Measure(Ragdoll ragdoll, Simulation sim, Vector3 n0, Quaternion thigh0)
{
    var thigh = sim.Bodies.GetBodyReference(Handle(ragdoll, "leg_a_l")!.Value).Pose.Orientation;
    var shin = sim.Bodies.GetBodyReference(Handle(ragdoll, "leg_c_l")!.Value).Pose.Orientation;
    var n = Vector3.Transform(n0, thigh * Quaternion.Inverse(thigh0));
    BioKneeGeometry.Frame(n, Vector3.Transform(Vector3.UnitY, thigh), out var t0, out var f0);
    var s = Vector3.Transform(Vector3.UnitY, shin);
    return (BioKneeGeometry.Theta(s, t0, f0) * (180f / MathF.PI), BioKneeGeometry.Lean(s, n) * (180f / MathF.PI));
}

// The shank's axial rotation on the thigh from the written pose (degrees, about the shank's reference direction knee to
// ankle): the long shin's rotation on the thigh since the reference pose (the reference rotations are the identity, so
// the written rotations are that), with its flexion about the knee axis taken off first (the angle the shank's
// direction has turned about n), then its twist (swing-twist, the twist first).
static float ShankTwist(SyntheticSkeleton skeleton, Vector3 n, Vector3 shankReference)
{
    var g = Quaternion.Normalize(Quaternion.Inverse(skeleton.Pose[skeleton.Index("leg_a_l")].Rotation) *
                                 skeleton.Pose[skeleton.Index("leg_c_l")].Rotation);
    var now = Vector3.Transform(shankReference, g);
    var from = shankReference - n * Vector3.Dot(shankReference, n);
    var to = now - n * Vector3.Dot(now, n);
    var flexion = MathF.Atan2(Vector3.Dot(n, Vector3.Cross(from, to)), Vector3.Dot(from, to));
    var q = Quaternion.Normalize(Quaternion.CreateFromAxisAngle(n, -flexion) * g);
    var along = q.X * shankReference.X + q.Y * shankReference.Y + q.Z * shankReference.Z;
    var twist = 2 * MathF.Atan2(along, q.W) * (180f / MathF.PI);
    return twist > 180f ? twist - 360f : twist < -180f ? twist + 360f : twist;
}

static object Context(Ragdoll ragdoll) =>
    typeof(Ragdoll).GetField("ctx", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ragdoll)!;

static Simulation? Sim(Ragdoll ragdoll)
{
    var ctx = Context(ragdoll);
    return (Simulation?)ctx.GetType().GetField("Simulation", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ctx);
}

static float TotalMass(Ragdoll ragdoll)
{
    var ctx = Context(ragdoll);
    return (float)ctx.GetType().GetField("TotalMass", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ctx)!;
}

static BodyHandle? Handle(Ragdoll ragdoll, string bone)
{
    var ctx = Context(ragdoll);
    return (BodyHandle?)ctx.GetType().GetMethod("FindBodyHandle", BindingFlags.Instance | BindingFlags.NonPublic)!.Invoke(ctx, new object[] { bone });
}

// The skeleton's model pose (identity rotations) as a parent-relative reference pose.
static BoneQs[] ParentRelative(SyntheticSkeleton skeleton)
{
    var reference = new BoneQs[skeleton.Pose.Length];
    for (var i = 0; i < reference.Length; i++)
    {
        var parent = skeleton.Parents[i];
        var local = parent >= 0 ? skeleton.ModelPosition(i) - skeleton.ModelPosition(parent) : skeleton.ModelPosition(i);
        reference[i] = new BoneQs { Translation = new Vector4(local, 0f), Rotation = Quaternion.Identity, Scale = new Vector4(1f, 1f, 1f, 0f) };
    }
    return reference;
}

// Bends the knee (the short segment and everything below it, about the knee pivot) to the given knee angle from
// straight, then leans the shank (the long shin and below, about its own top) off the knee's plane; returns the knee
// axis (model space) the library derives from the reference pose.
static Vector3 PoseKnee(SyntheticSkeleton skeleton, string side, float thetaDegrees, float leanDegrees, float twistDegrees,
    out float externalSign)
{
    int a = skeleton.Index("leg_a" + side), b = skeleton.Index("leg_b" + side), c = skeleton.Index("leg_c" + side),
        d = skeleton.Index("leg_d" + side), e = skeleton.Index("leg_e" + side);
    var thigh = Vector3.Normalize(skeleton.ModelPosition(b) - skeleton.ModelPosition(a));
    var n = BioKneeGeometry.KneeAxis(thigh, Vector3.UnitZ);
    var shin = Vector3.Normalize(skeleton.ModelPosition(d) - skeleton.ModelPosition(c));
    BioKneeGeometry.Frame(n, thigh, out var t0, out var f0);
    var now = BioKneeGeometry.Theta(shin, t0, f0);
    var turn = Quaternion.CreateFromAxisAngle(n, thetaDegrees * MathF.PI / 180f - now);
    Rotate(skeleton, b, new[] { b, c, d, e }, turn);
    var shinNow = Vector3.Normalize(skeleton.ModelPosition(d) - skeleton.ModelPosition(c));
    var leanAxis = Vector3.Normalize(Vector3.Cross(shinNow, n));
    var leanTurn = Quaternion.CreateFromAxisAngle(leanAxis, leanDegrees * MathF.PI / 180f);
    Rotate(skeleton, c, new[] { c, d, e }, leanTurn);
    // External rotation turns the toes outwards. A turn by +phi about the shank (knee to ankle) moves the toes
    // (shank x n, forwards) towards -n: external where the leg's outside (away from the pelvis) is -n.
    var outside = skeleton.ModelPosition(a) - skeleton.ModelPosition(skeleton.Index("pelvis"));
    externalSign = Vector3.Dot(outside, n) < 0 ? 1f : -1f;
    var shank = Vector3.Normalize(skeleton.ModelPosition(d) - skeleton.ModelPosition(c));
    var twistTurn = Quaternion.CreateFromAxisAngle(shank, externalSign * twistDegrees * MathF.PI / 180f);
    Rotate(skeleton, c, new[] { c, d, e }, twistTurn);
    return n;
}

static void Rotate(SyntheticSkeleton skeleton, int pivotBone, int[] bones, Quaternion turn)
{
    var pivot = skeleton.ModelPosition(pivotBone);
    foreach (var bone in bones)
    {
        var position = pivot + Vector3.Transform(skeleton.ModelPosition(bone) - pivot, turn);
        skeleton.Pose[bone] = new BoneQs
        {
            Translation = new Vector4(position, 0f),
            Rotation = Quaternion.Normalize(turn * skeleton.Pose[bone].Rotation),
            Scale = new Vector4(1f, 1f, 1f, 0f),
        };
    }
}

// The golden humanoid's profile with the knees' hinge frames taken from the reference pose, as the game's profile has.
static SkeletonProfile WithKneeHingeFrames(SkeletonProfile source)
{
    var copy = (SkeletonProfile)System.Runtime.CompilerServices.RuntimeHelpers.GetUninitializedObject(typeof(SkeletonProfile));
    foreach (var property in typeof(SkeletonProfile).GetProperties(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic))
        if (property.CanWrite)
            property.SetValue(copy, property.GetValue(source));
    typeof(SkeletonProfile).GetProperty(nameof(SkeletonProfile.HingeFrameTargets), BindingFlags.Instance | BindingFlags.NonPublic)!.SetValue(copy, ImmutableArray.Create(
        new HingeFrameTarget("leg_b_l", "leg_a_l", "leg_c_l"),
        new HingeFrameTarget("leg_b_r", "leg_a_r", "leg_c_r"),
        new HingeFrameTarget("leg_c_l", "leg_b_l", "leg_d_l"),
        new HingeFrameTarget("leg_c_r", "leg_b_r", "leg_d_r")));
    return copy;
}

internal sealed class RigResult
{
    public float Torque;
    public float StartTheta = float.NaN, StartLean, FirstMove, EndTheta;
    public float MinTheta = float.PositiveInfinity, MaxTheta = float.NegativeInfinity, MaxLean;
    public float[] PhaseMin = Array.Empty<float>(), PhaseMax = Array.Empty<float>(), PhaseMaxLean = Array.Empty<float>();
    public string Log = "";
    public List<float> Thetas = new();
    public float StartTwist = float.NaN, FirstTwistMove, EndTwist;
    public float[] PhaseMinTwist = Array.Empty<float>(), PhaseMaxTwist = Array.Empty<float>();
    public List<(float Theta, float Twist)> Samples = new();
}

/// <summary>Biomechanics on (with the anatomical range of motion it implies); everything else off.</summary>
internal sealed class BiomechanicsSettings : IHostSettingsSource
{
    public bool Refresh(HostSettings settings)
    {
        settings.Biomechanics = true;
        settings.RagdollAnatomicalRom = true;
        return false;
    }
}

/// <summary>What the linked host writes to: warnings, errors and the knee's build line are kept.</summary>
internal sealed class Output
{
    public readonly List<string> Problems = new();
    public readonly List<string> KneeLines = new();
    public void Line(string line)
    {
        if (line.StartsWith("RW", StringComparison.Ordinal) || line.StartsWith("RE", StringComparison.Ordinal)) Problems.Add(line);
        if (line.StartsWith("RI Biomechanics knee", StringComparison.Ordinal)) KneeLines.Add(line[3..]);
    }
    public static string F(float v) => BitConverter.SingleToUInt32Bits(v).ToString("X8");
    public static string V(Vector3 v) => $"{F(v.X)},{F(v.Y)},{F(v.Z)}";
    public static string Q(Quaternion q) => $"{F(q.X)},{F(q.Y)},{F(q.Z)},{F(q.W)}";
}

internal struct NoContacts : INarrowPhaseCallbacks
{
    public void Initialize(Simulation simulation) { }
    public bool AllowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, ref float speculativeMargin) => false;
    public bool AllowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) => false;
    public bool ConfigureContactManifold<TManifold>(int workerIndex, CollidablePair pair, ref TManifold manifold, out PairMaterialProperties pairMaterial)
        where TManifold : unmanaged, IContactManifold<TManifold>
    {
        pairMaterial = default;
        return false;
    }
    public bool ConfigureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ref ConvexContactManifold manifold) => false;
    public void Dispose() { }
}

/// <summary>
/// Pushes the left knee once per fixed step: a torque pair of (flex, side) x Torque on the thigh and the long shin,
/// flexion about the knee axis as the thigh carries it, sideways about the axis that leans the shank off the knee's
/// plane. Each phase lasts its number of fixed steps; the last one goes on until the run stops.
/// </summary>
internal sealed class KneePush((float Flex, float Side, int Frames)[] phases, Vector3 n0, float[]? twists, float externalSign)
    : AdvancedRagdoll.Bepu.IRagdollStepExtension
{
    public bool Active;
    public BodyHandle Thigh, Shin;
    public Quaternion Thigh0;
    public float Torque;
    public const float TwistTorque = 20f;
    public int Phase;
    private int steps;

    public void OnSubstep(AdvancedRagdoll.Bepu.RagdollExtensionContext ctx, float dt, ref bool handled)
    {
        if (!Active || ctx.Simulation is not { } sim) return;
        var p = phases[Math.Min(Phase, phases.Length - 1)];
        var thigh = sim.Bodies.GetBodyReference(Thigh);
        var shin = sim.Bodies.GetBodyReference(Shin);
        var n = Vector3.Transform(n0, thigh.Pose.Orientation * Quaternion.Inverse(Thigh0));
        var s = Vector3.Transform(Vector3.UnitY, shin.Pose.Orientation);
        var side = Vector3.Normalize(Vector3.Cross(s, n));
        var phase = Math.Min(Phase, phases.Length - 1);
        // The axial push (external positive), a fixed torque: the shank's axial wall is a few N m, not body weight.
        var twist = twists != null && phase < twists.Length ? twists[phase] * TwistTorque * externalSign : 0f;
        var impulse = ((n * p.Flex + side * p.Side) * Torque + s * twist) * dt;
        thigh.Awake = true;
        shin.Awake = true;
        shin.ApplyAngularImpulse(impulse);
        thigh.ApplyAngularImpulse(-impulse);
        if (++steps >= p.Frames && Phase < phases.Length) { Phase++; steps = 0; }
    }
}

/// <summary>No gravity, no damping; a constant angular acceleration about X on every dynamic body, every substep.</summary>
internal struct TorqueIntegrator : IPoseIntegratorCallbacks
{
    public static float AngularAcceleration;
    public readonly AngularIntegrationMode AngularIntegrationMode => AngularIntegrationMode.Nonconserving;
    public readonly bool AllowSubstepsForUnconstrainedBodies => false;
    public readonly bool IntegrateVelocityForKinematics => false;
    public void Initialize(Simulation simulation) { }
    public void PrepareForIntegration(float dt) { }
    public void IntegrateVelocity(System.Numerics.Vector<int> bodyIndices, BepuUtilities.Vector3Wide position,
        BepuUtilities.QuaternionWide orientation, BodyInertiaWide localInertia, System.Numerics.Vector<int> integrationMask,
        int workerIndex, System.Numerics.Vector<float> dt, ref BodyVelocityWide velocity)
    {
        velocity.Angular.X += new System.Numerics.Vector<float>(AngularAcceleration) * dt;
    }
}
