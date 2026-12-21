using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;

// Biomechanics grabs: src/AdvancedRagdoll/Rig/GripMechanics.cs, and the coupling it hands to BEPU's soft servo.
var failures = 0;
void Require(bool ok, string name)
{
    if (ok) return;
    failures++;
    Console.WriteLine($"FAIL {name}");
}
bool Near(float a, float b, float tolerance) => MathF.Abs(a - b) <= tolerance;

// === Force budget ===================================================================================================
{
    Span<float> caps = stackalloc float[3];
    // Caps add up to the budget and follow the demand.
    GripMechanics.Share(new float[] { 900f, 300f }, 2000f, caps[..2]);
    Require(Near(caps[0] + caps[1], 2000f, .01f), "budget: caps add up to the total");
    var floor = GripMechanics.MinimumShareOfEqual * 2000f / 2;
    Require(Near((caps[0] - floor) / (caps[1] - floor), 3f, .01f), "budget: above the floor, in proportion to demand");
    // No demand: an equal split; one grip: all of it.
    GripMechanics.Share(new float[] { 0f, 0f, 0f }, 1500f, caps);
    Require(Near(caps[0], 500f, .01f) && Near(caps[2], 500f, .01f), "budget: equal without demand");
    GripMechanics.Share(new float[] { 3f }, 1500f, caps[..1]);
    Require(Near(caps[0], 1500f, .01f), "budget: a single grip has the whole budget");
    // A grip that needs nothing keeps a floor; two grips together never exceed the total (no 2 x budget fight).
    GripMechanics.Share(new float[] { 5000f, 0f }, 2603f, caps[..2]);
    Require(caps[1] >= GripMechanics.MinimumShareOfEqual * 2603f / 2 - .01f, "budget: floor");
    Require(caps[0] + caps[1] <= 2603.01f, "budget: never more than the total");
    // Demand: what it used, more when it hit its cap.
    Require(GripMechanics.Demand(300f, 1000f) == 300f, "demand: unsaturated");
    Require(GripMechanics.Demand(990f, 1000f) > 1000f, "demand: saturated asks for more");
    Require(GripMechanics.Demand(float.NaN, 1000f) == 0f && GripMechanics.Demand(-1f, 1000f) == 0f, "demand: invalid");
    // The follower is exact: one step of 2 dt equals two of dt, at any dt.
    foreach (var dt in new[] { 1 / 30f, 1 / 60f, 1 / 240f })
    {
        var one = GripMechanics.Follow(100f, 900f, 2 * dt);
        var two = GripMechanics.Follow(GripMechanics.Follow(100f, 900f, dt), 900f, dt);
        Require(Near(one, two, .01f), $"follow: step independent at {1 / dt:F0} Hz");
    }
    // Blending two splits that each add up to the total keeps the total.
    GripMechanics.Share(new float[] { 100f, 900f }, 2000f, caps[..2]);
    float c0 = 1000f, c1 = 1000f;
    c0 = GripMechanics.Follow(c0, caps[0], 1 / 60f);
    c1 = GripMechanics.Follow(c1, caps[1], 1 / 60f);
    Require(Near(c0 + c1, 2000f, .05f), "follow: the blend keeps the total");
}

// === Reach ==========================================================================================================
{
    var (min, max) = GripMechanics.Reach(new[] { .30f, .25f });
    Require(Near(min, .05f, 1e-5f) && Near(max, .55f, 1e-5f), "reach: two links");
    (min, max) = GripMechanics.Reach(new[] { .3f, .1f, .1f, .05f });
    Require(Near(min, .05f, 1e-5f) && Near(max, .55f, 1e-5f), "reach: a long link limits the minimum");
    (min, max) = GripMechanics.Reach(new[] { .2f, .2f, .2f });
    Require(min == 0f && Near(max, .6f, 1e-5f), "reach: balanced links can close");
    (min, max) = GripMechanics.Reach(new[] { .4f });
    Require(Near(min, .4f, 1e-6f) && Near(max, .4f, 1e-6f), "reach: one rigid link");

    // Too far: pulled back onto the maximum, symmetric about the middle, along the same line.
    var a = new Vector3(-1, 0, 0);
    var b = new Vector3(1, 0, 0);
    var moved = GripMechanics.Project(ref a, ref b, .1f, 1.2f, .5f);
    Require(Near(Vector3.Distance(a, b), 1.2f, 1e-5f) && Near(moved, .8f, 1e-5f), "project: too far");
    Require(Near((a + b).Length(), 0f, 1e-5f) && a.Y == 0 && b.Z == 0, "project: about the middle, on the line");
    // Too close: pushed out to the minimum; inside: untouched.
    a = new Vector3(0, 0, 0);
    b = new Vector3(0, .02f, 0);
    GripMechanics.Project(ref a, ref b, .05f, 1f, .5f);
    Require(Near(Vector3.Distance(a, b), .05f, 1e-5f), "project: too close");
    a = new Vector3(0, 0, 0);
    b = new Vector3(0, .5f, 0);
    Require(GripMechanics.Project(ref a, ref b, .05f, 1f, .5f) == 0f && b.Y == .5f, "project: inside is left alone");
    // All of the correction on one side.
    a = Vector3.Zero;
    b = new Vector3(2, 0, 0);
    GripMechanics.Project(ref a, ref b, 0f, 1f, 0f);
    Require(a == Vector3.Zero && Near(b.X, 1f, 1e-5f), "project: weighted");
}

// === Slip ===========================================================================================================
{
    Require(GripMechanics.Slip(0f, 1f, GripMechanics.SlipDelay * .5f, .1f, 1 / 60f) == 0f, "slip: not before the delay");
    var p = 0f;
    for (var i = 0; i < 600; i++) p = GripMechanics.Slip(p, 1f, 1f, .1f, 1 / 60f);
    Require(Near(p, .1f, 1e-6f), "slip: stops at the end of the bone");
    Require(Near(GripMechanics.Slip(0f, -.5f, 1f, .1f, .1f), -.5f * GripMechanics.SlipSpeed * .1f, 1e-6f), "slip: towards the pull");
    Require(GripMechanics.Slip(0f, 1f, 1f, 0f, 1 / 60f) == 0f, "slip: not on a bone without length");
}

// === Coupling (arithmetic) ==========================================================================================
{
    var (f, z) = GripMechanics.Coupling(76f, 3.5f);
    var w = 2 * MathF.PI * f;
    var wc = 2 * MathF.PI * GripMechanics.CouplingFrequency;
    Require(Near(3.5f * w * w, 76f * wc * wc, 76f * wc * wc * 1e-4f), "coupling: stiffness on the driven mass");
    Require(Near(2 * z * 3.5f * w, 2 * GripMechanics.CouplingDamping * 76f * wc, 2 * 76f * wc * 1e-4f), "coupling: damping on the driven mass");
    // The effective mass of the centre is the mass; an offset across the direction lightens it.
    Func<Vector3, float> sphere = _ => 1f / .05f;
    Require(Near(GripMechanics.EffectiveMass(1f / 4f, Vector3.Zero, Vector3.UnitX, sphere), 4f, 1e-5f), "effective mass: centre");
    Require(GripMechanics.EffectiveMass(1f / 4f, new Vector3(0, .1f, 0), Vector3.UnitX, sphere) < 4f, "effective mass: lever arm");
    Require(Near(GripMechanics.EffectiveMass(1f / 4f, new Vector3(.1f, 0, 0), Vector3.UnitX, sphere), 4f, 1e-5f), "effective mass: along the arm");
}

// === Coupling on BEPU ===============================================================================================
// A 3.5 kg held body (a head) joined by a ball joint to the 72.5 kg rest of a 76 kg body behind it, no gravity. The target jumps
// 0.1 m along the line of the two. The coupling sized on the whole body must move the whole body like a critically damped 4 Hz oscillator: no
// overshoot, the analytical rise time, the same path at any step and substep count, and never more force than its cap.
{
    const float Driven = 76f, Held = 3.5f, Step = .1f;
    var wc = 2 * MathF.PI * GripMechanics.CouplingFrequency;
    // Critically damped: x(t) = 1 - (1 + w t) exp(-w t); 90 % at w t = 3.89.
    var rise90 = 3.89f / wc;

    var reference = Run(60, 16, scaled: true, maxForce: 1e7f);
    var overshoot = 0f;
    var t90 = -1f;
    foreach (var (t, x, _) in reference)
    {
        overshoot = MathF.Max(overshoot, x / Step - 1f);
        if (t90 < 0 && x >= .9f * Step) t90 = t;
    }
    Console.WriteLine($"coupling on BEPU: centre of mass overshoot {overshoot * 100:F2} %, 90 % after {t90 * 1000:F0} ms (analytical {rise90 * 1000:F0} ms)");
    Require(overshoot < .03f, "bepu coupling: no overshoot of the whole body");
    Require(t90 > 0 && MathF.Abs(t90 - rise90) < .25f * rise90, "bepu coupling: the whole body rises like the coupling on its mass");

    // Unscaled (the coupling frequency on the light body alone): far too soft for the body behind it.
    var unscaled = Run(60, 16, scaled: false, maxForce: 1e7f);
    var x150 = Sample(unscaled, .15f);
    Console.WriteLine($"  unscaled: {x150 / Step * 100:F0} % of the step after 150 ms, scaled {Sample(reference, .15f) / Step * 100:F0} %");
    Require(x150 < .5f * Sample(reference, .15f), "bepu coupling: scaling matters");
    // Scaling the frequency but not the damping: the whole body overshoots.
    var undamped = Run(60, 16, scaled: true, maxForce: 1e7f, dampingOverride: GripMechanics.CouplingDamping);
    var over = 0f;
    foreach (var s in undamped) over = MathF.Max(over, s.X / Step - 1f);
    Console.WriteLine($"  frequency scaled, damping not: overshoot {over * 100:F0} %");
    Require(over > .1f, "bepu coupling: the damping must scale with the frequency");

    // Step independence: 60 Hz x 16, 60 Hz x 4, 120 Hz x 8, 30 Hz x 16.
    foreach (var (rate, substeps) in new[] { (60, 4), (120, 8), (30, 16) })
    {
        var other = Run(rate, substeps, scaled: true, maxForce: 1e7f);
        var worst = 0f;
        foreach (var t in new[] { 2 / 30f, 4 / 30f, 6 / 30f, 12 / 30f }) // on both step grids
            worst = MathF.Max(worst, MathF.Abs(Sample(other, t) - Sample(reference, t)));
        Console.WriteLine($"  {rate} Hz x {substeps}: largest difference to 60 Hz x 16 {worst * 1000:F2} mm");
        Require(worst < .003f, $"bepu coupling: step independent at {rate} Hz x {substeps}");
    }

    // Bounded: with a cap of F the whole body never accelerates faster than F / M (5 % for the discrete steps).
    const float Cap = 400f;
    var capped = Run(60, 16, scaled: true, maxForce: Cap, step: 1f);
    var peak = 0f;
    for (var i = 2; i < capped.Count; i++)
    {
        var dt = capped[i].T - capped[i - 1].T;
        peak = MathF.Max(peak, MathF.Abs(capped[i].V - capped[i - 1].V) / dt);
    }
    Console.WriteLine($"  capped at {Cap} N: peak acceleration of the centre of mass {peak:F2} m/s^2 (cap / mass {Cap / Driven:F2})");
    Require(peak <= Cap / Driven * 1.05f, "bepu coupling: force bounded by its cap");

    float Sample(List<(float T, float X, float V)> run, float t)
    {
        foreach (var s in run) if (s.T >= t - 1e-5f) return s.X;
        return run[^1].X;
    }

    List<(float T, float X, float V)> Run(int rate, int substeps, bool scaled, float maxForce, float step = Step, float dampingOverride = -1f)
    {
        using var pool = new BufferPool();
        var sim = Simulation.Create(pool, new NoContacts(), new PlainIntegrator(), new SolveDescription(4, substeps));
        try
        {
            BodyInertia Ball(float mass) => new() { InverseMass = 1 / mass, InverseInertiaTensor = new Symmetric3x3 { XX = 10 / mass, YY = 10 / mass, ZZ = 10 / mass } };
            var held = sim.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(Vector3.Zero), Ball(Held), new CollidableDescription(), new BodyActivityDescription(-1f)));
            var rest = sim.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(new Vector3(-.3f, 0, 0)), Ball(Driven - Held), new CollidableDescription(), new BodyActivityDescription(-1f)));
            sim.Solver.Add(held, rest, new BallSocket { LocalOffsetA = new Vector3(-.15f, 0, 0), LocalOffsetB = new Vector3(.15f, 0, 0), SpringSettings = new SpringSettings(30, 1) });
            var (f, z) = scaled ? GripMechanics.Coupling(Driven, Held) : (GripMechanics.CouplingFrequency, GripMechanics.CouplingDamping);
            if (dampingOverride >= 0) z = dampingOverride;
            sim.Solver.Add(held, new OneBodyLinearServo
            {
                LocalOffset = Vector3.Zero,
                Target = new Vector3(step, 0, 0),
                ServoSettings = new ServoSettings(1000f, 0f, maxForce),
                SpringSettings = new SpringSettings(f, z),
            });
            var dt = 1f / rate;
            var result = new List<(float, float, float)>();
            for (var i = 1; i <= rate; i++)
            {
                sim.Timestep(dt);
                var a = sim.Bodies.GetBodyReference(held);
                var b = sim.Bodies.GetBodyReference(rest);
                var x = (a.Pose.Position.X * Held + (b.Pose.Position.X + .3f) * (Driven - Held)) / Driven;
                var v = (a.Velocity.Linear.X * Held + b.Velocity.Linear.X * (Driven - Held)) / Driven;
                result.Add((i * dt, x, v));
            }
            return result;
        }
        finally
        {
            sim.Dispose();
        }
    }
}

Console.WriteLine(failures == 0 ? "BioGrip: all checks passed" : $"BioGrip: {failures} check(s) failed");
return failures == 0 ? 0 : 1;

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

/// <summary>No gravity, no damping.</summary>
internal struct PlainIntegrator : IPoseIntegratorCallbacks
{
    public readonly AngularIntegrationMode AngularIntegrationMode => AngularIntegrationMode.Nonconserving;
    public readonly bool AllowSubstepsForUnconstrainedBodies => false;
    public readonly bool IntegrateVelocityForKinematics => false;
    public void Initialize(Simulation simulation) { }
    public void PrepareForIntegration(float dt) { }
    public void IntegrateVelocity(System.Numerics.Vector<int> bodyIndices, Vector3Wide position, QuaternionWide orientation,
        BodyInertiaWide localInertia, System.Numerics.Vector<int> integrationMask, int workerIndex,
        System.Numerics.Vector<float> dt, ref BodyVelocityWide velocity) { }
}
