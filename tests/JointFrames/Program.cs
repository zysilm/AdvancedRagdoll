// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The twist the rig build measures at the hand-off against the twist BEPU's TwistLimit acts on.
//   1. A range of +-0.01 rad around the measured twist leaves a resting pair of bodies at rest.
//   2. A range that starts 0.3 rad above the measured twist turns the child until the measured twist is inside it.
// A wrong sign or a wrong body order fails both. Run: dotnet run -c Release
using System;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuUtilities.Memory;

var measure = typeof(Ragdoll).GetNestedType("JointModel", BindingFlags.NonPublic)!
    .GetMethod("MeasureTwist", BindingFlags.Static | BindingFlags.NonPublic)!;
float Measure(Quaternion a, Quaternion b) => (float)measure.Invoke(null, new object[] { a, b })!;

var random = new Random(12345);
Quaternion RandomRotation(float maxAngle)
{
    var axis = Vector3.Normalize(new Vector3((float)random.NextDouble() - 0.5f, (float)random.NextDouble() - 0.5f, (float)random.NextDouble() - 0.5f));
    return Quaternion.CreateFromAxisAngle(axis, (float)random.NextDouble() * maxAngle);
}

var failures = 0;
var cases = 0;
var worstRestSpeed = 0f;
var worstRangeMiss = 0f;
for (var i = 0; i < 200; i++)
{
    var parentOrientation = RandomRotation(MathF.PI);
    var childOrientation = RandomRotation(MathF.PI);
    var basisA = RandomRotation(MathF.PI);                                        // world, rides the child
    var basisB = Quaternion.Normalize(RandomRotation(1.2f) * basisA);             // world, rides the parent
    var start = Measure(basisA, basisB);
    if (MathF.Abs(start) > 2.2f)
        continue; // too near the +-180 degree wrap for a range above it
    cases++;

    var atRest = Run(start - 0.01f, start + 0.01f, 1, out var restSpeed);
    worstRestSpeed = MathF.Max(worstRestSpeed, restSpeed);
    if (restSpeed > 0.05f || MathF.Abs(atRest - start) > 0.02f)
    {
        failures++;
        Console.WriteLine($"FAIL rest  case {i}: measured {start:F3}, a +-0.01 range around it moved the child at {restSpeed:F3} rad/s");
    }

    var pushed = Run(start + 0.3f, start + 0.5f, 240, out _);
    var miss = MathF.Max(0f, MathF.Max(start + 0.3f - pushed, pushed - (start + 0.5f)));
    worstRangeMiss = MathF.Max(worstRangeMiss, miss);
    if (miss > 0.05f)
    {
        failures++;
        Console.WriteLine($"FAIL range case {i}: measured {start:F3}, range [{start + 0.3f:F3}, {start + 0.5f:F3}], ended at {pushed:F3}");
    }

    float Run(float min, float max, int steps, out float speed)
    {
        using var pool = new BufferPool();
        using var sim = Simulation.Create(pool, new NoContacts(),
            new RagdollPoseIntegratorCallbacks(Vector3.Zero, 0f), new SolveDescription(8, 4));
        var parent = sim.Bodies.Add(BodyDescription.CreateKinematic(new RigidPose(Vector3.Zero, parentOrientation),
            new CollidableDescription(), new BodyActivityDescription(-1f)));
        var sphere = new Sphere(0.1f);
        var child = sim.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(Vector3.Zero, childOrientation), sphere.ComputeInertia(1f),
            new CollidableDescription(sim.Shapes.Add(sphere)), new BodyActivityDescription(-1f)));
        var localA = Quaternion.Normalize(Quaternion.Inverse(childOrientation) * basisA);
        var localB = Quaternion.Normalize(Quaternion.Inverse(parentOrientation) * basisB);
        sim.Solver.Add(child, parent, new BallSocket { LocalOffsetA = Vector3.Zero, LocalOffsetB = Vector3.Zero, SpringSettings = new SpringSettings(30f, 1f) });
        sim.Solver.Add(child, parent, new TwistLimit
        {
            LocalBasisA = localA,
            LocalBasisB = localB,
            MinimumAngle = min,
            MaximumAngle = max,
            SpringSettings = new SpringSettings(30f, 1f),
        });
        speed = 0f;
        for (var s = 0; s < steps; s++)
        {
            sim.Timestep(1f / 60f);
            speed = MathF.Max(speed, sim.Bodies.GetBodyReference(child).Velocity.Angular.Length());
        }
        var now = sim.Bodies.GetBodyReference(child).Pose.Orientation;
        return Measure(Quaternion.Normalize(now * localA), basisB);
    }
}

Console.WriteLine($"{cases} cases; worst speed inside a +-0.01 range: {worstRestSpeed:F4} rad/s; worst miss of a shifted range: {worstRangeMiss:F4} rad");
Console.WriteLine(failures == 0 ? "PASS" : $"FAILED ({failures})");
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
