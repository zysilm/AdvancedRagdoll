// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// PROTOTYPE (death guidance P0). One limb on a ball joint with the joint motor the rig uses (AngularMotor, target
// velocity 0, a torque budget, a softness), in a bare BEPU simulation with the ragdoll's own integrator callbacks,
// fixed step and solver settings. The limb starts horizontal, so gravity's torque about the joint is m g h: the
// unit the rig sizes its motors in ("tension").
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using AdvancedRagdoll;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.CollisionDetection;
using BepuPhysics.Constraints;
using BepuUtilities.Memory;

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

/// <summary>A limb: mass, distance of its centre from the joint (the rig's "lever"), radius.</summary>
internal readonly record struct Limb(string Name, float Mass, float Lever, float Radius);

internal sealed class Pendulum : IDisposable
{
    public const float Dt = 1f / 60f;
    private readonly BufferPool pool = new();
    public readonly Simulation Sim;
    public readonly BodyHandle Child;
    private readonly ConstraintHandle motor;
    public readonly float GravityTorque;
    public readonly float JointInertia;
    public readonly Limb Limb;

    public Pendulum(Limb limb, float tension, float softness, int iterations, int substeps, float startAngularSpeed = 0f)
    {
        Limb = limb;
        Sim = Simulation.Create(pool, new NoContacts(),
            new RagdollPoseIntegratorCallbacks(new Vector3(0, -RagdollTuning.Gravity, 0), RagdollTuning.Damping),
            new SolveDescription(iterations, substeps));
        var parent = Sim.Bodies.Add(BodyDescription.CreateKinematic(new RigidPose(Vector3.Zero), new CollidableDescription(), new BodyActivityDescription(-1f)));
        var capsule = new Capsule(limb.Radius, limb.Lever * 2f);
        var inertia = capsule.ComputeInertia(limb.Mass);
        // The capsule's length is local Y; it lies along world X (local +Y = world +X), its centre a lever from the joint.
        var orientation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -MathF.PI / 2f);
        Child = Sim.Bodies.Add(BodyDescription.CreateDynamic(new RigidPose(new Vector3(limb.Lever, 0, 0), orientation), inertia,
            new CollidableDescription(Sim.Shapes.Add(capsule)), new BodyActivityDescription(-1f)));
        Sim.Solver.Add(Child, parent, new BallSocket
        {
            LocalOffsetA = new Vector3(0, -limb.Lever, 0),
            LocalOffsetB = Vector3.Zero,
            SpringSettings = new SpringSettings(30f, 1f),
        });
        GravityTorque = limb.Mass * RagdollTuning.Gravity * limb.Lever;
        motor = Sim.Solver.Add(Child, parent, new AngularMotor
        {
            TargetVelocityLocalA = Vector3.Zero,
            Settings = new MotorSettings(GravityTorque * tension, softness),
        });
        // Inertia about the joint, about a horizontal axis across the limb.
        var transverse = 1f / inertia.InverseInertiaTensor.XX;
        JointInertia = transverse + limb.Mass * limb.Lever * limb.Lever;
        if (startAngularSpeed != 0f)
        {
            var body = Sim.Bodies.GetBodyReference(Child);
            body.Velocity.Angular = new Vector3(0, 0, -startAngularSpeed);
            body.Velocity.Linear = Vector3.Cross(body.Velocity.Angular, body.Pose.Position);
        }
    }

    /// <summary>How far the limb has dropped below horizontal, degrees.</summary>
    public float Drop
    {
        get
        {
            var p = Sim.Bodies.GetBodyReference(Child).Pose.Position;
            return MathF.Atan2(-p.Y, p.X) * 180f / MathF.PI;
        }
    }

    public float AngularSpeed => Sim.Bodies.GetBodyReference(Child).Velocity.Angular.Length();

    /// <summary>Signed speed about the fall axis, rad/s (positive = falling).</summary>
    public float FallSpeed => -Sim.Bodies.GetBodyReference(Child).Velocity.Angular.Z;

    public float KineticEnergy
    {
        get
        {
            var w = AngularSpeed;
            return 0.5f * JointInertia * w * w;
        }
    }

    /// <summary>One fixed step; <paramref name="extraTorque"/> (N m, about the fall axis) is applied as a force at the
    /// limb's centre for this step.</summary>
    public void Step(float extraTorque = 0f)
    {
        if (extraTorque != 0f)
        {
            var body = Sim.Bodies.GetBodyReference(Child);
            var p = body.Pose.Position;
            var r = p.Length();
            // Tangential, in the direction of falling.
            var tangent = Vector3.Normalize(new Vector3(p.Y, -p.X, 0));
            body.ApplyLinearImpulse(tangent * (extraTorque / r * Dt));
        }
        Sim.Timestep(Dt);
    }

    public void Dispose()
    {
        Sim.Dispose();
        pool.Clear();
    }
}

internal static class Micro
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private static readonly Limb[] Limbs =
    {
        new("thigh", 10f, 0.12f, 0.045f),
        new("calf", 3f, 0.19f, 0.035f),
        new("forearm", 1.2f, 0.07f, 0.025f),
        new("hand", 0.5f, 0.03f, 0.02f),
        new("head", 3.5f, 0.04f, 0.08f),
    };

    private static readonly (string Name, int Iterations, int Substeps)[] Solvers =
    {
        ("player 4x16", RagdollTuning.SolverIterations, RagdollTuning.SolverSubsteps),
        ("npc light 2x4", RagdollTuning.NpcSolverIterations, RagdollTuning.NpcLightSolverSubsteps),
    };

    private static string F(float v, string format = "F2") => v.ToString(format, Inv);

    public static void Run()
    {
        Console.WriteLine("== A. One limb held horizontal against gravity (drop below horizontal in degrees; 90 = hanging) ==");
        Console.WriteLine("limb | solver | softness | tension | drop 0.5 s | 1 s | 2 s | 3 s | speed at 3 s deg/s | verdict");
        foreach (var limb in new[] { Limbs[0], Limbs[3] })
        foreach (var solver in Solvers)
        foreach (var softness in new[] { 0.01f, 0.001f, 0.0001f, 0f })
        foreach (var tension in new[] { 0.35f, 1f, 3f, 6f })
        {
            using var p = new Pendulum(limb, tension, softness, solver.Iterations, solver.Substeps);
            var drops = new List<float>();
            for (var i = 1; i <= 180; i++)
            {
                p.Step();
                if (i is 30 or 60 or 120 or 180) drops.Add(p.Drop);
            }
            var speed = p.FallSpeed * 180f / MathF.PI;
            var verdict = drops[3] > 80f ? "falls" : drops[3] < 0.5f ? "holds" : drops[3] < 5f ? "holds, creeps" : "sags";
            Console.WriteLine($"{limb.Name} | {solver.Name} | {F(softness, "0.####")} | x{F(tension)} | {F(drops[0])} | {F(drops[1])} | {F(drops[2])} | {F(drops[3])} | {F(speed)} | {verdict}");
        }

        Console.WriteLine();
        Console.WriteLine("== B. Pushed beyond the budget, then let go (tension x3; push = 2.5 x gravity torque for 0.3 s: with gravity 3.5 x at the start, 0.5 x over the budget) ==");
        Console.WriteLine("limb | solver | softness | drop before | at end of push | +0.1 s | +0.5 s | +1 s | +3 s | speed at end of push rad/s | stops after s | resisting torque / budget | moved back deg");
        foreach (var limb in new[] { Limbs[0], Limbs[3] })
        foreach (var solver in Solvers)
        foreach (var softness in new[] { 0.01f, 0f })
        {
            const float tension = 3f;
            using var p = new Pendulum(limb, tension, softness, solver.Iterations, solver.Substeps);
            for (var i = 0; i < 30; i++) p.Step();
            var before = p.Drop;
            var push = 2.5f * p.GravityTorque;
            for (var i = 0; i < 18; i++) p.Step(push);
            var atEnd = p.Drop;
            var speedAtEnd = p.FallSpeed;
            // Friction: the joint resists with its whole budget while it slides. Push + gravity - resisting =
            // I * acceleration (gravity's torque at the mean angle of the push; the integrator's own damping,
            // x0.97 a frame, is not taken out, so the ratio reads a little above 1).
            var meanAngle = (before + atEnd) * 0.5f * MathF.PI / 180f;
            var resisting = push + p.GravityTorque * MathF.Cos(meanAngle) - p.JointInertia * speedAtEnd / 0.3f;
            var after = new List<float>();
            var stopAt = -1f;
            var lowest = atEnd;
            var movedBack = 0f;
            for (var i = 1; i <= 180; i++)
            {
                p.Step();
                var d = p.Drop;
                if (d > lowest) lowest = d;
                movedBack = MathF.Max(movedBack, lowest - d);
                if (stopAt < 0f && MathF.Abs(p.FallSpeed) < 0.01f) stopAt = i * Pendulum.Dt;
                if (i is 6 or 30 or 60 or 180) after.Add(d);
            }
            Console.WriteLine($"{limb.Name} | {solver.Name} | {F(softness, "0.####")} | {F(before)} | {F(atEnd)} | {F(after[0])} | {F(after[1])} | {F(after[2])} | {F(after[3])} | {F(speedAtEnd)} | {(stopAt < 0 ? "never" : F(stopAt, "F3"))} | {F(resisting / (tension * p.GravityTorque))} | {F(movedBack, "F3")}");
        }

        Console.WriteLine();
        Console.WriteLine("== C. A swinging limb coming to rest (6 rad/s downward from horizontal, tension x3): friction slows it linearly ==");
        Console.WriteLine("limb | solver | softness | speed rad/s after 0, 2, 4, 6, 8, 10 steps | the same with the whole budget resisting | stops at step | drop when stopped | drop 3 s later");
        foreach (var limb in new[] { Limbs[0], Limbs[3] })
        foreach (var solver in Solvers)
        foreach (var softness in new[] { 0.01f, 0f })
        {
            const float tension = 3f;
            using var p = new Pendulum(limb, tension, softness, solver.Iterations, solver.Substeps, 6f);
            var speeds = new List<float> { p.FallSpeed };
            var stop = -1;
            var dropAtStop = 0f;
            for (var i = 1; i <= 240; i++)
            {
                p.Step();
                if (i <= 10 && i % 2 == 0) speeds.Add(p.FallSpeed);
                if (stop < 0 && MathF.Abs(p.FallSpeed) < 0.01f) { stop = i; dropAtStop = p.Drop; }
            }
            // (budget - gravity) / I: gravity helps the fall; near horizontal its torque is the whole m g h.
            var decel = (tension - 1f) * p.GravityTorque / p.JointInertia;
            var expected = string.Join(", ", new[] { 0, 2, 4, 6, 8, 10 }.Select(f => F(MathF.Max(0f, 6f - decel * f * Pendulum.Dt))));
            Console.WriteLine($"{limb.Name} | {solver.Name} | {F(softness, "0.####")} | {string.Join(", ", speeds.Select(s => F(s)))} | {expected} | {stop} | {F(dropAtStop)} | {F(p.Drop)}");
        }

        Console.WriteLine();
        Console.WriteLine("== D. Buzz: the held limb left alone for 10 s (kinetic energy and speed should stay at zero) ==");
        Console.WriteLine("limb | solver | softness | tension | max kinetic energy J | max speed deg/s | energy rises > 1e-6 J in a step | drop after 10 s");
        foreach (var limb in Limbs)
        foreach (var solver in Solvers)
        foreach (var (softness, tension) in new[] { (0.01f, 3f), (0f, 3f), (0f, 6f), (0f, 20f) })
        {
            using var p = new Pendulum(limb, tension, softness, solver.Iterations, solver.Substeps);
            float maxKe = 0f, maxSpeed = 0f, last = 0f;
            var spikes = 0;
            for (var i = 0; i < 600; i++)
            {
                p.Step();
                var ke = p.KineticEnergy;
                if (ke - last > 1e-6f) spikes++;
                last = ke;
                maxKe = MathF.Max(maxKe, ke);
                maxSpeed = MathF.Max(maxSpeed, p.AngularSpeed * 180f / MathF.PI);
            }
            Console.WriteLine($"{limb.Name} | {solver.Name} | {F(softness, "0.####")} | x{F(tension)} | {maxKe.ToString("E2", Inv)} | {F(maxSpeed, "F3")} | {spikes} | {F(p.Drop, "F3")}");
        }
    }
}
