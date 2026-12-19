// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// PROTOTYPE (death guidance P0): numbers on "joint tension as friction". See README.md.
//
//   dotnet run -c Release              everything
//   dotnet run -c Release -- micro     one limb on a joint (Micro.cs)
//   dotnet run -c Release -- rig       the synthetic humanoid with the tension profiles (below)
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Tests;
using BepuPhysics;
using BepuPhysics.Constraints;

var what = args.Length > 0 ? args[0] : "all";
Console.WriteLine($"Vector<float>.Count={Vector<float>.Count}, runtime {Environment.Version}, {System.Runtime.InteropServices.RuntimeInformation.OSDescription}");
if (what is "all" or "micro") Micro.Run();
if (what is "all" or "rig") RigRuns.Run();
return 0;

/// <summary>The host files of the collapse golden test write into this; here the lines are dropped.</summary>
internal sealed class Output
{
    public readonly List<string> Log = new();
    public void Line(string line)
    {
        if (line.StartsWith("RI Ragdoll: guidance", StringComparison.Ordinal) || line.StartsWith("RW", StringComparison.Ordinal) ||
            line.StartsWith("RE", StringComparison.Ordinal)) Log.Add(line);
    }
}

internal sealed class TensionSettings : IHostSettingsSource
{
    public RagdollTensionProfile Profile;
    public bool Refresh(HostSettings settings)
    {
        settings.GuidedCollapse.Enabled = false;
        settings.GuidedCollapse.TensionProfile = Profile;
        return false;
    }
}

internal enum StartPose { SideLying, Kneeling, SupineLegUp, SupineKneesUp }

/// <summary>The synthetic humanoid of the collapse golden test on flat ground, started in a pose, with a tension profile.</summary>
internal sealed class TensionRig : IDisposable
{
    public const nint Actor = 0x1001;
    public readonly Output Output = new();
    public readonly ManualClock Clock = new();
    public readonly Ragdoll Ragdoll;
    public readonly TensionSettings Settings = new();
    public int Frame;

    private static readonly PropertyInfo SimulationProperty = typeof(Ragdoll).GetProperty("simulation", BindingFlags.Instance | BindingFlags.NonPublic)!;
    private static readonly MethodInfo FindBody = typeof(Ragdoll).GetMethod("FindBodyHandle", BindingFlags.Instance | BindingFlags.NonPublic)!;

    public static readonly string[] Legs = { "leg_a_l", "leg_b_l", "leg_c_l", "leg_d_l", "leg_a_r", "leg_b_r", "leg_c_r", "leg_d_r" };
    public static readonly string[] Torso = { "spine_a", "spine_b", "spine_c" };
    public static readonly string[] Arms = { "clavicle_l", "arm_a_l", "leg_c_l", "hand_l", "clavicle_r", "arm_a_r", "arm_b_r", "hand_r" };
    public static readonly string[] HeadNeck = { "neck", "head" };
    public static readonly string[] Light = { "neck", "head", "hand_l", "hand_r", "leg_d_l", "leg_d_r" };
    private static readonly Dictionary<string, string> ParentOf = new()
    {
        ["spine_a"] = "pelvis", ["spine_b"] = "spine_a", ["spine_c"] = "spine_b", ["neck"] = "spine_c", ["head"] = "neck",
        ["clavicle_l"] = "spine_c", ["arm_a_l"] = "clavicle_l", ["leg_c_l"] = "arm_a_l", ["hand_l"] = "leg_c_l",
        ["clavicle_r"] = "spine_c", ["arm_a_r"] = "clavicle_r", ["arm_b_r"] = "arm_a_r", ["hand_r"] = "arm_b_r",
        ["leg_a_l"] = "pelvis", ["leg_b_l"] = "leg_a_l", ["leg_c_l"] = "leg_b_l", ["leg_d_l"] = "leg_c_l",
        ["leg_a_r"] = "pelvis", ["leg_b_r"] = "leg_a_r", ["leg_c_r"] = "leg_b_r", ["leg_d_r"] = "leg_c_r",
    };

    private readonly Dictionary<string, Quaternion> startRelative = new();

    public TensionRig(StartPose pose, RagdollTensionProfile profile)
    {
        Settings.Profile = profile;
        var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.WideBent);
        if (pose == StartPose.SideLying)
        {
            // Lying on its left side, a few centimetres above the ground, knees bent as in the stance.
            skeleton.RootTransform = new RootTransform(new Vector3(0f, 0.27f, 0f),
                Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 2f), Vector3.One);
        }
        else if (pose is StartPose.SupineLegUp or StartPose.SupineKneesUp)
        {
            // On its back. Leg up: the left leg flat, the right one stretched 50 degrees up. Knees up: both feet planted.
            for (var side = 0; side < 2; side++)
            {
                var sx = side == 0 ? 1f : -1f;
                var b = side == 0 ? 18 : 23;
                var hip = new Vector3(0.10f * sx, 0.91f, 0f);
                var up = pose == StartPose.SupineKneesUp ? 55f : side == 1 ? 50f : 0f;
                var down = pose == StartPose.SupineKneesUp ? -60f : up;
                Vector3 Dir(float deg) => new(0f, -MathF.Cos(deg * MathF.PI / 180f), MathF.Sin(deg * MathF.PI / 180f));
                var knee = hip + Dir(up) * 0.42f;
                var ankle = knee + Dir(down) * 0.40f;
                skeleton.SetBone(b, hip);
                skeleton.SetBone(b + 1, knee);
                skeleton.SetBone(b + 2, knee + Dir(down) * 0.05f);
                skeleton.SetBone(b + 3, ankle);
                skeleton.SetBone(b + 4, ankle + Dir(pose == StartPose.SupineKneesUp ? 0f : up + 60f) * 0.12f);
            }
            skeleton.RootTransform = new RootTransform(new Vector3(0f, 0.13f, 0f),
                Quaternion.CreateFromAxisAngle(Vector3.UnitX, -MathF.PI / 2f), Vector3.One);
        }
        else
        {
            // Kneeling, sitting back on the heels, torso upright: hips low, thighs forward, shins flat on the ground.
            for (var i = 1; i < 18; i++) skeleton.SetBone(i, P(skeleton, i) - new Vector3(0f, 0.60f, 0f));
            for (var side = 0; side < 2; side++)
            {
                var sx = side == 0 ? 1f : -1f;
                var b = side == 0 ? 18 : 23;
                skeleton.SetBone(b, new Vector3(0.10f * sx, 0.31f, 0f));
                skeleton.SetBone(b + 1, new Vector3(0.12f * sx, 0.07f, 0.33f));
                skeleton.SetBone(b + 2, new Vector3(0.12f * sx, 0.06f, 0.28f));
                skeleton.SetBone(b + 3, new Vector3(0.12f * sx, 0.06f, -0.12f));
                skeleton.SetBone(b + 4, new Vector3(0.12f * sx, 0.03f, -0.24f));
            }
            skeleton.RootTransform = new RootTransform(new Vector3(0f, 0.02f, 0f), Quaternion.Identity, Vector3.One);
        }
        var skeletons = new SyntheticSkeletons();
        skeletons.ByActor[Actor] = skeleton;
        Ragdoll = new Ragdoll(new RagdollHostServices
        {
            Skeletons = skeletons,
            World = new SyntheticWorld((_, _) => 0f),
            Actors = new SyntheticActors(),
            Colliders = new NoColliders(),
            Settings = Settings,
            Log = new OutputLog(Output),
            Clock = Clock,
            Random = new SeededRandom(Output, 1),
            Scheduler = new InlineScheduler(),
            Build = new RagdollBuildInfo(false, true, "joint-tension"),
        }, new ProfileBook(), GoldenHumanoid.Profile);
        Ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);
    }

    private static Vector3 P(SyntheticSkeleton s, int i) => new(s.Pose[i].Translation.X, s.Pose[i].Translation.Y, s.Pose[i].Translation.Z);

    public Simulation? Simulation => SimulationProperty.GetValue(Ragdoll) as Simulation;

    public BodyHandle? Handle(string bone) => (BodyHandle?)FindBody.Invoke(Ragdoll, new object[] { bone });

    public void RenderFrame()
    {
        Clock.Now += (long)MathF.Round(Clock.Frequency / 60f);
        Ragdoll.OnRenderFrame();
        Frame++;
        if (startRelative.Count == 0 && Simulation != null)
            foreach (var bone in ParentOf.Keys)
                if (Relative(bone) is { } q) startRelative[bone] = q;
    }

    private Quaternion? Relative(string bone)
    {
        if (Simulation is not { } sim || Handle(bone) is not { } child || Handle(ParentOf[bone]) is not { } parent) return null;
        var c = sim.Bodies.GetBodyReference(child).Pose.Orientation;
        var p = sim.Bodies.GetBodyReference(parent).Pose.Orientation;
        return Quaternion.Normalize(Quaternion.Conjugate(p) * c);
    }

    /// <summary>How far a joint has turned from where physics started, degrees.</summary>
    public float Deviation(string bone)
    {
        if (!startRelative.TryGetValue(bone, out var start) || Relative(bone) is not { } now) return float.NaN;
        var d = Quaternion.Normalize(Quaternion.Conjugate(start) * now);
        return 2f * MathF.Acos(Math.Clamp(MathF.Abs(d.W), 0f, 1f)) * 180f / MathF.PI;
    }

    public float MaxDeviation(string[] bones) => bones.Select(Deviation).Where(v => !float.IsNaN(v)).DefaultIfEmpty(0f).Max();
    public float MeanDeviation(string[] bones) => bones.Select(Deviation).Where(v => !float.IsNaN(v)).DefaultIfEmpty(0f).Average();

    public float AngularSpeed(string bone)
        => Simulation is { } sim && Handle(bone) is { } h ? sim.Bodies.GetBodyReference(h).Velocity.Angular.Length() : 0f;

    public float Height(string bone) => Ragdoll.GetBodyWorldPosition(bone)?.Y ?? float.NaN;

    /// <summary>Kinetic energy of the rig's bodies (rotation with the mean principal inertia), and how many are awake.</summary>
    public (float Energy, int Awake) Energy()
    {
        if (Simulation is not { } sim) return (0f, 0);
        var energy = 0f;
        var awake = 0;
        foreach (var bone in ParentOf.Keys.Append("pelvis"))
        {
            if (Handle(bone) is not { } h) continue;
            var body = sim.Bodies.GetBodyReference(h);
            if (body.Awake) awake++;
            var inertia = body.LocalInertia;
            if (inertia.InverseMass <= 0f) continue;
            var meanInverse = (inertia.InverseInertiaTensor.XX + inertia.InverseInertiaTensor.YY + inertia.InverseInertiaTensor.ZZ) / 3f;
            energy += 0.5f * body.Velocity.Linear.LengthSquared() / inertia.InverseMass;
            if (meanInverse > 0f) energy += 0.5f * body.Velocity.Angular.LengthSquared() / meanInverse;
        }
        return (energy, awake);
    }

    /// <summary>The torque budget of a bone's joint motor right now, read back from the solver; NaN when none.</summary>
    public float MotorBudget(string bone)
    {
        if (Simulation is not { } sim || Handle(bone) is not { } h) return float.NaN;
        var body = sim.Bodies.GetBodyReference(h);
        foreach (var c in body.Constraints)
        {
            if (c.BodyIndexInConstraint != 0) continue; // the motor is added (child, parent)
            if (sim.Solver.HandleToConstraint[c.ConnectingConstraintHandle.Value].TypeId != AngularMotorTypeProcessor.BatchTypeId) continue;
            sim.Solver.GetDescription(c.ConnectingConstraintHandle, out AngularMotor motor);
            return motor.Settings.MaximumForce;
        }
        return float.NaN;
    }

    public float MotorSoftness(string bone)
    {
        if (Simulation is not { } sim || Handle(bone) is not { } h) return float.NaN;
        foreach (var c in sim.Bodies.GetBodyReference(h).Constraints)
        {
            if (c.BodyIndexInConstraint != 0) continue;
            if (sim.Solver.HandleToConstraint[c.ConnectingConstraintHandle.Value].TypeId != AngularMotorTypeProcessor.BatchTypeId) continue;
            sim.Solver.GetDescription(c.ConnectingConstraintHandle, out AngularMotor motor);
            return motor.Settings.Softness;
        }
        return float.NaN;
    }

    public void Dispose() => Ragdoll.Dispose();
}

internal static class RigRuns
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static string F(float v, string format = "F1") => float.IsNaN(v) ? "-" : v.ToString(format, Inv);

    public static void Run()
    {
        Console.WriteLine();
        Console.WriteLine("== E. The synthetic humanoid (22 bodies, flat ground, self-collision on, 12 s): how far the joints turn from the pose physics started in ==");
        Console.WriteLine("pose | profile | softness | legs max dev deg 0.5 s / 1 s / 2 s / 4 s / end | all joints mean dev 0.5 / 1 / 2 / 4 / end | pelvis height start / 1 s / 2 s / 4 s / end | asleep at s | energy rises after 1 s | max speed deg/s of light bodies 1..4 s / 4 s..end | max energy J 4 s..end");
        var all = TensionRig.Legs.Concat(TensionRig.Torso).Concat(TensionRig.Arms).Concat(TensionRig.HeadNeck).ToArray();
        foreach (var pose in new[] { StartPose.SideLying, StartPose.Kneeling })
        foreach (var (profile, softness) in new[]
                 {
                     (RagdollTensionProfile.None, 0f),
                     (RagdollTensionProfile.HoldLegs, 0.01f), (RagdollTensionProfile.HoldLegs, 0f),
                     (RagdollTensionProfile.HoldPose, 0.01f), (RagdollTensionProfile.HoldPose, 0f),
                     (RagdollTensionProfile.SlowSlump, 0f),
                 })
        {
            PoseHoldTuning.Softness = softness;
            using var rig = new TensionRig(pose, profile);
            var legs = new List<float>();
            var mean = new List<float>();
            var heights = new List<float>();
            var asleepAt = -1f;
            var rises = 0;
            float lastEnergy = 0f, lightEarly = 0f, lightLate = 0f, lateEnergy = 0f;
            var physicsFrame = -1;
            for (var i = 0; i < 12 * 60 + 6; i++)
            {
                rig.RenderFrame();
                if (rig.Simulation == null) continue;
                physicsFrame++;
                if (physicsFrame == 0) heights.Add(rig.Height("pelvis"));
                var (energy, awake) = rig.Energy();
                var t = physicsFrame / 60f;
                if (asleepAt < 0f && awake == 0) asleepAt = t;
                if (awake > 0) asleepAt = -1f;
                if (t > 1f && energy - lastEnergy > MathF.Max(0.01f, 0.2f * lastEnergy)) rises++;
                lastEnergy = energy;
                var light = TensionRig.Light.Max(rig.AngularSpeed) * 180f / MathF.PI;
                if (t is > 1f and <= 4f) lightEarly = MathF.Max(lightEarly, light);
                if (t > 4f) { lightLate = MathF.Max(lightLate, light); lateEnergy = MathF.Max(lateEnergy, energy); }
                if (physicsFrame is 30 or 60 or 120 or 240 or 720)
                {
                    legs.Add(rig.MaxDeviation(TensionRig.Legs));
                    mean.Add(rig.MeanDeviation(all));
                    if (physicsFrame != 30) heights.Add(rig.Height("pelvis"));
                }
            }
            Console.WriteLine($"{pose} | {profile} | {(profile == RagdollTensionProfile.None ? "-" : softness.ToString("0.###", Inv))} | " +
                              $"{string.Join(" / ", legs.Select(v => F(v)))} | {string.Join(" / ", mean.Select(v => F(v)))} | " +
                              $"{string.Join(" / ", heights.Select(v => F(v, "F2")))} | {(asleepAt < 0 ? "never" : F(asleepAt, "F2"))} | {rises} | " +
                              $"{F(lightEarly)} / {F(lightLate)} | {lateEnergy.ToString("E1", Inv)}");
            foreach (var line in rig.Output.Log.Where(l => !l.Contains("guidance", StringComparison.Ordinal)).Take(2)) Console.WriteLine("    " + line);
        }
        PoseHoldTuning.Softness = 0f;

        Console.WriteLine();
        Console.WriteLine("== G. Lying with a leg in the air: it comes down; feet that are planted stay (heights in m: right foot, right knee) ==");
        foreach (var pose in new[] { StartPose.SupineLegUp, StartPose.SupineKneesUp })
        foreach (var letDown in new[] { false, true })
        {
            PoseHoldTuning.LetDownRaisedLegs = letDown;
            using var rig = new TensionRig(pose, RagdollTensionProfile.Auto);
            while (rig.Simulation == null) rig.RenderFrame();
            string At() => $"{F(rig.Height("leg_d_r"), "F2")}/{F(rig.Height("leg_b_r"), "F2")}";
            var line = At();
            for (var i = 1; i <= 600; i++) { rig.RenderFrame(); if (i is 15 or 30 or 60 or 120 or 600) line += $"  {i / 60f:0.##}s {At()}"; }
            Console.WriteLine($"{pose}, let down {(letDown ? "on " : "off")}: start {line} | {rig.Output.Log.First(l => l.Contains("guidance", StringComparison.Ordinal))}");
            if (letDown && pose == StartPose.SupineLegUp && rig.Height("leg_d_r") > 0.15f) { Console.WriteLine("FAIL: the raised leg stays up"); Environment.ExitCode = 1; }
        }
        PoseHoldTuning.LetDownRaisedLegs = true;

        Console.WriteLine();
        Console.WriteLine("== F. A released joint comes back to its tension (budget of the left calf's motor, N m, read from the solver) ==");
        foreach (var profile in new[] { RagdollTensionProfile.None, RagdollTensionProfile.HoldPose })
        {
            using var rig = new TensionRig(StartPose.SideLying, profile);
            while (rig.Simulation == null) rig.RenderFrame();
            for (var i = 0; i < 20; i++) rig.RenderFrame();
            var before = rig.MotorBudget("leg_c_l");
            var softnessBefore = rig.MotorSoftness("leg_c_l");
            // What a landing does to the follow-through joints: the joint is released for 0.45 s.
            typeof(Ragdoll).GetMethod("ReleaseJointForFollowThrough", BindingFlags.Instance | BindingFlags.NonPublic)!.Invoke(rig.Ragdoll, new object[] { "leg_c_l", 0.45f });
            rig.RenderFrame();
            var during = rig.MotorBudget("leg_c_l");
            for (var i = 0; i < 35; i++) rig.RenderFrame();
            var after = rig.MotorBudget("leg_c_l");
            var softnessAfter = rig.MotorSoftness("leg_c_l");
            // The grab takes the body over: every tension goes at once.
            var slot = rig.Ragdoll.CreateGrabConstraint("spine_c", rig.Ragdoll.GetBodyWorldPosition("spine_c") ?? Vector3.Zero);
            var grabbed = rig.MotorBudget("leg_c_l");
            var grabbedLeg = rig.MotorBudget("leg_c_r");
            Console.WriteLine($"{profile}: before the release {F(before, "F4")} (softness {F(softnessBefore, "0.###")}), released {F(during, "F4")}, " +
                              $"0.6 s later {F(after, "F4")} (softness {F(softnessAfter, "0.###")}), after a grab {F(grabbed, "F4")} (right calf {F(grabbedLeg, "F4")}); " +
                              $"{string.Join("; ", rig.Output.Log)}");
        }
    }
}
