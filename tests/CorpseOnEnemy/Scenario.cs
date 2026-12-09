// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// One run (a corpse dropped onto an enemy, 10 s) and its measurements.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.Tests;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuPhysics.Trees;
using BepuPhysics.Constraints.Contact;
using BepuUtilities;
using CombatSimulator.Animation;

internal sealed class Metrics
{
    public string Colliders = "";
    public float Top, FirstContact = float.NaN, FallOff = float.NaN;
    public float DriftNet, DriftPath;                    // cm/s while supported (t >= 2 s), in the enemy's root frame
    public float BobPelvis = float.NaN, BobChest = float.NaN, BobContact = float.NaN, SupportAmp = float.NaN;
    public float PhaseContact = float.NaN;               // degrees the contact body lags the support point
    public float LiftOff = float.NaN;                    // fraction of supported frames with no enemy contact
    public float Jitter = float.NaN;                     // RMS frame-to-frame velocity change, cm/s per frame
    public float VelRms = float.NaN;                     // RMS body speed, cm/s
    public float PenMax, PenP95;                         // cm (solver contact depth against the enemy)
    public float LimitMax, HingeMax, StretchMax, DevMax; // degrees, degrees, cm, degrees
    public int LargeErrFrames, WedgedFrames;
    public float WedgedLongest;                          // s
    public float SupportedFrac;
    public float LoadMax;                                // cm, largest load offset the host applied
    public float DismountSpeed, DismountDv;              // after 5 s: peak body speed (m/s) and peak frame-to-frame velocity change (m/s)
    // Root lift (the host raising the enemy onto the corpse, see Scenario.Lift): peak, last frame and at the first contact
    // (cm), the share of the peak reached by the first contact, the fastest rise or fall (m/s), RMS frame-to-frame change of
    // the lift speed (mm/frame); side: share of the walker-corpse contacts facing sideways (normal under 30 deg from
    // horizontal); push: peak horizontal force the walker put on the corpse (N).
    public float LiftMax, LiftFinal, LiftAtContact = float.NaN, LiftRise = float.NaN, LiftSpeedMax, LiftJerk, SideFrac = float.NaN, PushMax;
    public float LiftStartedAt = float.NaN;           // s: first frame lifted over 1 cm

    public const string TableHeader =
        "run                                        | coll      | top  | 1st  | fall | drift net/path | bob pel/chest/cont (supp mm) lag | lift | jitter | vel  | pen max/p95 | lim/hinge deg | strch | dev | bigErr | wedged";

    public string TableRow(string label) =>
        $"{label,-42} | {Colliders,-9} | {Top,4:F2} | {S(FirstContact)} | {S(FallOff)} | {DriftNet,5:F2}/{DriftPath,5:F2}    | " +
        $"{R(BobPelvis)}/{R(BobChest)}/{R(BobContact)} ({(float.IsNaN(SupportAmp) ? "  -" : (SupportAmp * 1000).ToString("F1"))}) {(float.IsNaN(PhaseContact) ? "  -" : PhaseContact.ToString("F0")),4} | " +
        $"{(float.IsNaN(LiftOff) ? "  - " : (LiftOff * 100).ToString("F0") + "%"),4} | {Jitter,6:F2} | {VelRms,4:F1} | {PenMax,4:F1}/{PenP95,4:F1}   | {LimitMax,5:F0}/{HingeMax,4:F0}    | " +
        $"{StretchMax,5:F1} | {DevMax,3:F0} | {LargeErrFrames,6} | {WedgedFrames,4} ({WedgedLongest:F1}s)";

    private static string S(float v) => float.IsNaN(v) ? "  - " : v.ToString("F2");
    private static string R(float v) => float.IsNaN(v) ? "  - " : v.ToString("F2");

    public const string CsvHeader = "mode,run,colliders,top,firstContact,fallOff,driftNet,driftPath,bobPelvis,bobChest,bobContact,supportAmpMm,lagDeg,liftOff,jitter,velRms,penMax,penP95,limitMax,hingeMax,stretchMax,devMax,largeErrFrames,wedgedFrames,wedgedLongest,supportedFrac,loadMaxCm,dismountSpeed,dismountDv";
    public string CsvRow(string mode, string label) => string.Join(",", mode, label, Colliders, Top, FirstContact, FallOff, DriftNet, DriftPath,
        BobPelvis, BobChest, BobContact, SupportAmp * 1000, PhaseContact, LiftOff, Jitter, VelRms, PenMax, PenP95, LimitMax, HingeMax, StretchMax, DevMax,
        LargeErrFrames, WedgedFrames, WedgedLongest, SupportedFrac, LoadMax, DismountSpeed, DismountDv,
        LiftMax, LiftFinal, LiftAtContact, LiftRise, LiftSpeedMax, LiftJerk, SideFrac, PushMax, LiftStartedAt);

    // The root-lift table (--lift): the walk-over and the self-lift checks.
    public const string LiftHeader =
        "run                                        | lift   | coll      | disp cm | peak cm/s | push N | side | lift max/end cm | @contact cm (share) | from s | v max m/s | jerk mm | pen max | jitter | load cm";

    public string LiftRow(string label) =>
        $"{label,-42} | {Scenario.Lift,-6} | {Colliders,-9} | {DriftNet,7:F1} | {DriftPath,9:F0} | {PushMax,6:F0} | {(float.IsNaN(SideFrac) ? "  - " : (SideFrac * 100).ToString("F0") + "%"),4} | " +
        $"{LiftMax,6:F1}/{LiftFinal,5:F1}    | {(float.IsNaN(LiftAtContact) ? "   -" : LiftAtContact.ToString("F1")),5} ({(float.IsNaN(LiftRise) ? " - " : (LiftRise * 100).ToString("F0") + "%"),4})       | " +
        $"{(float.IsNaN(LiftStartedAt) ? "  - " : LiftStartedAt.ToString("F2")),6} | {LiftSpeedMax,9:F2} | {LiftJerk,7:F2} | {PenMax,7:F1} | {(float.IsNaN(Jitter) ? "   -" : Jitter.ToString("F2")),6} | {LoadMax,5:F1}";
}

/// <summary>How the host raises the enemy's root for a corpse (--lift): None (enemies today, bar the humanoid foot
/// solver), Probe (allies today: the walkable surface under the root, snapped to), FootIk (the humanoid foot solver's
/// pelvis share, emulated on the ankle bones), Anchor (Enemy Control's retained support query), Step (the plugin's shared
/// CorpseStep with the look-ahead).</summary>
internal enum LiftMode { None, Probe, FootIk, Anchor, Step }

/// <summary>The plugin's corpse step surface, answered by the test's one ragdoll (the plugin asks every ragdoll the same).</summary>
internal sealed class HarnessStepSurface(Ragdoll ragdoll, float maxClimb) : CombatSimulator.Combat.ICorpseStepSurface
{
    public bool TryStepHeight(nint walker, Vector3 from, Vector3 root, float terrainY, int pathSamples, out float rootY)
        => ragdoll.TryPreviewNpcTraversalRootHeight(walker, root, terrainY, maxClimb, out rootY, from, pathSamples);
}

internal static class Scenario
{
    private const nint CorpseActor = 0x1001;
    private const nint EnemyActor = 0x3003;
    private const float Seconds = 10f;
    private const float Clearance = 0.6f;

    private static readonly PropertyInfo SimulationProperty = typeof(Ragdoll).GetProperty("simulation", BindingFlags.Instance | BindingFlags.NonPublic)!;
    private static readonly MethodInfo FindBody = typeof(Ragdoll).GetMethod("FindBodyHandle", BindingFlags.Instance | BindingFlags.NonPublic)!;
    private static readonly FieldInfo CharacterCollidersField = typeof(Ragdoll).GetField("characterColliders", BindingFlags.Instance | BindingFlags.NonPublic)!;

    private struct Contact
    {
        public int Corpse, Enemy;
        public float Depth;
        public float Impulse;                            // accumulated normal impulse of the last substep (N s)
        public Vector3 NormalIntoCorpse, Point;
    }

    private struct DownHit : IRayHitHandler
    {
        public Dictionary<int, (int Bone, int Parent, bool Mesh)> Enemy;
        public float T;
        public bool AllowTest(CollidableReference c) => c.Mobility == CollidableMobility.Kinematic && Enemy.ContainsKey(c.BodyHandle.Value);
        public bool AllowTest(CollidableReference c, int childIndex) => true;
        public void OnRayHit(in RayData ray, ref float maximumT, float t, Vector3 normal, CollidableReference collidable, int childIndex)
        {
            if (t < T) T = t;
            maximumT = t;
        }
    }

    private static readonly float[] impulseBuffer = new float[16];
    private struct ImpulseList : IForEach<float>
    {
        public float[] Values; public int Count;
        public void LoopBody(float v) { if (Count < Values.Length) Values[Count] = v; Count++; }
    }

    private struct Collect : IForEach<int>
    {
        public int A, B, Count;
        public void LoopBody(int i) { if (Count == 0) A = i; else if (Count == 1) B = i; Count++; }
    }

    private static int Tid<T>() where T : unmanaged, IConstraintDescription<T> => T.ConstraintTypeId;

    private static readonly int C1 = Tid<Contact1>(), C2 = Tid<Contact2>(), C3 = Tid<Contact3>(), C4 = Tid<Contact4>();
    private static readonly int N2 = Tid<Contact2Nonconvex>(), N3 = Tid<Contact3Nonconvex>(), N4 = Tid<Contact4Nonconvex>();
    private static readonly int TBall = Tid<BallSocket>(), TSwing = Tid<SwingLimit>(), TTwist = Tid<TwistLimit>(),
        THinge = Tid<AngularHinge>(), TSwivel = Tid<AngularSwivelHinge>();

    /// <summary>Whether two-body contact normals point from B to A (BEPU's convention); checked on the first run.</summary>
    public static bool NormalFromBToA = true;
    public static bool ApplyLoad;
    public static LiftMode Lift = LiftMode.None;
    private static readonly bool LiftTrace = Environment.GetEnvironmentVariable("LIFT_TRACE") == "1";
    /// <summary>Walk-over crossing line (z, m): 0 across the torso, LegsZ across the thighs and knees.</summary>
    public static float WalkZ;
    public const float LegsZ = 0.7f;
    /// <summary>Which perturbed drop (0: the nominal one; see Corpse.Build).</summary>
    public static int Variant;
    private static readonly CharacterBoneOffset[] loadBuffer = new CharacterBoneOffset[512];
    public static bool Trace = Environment.GetEnvironmentVariable("CORPSE_TRACE") == "1";
    private static string WorstJoint = "";
    public static Dictionary<int, string> BodyNames = new();
    private static string Name(int h) => BodyNames.TryGetValue(h, out var n) ? n : h.ToString();
    private static readonly string[] CorePrefixes = { "j_kosi", "j_sebo", "j_kubi", "j_kao", "j_sako", "j_ude", "j_te", "j_asi" };
    private static bool Core(int h) => BodyNames.TryGetValue(h, out var n) && CorePrefixes.Any(p => n.StartsWith(p, StringComparison.Ordinal));

    public static Metrics Run(EnemyDef def, bool mesh, Placement placement, Motion motion, int fps, bool echo)
    {
        var output = new Output { Echo = echo };
        var skeletons = new SceneSkeletons();
        var enemy = new EnemyRig(def, EnemyActor, motion);
        enemy.WalkZ = WalkZ;
        skeletons.ByActor[EnemyActor] = enemy.Skel;
        var (support, topEstimate) = enemy.Support();
        var settings = new SceneSettings { Mesh = mesh };
        var clock = new ManualClock();
        var meshSource = new EnemyMeshSource(new Dictionary<nint, EnemyRig> { [EnemyActor] = enemy });
        Ragdoll Make() => new(new RagdollHostServices
        {
            Skeletons = skeletons,
            World = new SyntheticWorld((_, _) => 0f),
            Actors = new SceneActors(skeletons, CorpseActor),
            Colliders = new SceneColliders(def.Name.StartsWith("ground", StringComparison.Ordinal) ? new List<ColliderCandidate>() : new List<ColliderCandidate> { new(EnemyActor, true, def.Name) }),
            Settings = settings,
            Log = new OutputLog(output),
            Clock = clock,
            Random = new SeededRandom(output, 7),
            Scheduler = new InlineScheduler(),
            Meshes = meshSource,
            PoseBoard = new RagdollPoseBoard(),
            Build = new RagdollBuildInfo(false, true, "corpse-on-enemy"),
        }, NoCollapseProfiles.Instance, FfxivHumanoidProfile.Profile);

        // Probe: the enemy's actual colliders (capsules or mesh pieces, as this run builds them), ray cast straight down
        // under every corpse bone, so the corpse starts exactly Clearance above whatever it will land on.
        var probeCorpse = Corpse.Build(CorpseActor, placement, support, topEstimate + 3f, 0f);
        skeletons.ByActor[CorpseActor] = probeCorpse;
        var probe = Make();
        probe.Activate(CorpseActor, 0f, RagdollTriggerMode.FixedDelay);
        clock.Now += (long)MathF.Round(clock.Frequency / (float)fps);
        probe.OnRenderFrame();
        var probeSim = (Simulation)SimulationProperty.GetValue(probe)!;
        var probeEnemy = EnemyBodies(probe);
        var gap = float.MaxValue;
        var top = float.MinValue;
        for (var i = 0; i < probeCorpse.BoneCount; i++)
        {
            if (!probeCorpse.Names[i].StartsWith("j_", StringComparison.Ordinal)) continue;
            var p = probeCorpse.ModelPosition(i);
            for (var ox = -1; ox <= 1; ox++)
                for (var oz = -1; oz <= 1; oz++)
                {
                    var hit = new DownHit { Enemy = probeEnemy, T = float.MaxValue };
                    probeSim.RayCast(new Vector3(p.X + ox * 0.12f, 60f, p.Z + oz * 0.12f), new Vector3(0, -1, 0), 100f, ref hit);
                    if (hit.T == float.MaxValue) continue;
                    var y = 60f - hit.T;
                    top = MathF.Max(top, y);
                    gap = MathF.Min(gap, p.Y - 0.13f - y);
                }
        }
        probe.Deactivate();
        var clearance = placement == Placement.Settled ? 0.03f : Clearance;
        if (top == float.MinValue) { top = topEstimate; gap = 3f; }
        // Beside: lying on its back half a metre up, its spine just outside the enemy's flank (a little over it), so it falls
        // against the enemy's side and ends on the ground beside it.
        var corpse = placement == Placement.OnGround
            ? Corpse.Build(CorpseActor, Placement.OnGround, Vector3.Zero, 0f, 0.03f)
            : placement == Placement.Beside
            ? Corpse.Build(CorpseActor, Placement.OnGround, new Vector3(enemy.HalfWidth + 0.12f, 0f, 0f), 0f, 0.5f)
            : Corpse.Build(CorpseActor, placement, support, topEstimate + 3f - (gap - clearance), 0f, Variant);
        if (placement is Placement.OnGround or Placement.Beside) top = 0.4f; // supported = centre of mass above 0.2 m, i.e. always
        skeletons.ByActor[CorpseActor] = corpse;
        output.Lines.Clear();
        var ragdoll = Make();
        ragdoll.Activate(CorpseActor, 0f, RagdollTriggerMode.FixedDelay);

        var m = new Metrics { Top = top };
        var frames = (int)(Seconds * fps);
        var dt = 1f / fps;
        var t = new float[frames];
        var com = new Vector3[frames];
        var pelvis = new Vector3[frames];
        var chest = new Vector3[frames];
        var supported = new bool[frames];
        var contacts = new List<Contact>[frames];
        var boneWorld = new Matrix4x4[frames][];
        var velocities = new Dictionary<int, Vector3>[frames];
        var positions = new Dictionary<int, Vector3>[frames];
        var limit = new float[frames]; var hinge = new float[frames]; var stretch = new float[frames]; var dev = new float[frames];
        var rootInv = new Matrix4x4[frames];

        Dictionary<int, (int Bone, int Parent, bool Mesh)>? enemyBodies = null;
        List<(ConstraintHandle Handle, int Type, int A, int B)>? joints = null;
        var startRelative = new Dictionary<(int, int), Quaternion>();
        BodyHandle? pelvisHandle = null, chestHandle = null;

        // The host's root lift (applied the next frame, as the game's movement pass after the render frame does).
        var liftSeries = new float[frames];
        var walking = new bool[frames];
        var scale = MathF.Max(1f, def.Scale);
        var maxClimb = 0.65f * MathF.Min(scale, 2f);
        var step = new CombatSimulator.Combat.CorpseStep();
        var stepSurface = new HarnessStepSurface(ragdoll, maxClimb);
        var anchorActive = false;
        var ankles = new[] { enemy.Skel.Index("j_asi_d_l"), enemy.Skel.Index("j_asi_d_r") };

        for (var f = 0; f < frames; f++)
        {
            t[f] = f * dt;
            enemy.Update(t[f]);
            walking[f] = enemy.Velocity.LengthSquared() > 0.04f;
            clock.Now += (long)MathF.Round(clock.Frequency / (float)fps);
            ragdoll.OnRenderFrame();
            {
                var lift = enemy.Lift;
                var ground = enemy.RootPosition with { Y = enemy.RootPosition.Y - enemy.Lift };
                switch (Lift)
                {
                    case LiftMode.Probe:
                        // CombatCompanionManager.TryCrowdMove before: the surface under the root (CorpseModule's probe,
                        // 0.24 m times the draw scale), snapped to when it is up to 0.65 m above the ground.
                        lift = ragdoll.TryGetWalkableSurfaceHeight(ground, 0.24f * scale, out var sy) && sy > ground.Y && sy - ground.Y <= 0.65f
                            ? sy - ground.Y : 0f;
                        break;
                    case LiftMode.FootIk:
                    {
                        // NpcCorpseFootIkSolver's pelvis share: per ankle the surface under it (same probe), the stance it
                        // asks (gain + the lift already applied, when within 0.65 m times the scale), the smaller of two.
                        var need = new float[2];
                        for (var k = 0; k < 2; k++)
                        {
                            if (ankles[k] < 0) continue;
                            var ankle = enemy.BoneWorld(ankles[k]).Translation;
                            if (ragdoll.TryGetWalkableSurfaceHeight(ankle, 0.24f * scale, out var ay))
                            {
                                var gain = ay - ankle.Y;
                                if (gain + enemy.Lift <= 0.65f * scale) need[k] = MathF.Max(0f, gain + enemy.Lift);
                            }
                        }
                        lift = ankles[0] >= 0 && ankles[1] >= 0 ? MathF.Min(need[0], need[1]) : 0f;
                        break;
                    }
                    case LiftMode.Anchor:
                    {
                        // EnemyControlController.TickMovement before (a creature without leg bones): the retained support
                        // query, taken at once on acquisition, then up at 4.5 m/s, down at 1.5 m/s; without it down at 4.5 m/s.
                        var root = ground with { Y = ground.Y + enemy.Lift };
                        if (ragdoll.TryGetNpcTraversalRootHeight(EnemyActor, root, ground.Y, maxClimb, out var ry))
                        {
                            var desired = ry - ground.Y;
                            var maxRise = MathF.Max(0.03f * scale, 4.5f * scale * dt);
                            var maxFall = MathF.Max(0.02f * scale, 1.5f * scale * dt);
                            lift = desired > lift ? (anchorActive ? MathF.Min(desired, lift + maxRise) : desired) : MathF.Max(desired, lift - maxFall);
                            anchorActive = true;
                        }
                        else
                        {
                            lift = MathF.Max(0f, lift - MathF.Max(0.04f, 4.5f * dt));
                            anchorActive = lift > 0.001f;
                        }
                        break;
                    }
                    case LiftMode.Step:
                        lift = step.Update(stepSurface, EnemyActor, ground, enemy.Velocity, 0f, 0f, dt);
                        break;
                }
                enemy.Lift = float.IsFinite(lift) ? MathF.Max(0f, lift) : 0f;
                liftSeries[f] = enemy.Lift;
                if (LiftTrace && f % 6 == 0) Console.WriteLine($"    t={t[f]:F2} lift={enemy.Lift * 100f:F1}cm target={step.Target * 100f:F1}cm root=({enemy.RootPosition.X:F2},{enemy.RootPosition.Z:F2}) v={enemy.Velocity.Length():F2}");
            }
            enemy.LoadOffsets.Clear();
            if (ApplyLoad)
            {
                var n = ragdoll.GetCharacterLoadCorrection(EnemyActor, loadBuffer);
                for (var k = 0; k < n; k++)
                {
                    enemy.LoadOffsets.Add(loadBuffer[k]);
                    m.LoadMax = MathF.Max(m.LoadMax, enemy.LoadDisplacement * def.Scale * 100f);
                }
            }
            var sim = SimulationProperty.GetValue(ragdoll) as Simulation;
            boneWorld[f] = Enumerable.Range(0, enemy.Model.Length).Select(enemy.BoneWorld).ToArray();
            Matrix4x4.Invert(enemy.RootMatrix, out rootInv[f]);
            contacts[f] = new List<Contact>();
            velocities[f] = new Dictionary<int, Vector3>();
            positions[f] = new Dictionary<int, Vector3>();
            if (sim == null) { com[f] = new Vector3(float.NaN); continue; }

            if (enemyBodies == null)
            {
                enemyBodies = EnemyBodies(ragdoll);
                m.Colliders = (mesh && output.Lines.Any(l => l.Contains("MeshColliders:") && l.Contains("pieces="))
                    ? "mesh " : "caps ") + enemyBodies.Count;
                pelvisHandle = (BodyHandle?)FindBody.Invoke(ragdoll, new object[] { "j_kosi" });
                BodyNames.Clear();
                foreach (var bn in ragdoll.GetSimulatedBoneNames()) if (FindBody.Invoke(ragdoll, new object[] { bn }) is BodyHandle bh) BodyNames[bh.Value] = bn;
                chestHandle = (BodyHandle?)FindBody.Invoke(ragdoll, new object[] { "j_sebo_c" });
            }
            if (joints == null || f == 30) joints = Joints(sim);

            // The corpse: every dynamic body (there are no external bodies in this scene).
            var massSum = 0f;
            var weighted = Vector3.Zero;
            for (var h = 0; h <= sim.Bodies.HandlePool.HighestPossiblyClaimedId; h++)
            {
                var handle = new BodyHandle(h);
                if (!sim.Bodies.BodyExists(handle)) continue;
                var body = sim.Bodies.GetBodyReference(handle);
                if (body.Kinematic || enemyBodies.ContainsKey(h)) continue;
                var mass = body.LocalInertia.InverseMass > 0 ? 1f / body.LocalInertia.InverseMass : 0f;
                massSum += mass;
                weighted += body.Pose.Position * mass;
                velocities[f][h] = body.Velocity.Linear;
                positions[f][h] = body.Pose.Position;
            }
            com[f] = weighted / MathF.Max(massSum, 1e-6f);
            pelvis[f] = pelvisHandle is { } ph ? sim.Bodies.GetBodyReference(ph).Pose.Position : com[f];
            chest[f] = chestHandle is { } chh ? sim.Bodies.GetBodyReference(chh).Pose.Position : com[f];
            supported[f] = com[f].Y > 0.5f * top;

            ReadContacts(sim, enemyBodies, contacts[f]);
            if (float.IsNaN(m.FirstContact) && contacts[f].Any(c => c.Depth > -0.005f)) m.FirstContact = t[f];
            ReadJoints(sim, joints, startRelative, out limit[f], out hinge[f], out stretch[f], out dev[f]);
            if (Environment.GetEnvironmentVariable("CORPSE_TRACE_ENEMY") == "1" && f > 180 && f < 200)
            {
                var worst = enemyBodies!.Keys.Select(h => (h, sim.Bodies.GetBodyReference(new BodyHandle(h)))).OrderByDescending(x => x.Item2.Velocity.Angular.Length()).First();
                var act = contacts[f].Where(c => c.Depth > -0.002f).Select(c => c.Enemy).Distinct();
                Console.WriteLine($"    f={f} maxAng={worst.Item2.Velocity.Angular.Length():F3} bone={enemy.Skel.Names[Math.Max(0, enemyBodies[worst.h].Bone)]} contactBones={string.Join(",", act.Select(h => enemy.Skel.Names[Math.Max(0, enemyBodies[h].Bone)] + ":" + sim.Bodies.GetBodyReference(new BodyHandle(h)).Velocity.Angular.Length().ToString("F3") + "/" + sim.Bodies.GetBodyReference(new BodyHandle(h)).Velocity.Linear.Length().ToString("F3")))}");
            }
            if (Trace && f % (fps / 4) == 0)
            {
                var act = contacts[f].Where(c => c.Depth > -0.002f).ToList();
                var nAvg = act.Count > 0 ? act.Aggregate(Vector3.Zero, (s, c) => s + c.NormalIntoCorpse) / act.Count : Vector3.Zero;
                Console.WriteLine($"    t={t[f]:F2} com=({com[f].X:F2},{com[f].Y:F2},{com[f].Z:F2}) pel=({pelvis[f].X:F2},{pelvis[f].Y:F2},{pelvis[f].Z:F2}) " +
                                  $"contacts={act.Count} maxDepth={(act.Count > 0 ? act.Max(c => c.Depth) : 0):F3} nAvg=({nAvg.X:F2},{nAvg.Y:F2},{nAvg.Z:F2}) " +
                                  $"lim={limit[f]:F0} hinge={hinge[f]:F0} stretch={stretch[f] * 100:F1}cm off={enemy.LoadDisplacement * 100:F2}cm n={enemy.LoadOffsets.Count} vmax={(velocities[f].Count > 0 ? velocities[f].Values.Max(v => v.Length()) : 0):F2}");
            }
        }
        ragdoll.Deactivate();

        // --- Slide-off: the centre of mass below half the enemy's top for half a second.
        var below = 0;
        for (var f = 0; f < frames; f++)
        {
            below = !float.IsNaN(com[f].Y) && !supported[f] ? below + 1 : 0;
            if (below >= fps / 2) { m.FallOff = t[f - below + 1]; break; }
        }
        var fallFrame = float.IsNaN(m.FallOff) ? frames : (int)(m.FallOff * fps);
        m.SupportedFrac = fallFrame / (float)frames;

        // --- Drift while supported (t >= 2 s), in the enemy root's frame (a turning or stepping enemy carries the corpse).
        var d0 = (int)(2f * fps);
        if (fallFrame - d0 > fps)
        {
            Vector3 Local(int f) => Vector3.Transform(com[f], rootInv[f]) * enemy.Def.Scale;
            var first = Local(d0); var last = Local(fallFrame - 1);
            var duration = (fallFrame - 1 - d0) * dt;
            m.DriftNet = new Vector2(last.X - first.X, last.Z - first.Z).Length() / duration * 100f;
            var path = 0f;
            for (var f = d0 + 1; f < fallFrame; f++)
            {
                var a = Local(f - 1); var b = Local(f);
                path += new Vector2(b.X - a.X, b.Z - a.Z).Length();
            }
            m.DriftPath = path / duration * 100f;
        }

        // --- Dismount quality (turn and step at 5 s): no pops.
        for (var f = (int)(5f * fps) + 1; f < frames; f++)
            foreach (var (h, v) in velocities[f].Where(kv => positions[f].TryGetValue(kv.Key, out var p) && p.Y > 0.5f * top && positions[f - 1].TryGetValue(kv.Key, out var q) && q.Y > 0.5f * top))
            {
                // Upward or sideways only: falling off a tall enemy is fast but not a pop.
                m.DismountSpeed = MathF.Max(m.DismountSpeed, new Vector3(v.X, MathF.Max(0f, v.Y), v.Z).Length());
                if (velocities[f - 1].TryGetValue(h, out var pv)) m.DismountDv = MathF.Max(m.DismountDv, (v - pv).Length());
            }

        // --- Walk-through (drag check): how far the walking enemy moved the corpse on the ground (cm, world, from
        // 1.5 s) into DriftNet, and its peak horizontal speed (cm/s) into DriftPath.
        if (motion == Motion.Walk)
        {
            var w0 = (int)(1.5f * fps);
            m.DriftNet = new Vector2(com[frames - 1].X - com[w0].X, com[frames - 1].Z - com[w0].Z).Length() * 100f;
            m.DriftPath = 0f;
            for (var f = w0 + 1; f < frames; f++)
                m.DriftPath = MathF.Max(m.DriftPath, new Vector2(com[f].X - com[f - 1].X, com[f].Z - com[f - 1].Z).Length() * fps * 100f);
        }

        // --- Walk-over: corpse displacement over the whole walk (cm) and its peak horizontal speed (cm/s); the push (peak
        // horizontal force through the walker's contacts, N) and the share of sideways contacts while walking.
        var substepDt = (1f / 60f) / MathF.Max(1, (SimulationProperty.GetValue(ragdoll) as Simulation)?.Solver.SubstepCount ?? 1);
        if (motion is Motion.WalkOver or Motion.WalkStop)
        {
            var w0 = Math.Max(1, (int)(EnemyRig.WalkStartTime * fps) - 1);
            m.DriftNet = new Vector2(com[frames - 1].X - com[w0].X, com[frames - 1].Z - com[w0].Z).Length() * 100f;
            m.DriftPath = 0f;
            for (var f = w0 + 1; f < frames; f++)
                m.DriftPath = MathF.Max(m.DriftPath, new Vector2(com[f].X - com[f - 1].X, com[f].Z - com[f - 1].Z).Length() * fps * 100f);
        }
        {
            int side = 0, all = 0;
            for (var f = 0; f < frames; f++)
            {
                var force = Vector3.Zero;
                foreach (var c in contacts[f])
                {
                    if (c.Depth <= -0.002f) continue;
                    force += c.NormalIntoCorpse * (c.Impulse / substepDt);
                    if (!walking[f]) continue;
                    all++;
                    if (MathF.Abs(c.NormalIntoCorpse.Y) < 0.5f) side++;
                }
                if (t[f] >= EnemyRig.WalkStartTime || motion is not (Motion.WalkOver or Motion.WalkStop)) m.PushMax = MathF.Max(m.PushMax, new Vector2(force.X, force.Z).Length());
            }
            if (all > 0) m.SideFrac = side / (float)all;
        }

        // --- Root lift: profile, the first walker contact, smoothness.
        {
            var prevSpeed = 0f;
            double jerk = 0; var nj = 0;
            for (var f = 0; f < frames; f++)
            {
                m.LiftMax = MathF.Max(m.LiftMax, liftSeries[f] * 100f);
                if (float.IsNaN(m.LiftStartedAt) && liftSeries[f] > 0.01f) m.LiftStartedAt = t[f];
                if (f == 0) continue;
                var speed = (liftSeries[f] - liftSeries[f - 1]) * fps;
                m.LiftSpeedMax = MathF.Max(m.LiftSpeedMax, MathF.Abs(speed));
                if (f > 1) { jerk += (speed - prevSpeed) * (speed - prevSpeed); nj++; }
                prevSpeed = speed;
                if (motion is Motion.WalkOver or Motion.WalkStop && float.IsNaN(m.LiftAtContact) && walking[f] && contacts[f].Any(c => c.Depth > -0.002f))
                    m.LiftAtContact = liftSeries[f - 1] * 100f;
            }
            m.LiftFinal = liftSeries[frames - 1] * 100f;
            m.LiftJerk = (float)Math.Sqrt(jerk / Math.Max(1, nj)) / fps * 1000f;
            if (!float.IsNaN(m.LiftAtContact) && m.LiftMax > 0.5f) m.LiftRise = m.LiftAtContact / m.LiftMax;
        }

        // --- Resting window: supported frames from 3 s on (an integer number of breaths for the lock-in).
        var breathPeriod = 1f / def.BreathHz;
        var windowStart = Seconds - MathF.Floor((Seconds - 3f) / breathPeriod) * breathPeriod;
        var control = def.Name.StartsWith("ground", StringComparison.Ordinal);
        var window = Enumerable.Range(0, frames).Where(f => t[f] >= windowStart && (control || f < fallFrame)).ToList();
        if (window.Count > fps)
        {
            // Jitter: RMS frame-to-frame change of body velocity; RMS speed.
            double sum = 0, sumV = 0; var n = 0; var nV = 0;
            foreach (var f in window)
            {
                if (f == 0) continue;
                foreach (var (h, v) in velocities[f])
                {
                    sumV += v.LengthSquared(); nV++;
                    if (velocities[f - 1].TryGetValue(h, out var pv)) { sum += (v - pv).LengthSquared(); n++; }
                }
            }
            m.Jitter = (float)Math.Sqrt(sum / Math.Max(1, n)) * 100f;
            m.VelRms = (float)Math.Sqrt(sumV / Math.Max(1, nV)) * 100f;
            m.LiftOff = window.Count(f => !contacts[f].Any(c => c.Depth > -0.002f)) / (float)window.Count;

            // Bob: the enemy bone carrying most of the contact, the mean contact point on it, its vertical motion vs the corpse.
            var byBone = new Dictionary<int, int>();
            foreach (var f in window)
                foreach (var c in contacts[f].Where(c => c.Depth > -0.002f))
                    if (enemyBodies!.TryGetValue(c.Enemy, out var eb)) byBone[eb.Bone] = byBone.GetValueOrDefault(eb.Bone) + 1;
            if (motion == Motion.Idle && byBone.Count > 0)
            {
                var bone = byBone.MaxBy(kv => kv.Value).Key;
                var anchor = Vector3.Zero; var count = 0;
                var corpseBodies = new Dictionary<int, int>();
                foreach (var f in window)
                    foreach (var c in contacts[f].Where(c => c.Depth > -0.002f && enemyBodies![c.Enemy].Bone == bone))
                    {
                        Matrix4x4.Invert(boneWorld[f][bone], out var inv);
                        anchor += Vector3.Transform(c.Point, inv); count++;
                        corpseBodies[c.Corpse] = corpseBodies.GetValueOrDefault(c.Corpse) + 1;
                    }
                anchor /= count;
                var contactBody = corpseBodies.MaxBy(kv => kv.Value).Key;
                var tw = window.Select(f => (double)t[f]).ToList();
                var ys = window.Select(f => (double)Vector3.Transform(anchor, boneWorld[f][bone]).Y).ToList();
                var (aS, pS) = LockIn(tw, ys, def.BreathHz);
                m.SupportAmp = (float)aS;
                var (aP, _) = LockIn(tw, window.Select(f => (double)pelvis[f].Y).ToList(), def.BreathHz);
                var (aC, _) = LockIn(tw, window.Select(f => (double)chest[f].Y).ToList(), def.BreathHz);
                var (aB, pB) = LockIn(tw, window.Select(f => (double)(positions[f].TryGetValue(contactBody, out var q) ? q.Y : pelvis[f].Y)).ToList(), def.BreathHz);
                m.BobPelvis = (float)(aP / aS); m.BobChest = (float)(aC / aS); m.BobContact = (float)(aB / aS);
                m.PhaseContact = (float)(((pS - pB) * 180.0 / Math.PI + 540.0) % 360.0 - 180.0);
            }
        }

        // --- Penetration, wedging, joints: from the first contact to the fall (or the end).
        var from = float.IsNaN(m.FirstContact) ? 0 : (int)(m.FirstContact * fps);
        var depths = new List<float>();
        var run = 0;
        for (var f = from; f < frames; f++)
        {
            var active = contacts[f].Where(c => c.Depth > -0.002f).ToList();
            if (active.Count > 0) depths.Add(MathF.Max(0f, active.Max(c => c.Depth)));
            var wedged = active.GroupBy(c => c.Corpse).Any(g =>
            {
                var ns = g.Select(c => c.NormalIntoCorpse).ToList();
                for (var i = 0; i < ns.Count; i++)
                    for (var j = i + 1; j < ns.Count; j++)
                        if (Vector3.Dot(ns[i], ns[j]) < -0.5f) return true;
                return false;
            });
            if (wedged) { m.WedgedFrames++; run++; m.WedgedLongest = MathF.Max(m.WedgedLongest, run * dt); } else run = 0;
            m.LimitMax = MathF.Max(m.LimitMax, limit[f]);
            m.HingeMax = MathF.Max(m.HingeMax, hinge[f]);
            m.StretchMax = MathF.Max(m.StretchMax, stretch[f] * 100f);
            m.DevMax = MathF.Max(m.DevMax, dev[f]);
            if (limit[f] > 15f || hinge[f] > 15f || stretch[f] > 0.03f) m.LargeErrFrames++;
        }
        if (depths.Count > 0)
        {
            depths.Sort();
            m.PenMax = depths[^1] * 100f;
            m.PenP95 = depths[(int)(0.95f * (depths.Count - 1))] * 100f;
        }
        return m;
    }


    private static Dictionary<int, (int Bone, int Parent, bool Mesh)> EnemyBodies(Ragdoll ragdoll)
    {
        var result = new Dictionary<int, (int, int, bool)>();
        var cc = CharacterCollidersField.GetValue(ragdoll)!;
        var states = (IList)cc.GetType().GetProperty("States", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(cc)!;
        foreach (var state in states)
        {
            var st = state.GetType();
            if ((bool)st.GetField("IsFallback")!.GetValue(state)!)
            {
                result[((BodyHandle)st.GetField("FallbackHandle")!.GetValue(state)!).Value] = (-1, -1, false);
                continue;
            }
            foreach (var piece in (IList)st.GetField("BoneStatics")!.GetValue(state)!)
            {
                var pt = piece.GetType();
                result[((BodyHandle)pt.GetField("Handle")!.GetValue(piece)!).Value] =
                    ((int)pt.GetField("BoneIndex")!.GetValue(piece)!, (int)pt.GetField("ParentBoneIndex")!.GetValue(piece)!,
                     (bool)pt.GetField("IsMeshPiece")!.GetValue(piece)!);
            }
        }
        return result;
    }

    private static (int A, int B) Bodies(Simulation sim, ConstraintHandle handle)
    {
        var c = new Collect();
        sim.Solver.EnumerateConnectedBodyReferences(handle, ref c);
        var set = sim.Solver.HandleToConstraint[handle.Value].SetIndex;
        int H(int r) => set == 0 ? sim.Bodies.ActiveSet.IndexToHandle[r].Value : r;
        return c.Count >= 2 ? (H(c.A), H(c.B)) : (c.Count == 1 ? (H(c.A), -1) : (-1, -1));
    }

    private static void ReadContacts(Simulation sim, Dictionary<int, (int Bone, int Parent, bool Mesh)> enemyBodies, List<Contact> into)
    {
        for (var h = 0; h <= sim.Solver.HandlePool.HighestPossiblyClaimedId; h++)
        {
            var handle = new ConstraintHandle(h);
            if (!sim.Solver.ConstraintExists(handle)) continue;
            var type = sim.Solver.HandleToConstraint[h].TypeId;
            if (type != C1 && type != C2 && type != C3 && type != C4 && type != N2 && type != N3 && type != N4) continue;
            var (a, b) = Bodies(sim, handle);
            if (a < 0 || b < 0) continue;
            var aEnemy = enemyBodies.ContainsKey(a);
            var bEnemy = enemyBodies.ContainsKey(b);
            if (aEnemy == bEnemy) continue;
            var corpseIsA = !aEnemy;
            var posA = sim.Bodies.GetBodyReference(new BodyHandle(a)).Pose.Position;
            // Accumulated impulses: convex: tangent (2), one penetration per contact, twist; nonconvex: per contact
            // tangent (2), penetration.
            var impulses = new ImpulseList { Values = impulseBuffer };
            Array.Clear(impulseBuffer);
            sim.Solver.EnumerateAccumulatedImpulses(handle, ref impulses);
            var nonconvex = type == N2 || type == N3 || type == N4;
            var index = 0;
            void Add(Vector3 offsetA, float depth, Vector3 normal)
            {
                var n = NormalFromBToA ? normal : -normal;
                var slot = nonconvex ? 3 * index + 2 : 2 + index;
                index++;
                into.Add(new Contact
                {
                    Corpse = corpseIsA ? a : b, Enemy = corpseIsA ? b : a, Depth = depth,
                    Impulse = slot < impulseBuffer.Length ? MathF.Max(0f, impulseBuffer[slot]) : 0f,
                    NormalIntoCorpse = corpseIsA ? n : -n, Point = posA + offsetA,
                });
            }
            if (type == C1) { sim.Solver.GetDescription(handle, out Contact1 d); Add(d.Contact0.OffsetA, d.Contact0.PenetrationDepth, d.Normal); }
            else if (type == C2) { sim.Solver.GetDescription(handle, out Contact2 d); Add(d.Contact0.OffsetA, d.Contact0.PenetrationDepth, d.Normal); Add(d.Contact1.OffsetA, d.Contact1.PenetrationDepth, d.Normal); }
            else if (type == C3) { sim.Solver.GetDescription(handle, out Contact3 d); Add(d.Contact0.OffsetA, d.Contact0.PenetrationDepth, d.Normal); Add(d.Contact1.OffsetA, d.Contact1.PenetrationDepth, d.Normal); Add(d.Contact2.OffsetA, d.Contact2.PenetrationDepth, d.Normal); }
            else if (type == C4) { sim.Solver.GetDescription(handle, out Contact4 d); Add(d.Contact0.OffsetA, d.Contact0.PenetrationDepth, d.Normal); Add(d.Contact1.OffsetA, d.Contact1.PenetrationDepth, d.Normal); Add(d.Contact2.OffsetA, d.Contact2.PenetrationDepth, d.Normal); Add(d.Contact3.OffsetA, d.Contact3.PenetrationDepth, d.Normal); }
            else if (type == N2) { sim.Solver.GetDescription(handle, out Contact2Nonconvex d); Add(d.Contact0.OffsetA, d.Contact0.PenetrationDepth, d.Contact0.Normal); Add(d.Contact1.OffsetA, d.Contact1.PenetrationDepth, d.Contact1.Normal); }
            else if (type == N3) { sim.Solver.GetDescription(handle, out Contact3Nonconvex d); Add(d.Contact0.OffsetA, d.Contact0.PenetrationDepth, d.Contact0.Normal); Add(d.Contact1.OffsetA, d.Contact1.PenetrationDepth, d.Contact1.Normal); Add(d.Contact2.OffsetA, d.Contact2.PenetrationDepth, d.Contact2.Normal); }
            else if (type == N4) { sim.Solver.GetDescription(handle, out Contact4Nonconvex d); Add(d.Contact0.OffsetA, d.Contact0.PenetrationDepth, d.Contact0.Normal); Add(d.Contact1.OffsetA, d.Contact1.PenetrationDepth, d.Contact1.Normal); Add(d.Contact2.OffsetA, d.Contact2.PenetrationDepth, d.Contact2.Normal); Add(d.Contact3.OffsetA, d.Contact3.PenetrationDepth, d.Contact3.Normal); }
        }
    }

    private static List<(ConstraintHandle, int, int, int)> Joints(Simulation sim)
    {
        var result = new List<(ConstraintHandle, int, int, int)>();
        for (var h = 0; h <= sim.Solver.HandlePool.HighestPossiblyClaimedId; h++)
        {
            var handle = new ConstraintHandle(h);
            if (!sim.Solver.ConstraintExists(handle)) continue;
            var type = sim.Solver.HandleToConstraint[h].TypeId;
            if (type != TBall && type != TSwing && type != TTwist && type != THinge && type != TSwivel) continue;
            var (a, b) = Bodies(sim, handle);
            if (a < 0 || b < 0) continue;
            if (sim.Bodies.GetBodyReference(new BodyHandle(a)).Kinematic || sim.Bodies.GetBodyReference(new BodyHandle(b)).Kinematic) continue;
            // Skeleton joints only: skirt cloth (j_sk_*) and soft tissue hang on deliberately soft joints.
            if (!Core(a) || !Core(b)) continue;
            result.Add((handle, type, a, b));
        }
        return result;
    }

    private static float Angle(Vector3 a, Vector3 b) => MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)), -1f, 1f));

    private static void ReadJoints(Simulation sim, List<(ConstraintHandle Handle, int Type, int A, int B)> joints,
        Dictionary<(int, int), Quaternion> startRelative, out float limit, out float hinge, out float stretch, out float dev)
    {
        limit = hinge = stretch = dev = 0f;
        const float R2D = 180f / MathF.PI;
        foreach (var (handle, type, a, b) in joints)
        {
            if (!sim.Solver.ConstraintExists(handle)) continue;
            var pa = sim.Bodies.GetBodyReference(new BodyHandle(a)).Pose;
            var pb = sim.Bodies.GetBodyReference(new BodyHandle(b)).Pose;
            if (type == TBall)
            {
                sim.Solver.GetDescription(handle, out BallSocket d);
                var wa = pa.Position + Vector3.Transform(d.LocalOffsetA, pa.Orientation);
                var wb = pb.Position + Vector3.Transform(d.LocalOffsetB, pb.Orientation);
                var gap = Vector3.Distance(wa, wb);
                if (gap > stretch) { stretch = gap; WorstJoint = $"ball {Name(a)}-{Name(b)} speedA={sim.Bodies.GetBodyReference(new BodyHandle(a)).Velocity.Linear.Length():F2}"; }
                var rel = Quaternion.Normalize(Quaternion.Inverse(pa.Orientation) * pb.Orientation);
                if (!startRelative.TryGetValue((a, b), out var r0)) startRelative[(a, b)] = r0 = rel;
                var diff = Quaternion.Normalize(rel * Quaternion.Inverse(r0));
                dev = MathF.Max(dev, 2f * MathF.Acos(Math.Clamp(MathF.Abs(diff.W), 0f, 1f)) * R2D);
            }
            else if (type == TSwing)
            {
                sim.Solver.GetDescription(handle, out SwingLimit d);
                var angle = Angle(Vector3.Transform(d.AxisLocalA, pa.Orientation), Vector3.Transform(d.AxisLocalB, pb.Orientation));
                limit = MathF.Max(limit, (angle - d.MaximumSwingAngle) * R2D);
            }
            else if (type == TTwist)
            {
                sim.Solver.GetDescription(handle, out TwistLimit d);
                var ba = pa.Orientation * d.LocalBasisA;
                var bb = pb.Orientation * d.LocalBasisB;
                var za = Vector3.Transform(Vector3.UnitZ, ba);
                var zb = Vector3.Transform(Vector3.UnitZ, bb);
                var axis = Vector3.Cross(zb, za);
                var align = axis.LengthSquared() > 1e-12f
                    ? Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), Angle(zb, za)) : Quaternion.Identity;
                var xb = Vector3.Transform(Vector3.Transform(Vector3.UnitX, bb), align);
                var twist = MathF.Atan2(Vector3.Dot(xb, Vector3.Transform(Vector3.UnitY, ba)), Vector3.Dot(xb, Vector3.Transform(Vector3.UnitX, ba)));
                limit = MathF.Max(limit, MathF.Max(d.MinimumAngle - twist, twist - d.MaximumAngle) * R2D);
            }
            else if (type == THinge)
            {
                sim.Solver.GetDescription(handle, out AngularHinge d);
                hinge = MathF.Max(hinge, Angle(Vector3.Transform(d.LocalHingeAxisA, pa.Orientation), Vector3.Transform(d.LocalHingeAxisB, pb.Orientation)) * R2D);
            }
            else if (type == TSwivel)
            {
                sim.Solver.GetDescription(handle, out AngularSwivelHinge d);
                var dot = Vector3.Dot(Vector3.Normalize(Vector3.Transform(d.LocalSwivelAxisA, pa.Orientation)),
                    Vector3.Normalize(Vector3.Transform(d.LocalHingeAxisB, pb.Orientation)));
                hinge = MathF.Max(hinge, MathF.Abs(MathF.Asin(Math.Clamp(dot, -1f, 1f))) * R2D);
            }
        }
    }

    /// <summary>Amplitude and phase of the component at <paramref name="hz"/> of a linearly detrended series.</summary>
    private static (double Amp, double Phase) LockIn(IList<double> t, IList<double> y, double hz)
    {
        var n = t.Count;
        double mt = t.Average(), my = y.Average(), sxy = 0, sxx = 0;
        for (var i = 0; i < n; i++) { sxy += (t[i] - mt) * (y[i] - my); sxx += (t[i] - mt) * (t[i] - mt); }
        var slope = sxx > 0 ? sxy / sxx : 0;
        double c = 0, s = 0;
        for (var i = 0; i < n; i++)
        {
            var r = y[i] - (my + slope * (t[i] - mt));
            c += r * Math.Cos(2 * Math.PI * hz * t[i]);
            s += r * Math.Sin(2 * Math.PI * hz * t[i]);
        }
        return (2 * Math.Sqrt(c * c + s * s) / n, Math.Atan2(s, c));
    }
}
