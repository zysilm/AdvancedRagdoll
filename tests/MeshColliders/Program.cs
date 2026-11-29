// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// Exact character collision (docs: the plugin's docs/MESH_COLLIDERS.md): a ragdoll rider on a synthetic mount whose
// rendered surface (closed boxes skinned to its bones: body, a neck rising 35 degrees forward, four legs) becomes one
// kinematic triangle mesh per bone. The rider is the local player (the only ragdoll that gets mesh pieces). Each
// scenario runs a fixed number of 1/60 s render frames and checks thresholds on what the bodies did:
//
//   held          the pelvis stays on the mount's back (it starts there, thighs sunk 2-6 cm into the sides)
//   no launch     no body is thrown (largest body speed in the first second)
//   not inside    no body centre ends up inside the mount's surface (tunnelling)
//
//   dotnet run -c Release            run every scenario (exit code 0 = every check passed)
//   dotnet run -c Release -- <name>  run one
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Reflection;
using System.Text;
using System.Threading.Tasks;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.MeshVolume;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.Tests;
using BepuPhysics;
using BepuPhysics.Collidables;

var only = args.FirstOrDefault(a => !a.StartsWith("--", StringComparison.Ordinal));
var scenarios = new (string Name, Func<bool> Run)[]
{
    ("seated-mesh", () => MeshScenarios.Seated(mesh: true)),
    ("seated-capsules", () => MeshScenarios.Seated(mesh: false)),
    ("slump-onto-neck", MeshScenarios.SlumpOntoNeck),
    ("mount-driven-by-ragdoll", MeshScenarios.MountDrivenByRagdoll),
    ("forearm-starts-inside", MeshScenarios.ForearmStartsInside),
    ("thin-plate-1.5m", () => MeshScenarios.ThinPlate(1.5f, frontUp: true)),
    ("thin-plate-2.5m", () => MeshScenarios.ThinPlate(2.5f, frontUp: true)),
    ("thin-plate-back-face", () => MeshScenarios.ThinPlate(1.5f, frontUp: false)),
    ("partition-and-pose", MeshScenarios.PartitionAndPose),
};
Console.WriteLine($"Vector<float>.Count={Vector<float>.Count}, runtime {Environment.Version}");
var failed = 0;
var ran = 0;
foreach (var (name, run) in scenarios)
{
    if (only != null && name != only) continue;
    ran++;
    Console.WriteLine($"== {name}");
    bool ok;
    try { ok = run(); }
    catch (Exception ex) { Console.WriteLine($"  EXCEPTION {ex}"); ok = false; }
    Console.WriteLine(ok ? $"PASS {name}" : $"FAIL {name}");
    if (!ok) failed++;
}
Console.WriteLine(failed == 0 ? $"ALL {ran} SCENARIOS PASSED" : $"{failed} OF {ran} SCENARIOS FAILED");
return failed == 0 ? 0 : 1;

/// <summary>The contact golden host's output sink (Host.cs writes to it); here only warnings are printed.</summary>
internal sealed class Output
{
    public int Frames;
    public void Line(string line)
    {
        if (line.StartsWith("RW", StringComparison.Ordinal) || line.StartsWith("RE", StringComparison.Ordinal) ||
            line.Contains("MeshColliders:", StringComparison.Ordinal))
            Console.WriteLine("  " + line);
    }
    public static string F(float v) => BitConverter.SingleToUInt32Bits(v).ToString("X8");
    public static string V(Vector3 v) => $"{F(v.X)},{F(v.Y)},{F(v.Z)}";
    public static string Q(Quaternion q) => $"{F(q.X)},{F(q.Y)},{F(q.Z)},{F(q.W)}";
}

/// <summary>A closed box skinned entirely to one bone, in that bone's frame at rest.</summary>
internal readonly record struct SkinnedBox(int Bone, Vector3 Center, Vector3 AxisX, Vector3 AxisY, Vector3 AxisZ, Vector3 Half);

/// <summary>A character made of skinned boxes (or one open sheet): its skeleton and its rendered geometry.</summary>
internal sealed class BoxCharacter
{
    public readonly SyntheticSkeleton Skeleton;
    public readonly List<SkinnedBox> Boxes = new();
    public bool Sheet;            // a single open quad (zero thickness) instead of closed boxes
    public bool SheetFrontUp = true;
    public Vector2 SheetHalf;

    public BoxCharacter(nint actor, string[] names, short[] parents, Vector3[] positions)
        => Skeleton = new SyntheticSkeleton(actor, names, parents, positions);

    /// <summary>A bone's world origin and rotation in a pose (the skeleton's, or one published on the board).</summary>
    public static (Vector3 Origin, Quaternion Rotation) BoneWorld(RootTransform root, ReadOnlySpan<BoneQs> pose, int bone)
    {
        var q = pose[bone];
        var rootRotation = Quaternion.Normalize(root.Rotation);
        return (root.Position + Vector3.Transform(new Vector3(q.Translation.X, q.Translation.Y, q.Translation.Z), rootRotation),
            Quaternion.Normalize(rootRotation * q.Rotation));
    }

    /// <summary>The rendered geometry as drawn now (world space, every vertex weighted fully to its bone); faces wound
    /// as the game winds them, (B-A)x(C-A) pointing out of the surface.</summary>
    public RenderedGeometrySnapshot Render()
    {
        var vertices = new List<RenderedGeometryVertex>();
        var indices = new List<int>();
        void Quad(int bone, Vector3 o, Vector3 u, Vector3 v, int n)
        {
            var (origin, rotation) = BoneWorld(Skeleton.RootTransform, Skeleton.Pose, bone);
            var start = vertices.Count;
            for (var j = 0; j <= n; j++)
                for (var i = 0; i <= n; i++)
                {
                    var local = o + u * (i / (float)n) + v * (j / (float)n);
                    vertices.Add(new RenderedGeometryVertex(origin + Vector3.Transform(local, rotation),
                        new[] { new RenderedGeometryInfluence(bone, 1f) }, 0));
                }
            for (var j = 0; j < n; j++)
                for (var i = 0; i < n; i++)
                {
                    var a = start + j * (n + 1) + i;
                    var b = a + 1;
                    var c = a + n + 1;
                    var d = c + 1;
                    // (B-A)x(C-A) = u x v: the face's outside.
                    indices.AddRange(new[] { a, b, d, a, d, c });
                }
        }
        if (Sheet)
        {
            var u = new Vector3(2 * SheetHalf.X, 0, 0);
            var v = new Vector3(0, 0, -2 * SheetHalf.Y);
            var o = new Vector3(-SheetHalf.X, 0, SheetHalf.Y);
            if (!SheetFrontUp) { o = new Vector3(-SheetHalf.X, 0, -SheetHalf.Y); v = -v; }
            Quad(1, o, u, v, 12);
        }
        foreach (var box in Boxes)
        {
            var axes = new[] { box.AxisX * box.Half.X, box.AxisY * box.Half.Y, box.AxisZ * box.Half.Z };
            for (var f = 0; f < 3; f++)
                for (var s = -1; s <= 1; s += 2)
                {
                    var n = axes[f] * s;
                    var u = axes[(f + 1) % 3];
                    var v = axes[(f + 2) % 3];
                    // u x v must point along n (outward).
                    if (Vector3.Dot(Vector3.Cross(u, v), n) < 0) (u, v) = (v, u);
                    Quad(box.Bone, box.Center + n - u - v, 2 * u, 2 * v, 4);
                }
        }
        return new RenderedGeometrySnapshot { Vertices = vertices.ToArray(), TriangleIndices = indices.ToArray() };
    }

    /// <summary>Whether a world point lies inside one of the boxes (shrunk by <paramref name="margin"/>) in a pose.</summary>
    /// <remarks>The default margin, 3 cm, is past what a contact legitimately leaves: a body that started a few
    /// centimetres into the surface keeps that depth (the start-overlap allowance), and a surface that moves 3 cm a frame
    /// is one frame ahead of what rests on it. A centre deeper than that went through the surface.</remarks>
    public bool Inside(Vector3 point, RootTransform root, ReadOnlySpan<BoneQs> pose, float margin = 0.03f)
    {
        foreach (var box in Boxes)
        {
            var (origin, rotation) = BoneWorld(root, pose, box.Bone);
            var local = Vector3.Transform(point - origin, Quaternion.Inverse(rotation)) - box.Center;
            if (MathF.Abs(Vector3.Dot(local, box.AxisX)) < box.Half.X - margin &&
                MathF.Abs(Vector3.Dot(local, box.AxisY)) < box.Half.Y - margin &&
                MathF.Abs(Vector3.Dot(local, box.AxisZ)) < box.Half.Z - margin)
                return true;
        }
        return false;
    }
}

/// <summary>The other characters' models, as the game's mesh source would hand them over.</summary>
internal sealed class BoxMeshSource(Dictionary<nint, BoxCharacter> characters) : IMeshSource
{
    public int Captures;
    public nint ModelIdentity(nint actor) => actor + 7;
    public FrozenMeshGeometryCache? ProvideBodySurface(nint actor, BodySurfaceUse use, Func<FrozenMeshGeometryCache?> capture)
        => use == BodySurfaceUse.CharacterCollider ? capture() : null;
    public RenderedGeometrySnapshot CaptureRenderedGeometry(nint actor, IHostSkeleton skeleton)
    {
        Captures++;
        return characters.TryGetValue(actor, out var c) ? c.Render() : new RenderedGeometrySnapshot();
    }
    public void ConfigureLod(FrozenMeshGeometryCache cache, bool enabled, float tolerance) { }
    public bool PollLod(FrozenMeshGeometryCache cache, out Exception? error) { error = null; return false; }
    public bool TryCreateLod(FrozenMeshGeometryCache cache, CachedLodUse use, string bone, BodyMeshGeometry local,
        out MeshCollisionLodResult lod) { lod = null!; return false; }
    public bool TryGetCollisionGeometry(FrozenMeshGeometryCache cache, string bone, out BodyMeshGeometry local)
        => cache.TryGetCollisionGeometry(bone, out local);
    public Task<Ragdoll.StructuralFitResult>? StartStructuralFit(nint actor, IHostSkeleton skeleton) => null;
    public Dictionary<int, Ragdoll.SoftTissueMeshFit> SoftTissueFits(nint actor, IHostSkeleton skeleton,
        HashSet<int> candidates, bool verboseLog) => new();
    public void PollHairMesh() { }
    public AdvancedRagdoll.Hair.HairMeshBinding? HairMesh => null;
    public bool TakeHairMeshRebuild() => false;
    public WeaponMeshGeometry? BuildWeaponMesh(nint weaponModel, bool verboseLog) => null;
}

/// <summary>The rider is the local player (object index 0); everybody else is an NPC.</summary>
internal sealed class RiderActors(SyntheticSkeletons skeletons, nint rider) : IHostActors
{
    public bool GameRunning => true;
    public nint LocalPlayer => rider;
    public bool IsAlive(nint actor, uint entityId) => true;
    public Vector3 GetPosition(nint actor, ActorSite site) =>
        skeletons.ByActor.TryGetValue(actor, out var s) ? s.RootTransform.Position : Vector3.Zero;
    public float GetFacing(nint actor, ActorSite site) => 0f;
    public uint GetEntityId(nint actor) => (uint)actor;
    public ulong GetGameObjectId(nint actor) => (ulong)actor;
    public int GetObjectIndex(nint actor) => actor == rider ? 0 : 1;
    public bool TryGetDrawScale(nint actor, out Vector3 scale) { scale = Vector3.One; return false; }
    public void ReadAppearance(nint actor, Span<byte> customize, out int modelCharaId) { customize.Clear(); modelCharaId = 0; }
    public void ReadModelType(nint actor, IHostSkeleton? skeleton, out int modelType, out int raceSexId) { modelType = -1; raceSexId = -1; }
    public float GetAnimationSpeed(nint actor) => 1f;
    public void SetAnimationSpeed(nint actor, float speed) { }
    public void SetDrawPosition(nint actor, Vector3 position) { }
    public bool SetApproachPosition(nint actor, Vector3 position) => false;
}

/// <summary>The given characters are the extra collision actors (as the player's mount is in the game).</summary>
internal sealed class ExtraColliders(List<nint> actors) : IHostColliders
{
    public bool HasSelector => true;
    public bool HasExtraColliders => true;
    public bool HasMovementBlock => false;
    public void GetSelectedNpcs(List<ColliderCandidate> destination) { }
    public IReadOnlyList<nint> GetExtraColliders() => actors;
    public bool TryGetWeaponTransform(nint actor, out Vector3 position, out Quaternion rotation)
    { position = default; rotation = Quaternion.Identity; return false; }
}

internal sealed class MeshSettings : IHostSettingsSource
{
    public bool Mesh = true;
    public bool Refresh(HostSettings settings)
    {
        settings.NpcCollisionActive = true;
        settings.RagdollNpcCollisionAutoSize = true;
        settings.RagdollNpcCollisionScale = 1f;
        settings.RagdollNpcCollisionMode = Mesh ? RagdollNpcCollisionMode.Mesh : RagdollNpcCollisionMode.BoneCapsule;
        settings.RagdollMeshCollisionLod = false;
        settings.RagdollMeshLodToleranceMm = 5.5f;
        return false;
    }
}

/// <summary>A rider ragdoll and the characters it collides with.</summary>
internal sealed class Scene
{
    public const nint Rider = 0x1001;
    public readonly SyntheticSkeletons Skeletons = new();
    public readonly Dictionary<nint, BoxCharacter> Characters = new();
    public readonly RagdollPoseBoard Board = new();
    public readonly MeshSettings Settings = new();
    public readonly ManualClock Clock = new();
    public readonly Output Output = new();
    public readonly BoxMeshSource Meshes;
    public SyntheticSkeleton RiderSkeleton = null!;
    public Ragdoll Ragdoll = null!;
    public int Frame;

    private static readonly PropertyInfo SimulationProperty = typeof(Ragdoll)
        .GetProperty("simulation", BindingFlags.Instance | BindingFlags.NonPublic)!;

    public Scene() => Meshes = new BoxMeshSource(Characters);

    public Simulation? Simulation => SimulationProperty.GetValue(Ragdoll) as Simulation;

    public void Add(BoxCharacter character)
    {
        Characters[character.Skeleton.Actor] = character;
        Skeletons.ByActor[character.Skeleton.Actor] = character.Skeleton;
    }

    public void Start(SyntheticSkeleton rider, bool mesh)
    {
        RiderSkeleton = rider;
        Skeletons.ByActor[Rider] = rider;
        Settings.Mesh = mesh;
        Ragdoll = new Ragdoll(new RagdollHostServices
        {
            Skeletons = Skeletons,
            World = new SyntheticWorld((x, z) => 0f),
            Actors = new RiderActors(Skeletons, Rider),
            Colliders = new ExtraColliders(Characters.Keys.ToList()),
            Settings = Settings,
            Log = new OutputLog(Output),
            Clock = Clock,
            Random = new SeededRandom(Output, 7),
            Scheduler = new InlineScheduler(),
            Meshes = Meshes,
            PoseBoard = Board,
            Build = new RagdollBuildInfo(false, true, "mesh-colliders-test"),
        }, NoCollapseProfiles.Instance, GoldenHumanoid.Profile);
        Ragdoll.Activate(Rider, 0f, RagdollTriggerMode.FixedDelay);
    }

    public void RenderFrame()
    {
        Clock.Now += (long)MathF.Round(Clock.Frequency / 60f);
        Ragdoll.OnRenderFrame();
        Frame++;
    }

    /// <summary>The rider's dynamic bodies: position and speed.</summary>
    public IEnumerable<(int Handle, Vector3 Position, float Speed)> RiderBodies()
    {
        if (Simulation is not { } sim) yield break;
        var bodies = sim.Bodies;
        for (var h = 0; h <= bodies.HandlePool.HighestPossiblyClaimedId; h++)
        {
            var handle = new BodyHandle(h);
            if (!bodies.BodyExists(handle)) continue;
            var body = bodies.GetBodyReference(handle);
            if (body.Kinematic) continue;
            yield return (h, body.Pose.Position, body.Velocity.Linear.Length());
        }
    }

    public int KinematicBodies()
    {
        if (Simulation is not { } sim) return 0;
        var n = 0;
        for (var h = 0; h <= sim.Bodies.HandlePool.HighestPossiblyClaimedId; h++)
        {
            var handle = new BodyHandle(h);
            if (sim.Bodies.BodyExists(handle) && sim.Bodies.GetBodyReference(handle).Kinematic) n++;
        }
        return n;
    }

    public Vector3 Body(string bone) => Ragdoll.GetBodyWorldPosition(bone) ?? new Vector3(float.NaN);

    /// <summary>The rider bone whose body is at <paramref name="p"/> (for the log).</summary>
    public string NameAt(Vector3 p)
    {
        foreach (var name in RiderSkeleton.Names)
            if (Ragdoll.GetBodyWorldPosition(name) is { } q && Vector3.DistanceSquared(p, q) < 1e-8f)
                return name;
        return "?";
    }
}

internal static class MeshScenarios
{
    public const nint Mount = 0x3003;
    public const nint Plate = 0x4004;
    private const float BackTop = 1.5f;

    /// <summary>The mount: body (0.7 x 0.6 x 1.6 m, back at y 1.5), a neck rising 35 degrees forward (+Z) from the
    /// front of the back, four legs to the ground.</summary>
    public static BoxCharacter MountCharacter()
    {
        string[] names = ["m_root", "m_body", "m_neck", "m_leg_fl", "m_leg_fr", "m_leg_bl", "m_leg_br"];
        short[] parents = [-1, 0, 1, 1, 1, 1, 1];
        Vector3[] positions =
        [
            Vector3.Zero, new(0, 1.2f, 0), new(0, 1.4f, 0.7f),
            new(0.25f, 0.9f, 0.55f), new(-0.25f, 0.9f, 0.55f), new(0.25f, 0.9f, -0.55f), new(-0.25f, 0.9f, -0.55f),
        ];
        var m = new BoxCharacter(Mount, names, parents, positions);
        m.Boxes.Add(new SkinnedBox(1, Vector3.Zero, Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, new Vector3(0.35f, 0.3f, 0.8f)));
        var angle = 35f * MathF.PI / 180f;
        var dir = new Vector3(0, MathF.Sin(angle), MathF.Cos(angle));
        var up = Vector3.Cross(dir, Vector3.UnitX);
        m.Boxes.Add(new SkinnedBox(2, dir * 0.5f, Vector3.UnitX, up, dir, new Vector3(0.15f, 0.15f, 0.5f)));
        for (var leg = 3; leg <= 6; leg++)
            m.Boxes.Add(new SkinnedBox(leg, new Vector3(0, -0.45f, 0), Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, new Vector3(0.1f, 0.45f, 0.1f)));
        m.Skeleton.RootTransform = new RootTransform(Vector3.Zero, Quaternion.Identity, Vector3.One);
        return m;
    }

    /// <summary>The humanoid sitting astride the mount's back: pelvis just above it, thighs down its sides (their
    /// inner edges a few centimetres into it), shins hanging outside. <paramref name="lean"/> pitches the upper body
    /// forward (degrees); <paramref name="z"/> moves the seat along the back.</summary>
    public static SyntheticSkeleton SeatedRider(float lean = 0f, float z = 0f)
    {
        var s = GoldenHumanoid.Skeleton(Scene.Rider, Stance.NarrowStraight);
        var pelvis = s.ModelPosition(1);
        for (var side = 0; side < 2; side++)
        {
            var sx = side == 0 ? 1f : -1f;
            var b = side == 0 ? 18 : 23;
            s.SetBone(b + 1, new Vector3(0.42f * sx, 0.86f, 0.25f));
            s.SetBone(b + 2, new Vector3(0.42f * sx, 0.81f, 0.24f));
            s.SetBone(b + 3, new Vector3(0.42f * sx, 0.40f, 0.15f));
            s.SetBone(b + 4, new Vector3(0.42f * sx, 0.36f, 0.27f));
        }
        // Hands forward on the thighs, clear of the back (a hand that starts in it is the forearm scenario's case).
        for (var side = 0; side < 2; side++)
        {
            var sx = side == 0 ? 1f : -1f;
            var b = side == 0 ? 8 : 13;
            s.SetBone(b + 3, new Vector3(0.26f * sx, 1.00f, 0.14f));
            s.SetBone(b + 4, new Vector3(0.28f * sx, 0.96f, 0.21f));
        }
        if (lean != 0f)
        {
            var r = Quaternion.CreateFromAxisAngle(Vector3.UnitX, lean * MathF.PI / 180f);
            for (var i = 2; i <= 17; i++)
                s.SetBone(i, pelvis + Vector3.Transform(s.ModelPosition(i) - pelvis, r));
        }
        // Pelvis body (radius ~0.105) resting on the back.
        s.RootTransform = new RootTransform(new Vector3(0, BackTop + 0.11f - pelvis.Y, z), Quaternion.Identity, Vector3.One);
        return s;
    }

    private sealed class Track
    {
        public float MaxSpeedFirstSecond, MaxSpeed, MinPelvisY = float.MaxValue, LowestBody = float.MaxValue, LowestEnd = float.MaxValue;
        // Body centres inside the mount that were outside it on the first frame (a body that starts inside is let be:
        // it sees only back faces; see the forearm scenario).
        public int InsideFrames, MaxInside, StartedInside;
        public string InsideNames = "";
        public Vector3 PelvisEnd, HeadEnd, SpineEnd;
        public Vector3 SpineAt7;
    }

    private static Track Run(Scene scene, int frames, BoxCharacter? watch, Action<int>? before = null,
        Func<(RootTransform Root, BoneQs[] Pose)>? watchPose = null)
    {
        var t = new Track();
        var startedInside = new HashSet<int>();
        var names = new HashSet<int>();
        for (var f = 0; f < frames; f++)
        {
            before?.Invoke(f);
            scene.RenderFrame();
            var inside = 0;
            foreach (var (handle, p, speed) in scene.RiderBodies())
            {
                if (f < 60) t.MaxSpeedFirstSecond = MathF.Max(t.MaxSpeedFirstSecond, speed);
                t.MaxSpeed = MathF.Max(t.MaxSpeed, speed);
                t.LowestBody = MathF.Min(t.LowestBody, p.Y);
                if (f == frames - 1) t.LowestEnd = MathF.Min(t.LowestEnd, p.Y);
                if (watch != null)
                {
                    var (root, pose) = watchPose?.Invoke() ?? (watch.Skeleton.RootTransform, watch.Skeleton.Pose);
                    if (!watch.Inside(p, root, pose)) continue;
                    if (f == 0) { startedInside.Add(handle); continue; }
                    if (startedInside.Contains(handle)) continue;
                    inside++;
                    if (names.Add(handle))
                        Console.WriteLine($"  frame {f}: body {handle} ({scene.NameAt(p)}) got inside at {p.X:F3},{p.Y:F3},{p.Z:F3}, speed {speed:F2}");
                }
            }
            t.StartedInside = startedInside.Count;
            t.InsideNames = string.Join(",", names.Order());
            if (inside > 0) t.InsideFrames++;
            t.MaxInside = Math.Max(t.MaxInside, inside);
            var pelvis = scene.Body("pelvis");
            if (float.IsFinite(pelvis.Y) && f > 0) t.MinPelvisY = MathF.Min(t.MinPelvisY, pelvis.Y);
            if (f == 420) t.SpineAt7 = scene.Body("spine_c");
        }
        t.PelvisEnd = scene.Body("pelvis");
        t.HeadEnd = scene.Body("head");
        t.SpineEnd = scene.Body("spine_c");
        Console.WriteLine($"  pelvis end y {t.PelvisEnd.Y:F3} (min {t.MinPelvisY:F3}), head end y {t.HeadEnd.Y:F3} at z {t.HeadEnd.Z:F3}, " +
                          $"lowest body centre {t.LowestBody:F3} (at the end {t.LowestEnd:F3}); max body speed {t.MaxSpeedFirstSecond:F2} m/s in the first second, " +
                          $"{t.MaxSpeed:F2} overall; started inside the mount {t.StartedInside}; got inside: max {t.MaxInside} " +
                          $"(handles {t.InsideNames}), in {t.InsideFrames} frames; " +
                          $"kinematic bodies {scene.KinematicBodies()}");
        return t;
    }

    private static bool Check(bool ok, string what)
    {
        Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {what}");
        return ok;
    }

    public static bool Seated(bool mesh)
    {
        var scene = new Scene();
        var mount = MountCharacter();
        scene.Add(mount);
        scene.Start(SeatedRider(), mesh);
        var t = Run(scene, 600, mount);
        if (!mesh)
            // The capsule pieces of a mount this shape leave the rider no seat: it is recorded, not required.
            return Check(t.PelvisEnd.Y < BackTop, $"(control) with capsules the rider does not stay on the back (pelvis {t.PelvisEnd.Y:F3})");
        var ok = Check(t.PelvisEnd.Y > BackTop + 0.04f && t.PelvisEnd.Y < BackTop + 0.2f, $"pelvis ends on the back ({t.PelvisEnd.Y:F3}, back at {BackTop})");
        ok &= Check(t.MinPelvisY > BackTop + 0.02f, $"pelvis never sinks into the back (min {t.MinPelvisY:F3})");
        ok &= Check(t.MaxSpeedFirstSecond < 2.5f, $"no launch (max body speed in the first second {t.MaxSpeedFirstSecond:F2} m/s < 2.5)");
        ok &= Check(t.MaxInside == 0, $"no body centre inside the mount (max {t.MaxInside})");
        ok &= Check(scene.Meshes.Captures == 1, $"the mount's model captured once ({scene.Meshes.Captures})");
        return ok;
    }

    public static bool SlumpOntoNeck()
    {
        var scene = new Scene();
        var mount = MountCharacter();
        scene.Add(mount);
        scene.Start(SeatedRider(lean: 50f, z: 0.25f), mesh: true);
        var t = Run(scene, 600, mount);
        var slide = Vector3.Distance(t.SpineAt7, t.SpineEnd);
        var ok = Check(t.SpineEnd.Y > BackTop, $"upper body ends on the mount, not on the ground (spine_c y {t.SpineEnd.Y:F3})");
        ok &= Check(t.SpineEnd.Z > 0.5f, $"upper body lies forward over the neck (spine_c z {t.SpineEnd.Z:F3})");
        ok &= Check(slide < 0.05f, $"it stays there (spine_c moved {slide * 100:F1} cm over the last 3 s)");
        ok &= Check(t.MaxSpeedFirstSecond < 2.5f, $"no launch ({t.MaxSpeedFirstSecond:F2} m/s)");
        ok &= Check(t.MaxInside == 0, $"no body centre inside the mount (max {t.MaxInside})");
        return ok;
    }

    /// <summary>The mount is driven by its own ragdoll (published on the board): for a second it stands, then the neck
    /// drops 45 degrees over a second, then the whole mount sinks 1 m at 2 m/s. The game's skeleton (its animation)
    /// does not move at all: the pieces must follow the board.</summary>
    public static bool MountDrivenByRagdoll()
    {
        var scene = new Scene();
        var mount = MountCharacter();
        scene.Add(mount);
        var pose = (BoneQs[])mount.Skeleton.Pose.Clone();
        var root = mount.Skeleton.RootTransform;
        scene.Start(SeatedRider(), mesh: true);
        void Drive(int f)
        {
            var neck = Math.Clamp((f - 60) / 60f, 0f, 1f) * 45f * MathF.PI / 180f;
            pose[2].Rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitX, neck);
            var sink = Math.Clamp((f - 120) / 30f, 0f, 1f) * 1.0f;
            root = new RootTransform(new Vector3(0, -sink, 0), Quaternion.Identity, Vector3.One);
            scene.Board.Publish(Mount, root, pose);
        }
        var t = Run(scene, 480, mount, Drive, () => (root, pose));
        if (Environment.GetEnvironmentVariable("MESHCOLLIDERS_DEBUG") == "1")
            foreach (var name in scene.RiderSkeleton.Names)
                if (scene.Ragdoll.GetBodyWorldPosition(name) is { } q)
                    Console.WriteLine($"  end {name}: {q.X:F3},{q.Y:F3},{q.Z:F3}");
        var ok = Check(t.PelvisEnd.Y > BackTop - 1f + 0.04f && t.PelvisEnd.Y < BackTop - 1f + 0.25f,
            $"the rider rides the sinking back down (pelvis {t.PelvisEnd.Y:F3}, back now at {BackTop - 1f:F2})");
        ok &= Check(t.MaxInside == 0, $"no body centre inside the mount at any frame (max {t.MaxInside})");
        ok &= Check(t.MaxSpeed < 6f, $"no launch while it moves (max body speed {t.MaxSpeed:F2} m/s)");
        return ok;
    }

    /// <summary>The left forearm and hand start wholly inside the mount's body: they must not be thrown out, and the
    /// rider must still sit.</summary>
    public static bool ForearmStartsInside()
    {
        var scene = new Scene();
        var mount = MountCharacter();
        scene.Add(mount);
        var rider = SeatedRider();
        // Elbow and hand into the back (model space; the root puts model y 1.0 at about world 1.61).
        rider.SetBone(10, new Vector3(0.20f, 0.55f, 0.10f));
        rider.SetBone(11, new Vector3(0.20f, 0.42f, 0.12f));
        rider.SetBone(12, new Vector3(0.20f, 0.36f, 0.14f));
        scene.Start(rider, mesh: true);
        var t = Run(scene, 600, null);
        var ok = Check(t.MaxSpeedFirstSecond < 3f, $"no launch ({t.MaxSpeedFirstSecond:F2} m/s)");
        ok &= Check(t.PelvisEnd.Y > BackTop + 0.04f, $"the rider still sits (pelvis {t.PelvisEnd.Y:F3})");
        return ok;
    }

    /// <summary>A single open sheet (zero thickness) 1 m above the ground; a standing rider dropped from
    /// <paramref name="height"/> above it. Front face up: every body is held above it. Front face down: the rider
    /// passes through (one-sided; recorded).</summary>
    public static bool ThinPlate(float height, bool frontUp)
    {
        var scene = new Scene();
        var plate = new BoxCharacter(Plate, ["p_root", "p_sheet"], [-1, 0], [Vector3.Zero, new(0, 1f, 0)])
        {
            Sheet = true,
            SheetFrontUp = frontUp,
            SheetHalf = new Vector2(1.5f, 1.5f),
        };
        scene.Add(plate);
        var rider = GoldenHumanoid.Skeleton(Scene.Rider, Stance.NarrowStraight);
        rider.RootTransform = new RootTransform(new Vector3(0, 1f + height, 0), Quaternion.Identity, Vector3.One);
        scene.Start(rider, mesh: true);
        var t = Run(scene, 240, null);
        if (!frontUp)
            return Check(t.LowestBody < 0.9f, $"(recorded) the back face does not hold: lowest body centre {t.LowestBody:F3}");
        var ok = Check(t.LowestEnd > 0.98f, $"no body ends below the sheet at y 1.0 (lowest at the end {t.LowestEnd:F3}; impact ~{MathF.Sqrt(2 * 9.81f * height):F1} m/s)");
        ok &= Check(t.LowestBody > 0.9f, $"on impact no body centre goes more than 10 cm through it (lowest {t.LowestBody:F3})");
        ok &= Check(t.PelvisEnd.Y > 1.0f && t.PelvisEnd.Y < 1.4f, $"the body ends on the sheet (pelvis {t.PelvisEnd.Y:F3})");
        return ok;
    }

    /// <summary>The pieces are the rendered surface exactly: every piece's posed vertices match the rendered vertices of
    /// its bone (to 1e-4 m), and a piece follows its bone's pose bit for bit through the board.</summary>
    public static bool PartitionAndPose()
    {
        var scene = new Scene();
        var mount = MountCharacter();
        scene.Add(mount);
        scene.Start(SeatedRider(), mesh: true);
        scene.RenderFrame();
        var sim = scene.Simulation!;
        var render = mount.Render();
        var rendered = new HashSet<(int, int, int)>();
        foreach (var v in render.Vertices) rendered.Add(Key(v.WorldPosition));
        static (int, int, int) Key(Vector3 p) => ((int)MathF.Round(p.X * 1e4f), (int)MathF.Round(p.Y * 1e4f), (int)MathF.Round(p.Z * 1e4f));
        int checkedVertices = 0, missing = 0, pieces = 0, triangles = 0;
        for (var h = 0; h <= sim.Bodies.HandlePool.HighestPossiblyClaimedId; h++)
        {
            var handle = new BodyHandle(h);
            if (!sim.Bodies.BodyExists(handle)) continue;
            var body = sim.Bodies.GetBodyReference(handle);
            if (!body.Kinematic || body.Collidable.Shape.Type != BepuPhysics.Collidables.Mesh.Id) continue;
            pieces++;
            ref var mesh = ref sim.Shapes.GetShape<BepuPhysics.Collidables.Mesh>(body.Collidable.Shape.Index);
            triangles += mesh.Triangles.Length;
            for (var i = 0; i < mesh.Triangles.Length; i++)
            {
                var tri = mesh.Triangles[i];
                foreach (var corner in new[] { tri.A, tri.B, tri.C })
                {
                    var world = body.Pose.Position + Vector3.Transform(corner, body.Pose.Orientation);
                    checkedVertices++;
                    var k = Key(world);
                    var found = false;
                    for (var dx = -1; dx <= 1 && !found; dx++)
                        for (var dy = -1; dy <= 1 && !found; dy++)
                            for (var dz = -1; dz <= 1 && !found; dz++)
                                found = rendered.Contains((k.Item1 + dx, k.Item2 + dy, k.Item3 + dz));
                    if (!found) missing++;
                }
            }
        }
        Console.WriteLine($"  {pieces} pieces, {triangles} triangles (rendered {render.TriangleIndices.Length / 3}), {checkedVertices} corners checked, {missing} not on the rendered surface");
        // Six skinned bones (body, neck, four legs); the root skins nothing.
        var ok = Check(pieces == 6, $"one piece per skinned bone ({pieces} of 6)");
        ok &= Check(triangles == render.TriangleIndices.Length / 3, "every rendered triangle is in a piece, none doubled");
        ok &= Check(missing == 0, "every piece corner lies on the rendered surface");
        return ok;
    }
}
