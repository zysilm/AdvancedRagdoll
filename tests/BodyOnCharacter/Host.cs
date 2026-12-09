// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The host of the body-on-character test. Real game skeletons (read from the .sklb with
// the hull-fit test's reader), an enemy animated by a synthesized idle, the ragdoll as the local player, the enemy as the
// one combat target (the plugin passes its combat targets as collider candidates), and for exact character collision
// the enemy's real model decoded with the plugin's capture decoder.
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Reflection;
using System.Runtime.Loader;
using System.Threading.Tasks;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.MeshVolume;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.Tests;
using CombatSimulator.Animation;
using Lumina;

/// <summary>The host files of the contact golden test write into this; warnings and errors are kept.</summary>
internal sealed class Output
{
    public readonly List<string> Lines = new();
    public bool Echo;
    public void Line(string line)
    {
        if (line.StartsWith("RW", StringComparison.Ordinal) || line.StartsWith("RE", StringComparison.Ordinal) ||
            line.Contains("MeshColliders:", StringComparison.Ordinal) || line.Contains("bone collision", StringComparison.Ordinal) ||
            line.Contains("guidance", StringComparison.OrdinalIgnoreCase))
        {
            Lines.Add(line);
            if (Echo) Console.WriteLine("    " + line);
        }
    }
    public static string F(float v) => BitConverter.SingleToUInt32Bits(v).ToString("X8");
    public static string V(Vector3 v) => $"{F(v.X)},{F(v.Y)},{F(v.Z)}";
    public static string Q(Quaternion q) => $"{F(q.X)},{F(q.Y)},{F(q.Z)},{F(q.W)}";
}

/// <summary>The installed game, read with Lumina; models through the plugin's validated raw parser (by reflection on
/// the built plugin, as the hull-fit test does: Lumina's own MdlFile rejects about half of the monster models).</summary>
internal static class GameFiles
{
    public static GameData Game = null!;
    private static MethodInfo? parse;

    public static void Init(string sqpack)
    {
        Game = new GameData(sqpack);
        var pluginDirectory = "C:/PROJECT/FFXIV-CombatSimulator/CombatSimulator/bin/Release";
        var devDirectory = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), "XIVLauncher/addon/Hooks/dev");
        AssemblyLoadContext.Default.Resolving += (_, name) =>
        {
            foreach (var directory in new[] { pluginDirectory, devDirectory })
            {
                var file = Path.Combine(directory, name.Name + ".dll");
                if (File.Exists(file)) return AssemblyLoadContext.Default.LoadFromAssemblyPath(file);
            }
            return null;
        };
        var pluginFile = Path.Combine(pluginDirectory, "CombatSimulator.dll");
        if (!File.Exists(pluginFile)) return;
        var plugin = AssemblyLoadContext.Default.LoadFromAssemblyPath(pluginFile);
        parse = plugin.GetType("CombatSimulator.Animation.RagdollController", true)!
            .GetMethod("TryReadModelGeometryData", BindingFlags.NonPublic | BindingFlags.Static);
    }

    public static Skeleton ReadSkeleton(string path) => Skeleton.Read(Game.GetFile(path)?.Data ?? throw new FileNotFoundException(path));

    public static ModelGeometryData? ReadModel(string path)
    {
        var bytes = Game.GetFile(path)?.Data;
        if (bytes == null || parse == null) return null;
        object?[] parameters = { bytes, null };
        if (!(bool)parse.Invoke(null, parameters)!) return null;
        var source = parameters[1]!;
        var data = new ModelGeometryData();
        foreach (var field in typeof(ModelGeometryData).GetFields())
            field.SetValue(data, source.GetType().GetField(field.Name)!.GetValue(source));
        return data;
    }
}

/// <summary>A game skeleton for the ragdoll: bone names, parents and a model-space pose with rotations.</summary>
internal sealed class RealSkeleton : IHostSkeleton
{
    public RealSkeleton(nint actor, string[] names, int[] parents)
    {
        Actor = actor;
        Names = names;
        Parents = parents.Select(p => (short)p).ToArray();
        Pose = new BoneQs[names.Length];
    }

    public readonly string[] Names;
    public readonly short[] Parents;
    public readonly BoneQs[] Pose;
    public RootTransform RootTransform = new(Vector3.Zero, Quaternion.Identity, Vector3.One);

    public void SetModel(int i, Matrix4x4 model)
    {
        Matrix4x4.Decompose(model, out _, out var rotation, out var translation);
        Pose[i] = new BoneQs
        {
            Translation = new Vector4(translation, 0f),
            Rotation = Quaternion.Normalize(rotation),
            Scale = new Vector4(1f, 1f, 1f, 0f),
        };
    }

    public void SetModel(int i, Vector3 position, Quaternion rotation) => Pose[i] = new BoneQs
    {
        Translation = new Vector4(position, 0f),
        Rotation = Quaternion.Normalize(rotation),
        Scale = new Vector4(1f, 1f, 1f, 0f),
    };

    public Vector3 ModelPosition(int i) => new(Pose[i].Translation.X, Pose[i].Translation.Y, Pose[i].Translation.Z);
    public int Index(string name) => Array.IndexOf(Names, name);

    public nint Actor { get; }
    public nint DrawIdentity => Actor + 1;
    public int BoneCount => Pose.Length;
    public int ParentCount => Parents.Length;
    public Span<BoneQs> ModelPose => Pose;
    public short Parent(int bone) => Parents[bone];
    public int BoneNameCount => Names.Length;
    public string? BoneName(int bone) => Names[bone];
    public ReadOnlySpan<BoneQs> ReferencePose => ReadOnlySpan<BoneQs>.Empty;
    public bool HasRoot => true;
    public RootTransform Root => RootTransform;
    public bool TryGetDominantAnimation(out RagdollAnimationSample sample) { sample = default; return false; }
    public int PartCount => 1;
    public bool PartAvailable(int part) => part == 0;
    public bool PartHasPose(int part) => part == 0;
    public bool PartInSync(int part) => true;
    public nint PartIdentity(int part) => part == 0 ? Actor + 2 : 0;
    public nint PartPoseIdentity(int part) => part == 0 ? Actor + 3 : 0;
    public Span<BoneQs> PartModelPose(int part) => part == 0 ? Pose : Span<BoneQs>.Empty;
    public int PartModelPoseLength(int part) => part == 0 ? Pose.Length : 0;
    public int PartBoneNameCount(int part) => part == 0 ? Names.Length : 0;
    public string? PartBoneName(int part, int bone) => part == 0 ? Names[bone] : null;
    public int PartParentCount(int part) => part == 0 ? Parents.Length : 0;
    public short PartParent(int part, int bone) => part == 0 ? Parents[bone] : (short)-1;
    public ReadOnlySpan<BoneQs> PartReferencePose(int part) => ReadOnlySpan<BoneQs>.Empty;
    public int PartReferenceCount(int part) => 0;
    public int PartConnectedBone(int part) => -1;
    public int PartConnectedParentBone(int part) => -1;
    public void ResyncPartModelPose(int part) { }
}

internal sealed class SceneSkeletons : IHostSkeletonSource
{
    public readonly Dictionary<nint, RealSkeleton> ByActor = new();
    public IHostSkeleton? TryGetSkeleton(nint actor, PosePurpose site = PosePurpose.Other) =>
        ByActor.TryGetValue(actor, out var s) ? s : null;
    public Vector3? GetBoneWorldPosition(nint actor, string boneName)
    {
        if (!ByActor.TryGetValue(actor, out var s)) return null;
        var i = s.Index(boneName);
        if (i < 0) return null;
        var r = s.RootTransform;
        return r.Position + Vector3.Transform(s.ModelPosition(i) * r.Scale, r.Rotation);
    }
}

/// <summary>The ragdoll is the local player (object index 0, the only ragdoll that gets exact character collision);
/// the enemy is an NPC with its draw scale.</summary>
internal sealed class SceneActors(SceneSkeletons skeletons, nint player) : IHostActors
{
    public bool GameRunning => true;
    public nint LocalPlayer => player;
    public bool IsAlive(nint actor, uint entityId) => true;
    public Vector3 GetPosition(nint actor, ActorSite site) =>
        skeletons.ByActor.TryGetValue(actor, out var s) ? s.RootTransform.Position : Vector3.Zero;
    public float GetFacing(nint actor, ActorSite site)
    {
        if (!skeletons.ByActor.TryGetValue(actor, out var s)) return 0f;
        var f = Vector3.Transform(Vector3.UnitZ, s.RootTransform.Rotation);
        return MathF.Atan2(f.X, f.Z);
    }
    public uint GetEntityId(nint actor) => (uint)actor;
    public ulong GetGameObjectId(nint actor) => (ulong)actor;
    public int GetObjectIndex(nint actor) => actor == player ? 0 : 1;
    public bool TryGetDrawScale(nint actor, out Vector3 scale)
    {
        scale = Vector3.One;
        if (actor == player || !skeletons.ByActor.TryGetValue(actor, out var s)) return false;
        scale = s.RootTransform.Scale;
        return true;
    }
    public void ReadAppearance(nint actor, Span<byte> customize, out int modelCharaId) { customize.Clear(); modelCharaId = 0; }
    public void ReadModelType(nint actor, IHostSkeleton? skeleton, out int modelType, out int raceSexId) { modelType = -1; raceSexId = -1; }
    public float GetAnimationSpeed(nint actor) => 1f;
    public void SetAnimationSpeed(nint actor, float speed) { }
    public void SetDrawPosition(nint actor, Vector3 position) { }
    public bool SetApproachPosition(nint actor, Vector3 position) => false;
}

/// <summary>The enemy is the one combat target (the plugin's collider candidates are its combat targets).</summary>
internal sealed class SceneColliders(List<ColliderCandidate> targets) : IHostColliders
{
    public bool HasSelector => true;
    public bool HasExtraColliders => false;
    public bool HasMovementBlock => false;
    public void GetSelectedNpcs(List<ColliderCandidate> destination) { destination.Clear(); destination.AddRange(targets); }
    public IReadOnlyList<nint> GetExtraColliders() => Array.Empty<nint>();
    public bool TryGetWeaponTransform(nint actor, out Vector3 position, out Quaternion rotation)
    { position = default; rotation = Quaternion.Identity; return false; }
}

/// <summary>The user's ragdoll settings that bear on this (from their CombatSimulator.json): character collision on,
/// auto size, the collision mode under test, guidance mode Auto, anatomical ROM off, exact ground on (no triangles
/// offline, so the plane), terrain detection extended. Hair off (no hair skeleton offline), mesh LOD off (no LOD
/// worker offline; the user has it on with 5.5 mm tolerance).</summary>
internal sealed class SceneSettings : IHostSettingsSource
{
    public bool Mesh;
    public bool Refresh(HostSettings s)
    {
        s.NpcCollisionActive = true;
        s.RagdollNpcCollisionAutoSize = true;
        s.RagdollNpcCollisionScale = 0.0001f;
        s.RagdollNpcCollisionMode = Mesh ? RagdollNpcCollisionMode.Mesh : RagdollNpcCollisionMode.BoneCapsule;
        s.RagdollMeshCollisionLod = false;
        s.RagdollMeshLodToleranceMm = 5.5f;
        s.RagdollAnatomicalRom = false;
        s.RagdollExactGroundCollision = true;
        s.ExtendTerrainDetection = true;
        s.RagdollHairPhysics = false;
        s.RagdollMeshVolumes = false;
        s.GuidedCollapse = new GuidedCollapseOptions { TensionProfile = RagdollTensionProfile.Auto };
        return false;
    }
}

/// <summary>The enemy's model as the game's capture would hand it over: the real .mdl (LOD 0, every attribute) skinned
/// to the enemy's current pose with the plugin's decoder.</summary>
internal sealed class EnemyMeshSource(Dictionary<nint, EnemyRig> enemies) : IMeshSource
{
    public int Captures;
    public nint ModelIdentity(nint actor) => actor + 7;
    public FrozenMeshGeometryCache? ProvideBodySurface(nint actor, BodySurfaceUse use, Func<FrozenMeshGeometryCache?> capture)
        => use == BodySurfaceUse.CharacterCollider && enemies.ContainsKey(actor) ? capture() : null;
    public RenderedGeometrySnapshot CaptureRenderedGeometry(nint actor, IHostSkeleton skeleton)
    {
        Captures++;
        return enemies.TryGetValue(actor, out var e) ? e.Render() : new RenderedGeometrySnapshot();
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
