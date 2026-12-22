// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// Soft tissue: it returns to the skeleton's reference pose whatever pose it was handed over in, keeps it against gravity
// on every side and after a lift, and is flattened by the ground when the body lies on it, and only then.
using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Linq;
using System.Numerics;
using System.Reflection;
using System.Threading.Tasks;
using AdvancedRagdoll;
using AdvancedRagdoll.Hair;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.MeshVolume;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;
using BepuPhysics;

var failed = 0;
void Check(bool ok, string what)
{
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}");
    if (!ok) failed++;
}

const float Down = MathF.PI / 2f;
foreach (var (name, pitch) in new[] { ("face down", Down), ("on the back", -Down) })
{
    using var body = new SoftBody(pitch, start: 25f, withReference: true);
    body.Run(2);
    Check(body.Angle is > 18f and < 30f, $"{name}: starts from the pose it was handed over in ({body.Angle:F1} deg)");
    var worst = body.Run(20);
    Check(worst < 35f, $"{name}: eases to its rest shape without being thrown past the start ({worst:F1} deg at most)");
    body.Run(280);
    Check(body.Angle < 7f, $"{name}: rests in the reference shape ({body.Angle:F1} deg)");
    var scale = body.Scale;
    if (pitch > 0f)
    {
        Check(scale.Z is > 0.65f and < 0.9f && scale.X > scale.Y && scale.X is > 1.15f and < 1.35f,
            $"{name}: flat along the ground's normal, wider across ({scale})");
        Check(MathF.Abs(scale.X * scale.Y * scale.Z - 1f) < 0.03f, $"{name}: keeps its volume ({scale.X * scale.Y * scale.Z:F3})");
        Check(body.Apart > 0.145f, $"{name}: the two sides part ({body.Apart * 100f:F1} cm, 14 at rest)");
        Check(body.Angle < 7f, $"{name}: lies level ({body.Angle:F1} deg)");
        var before = scale.Z;
        body.Run(60);
        Check(MathF.Abs(body.Scale.Z - before) < 0.01f, $"{name}: the flattening holds still and does not add up ({before:F3} -> {body.Scale.Z:F3})");
        body.Lift(3f);
        body.Run(30);
        Check(body.Scale.Z > 0.98f, $"{name}: full again half a second after it is lifted ({body.Scale.Z:F3})");
        Check(body.Angle < 12f, $"{name}: keeps its shape in the air ({body.Angle:F1} deg)");
        body.Run(200);
        Check(body.Scale.Z < 0.9f, $"{name}: flat again when it is back down ({body.Scale.Z:F3})");
        body.Ragdoll.Deactivate();
        Check(body.Scale == Vector3.One && MathF.Abs(body.Apart - 0.14f) < 0.001f, $"{name}: the skeleton is handed back without it ({body.Scale}, {body.Apart * 100f:F1} cm)");
    }
    else
        Check(scale == Vector3.One, $"{name}: not flattened ({scale})");
}
using (var body = new SoftBody(Down, start: 25f, withReference: false))
{
    body.Run(300);
    Check(body.Angle > 18f, $"no reference pose: keeps the pose it was handed over in ({body.Angle:F1} deg)");
}
Console.WriteLine(failed == 0 ? "PASS" : $"FAIL: {failed} check(s)");
return failed == 0 ? 0 : 1;

/// <summary>What Host.cs writes its log and draws to.</summary>
internal sealed class Output
{
    public void Line(string line)
    {
        if (line.StartsWith("RE") || line.StartsWith("RW")) Console.WriteLine("     " + line);
    }
}

/// <summary>The synthetic humanoid with two soft bodies on its upper trunk, lying just above flat ground.</summary>
internal sealed class SoftBody : IDisposable, IHostSkeletonSource
{
    private const nint Actor = 0x1001;
    private readonly PosedSkeleton skeleton;
    private readonly ManualClock clock = new();
    private readonly int tissue, trunk;
    public readonly Ragdoll Ragdoll;

    public SoftBody(float pitch, float start, bool withReference)
    {
        var plain = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
        trunk = Array.IndexOf(plain.Names, "spine_c");
        tissue = plain.Names.Length;
        var at = plain.Pose[trunk].Translation;
        var positions = plain.Pose.Select(b => new Vector3(b.Translation.X, b.Translation.Y, b.Translation.Z))
            .Append(new Vector3(0.07f, at.Y + 0.05f, 0.01f)).Append(new Vector3(-0.07f, at.Y + 0.05f, 0.01f)).ToArray();
        skeleton = new PosedSkeleton(new SyntheticSkeleton(Actor, plain.Names.Append("breast_l").Append("breast_r").ToArray(),
            plain.Parents.Append((short)trunk).Append((short)trunk).ToArray(), positions), withReference);
        for (var i = tissue; i < tissue + 2; i++)
            skeleton.Inner.Pose[i].Rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitX, start * MathF.PI / 180f);
        var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitX, pitch);
        skeleton.Inner.RootTransform = new RootTransform(new Vector3(0f, 0.25f, 0f), turn, Vector3.One);

        Ragdoll = new Ragdoll(new RagdollHostServices
        {
            Skeletons = this, World = new SyntheticWorld((_, _) => 0f), Actors = new HumanActors(), Colliders = new NoColliders(),
            Settings = new SyntheticSettings(), Log = new OutputLog(new Output()), Clock = clock,
            Random = new SeededRandom(new Output(), 1), Scheduler = new InlineScheduler(), Meshes = new TrunkFit(),
            Build = new RagdollBuildInfo(false, true, "test"),
        }, new ProfileBook(), Profile());
        Ragdoll.Activate(Actor, 0f, RagdollTriggerMode.FixedDelay);
    }

    /// <summary>Degrees between the tissue and its reference shape on the trunk.</summary>
    public float Angle
    {
        get
        {
            var pose = skeleton.Inner.Pose;
            var q = Quaternion.Normalize(Quaternion.Inverse(pose[trunk].Rotation) * pose[tissue].Rotation);
            return 2f * MathF.Acos(Math.Clamp(MathF.Abs(q.W), 0f, 1f)) * 180f / MathF.PI;
        }
    }

    /// <summary>Distance between the two soft bodies' bones.</summary>
    public float Apart
    {
        get
        {
            var d = skeleton.Inner.Pose[tissue].Translation - skeleton.Inner.Pose[tissue + 1].Translation;
            return new Vector3(d.X, d.Y, d.Z).Length();
        }
    }

    public Vector3 Scale => new(skeleton.Inner.Pose[tissue].Scale.X, skeleton.Inner.Pose[tissue].Scale.Y, skeleton.Inner.Pose[tissue].Scale.Z);

    /// <summary>Renders frames; returns the largest <see cref="Angle"/> seen.</summary>
    public float Run(int frames)
    {
        var worst = 0f;
        for (var i = 0; i < frames; i++)
        {
            clock.Now += clock.Frequency / 60;
            Ragdoll.OnRenderFrame();
            worst = MathF.Max(worst, Angle);
        }
        return worst;
    }

    public void Lift(float height)
    {
        var simulation = (Simulation)typeof(Ragdoll).GetProperty("simulation", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(Ragdoll)!;
        for (var h = 0; h <= simulation.Bodies.HandlePool.HighestPossiblyClaimedId; h++)
            if (simulation.Bodies.BodyExists(new BodyHandle(h)))
            {
                var body = simulation.Bodies.GetBodyReference(new BodyHandle(h));
                body.Awake = true;
                body.Pose.Position.Y += height;
            }
    }

    public IHostSkeleton? TryGetSkeleton(nint actor, PosePurpose site = PosePurpose.Other) => actor == Actor ? skeleton : null;
    public Vector3? GetBoneWorldPosition(nint actor, string boneName) => null;
    public void Dispose() => Ragdoll.Dispose();

    // The golden test's profile with the two soft bodies added.
    private static SkeletonProfile Profile()
    {
        var profile = (SkeletonProfile)typeof(object).GetMethod("MemberwiseClone", BindingFlags.Instance | BindingFlags.NonPublic)!
            .Invoke(GoldenHumanoid.Profile, null)!;
        typeof(SkeletonProfile).GetProperty(nameof(SkeletonProfile.BoneDefinitions), BindingFlags.Instance | BindingFlags.NonPublic)!.SetValue(profile,
            profile.BoneDefinitions.AddRange(new[] { "breast_l", "breast_r" }.Select(name => new SkeletonBoneDefinition
            {
                Name = name, SkeletonParent = "spine_c", CapsuleRadius = 0.06f, CapsuleHalfLength = 0.045f, Mass = 0.1f,
                SwingLimit = 0.25f, SoftBody = true,
            })));
        return profile;
    }
}

/// <summary>The synthetic skeleton with a reference pose: the pose it stands in, its soft tissue undeflected.</summary>
internal sealed class PosedSkeleton(SyntheticSkeleton inner, bool withReference) : IHostSkeleton
{
    public readonly SyntheticSkeleton Inner = inner;
    private readonly BoneQs[] reference = withReference ? Local(inner) : Array.Empty<BoneQs>();

    private static BoneQs[] Local(SyntheticSkeleton s)
    {
        var local = (BoneQs[])s.Pose.Clone();
        for (var i = 0; i < local.Length; i++)
            if (s.Parents[i] >= 0) local[i].Translation = s.Pose[i].Translation - s.Pose[s.Parents[i]].Translation;
        return local;
    }

    public ReadOnlySpan<BoneQs> ReferencePose => reference;
    public nint Actor => Inner.Actor;
    public nint DrawIdentity => Inner.DrawIdentity;
    public int BoneCount => Inner.BoneCount;
    public int ParentCount => Inner.ParentCount;
    public Span<BoneQs> ModelPose => Inner.ModelPose;
    public short Parent(int bone) => Inner.Parent(bone);
    public int BoneNameCount => Inner.BoneNameCount;
    public string? BoneName(int bone) => Inner.BoneName(bone);
    public bool HasRoot => true;
    public RootTransform Root => Inner.Root;
    public bool TryGetDominantAnimation(out RagdollAnimationSample sample) => Inner.TryGetDominantAnimation(out sample);
    public int PartCount => Inner.PartCount;
    public bool PartAvailable(int part) => Inner.PartAvailable(part);
    public bool PartHasPose(int part) => Inner.PartHasPose(part);
    public bool PartInSync(int part) => Inner.PartInSync(part);
    public nint PartIdentity(int part) => Inner.PartIdentity(part);
    public nint PartPoseIdentity(int part) => Inner.PartPoseIdentity(part);
    public Span<BoneQs> PartModelPose(int part) => Inner.PartModelPose(part);
    public int PartModelPoseLength(int part) => Inner.PartModelPoseLength(part);
    public int PartBoneNameCount(int part) => Inner.PartBoneNameCount(part);
    public string? PartBoneName(int part, int bone) => Inner.PartBoneName(part, bone);
    public int PartParentCount(int part) => Inner.PartParentCount(part);
    public short PartParent(int part, int bone) => Inner.PartParent(part, bone);
    public ReadOnlySpan<BoneQs> PartReferencePose(int part) => part == 0 ? reference : ReadOnlySpan<BoneQs>.Empty;
    public int PartReferenceCount(int part) => part == 0 ? reference.Length : 0;
    public int PartConnectedBone(int part) => -1;
    public int PartConnectedParentBone(int part) => -1;
    public void ResyncPartModelPose(int part) { }
}

/// <summary>One human (hull fits are made for humans only).</summary>
internal sealed class HumanActors : IHostActors
{
    public bool GameRunning => true;
    public nint LocalPlayer => 0;
    public bool IsAlive(nint actor, uint entityId) => true;
    public Vector3 GetPosition(nint actor, ActorSite site) => Vector3.Zero;
    public float GetFacing(nint actor, ActorSite site) => 0f;
    public uint GetEntityId(nint actor) => (uint)actor;
    public ulong GetGameObjectId(nint actor) => (ulong)actor;
    public int GetObjectIndex(nint actor) => 1;
    public bool TryGetDrawScale(nint actor, out Vector3 scale) { scale = Vector3.One; return false; }
    public void ReadAppearance(nint actor, Span<byte> customize, out int modelCharaId) { customize.Clear(); customize[0] = 1; modelCharaId = 0; }
    public void ReadModelType(nint actor, IHostSkeleton? skeleton, out int modelType, out int raceSexId) { modelType = -1; raceSexId = -1; }
    public float GetAnimationSpeed(nint actor) => 1f;
    public void SetAnimationSpeed(nint actor, float speed) { }
    public void SetDrawPosition(nint actor, Vector3 position) { }
    public bool SetApproachPosition(nint actor, Vector3 position) => false;
}

/// <summary>A box hull on the upper trunk whose soft tissue reaches 3 cm past it.</summary>
internal sealed class TrunkFit : IMeshSource
{
    public nint ModelIdentity(nint actor) => 0;
    public FrozenMeshGeometryCache? ProvideBodySurface(nint actor, BodySurfaceUse use, Func<FrozenMeshGeometryCache?> capture) => null;
    public RenderedGeometrySnapshot CaptureRenderedGeometry(nint actor, IHostSkeleton skeleton) => new();
    public void ConfigureLod(FrozenMeshGeometryCache cache, bool enabled, float tolerance) { }
    public bool PollLod(FrozenMeshGeometryCache cache, out Exception? error) { error = null; return false; }
    public bool TryCreateLod(FrozenMeshGeometryCache cache, CachedLodUse use, string bone, BodyMeshGeometry local,
        out MeshCollisionLodResult lod) { lod = null!; return false; }
    public bool TryGetCollisionGeometry(FrozenMeshGeometryCache cache, string bone, out BodyMeshGeometry local)
        => cache.TryGetSurfaceGeometry(bone, out local);
    public Task<Ragdoll.StructuralFitResult>? StartStructuralFit(nint actor, IHostSkeleton skeleton)
    {
        var corners = new List<Vector3>();
        foreach (var x in new[] { -0.11f, 0.11f }) foreach (var y in new[] { 0f, 0.17f }) foreach (var z in new[] { -0.1f, 0.1f })
            corners.Add(new Vector3(x, y, z));
        var fit = new StructuralMeshFitter.Fit
        {
            RadiusX = 0.11f, RadiusZ = 0.1f, HalfLength = 0.085f, CenterBoneLocal = new Vector3(0f, 0.085f, 0f),
            AxisBoneLocal = Vector3.UnitY, UseBox = true, HullPoints = corners.ToArray(), SoftGive = 0.03f,
        };
        return Task.FromResult(new Ragdoll.StructuralFitResult(new Dictionary<string, StructuralMeshFitter.Fit> { ["spine_c"] = fit }, "test"));
    }
    public Dictionary<int, Ragdoll.SoftTissueMeshFit> SoftTissueFits(nint actor, IHostSkeleton skeleton,
        HashSet<int> candidates, bool verboseLog) => new();
    public void PollHairMesh() { }
    public HairMeshBinding? HairMesh => null;
    public bool TakeHairMeshRebuild() => false;
    public WeaponMeshGeometry? BuildWeaponMesh(nint weaponModel, bool verboseLog) => null;
}
