// This Source Code Form is subject to the Mozilla Public License, v. 2.0.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using AdvancedRagdoll.MeshVolume;
using AdvancedRagdoll.Hosting;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    // The cached body surfaces this controller carries over activations (read for the recording; the replay restores
    // them through MeshVolumes.RestoreCarried).
    private FrozenMeshGeometryCache? frozenMeshCache => meshVolumes.FrozenMeshCache;
    private nint frozenMeshActor => meshVolumes.FrozenMeshActor;
    private uint frozenMeshEntity => meshVolumes.FrozenMeshEntity;
    private int observedMeshCacheRevision => meshVolumes.ObservedMeshCacheRevision;
    private int activeMeshCacheRevision => meshVolumes.ActiveMeshCacheRevision;
    private bool observedMeshEnabled => meshVolumes.ObservedMeshEnabled;
    private bool cachedMeshLodEnabled => meshVolumes.CachedMeshLodEnabled;
    private float cachedMeshLodTolerance => meshVolumes.CachedMeshLodTolerance;
    private long nextMeshCacheAttempt => meshVolumes.NextMeshCacheAttempt;
    private Dictionary<nint, (uint Entity, nint Draw, FrozenMeshGeometryCache? Cache)> weaponContactMeshes => meshVolumes.WeaponContactMeshes;
    private List<nint> weaponContactMeshOrder => meshVolumes.WeaponContactMeshOrder;

    private sealed partial class MeshVolumes
    {
        private FrozenMeshGeometryCache? frozenMeshCache;
        private nint frozenMeshActor;
        private uint frozenMeshEntity;
        private int observedMeshCacheRevision = -1;
        private bool observedMeshEnabled, cachedMeshLodEnabled;
        private float cachedMeshLodTolerance;
        private long nextMeshCacheAttempt;

        // Other actors' surfaces for weapon contacts only. A failed capture is kept as null so a
        // non-humanoid or unreadable model is not retried on every weapon drop.
        private const int MaxWeaponContactMeshes = 8;
        private readonly Dictionary<nint, (uint Entity, nint Draw, FrozenMeshGeometryCache? Cache)> weaponContactMeshes = new();
        private readonly List<nint> weaponContactMeshOrder = new();

        // What the recording writes of the carried surfaces (format version 3).
        internal FrozenMeshGeometryCache? FrozenMeshCache => frozenMeshCache;
        internal nint FrozenMeshActor => frozenMeshActor;
        internal uint FrozenMeshEntity => frozenMeshEntity;
        internal int ObservedMeshCacheRevision => observedMeshCacheRevision;
        internal bool ObservedMeshEnabled => observedMeshEnabled;
        internal bool CachedMeshLodEnabled => cachedMeshLodEnabled;
        internal float CachedMeshLodTolerance => cachedMeshLodTolerance;
        internal long NextMeshCacheAttempt => nextMeshCacheAttempt;
        internal Dictionary<nint, (uint Entity, nint Draw, FrozenMeshGeometryCache? Cache)> WeaponContactMeshes => weaponContactMeshes;
        internal List<nint> WeaponContactMeshOrder => weaponContactMeshOrder;

        /// <summary>The rendered surface already cached for this actor; never captures for hair.</summary>
        internal FrozenMeshGeometryCache? CachedSurfaceFor(nint address)
        {
            if (address == 0) return null;
            var entity = ctx.Actors.GetEntityId(address);
            if (frozenMeshCache != null && frozenMeshActor == address && frozenMeshEntity == entity) return frozenMeshCache;
            return weaponContactMeshes.TryGetValue(address, out var known) && known.Entity == entity ? known.Cache : null;
        }

        // Weapon and hair contacts need the cache on the main controller only; body mesh volumes need it everywhere.
        private bool FrozenMeshCacheWanted => ctx.Settings.RagdollMeshVolumes ||
            (ctx.Settings.WeaponBodyMeshContacts || ctx.Settings.RagdollHairPhysics && ctx.Settings.RagdollHairBodyMesh) && ctx.RunAnimatedHair;

        // Called from the render owner even while inactive. Only the main controller preloads
        // the local player; other controllers capture their own target on first activation.
        internal void UpdateFrozenMeshCache()
        {
            var settings = ctx.Settings;
            var wanted = FrozenMeshCacheWanted;
            if (observedMeshEnabled != wanted || observedMeshCacheRevision != settings.RagdollMeshCacheRevision)
            {
                frozenMeshCache?.Dispose(); frozenMeshCache = null;
                frozenMeshActor = 0; nextMeshCacheAttempt = 0;
                ClearWeaponContactMeshes();
                observedMeshEnabled = wanted;
                observedMeshCacheRevision = settings.RagdollMeshCacheRevision;
            }
            if (!wanted) return;
            // Body LOD follows the user's setting; weapon contacts always use the coarse LOD (hair queries the full surface).
            var lodEnabled = settings.RagdollMeshCollisionLod || settings.WeaponBodyMeshContacts;
            var tolerance = settings.RagdollMeshCollisionLod
                ? (float.IsFinite(settings.RagdollMeshLodToleranceMm) ? Math.Clamp(settings.RagdollMeshLodToleranceMm, .5f, 50f) : 3f) * .001f
                : RagdollTuning.WeaponBodyMeshLodToleranceMm * .001f;
            PollWeaponContactMeshes();
            var localPlayer = ctx.Actors.LocalPlayer;
            nint address;
            if (settings.RagdollMeshVolumes)
            {
                if (ctx.IsActive && !ctx.TargetObjectAlive()) return;
                address = ctx.IsActive ? ctx.TargetCharacterAddress : ctx.RunAnimatedHair ? localPlayer : 0;
            }
            else address = localPlayer; // Weapon-only: other actors are captured on demand by GetWeaponContactMesh.
            if (address == 0) return;
            var entity = ctx.Actors.GetEntityId(address);
            if (frozenMeshActor != address || frozenMeshEntity != entity)
            {
                frozenMeshCache?.Dispose(); frozenMeshCache = null;
                frozenMeshActor = address; frozenMeshEntity = entity; nextMeshCacheAttempt = 0;
            }
            if (frozenMeshCache == null && ctx.Clock.GetTickCount64(ClockSite.MeshCacheRetry) >= nextMeshCacheAttempt)
            {
                nextMeshCacheAttempt = ctx.Clock.GetTickCount64(ClockSite.MeshCacheRetry) + 2000;
                frozenMeshCache = ctx.Meshes.ProvideBodySurface(address, BodySurfaceUse.Frozen, () => CaptureFrozenMeshCache(address));
                cachedMeshLodTolerance = -1; // Queue LOD once for this capture, including prewarming.
            }
            if (frozenMeshCache == null) return;
            if (cachedMeshLodEnabled != lodEnabled || cachedMeshLodTolerance != tolerance)
            {
                cachedMeshLodEnabled = lodEnabled; cachedMeshLodTolerance = tolerance;
                ctx.Meshes.ConfigureLod(frozenMeshCache, cachedMeshLodEnabled, tolerance);
            }
            if (ctx.Meshes.PollLod(frozenMeshCache, out var error) && error != null)
                ctx.Log.Warning(error, "Frozen collision cache LOD failed; full cached surface retained.");
        }

        /// <summary>Cached bone-local surface of an actor for weapon contacts. Reuses this controller's
        /// own cache when it holds that actor; otherwise captures once (synchronously) per actor.</summary>
        internal FrozenMeshGeometryCache? GetWeaponContactMesh(nint address)
        {
            if (!ctx.Settings.WeaponBodyMeshContacts || address == 0) return null;
            var entity = ctx.Actors.GetEntityId(address);
            if (frozenMeshCache != null && frozenMeshActor == address && frozenMeshEntity == entity) return frozenMeshCache;
            // Client-spawned actors can reuse an address and entity id; a new draw object means a new model.
            var draw = ctx.Meshes.ModelIdentity(address);
            if (weaponContactMeshes.TryGetValue(address, out var known) && known.Entity == entity && known.Draw == draw) return known.Cache;
            known.Cache?.Dispose();
            weaponContactMeshOrder.Remove(address);
            while (weaponContactMeshOrder.Count >= MaxWeaponContactMeshes)
            {
                var oldest = weaponContactMeshOrder[0];
                weaponContactMeshOrder.RemoveAt(0);
                if (weaponContactMeshes.Remove(oldest, out var evicted)) evicted.Cache?.Dispose();
            }
            // Body status text belongs to this controller's own ragdoll, not to another actor's capture.
            var status = Status;
            var cache = ctx.Meshes.ProvideBodySurface(address, BodySurfaceUse.WeaponContact, () => CaptureFrozenMeshCache(address));
            Status = status;
            if (cache != null) ctx.Meshes.ConfigureLod(cache, true, RagdollTuning.WeaponBodyMeshLodToleranceMm * .001f);
            weaponContactMeshes[address] = (entity, draw, cache);
            weaponContactMeshOrder.Add(address);
            return cache;
        }

        /// <summary>The rendered body of a character, partitioned into the rig's regions and frozen bone-local. The
        /// mesh source runs this (<see cref="IMeshSource.ProvideBodySurface"/>); the models come from it too.</summary>
        private FrozenMeshGeometryCache? CaptureFrozenMeshCache(nint address)
        {
            var skel = ctx.Skeletons.TryGetSkeleton(address);
            if (skel == null) return null;
            if (!skel.HasRoot) return null;
            var defs = skeletonReader.GetBoneDefs();
            var names = new Dictionary<string, int>();
            var byName = new Dictionary<string, RagdollBoneDef>();
            foreach (var def in defs)
            {
                var index = ResolveBoneIndex(skel, def.Name);
                if (index < 0) continue;
                names[def.Name] = index; byName[def.Name] = def;
            }
            if (!skeletonReader.IsHumanoidSkeleton(names)) return null;
            FrozenMeshGeometryCache? next = null;
            try
            {
                if (ctx.Settings.RagdollSoftTissueModBones && address == ctx.Actors.LocalPlayer)
                    skeletonReader.AppendModSoftTissueDefs(skel, defs, names, byName);
                var worldParts = CaptureBodyMeshVolumes(address, skel, byName, names);
                if (worldParts.Count == 0) return null;
                next = new();
                var root = skel.Root;
                var rootPosition = new Vector3(root.Position.X, root.Position.Y, root.Position.Z);
                var rootRotation = Quaternion.Normalize(new(root.Rotation.X, root.Rotation.Y, root.Rotation.Z, root.Rotation.W));
                var scale = ctx.GetCharacterScale(address, skel);
                foreach (var entry in names)
                {
                    if (!worldParts.TryGetValue(entry.Value, out var geometry)) continue;
                    ref var pose = ref skel.ModelPose[entry.Value];
                    var origin = rootPosition + Vector3.Transform(new Vector3(pose.Translation.X, pose.Translation.Y, pose.Translation.Z) * scale, rootRotation);
                    var rotation = Quaternion.Normalize(rootRotation * new Quaternion(pose.Rotation.X, pose.Rotation.Y, pose.Rotation.Z, pose.Rotation.W));
                    next.Add(entry.Key, geometry, origin, rotation);
                }
                var result = next; next = null;
                ctx.Log.Info($"Frozen collision cache loaded for 0x{address:X}: {result.Count} regions; reused until explicit refresh or actor change.");
                return result;
            }
            finally { next?.Dispose(); }
        }

        // Other characters' collision surfaces (Exact character collision, docs/MESH_COLLIDERS.md §3.2): the model of a
        // character does not depend on the ragdoll that collides with it, so the surface is kept per character model and
        // reused by later activations of this controller. The mesh source is still asked every time (the recording
        // writes the surface it handed over); the capture it runs answers from here when it can.
        private const int MaxCharacterColliderSurfaces = 8;
        private readonly Dictionary<nint, (uint Entity, nint Draw, FrozenMeshGeometryCache? Cache)> characterSurfaces = new();
        private readonly List<nint> characterSurfaceOrder = new();

        /// <summary>A character's collision surface, as the mesh source hands it over (recorded); its reduced
        /// surfaces are queued once and taken as they finish. Null when the model cannot be read.</summary>
        internal FrozenMeshGeometryCache? ProvideCharacterSurface(nint address)
        {
            var cache = ctx.Meshes.ProvideBodySurface(address, BodySurfaceUse.CharacterCollider, () => CharacterSurface(address));
            if (cache == null) return null;
            var settings = ctx.Settings;
            var tolerance = (float.IsFinite(settings.RagdollMeshLodToleranceMm) ? Math.Clamp(settings.RagdollMeshLodToleranceMm, .5f, 50f) : 3f) * .001f;
            if (!cache.LodConfigured(settings.RagdollMeshCollisionLod, tolerance))
                ctx.Meshes.ConfigureLod(cache, settings.RagdollMeshCollisionLod, tolerance);
            while (ctx.Meshes.PollLod(cache, out var error))
                if (error != null) ctx.Log.Warning(error, "Character collision surface LOD failed; full surface retained.");
            return cache;
        }

        /// <summary>The cached surface of this character model, or a new capture (only ever run by the mesh source).</summary>
        private FrozenMeshGeometryCache? CharacterSurface(nint address)
        {
            var entity = ctx.Actors.GetEntityId(address);
            var draw = ctx.Meshes.ModelIdentity(address);
            if (characterSurfaces.TryGetValue(address, out var known) && known.Entity == entity && known.Draw == draw)
                return known.Cache;
            known.Cache?.Dispose();
            characterSurfaceOrder.Remove(address);
            while (characterSurfaceOrder.Count >= MaxCharacterColliderSurfaces)
            {
                var oldest = characterSurfaceOrder[0];
                characterSurfaceOrder.RemoveAt(0);
                if (characterSurfaces.Remove(oldest, out var evicted)) evicted.Cache?.Dispose();
            }
            var cache = CaptureCharacterSurface(address);
            characterSurfaces[address] = (entity, draw, cache);
            characterSurfaceOrder.Add(address);
            return cache;
        }

        /// <summary>
        /// The rendered models of any character (a mount, a monster, a person), cut along its skin weights into one
        /// region per skeleton bone and frozen bone-local. Every influence stays on its own bone (unlike the ragdoll's
        /// own surface, which folds bones into its rig's regions); a triangle shared by several bones is split exactly
        /// where their weights are equal (<see cref="BodyMeshPartitioner"/>), so no area is lost or doubled.
        /// </summary>
        private FrozenMeshGeometryCache? CaptureCharacterSurface(nint address)
        {
            var started = System.Diagnostics.Stopwatch.GetTimestamp();
            var skel = ctx.Skeletons.TryGetSkeleton(address);
            if (skel == null || !skel.HasRoot) return null;
            FrozenMeshGeometryCache? next = null;
            try
            {
                var source = ctx.Meshes.CaptureRenderedGeometry(address, skel);
                var faces = source.TriangleIndices.Length / 3;
                if (faces == 0 || faces > MaxCharacterSourceFaces)
                {
                    ctx.Log.Info($"MeshColliders: 0x{address:X} model {(faces == 0 ? "unreadable" : $"has {faces} faces (over {MaxCharacterSourceFaces})")}; bone capsules for it.");
                    return null;
                }
                var boneCount = Math.Min(skel.BoneCount, skel.ParentCount);
                var vertices = new MeshWeightedVertex[source.Vertices.Length];
                var weights = new Dictionary<int, float>();
                for (int i = 0; i < vertices.Length; i++)
                {
                    weights.Clear();
                    foreach (var influence in source.Vertices[i].Influences)
                    {
                        if ((uint)influence.BoneIndex >= (uint)boneCount || !(influence.Weight > 0f)) continue;
                        weights[influence.BoneIndex] = weights.GetValueOrDefault(influence.BoneIndex) + influence.Weight;
                    }
                    var mapped = new MeshBodyWeight[weights.Count];
                    int j = 0; float sum = 0f;
                    foreach (var value in weights.Values) sum += value;
                    foreach (var pair in weights) mapped[j++] = new MeshBodyWeight(pair.Key, pair.Value / sum);
                    vertices[i] = new MeshWeightedVertex(source.Vertices[i].WorldPosition, mapped);
                }
                var parts = BodyMeshPartitioner.Partition(vertices, source.TriangleIndices);
                if (parts.Count == 0) return null;
                next = new();
                var root = skel.Root;
                var rootRotation = Quaternion.Normalize(root.Rotation);
                var scale = ctx.GetCharacterScale(address, skel);
                var names = new HashSet<string>(StringComparer.Ordinal);
                var regionFaces = 0;
                foreach (var part in parts.OrderBy(p => p.Key))
                {
                    var name = part.Key < skel.BoneNameCount ? skel.BoneName(part.Key) : null;
                    if (string.IsNullOrEmpty(name) || !names.Add(name)) continue;
                    ref var pose = ref skel.ModelPose[part.Key];
                    var origin = root.Position + Vector3.Transform(new Vector3(pose.Translation.X, pose.Translation.Y, pose.Translation.Z) * scale, rootRotation);
                    var rotation = Quaternion.Normalize(rootRotation * pose.Rotation);
                    next.Add(name, part.Value, origin, rotation);
                    regionFaces += part.Value.Indices.Length / 3;
                }
                var result = next; next = null;
                var ms = System.Diagnostics.Stopwatch.GetElapsedTime(started).TotalMilliseconds;
                ctx.Log.Info($"MeshColliders: captured 0x{address:X}: {result.Count} bone regions, {faces} source faces -> {regionFaces} faces, {ms:F1} ms.");
                return result;
            }
            catch (Exception ex)
            {
                ctx.Log.Warning(ex, $"MeshColliders: capture of 0x{address:X} failed; bone capsules for it.");
                return null;
            }
            finally { next?.Dispose(); }
        }

        /// <summary>Source faces a character's models may have for its collision surface (the ragdoll's own surface has
        /// the same limit).</summary>
        internal const int MaxCharacterSourceFaces = 100000;

        private void ClearCharacterSurfaces()
        {
            foreach (var entry in characterSurfaces.Values) entry.Cache?.Dispose();
            characterSurfaces.Clear();
            characterSurfaceOrder.Clear();
        }

        private void PollWeaponContactMeshes()
        {
            foreach (var entry in weaponContactMeshes.Values)
                if (entry.Cache != null && ctx.Meshes.PollLod(entry.Cache, out var error) && error != null)
                    ctx.Log.Warning(error, "Weapon contact mesh LOD failed; full cached surface retained.");
        }

        private void ClearWeaponContactMeshes()
        {
            foreach (var entry in weaponContactMeshes.Values) entry.Cache?.Dispose();
            weaponContactMeshes.Clear();
            weaponContactMeshOrder.Clear();
        }

        /// <summary>The ragdoll is disposed: the carried surfaces go with it.</summary>
        internal void DisposeCaches()
        {
            frozenMeshCache?.Dispose(); frozenMeshCache = null;
            ClearWeaponContactMeshes();
            ClearCharacterSurfaces();
        }

        // a6-12
        /// <summary>The replay puts back the body surfaces carried over from earlier activations (format version 3).
        /// Nothing replaced is disposed.</summary>
        internal void RestoreCarried(ReplayCarriedState s)
        {
            frozenMeshActor = s.FrozenMeshActor;
            frozenMeshEntity = s.FrozenMeshEntity;
            observedMeshEnabled = s.ObservedMeshEnabled;
            observedMeshCacheRevision = s.ObservedMeshCacheRevision;
            cachedMeshLodEnabled = s.CachedMeshLodEnabled;
            cachedMeshLodTolerance = s.CachedMeshLodTolerance;
            nextMeshCacheAttempt = s.NextMeshCacheAttempt;
            frozenMeshCache = s.FrozenMeshCache;
            weaponContactMeshes.Clear();
            weaponContactMeshOrder.Clear();
            foreach (var entry in s.WeaponContactMeshes)
            {
                weaponContactMeshes[entry.Actor] = (entry.Entity, entry.Draw, entry.Cache);
                weaponContactMeshOrder.Add(entry.Actor);
            }
        }
    }
}
