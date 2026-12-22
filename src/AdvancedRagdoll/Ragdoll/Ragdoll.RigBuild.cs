// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using AdvancedRagdoll.MeshVolume;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.SkeletonProfiles;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuPhysics.Constraints;
using BepuUtilities.Memory;
using AdvancedRagdoll.Hosting;
using BepuSimulation = BepuPhysics.Simulation;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    // The rig build (RigBuilder below): the simulation, the bodies and their shapes, each joint's constraints.
    private readonly RigBuilder rigBuilder;

    private bool InitializePhysics()
    {
        water.Reset();
        meshVolumes.BeginRig(settings.RagdollMeshVolumes, settings.RagdollMeshCacheRevision);
        var skel = skeletons.TryGetSkeleton(targetCharacterAddress, PosePurpose.Init);
        if (skel == null) return false;
        initialBoneCount = skel.BoneCount;
        if (rec != null) RecInitBegin(skel);
        var BoneDefs = GetBoneDefs();

        // Get skeleton transform for proper world↔model conversion
        // This is the authoritative transform — NOT GameObject.Rotation (which is just a float yaw).
        if (!skel.HasRoot) return false;

        var skeletonRoot = skel.Root;
        skelWorldPos = skeletonRoot.Position;
        skelWorldRot = skeletonRoot.Rotation;
        skelWorldRotInv = Quaternion.Inverse(skelWorldRot);
        skelWorldScale = GetCharacterScale(targetCharacterAddress, skel);

        log.Info($"Ragdoll: Skeleton transform pos=({skelWorldPos.X:F3},{skelWorldPos.Y:F3},{skelWorldPos.Z:F3}) " +
                 $"rot=({skelWorldRot.X:F3},{skelWorldRot.Y:F3},{skelWorldRot.Z:F3},{skelWorldRot.W:F3}) " +
                 $"scale=({skelWorldScale.X:F3},{skelWorldScale.Y:F3},{skelWorldScale.Z:F3})");

        // Resolve bone indices
        var nameToIndex = new Dictionary<string, int>();
        // Name → definition, used to walk the config parent chain when a bone's
        // direct parent is missing from the skeleton (see parent resolution below).
        var defByName = new Dictionary<string, RagdollBoneDef>();
        ragdollBones.Clear();
        rigBuilder.ClearSoftBodies();
        // Squash state must not survive into a new rig: stale TouchedScale/BaseScale entries
        // from the previous corpse would map onto different bone indices.
        softTissue.BeginRig(skel);

        foreach (var def in BoneDefs)
        {
            defByName[def.Name] = def;

            var idx = ResolveBoneIndex(skel, def.Name);
            if (idx < 0)
            {
                log.Warning($"Ragdoll: Bone '{def.Name}' not found, skipping");
                continue;
            }
            nameToIndex[def.Name] = idx;
        }

        // --- Humanoid vs non-humanoid dispatch ---
        // Humanoid skeletons keep the hand-tuned human profile and existing passes,
        // completely unchanged. Non-humanoid skeletons (bats, birds, dragons,
        // quadrupeds) get a ragdoll generated from their real bone topology with
        // adaptive capsule sizing and generic ball joints, then run the SAME passes.
        bool genericSkeleton = !IsHumanoidSkeleton(nameToIndex);
        activeRagdollIsGeneric = genericSkeleton;
        if (genericSkeleton)
        {
            var (genDefs, genNameToIndex) = BuildGenericSkeletonDefs(skel);
            log.Info($"Ragdoll: non-humanoid skeleton — generated {genDefs.Length} generic ragdoll bones (human matches were {nameToIndex.Count})");
            BoneDefs = genDefs;
            nameToIndex = genNameToIndex;
            defByName.Clear();
            foreach (var def in BoneDefs)
                defByName[def.Name] = def;
        }

        // Mod-skeleton soft tissue (extra jiggle bones some skeletons add): humanoid rigs only — the generic path
        // renames bones (gen_N) and auto-sizes everything itself.
        //
        // And the LOCAL PLAYER only. Soft tissue is by far the most expensive thing a rig can carry:
        // under All-bones coverage it quadruples the body count (~40 -> ~168) and adds several
        // hundred constraints, all of which are solved every substep until the corpse settles. That
        // was being paid per humanoid NPC corpse too, so a wave that died together multiplied it by
        // the wave — which is exactly the activation spike, and it cleared up as they settled onto
        // the resting fast path. The camera is on your own body; a mook's flesh jiggle is not worth
        // one frame of everyone else's.
        if (!genericSkeleton && targetIsLocalPlayer && settings.RagdollSoftTissueModBones)
            BoneDefs = AppendModSoftTissueDefs(skel, BoneDefs, nameToIndex, defByName);

        BoneDefs = BuildActivePhysicsDefsForDismemberment(skel, BoneDefs, nameToIndex);

        // Record the active defs so StepAndApply reads capsule extents from the set
        // actually in use (human or generated) rather than re-deriving the human set.
        skeletonReader.SetActiveDefs(BoneDefs);
        if (rec != null) RecBoneDefs(BoneDefs, nameToIndex, genericSkeleton);

        // Raycast for ground height
        ground.SetGroundY(skelWorldPos.Y);
        if (world.Raycast(RaycastSite.InitGround,
                new Vector3(skelWorldPos.X, skelWorldPos.Y + TerrainRaycastStartYOffset, skelWorldPos.Z),
                new Vector3(0, -1, 0),
                TerrainRaycastDistance,
                out var hitInfo))
        {
            ground.SetGroundY(hitInfo.Point.Y);
        }
        log.Info($"Ragdoll: Raycast ground Y={groundY:F3}");

        // Create BEPU simulation
        // When self-collision is enabled, ConnectedPairs filters only directly jointed bodies;
        // every non-adjacent pair can contact (forearm vs torso, legs vs legs, and so on).
        // When disabled (null), only body-static collisions are allowed.
        // Generic (non-humanoid) ragdolls force self-collision OFF: their generated
        // capsules commonly overlap (fat/compact bodies like toads), and body-body
        // contact on overlapping capsules produces explosive separation forces. The
        // human profile is hand-tuned so its capsules don't overlap, so it keeps it.
        var connectedPairs = !genericSkeleton
            ? new HashSet<(int, int)>()
            : null;
        var rootRelief = genericSkeleton ? null : new LimbRootRelief();

        rigBuilder.ResolveSolverBudget(targetIsLocalPlayer, genericSkeleton, out var solverIterations, out var solverSubsteps);

        bufferPool = new BufferPool();
        rigBuilder.CreateSimulation(
            new RagdollNarrowPhaseCallbacks
            {
                ConnectedPairs = connectedPairs,
                StartOverlap = startOverlap = new StartOverlapAllowance(),
                RootRelief = rootRelief,
                ExternalDynamicBodies = externalDynamicBodyHandles,
                ExternalRigDynamicBodies = externalRigDynamicBodyHandles,
                ExternalRigNoRagdollContactBodies = externalRigNoRagdollContactBodyHandles,
                ExternalRigConnectedPairs = externalRigConnectedPairs,
                SoftKinematicBodies = softKinematicBodyHandles,
                NpcCollisionKinematicBodies = npcCollisionKinematicBodyHandles,
                MeshPieceBodies = characterColliders.MeshPieceBodyHandles,
                SupportWeights = characterColliders.SupportWeights,
                GroundedBodies = corpseTraversal.GroundedBodies,
                NpcTraversalGhostKinematicBodies = npcTraversalGhostKinematicBodyHandles,
                NpcTraversalDynamicBodies = npcTraversalDynamicBodyHandles,
                SoftBodyBodies = rigBuilder.SoftBodyBodies,
                WeaponContactBodies = weaponContact.WeaponBodies,
                WeaponContactProxyBodies = weaponContact.ProxyBodies,
                WeaponContactProxiedBodies = weaponContact.ProxiedBodies,
                SoftBodyStaticCollision = settings.RagdollSoftTissueCollision,
                Friction = RagdollTuning.Friction,
                Config = settings,
                BioParts = bioContactParts,
                Extensions = extensionSet,
            },
            solverIterations, solverSubsteps, genericSkeleton, groundY);

        // Build terrain mesh(es) from raycasts to capture hills, slopes, and valleys.
        // The player patch covers the death spot. A victory-sequence grab can drag
        // the player ragdoll onto an enemy and then release it; without ground there
        // the body falls through to the safety box (~2m under the floor). So we also
        // lay a patch under each nearby enemy (their positions don't move during the
        // grab), bounded by distance + count so a large spawn wave doesn't fire tens
        // of thousands of raycasts in one frame.
        // Size the patches to this body: the ground must reach at least twice as far as the body does.
        var bodyReach = 0f;
        var reachBones = Math.Min(skel.BoneCount, skel.ParentCount);
        for (var i = 0; i < reachBones; i++)
        {
            ref var bone = ref skel.ModelPose[i];
            var offset = new Vector3(bone.Translation.X, bone.Translation.Y, bone.Translation.Z) * skelWorldScale;
            if (float.IsFinite(offset.LengthSquared())) bodyReach = MathF.Max(bodyReach, offset.Length());
        }
        ground.SizePatches(bodyReach);

        int enemyPatches = 0;
        AddTerrainPatch(skelWorldPos.X, skelWorldPos.Z, groundY);
        if (colliders.HasSelector && settings.ExtendTerrainDetection)
        {
            const float maxEnemyPatchDist = 40f;
            const int maxEnemyPatches = 16;

            var nearby = new List<(float DistSq, float X, float Z)>();
            var candidates = new List<ColliderCandidate>();
            colliders.GetSelectedNpcs(candidates);
            if (rec != null) RecSelectedNpcs("terrainPatchCandidates", candidates);
            foreach (var npc in candidates)
            {
                if (!npc.HasCharacter || npc.Address == targetCharacterAddress)
                    continue;
                var pos = actors.GetPosition(npc.Address, ActorSite.TerrainPatchCandidate);
                if (rec != null) RecActorPosition(ActorSite.TerrainPatchCandidate, npc.Address, pos);
                var dx = pos.X - skelWorldPos.X;
                var dz = pos.Z - skelWorldPos.Z;
                var distSq = dx * dx + dz * dz;
                if (distSq <= maxEnemyPatchDist * maxEnemyPatchDist)
                    nearby.Add((distSq, pos.X, pos.Z));
            }
            nearby.Sort((a, b) => a.DistSq.CompareTo(b.DistSq));
            int count = Math.Min(nearby.Count, maxEnemyPatches);
            for (int i = 0; i < count; i++)
            {
                AddTerrainPatch(nearby[i].X, nearby[i].Z, groundY);
                enemyPatches++;
            }
        }
        log.Info($"Ragdoll: terrain patches built (player + {enemyPatches} enemies) + safety box at Y={groundY - SafetyGroundDrop:F3}");

        // --- Pass 1: Collect bone world positions and rotations ---
        var pose = skel.ModelPose;
        var bonePoses = rigBuilder.CollectBonePoses(skel, pose, BoneDefs, nameToIndex,
            new HandoffSample(handoffSampleValid, handoffSampleDt, handoffSkelPos, handoffSkelRot, handoffSkelScale,
                handoffPrevPos, handoffPrevRot, handoffPrevCount));
        var boneWorldPositions = bonePoses.WorldPositions;
        var boneWorldRotations = bonePoses.WorldRotations;

        // Store real terrain level before any offset
        ground.KeepRealGround();

        // Fit collision geometry before body creation. Bodies may be offset from their bone and use
        // a measured axis/length, but joint anchors and topology remain on the skeleton pivots.
        if (rec != null) RecMeshCache(frozenMeshCache, "body");
        var bodyMeshVolumes = settings.RagdollMeshVolumes && !genericSkeleton
            ? meshVolumes.BuildBodyMeshVolumes(skel, defByName, nameToIndex, boneWorldPositions, boneWorldRotations)
            : new Dictionary<int, BodyMeshGeometry>();
        if (!settings.RagdollMeshVolumes) meshVolumes.SetStatus("Rendered mesh collision disabled");
        var structuralMeshFits = !genericSkeleton &&
                                 ReadCharacterSurfaceIdentity().IsHumanoid
            ? structuralFit.Resolve(skel, scheduler)
            : new Dictionary<string, StructuralMeshFitter.Fit>(StringComparer.Ordinal);
        if (rec != null) RecStructuralFits(structuralMeshFits);

        // Knee/ankle hinge frames from the bind pose (see BuildBindPoseHingeFrames). Always on
        // for humanoids — unlike structural mesh geometry, this is not an Advanced Filter; it
        // replaces a fragile axis computation, not an authored collision volume.
        var bindPoseHingeFrames = !genericSkeleton
            ? joints.BuildBindPoseHingeFrames(skel)
            : new Dictionary<string, BindPoseHingeFrame>(StringComparer.Ordinal);

        // The reference pose of the skeleton's bones, for the joints' anatomical frames (JointModel.JointFrame).
        // A generated rig has no anatomy to refer to: its joints keep the frame of the skeleton root.
        joints.CaptureReferencePose(genericSkeleton ? null : skel);

        // Deliberately NOT gated on RagdollVerboseLog: that flag also turns on per-step/per-joint
        // logging elsewhere, which floods the log file. This fires once per activation regardless.
        if (!genericSkeleton)
            joints.LogLegBoneStructureDiagnostics(skel, boneWorldPositions, boneWorldRotations);

        var bodies = rigBuilder.CreateBodies(skel, pose, BoneDefs, nameToIndex, defByName, bonePoses,
            structuralMeshFits, bodyMeshVolumes, genericSkeleton, groundY);

        if (settings.RagdollMeshVolumes && !genericSkeleton)
        {
            var acceptedMeshes = ragdollBones.Count(b => b.MeshGeometry != null);
            var fallbackBodies = ragdollBones.Count - acceptedMeshes;
            meshVolumes.AppendStatus($"; accepted {acceptedMeshes} mesh / {fallbackBodies} fallback bodies");
            int fullFaces = 0, collisionFaces = 0;
            float measuredError = 0;
            foreach (var rb in ragdollBones)
            {
                fullFaces += rb.MeshGeometry?.Indices.Length / 3 ?? 0;
                collisionFaces += rb.MeshLod?.CollisionFaceCount ?? rb.MeshGeometry?.Indices.Length / 3 ?? 0;
                measuredError = MathF.Max(measuredError, rb.MeshLod?.MaximumSampledSurfaceError ?? 0);
            }
            meshVolumes.AppendStatus($"; initial collision {collisionFaces}/{fullFaces} faces, sampled initial error {measuredError * 1000:F2} mm");
            log.Info($"Ragdoll collision geometry: {MeshGeometryStatus}");
        }

        rigBuilder.ApplyStartupLift(bodies, bonePoses, terrainLift);

        // What the rig actually weighs, kept so that anything asked to pick it up can size itself
        // against it instead of against a number somebody guessed once.
        ragdollTotalMass = bodies.TotalMass;

        // Build one compact final-collision surface cache after the rigid bodies exist. It uses
        // their real scaled dimensions and follows those same poses for every consumer.
        surfaceRuntime.Build(genericSkeleton, activeDefByName);

        // The bodies that actually arrive when this rig lands. Empty on a rig with no recognisable torso
        // (a non-humanoid), and IsTorsoBody then falls back to treating every body as one.
        impacts.CollectTorsoBodies();

        // Tier D — one-time sanity log: resolved total should be ~RagdollBodyMass minus the
        // excluded cloth/weapon/breast bones (which keep their tiny literal masses).
        log.Info($"[Ragdoll Init] Anthropometric mass: resolved total = {bodies.TotalMass:F2} kg (body mass = {RagdollTuning.BodyMass:F1} kg)");

        rigBuilder.CreateJoints(BoneDefs, bonePoses, bindPoseHingeFrames, connectedPairs, rootRelief);
        softTissue.BuildPads(skel, structuralMeshFits);

        // Nothing to simulate (e.g. a non-humanoid skeleton with no qualifying segments).
        // Bail BEFORE freezing the animation — freezing a rig we can't drive would leave the
        // corpse stuck mid-pose. Caller (OnRenderFrame) Deactivates on the false return.
        if (ragdollBones.Count == 0)
        {
            if (rec != null) RecInitEnd(false, solverIterations, solverSubsteps, genericSkeleton);
            log.Warning("Ragdoll: no ragdoll bodies were created; aborting activation.");
            return false;
        }

        // Build ragdoll bone index set for fast lookup during propagation
        poseWriter.CollectBoneIndices();
        joints.LogJointFrames();

        // Freeze animation so the death animation stops fighting physics.
        // With OverallSpeed=0, the animation system stops advancing time,
        // so it writes the same frozen frame each render. We then overwrite
        // ragdoll bones with physics, and propagate to non-ragdoll descendants.
        savedOverallSpeed = actors.GetAnimationSpeed(targetCharacterAddress);
        actors.SetAnimationSpeed(targetCharacterAddress, 0f);
        animationFrozen = true;
        log.Info($"Ragdoll: Animation frozen (saved speed={savedOverallSpeed:F2})");

        // Resolve the belly-follow bone: it must follow the pelvis to prevent mesh tearing
        nHaraIndex = ResolveBoneIndex(skel, skeletonProfile.Landmarks.BellyFollow);
        poseWriter.SetHeadBoneIndex(ResolveBoneIndex(skel, skeletonProfile.Landmarks.Head));
        CaptureFaceTraversalLandmarks(skel);
        log.Info($"Ragdoll: belly-follow bone index={nHaraIndex}, head bone index={kaoBodyBoneIndex}");

        // Create NPC collision volumes — dynamically discover bones from each NPC's skeleton.
        // Works for any model (humanoid, monster, dragon) — no hardcoded bone names.
        characterColliders.ClearStates();
        characterLoads.Clear();
        meshPieceTriangles = 0;
        corpseTraversal.ClearAnchors();
        if (settings.NpcCollisionActive && colliders.HasSelector)
        {
            var scale = settings.RagdollNpcCollisionScale;
            var capsuleRadius = settings.RagdollNpcCollisionAutoSize ? NpcDefaultBoneRadius : NpcDefaultBoneRadius * scale;

            var selectedNpcs = new List<ColliderCandidate>();
            colliders.GetSelectedNpcs(selectedNpcs);
            log.Info($"Ragdoll: NPC bone collision — {selectedNpcs.Count} NPCs, autoSize={settings.RagdollNpcCollisionAutoSize}, scale={scale:F2}");

            // Dedupe across both sources so a character (e.g. a companion that also
            // appears elsewhere) only gets one set of collision statics.
            var addedCollisionAddresses = new HashSet<nint>();

            // Extra collision actors — in party mode the local player and every spawned
            // companion. They get the SAME full per-bone collision as enemies so every
            // ragdoll collides with every living character, not just enemies. Evaluated
            // here (at activation) so a dying player's ragdoll sees the live companions.
            var extraCollisionAddresses = colliders.GetExtraColliders();
            if (rec != null) { RecActorList("extraCollisionProvider", extraCollisionAddresses); RecSelectedNpcs("selectedNpcs", selectedNpcs); }
            foreach (var address in extraCollisionAddresses)
            {
                if (address == nint.Zero || address == targetCharacterAddress)
                    continue;
                if (!addedCollisionAddresses.Add(address))
                    continue;

                BuildCharacterCollision(address, "extra actor", scale, capsuleRadius);
            }

            foreach (var npc in selectedNpcs)
            {
                if (!npc.HasCharacter)
                {
                    log.Warning($"Ragdoll: NPC '{npc.Name}' has null BattleChara, skipping");
                    continue;
                }

                var npcAddr = npc.Address;
                if (npcAddr == targetCharacterAddress)
                    continue;
                if (!addedCollisionAddresses.Add(npcAddr))
                    continue;

                BuildCharacterCollision(npcAddr, $"NPC '{npc.Name}'", scale, capsuleRadius);
            }
        }
        BuildBodyHandoffCollider();

        var totalNpcStatics = 0;
        var activeNpcStatics = 0;
        foreach (var s in npcCollisionStates)
        {
            totalNpcStatics += s.IsFallback ? 1 : s.BoneStatics.Count;
            activeNpcStatics += s.IsFallback
                ? 1
                : s.Lightweight && !s.MeshPieces
                    ? Math.Min(NpcLightweightCollisionSegments, s.BoneStatics.Count)
                    : s.BoneStatics.Count;
        }
        var collisionVolumeSummary = activeNpcStatics == totalNpcStatics
            ? $"{totalNpcStatics} collision volumes"
            : $"{activeNpcStatics} active / {totalNpcStatics} allocated collision volumes";
        log.Info($"Ragdoll: Physics initialized — {ragdollBones.Count} bodies, {npcCollisionStates.Count} NPCs ({collisionVolumeSummary}), ground={groundY:F3}");

        // Initialize hair physics — the BEPU rig is the only implementation (the legacy
        // pendulum simulator is retired). If the rig cannot build (no head ragdoll body /
        // no simulatable hair partial), hair simply stays rigid this activation.
        if (settings.RagdollHairPhysics && kaoBodyBoneIndex >= 0)
            hairRig.Build(skel);

        if (rec != null) RecInitEnd(ragdollBones.Count > 0, solverIterations, solverSubsteps, genericSkeleton);
        return ragdollBones.Count > 0;
    }

    /// <summary>The death animation's last sampled frame before the handoff (Ragdoll.Activation.cs), from which the
    /// rig build finite-differences each body's starting velocity.</summary>
    private readonly struct HandoffSample
    {
        public readonly bool Valid;
        public readonly float SampleDt;
        public readonly Vector3 SkelPos;
        public readonly Quaternion SkelRot;
        public readonly Vector3 SkelScale;
        public readonly Vector3[]? PrevPos;
        public readonly Quaternion[]? PrevRot;
        public readonly int PrevCount;

        public HandoffSample(bool valid, float sampleDt, Vector3 skelPos, Quaternion skelRot, Vector3 skelScale,
            Vector3[]? prevPos, Quaternion[]? prevRot, int prevCount)
        {
            Valid = valid;
            SampleDt = sampleDt;
            SkelPos = skelPos;
            SkelRot = skelRot;
            SkelScale = skelScale;
            PrevPos = prevPos;
            PrevRot = prevRot;
            PrevCount = prevCount;
        }
    }

    /// <summary>The bone poses the rig is built in (pass 1): each bone's world position and rotation, the handoff
    /// velocity per bone, and the first child of each bone among the definitions and in the full skeleton.</summary>
    private sealed class BonePoses
    {
        public readonly Dictionary<string, Vector3> WorldPositions;
        public readonly Dictionary<string, Quaternion> WorldRotations;
        public readonly Dictionary<string, (Vector3 Lin, Vector3 Ang)> HandoffSeedVelocity;
        public readonly Dictionary<string, string> BoneToFirstChild;
        public readonly Dictionary<int, int> SkeletonFirstChild;

        public BonePoses(Dictionary<string, Vector3> worldPositions, Dictionary<string, Quaternion> worldRotations,
            Dictionary<string, (Vector3 Lin, Vector3 Ang)> handoffSeedVelocity, Dictionary<string, string> boneToFirstChild,
            Dictionary<int, int> skeletonFirstChild)
        {
            WorldPositions = worldPositions;
            WorldRotations = worldRotations;
            HandoffSeedVelocity = handoffSeedVelocity;
            BoneToFirstChild = boneToFirstChild;
            SkeletonFirstChild = skeletonFirstChild;
        }
    }

    /// <summary>What creating the bodies (pass 2) measured: the rig's total mass, the lift the proxy shapes would
    /// need, and the deepest initial ground penetration of a mesh body.</summary>
    private readonly struct BodyBuildResult
    {
        public readonly float TotalMass;
        public readonly float RequiredRigLift;
        public readonly float InitialMeshPenetration;
        public readonly string InitialMeshPenetrationBone;

        public BodyBuildResult(float totalMass, float requiredRigLift, float initialMeshPenetration,
            string initialMeshPenetrationBone)
        {
            TotalMass = totalMass;
            RequiredRigLift = requiredRigLift;
            InitialMeshPenetration = initialMeshPenetration;
            InitialMeshPenetrationBone = initialMeshPenetrationBone;
        }
    }

    /// <summary>
    /// The rig build, once per activation: the solver budget and the simulation with its safety ground, the bone poses
    /// the rig is built in, the bodies with their shapes, mass, inertia and handoff velocity, the startup lift, and each
    /// joint's own constraints (in the same order, calling the joint model for the anatomical additions), the connected
    /// pairs and the soft-tissue leashes. It owns the set of soft-tissue bodies; it fills the joint model's and the soft
    /// tissue's tables through their methods, and calls the mesh volumes and the structural fit for the shapes they
    /// make. The ragdoll's InitializePhysics runs the steps and does everything between them that reads or records the
    /// host or another subsystem's state. One host read stays inside: <see cref="CreateJoints"/> reads the target's
    /// facing (<c>IHostActors.GetFacing</c>) for the anatomical frame. It is not recorded there, as before; the replay
    /// answers it from the facing in the target's Identity record, written at the start of the rig build. A component
    /// (docs/ARCHITECTURE.md §8).
    /// </summary>
    private sealed class RigBuilder
    {
        private readonly SimulationContext ctx;
        private readonly MeshVolumes meshVolumes;
        private readonly StructuralFit structuralFit;
        private readonly JointModel joints;
        private readonly SoftTissue softTissue;

        // Soft-tissue (SoftBody) rig bodies — excluded from ALL contact generation (see
        // RagdollNarrowPhaseCallbacks.SoftBodyBodies).
        private readonly HashSet<int> softBodyBodyHandles = new();
        // Links of a soft chain (a soft body hanging from another): they dangle, with the springs they were authored with.
        private readonly HashSet<string> softChainLinks = new(StringComparer.Ordinal);

        internal RigBuilder(SimulationContext ctx, MeshVolumes meshVolumes, StructuralFit structuralFit,
            JointModel joints, SoftTissue softTissue)
        {
            this.ctx = ctx;
            this.meshVolumes = meshVolumes;
            this.structuralFit = structuralFit;
            this.joints = joints;
            this.softTissue = softTissue;
        }

        internal HashSet<int> SoftBodyBodies => softBodyBodyHandles;

        private HostSettings settings => ctx.Settings;
        private IRagdollLog log => ctx.Log;
        private SkeletonProfile skeletonProfile => ctx.Profile;
        private List<RagdollBone> ragdollBones => ctx.Bodies;

        /// <summary>The solver iterations and substeps of this rig.</summary>
        internal void ResolveSolverBudget(bool targetIsLocalPlayer, bool genericSkeleton, out int solverIterations,
            out int solverSubsteps)
        {
            // Solver budget. An NPC corpse gets its own, much cheaper allocation: the expensive part of
            // a ragdoll is the couple of seconds before it settles, and when a wave dies together those
            // windows all overlap. Nobody is looking closely at the fourth body on the floor, so it does
            // not need the player's solve rate.
            solverIterations = targetIsLocalPlayer
                ? RagdollTuning.SolverIterations
                : RagdollTuning.NpcSolverIterations;

            // Party combat ragdolls deal with many more colliding bodies/statics, so hold a FLOOR under
            // the player's iteration count while party combat ragdolls are enabled.
            //
            // A floor, not an override: this used to assign 8 outright, which also dragged a deliberately
            // raised setting back DOWN to 8 — the opposite of the stability it was added for, and it made
            // the Advanced slider look broken (silently ignored) for anyone running with companions on.
            //
            // Player only. The floor is a blunt "the scene is busy" heuristic, and applying it to NPC
            // corpses would quietly overrule the cheap budget they were just given — in precisely the
            // busy scene that budget exists for.
            var partyRagdollActive = settings.EnableCombatCompanions &&
                (settings.PartyCompanionDeathRagdoll || settings.EnableNpcDeathRagdoll);
            if (targetIsLocalPlayer && partyRagdollActive)
                solverIterations = Math.Max(solverIterations, PartyMinSolverIterations);
            // Generic rigs build a stiffer, less-conditioned constraint network — give the
            // solver more iterations so it converges instead of pumping energy each frame.
            // This one is a stability requirement of the rig's own topology, not a scene heuristic,
            // so it holds for NPC corpses too.
            if (genericSkeleton)
                solverIterations = Math.Max(solverIterations, SkeletonProfile.Auto().ClassConstants.MinSolverIterations);

            solverSubsteps = targetIsLocalPlayer
                ? RagdollTuning.SolverSubsteps
                : settings.NpcRagdollFineDetail
                    ? RagdollTuning.NpcSolverSubsteps
                    : RagdollTuning.NpcLightSolverSubsteps;
        }

        /// <summary>Creates the simulation on the ragdoll's buffer pool with the contact callbacks the ragdoll wired,
        /// and lays the safety ground under the character.</summary>
        internal void CreateSimulation(RagdollNarrowPhaseCallbacks callbacks, int solverIterations, int solverSubsteps,
            bool genericSkeleton, float groundY)
        {
            // FallbackBatchThreshold raised from the default 64: the pelvis alone carries the
            // hip/spine/cloth constraint fan-out plus self-collision and NPC-volume contacts,
            // and 2.5.0-beta's SequentialFallbackBatch NREs when removing kinematic-body
            // contacts that overflowed into it. Keep everything in synchronized batches.
            var simulation = ctx.Simulation = BepuSimulation.Create(
                ctx.BufferPool!,
                callbacks,
                new RagdollPoseIntegratorCallbacks(
                    new Vector3(0, -RagdollTuning.Gravity, 0),
                    RagdollTuning.Damping),
                new SolveDescription(solverIterations, solverSubsteps)
                {
                    // Lightweight swarm collision normally keeps the actual count below the old 128
                    // threshold. Leave additional headroom for the ragdoll's own joints and unusual
                    // poses so the known beta fallback-removal path remains a last resort.
                    FallbackBatchThreshold = 256,
                });
            if (settings.RagdollMeshVolumes && !genericSkeleton)
            {
                CollisionWorkBudget.Register(simulation.NarrowPhase.CollisionTaskRegistry, () => settings.RagdollMeshContactQuality);
                meshVolumes.InitializeMeshTiming();
            }

            // Safety net: flat box well below the character prevents infinite falling
            // if the terrain mesh has gaps or winding issues.
            var groundThickness = 10f;
            var safetyBoxIndex = simulation.Shapes.Add(new Box(1000, groundThickness, 1000));
            simulation.Statics.Add(new StaticDescription(
                new Vector3(0, groundY - groundThickness / 2f - SafetyGroundDrop, 0),
                Quaternion.Identity,
                safetyBoxIndex));
        }

        /// <summary>Pass 1: the bone poses the rig is built in.</summary>
        internal BonePoses CollectBonePoses(IHostSkeleton skel, Span<BoneQs> pose, RagdollBoneDef[] BoneDefs,
            Dictionary<string, int> nameToIndex, in HandoffSample handoff)
        {
            var boneWorldPositions = new Dictionary<string, Vector3>();
            var boneWorldRotations = new Dictionary<string, Quaternion>();
            // Handoff velocity per bone, finite-differenced against the last animated frame so the
            // physics bodies continue the animation's motion instead of starting at rest.
            var handoffSeedVel = new Dictionary<string, (Vector3 Lin, Vector3 Ang)>();
            var canSeedHandoff = handoff.Valid
                && handoff.PrevPos != null && handoff.SampleDt > 1e-5f;
            foreach (var def in BoneDefs)
            {
                if (!nameToIndex.TryGetValue(def.Name, out var idx)) continue;
                ref var mt = ref pose[idx];
                var modelPos = new Vector3(mt.Translation.X, mt.Translation.Y, mt.Translation.Z);
                var modelRot = new Quaternion(mt.Rotation.X, mt.Rotation.Y, mt.Rotation.Z, mt.Rotation.W);
                var worldPos = ctx.ModelToWorld(modelPos);
                var worldRot = ctx.ModelRotToWorld(modelRot);
                boneWorldPositions[def.Name] = worldPos;
                boneWorldRotations[def.Name] = worldRot;

                if (canSeedHandoff && idx < handoff.PrevCount)
                {
                    var prevWorldPos = handoff.SkelPos + Vector3.Transform(handoff.PrevPos![idx] * handoff.SkelScale, handoff.SkelRot);
                    var prevWorldRot = Quaternion.Normalize(handoff.SkelRot * handoff.PrevRot![idx]);
                    var lin = (worldPos - prevWorldPos) / handoff.SampleDt;
                    var ang = AngularVelocityFromQuats(prevWorldRot, worldRot, handoff.SampleDt);
                    handoffSeedVel[def.Name] = (lin, ang);
                }
            }

            // Build child lookup: for each bone, find its first child in BoneDefs
            var boneToFirstChild = new Dictionary<string, string>();
            foreach (var def in BoneDefs)
            {
                if (def.ParentName != null && !boneToFirstChild.ContainsKey(def.ParentName))
                    boneToFirstChild[def.ParentName] = def.Name;
            }

            // Build first-child lookup from full skeleton hierarchy (not just BoneDefs).
            // Used for leaf bones to find the actual child bone direction (e.g., forearm
            // needs elbow→wrist direction from the hand bone, not shoulder→elbow from parent).
            var skelFirstChild = new Dictionary<int, int>();
            for (int i = 0; i < skel.BoneCount && i < skel.ParentCount; i++)
            {
                var parentIdx = skel.Parent(i);
                if (parentIdx >= 0 && !skelFirstChild.ContainsKey(parentIdx))
                    skelFirstChild[parentIdx] = i;
            }

            return new BonePoses(boneWorldPositions, boneWorldRotations, handoffSeedVel, boneToFirstChild, skelFirstChild);
        }

        /// <summary>Pass 2: one body per bone, with its shape, mass, inertia and handoff velocity.</summary>
        internal BodyBuildResult CreateBodies(IHostSkeleton skel, Span<BoneQs> pose, RagdollBoneDef[] BoneDefs,
            Dictionary<string, int> nameToIndex, Dictionary<string, RagdollBoneDef> defByName, BonePoses poses,
            Dictionary<string, StructuralMeshFitter.Fit> structuralMeshFits, Dictionary<int, BodyMeshGeometry> bodyMeshVolumes,
            bool genericSkeleton, float groundY)
        {
            var simulation = ctx.Simulation!;
            var boneWorldPositions = poses.WorldPositions;
            var boneWorldRotations = poses.WorldRotations;
            var handoffSeedVel = poses.HandoffSeedVelocity;
            var boneToFirstChild = poses.BoneToFirstChild;
            var skelFirstChild = poses.SkeletonFirstChild;

            // --- Pass 2: Create physics bodies ---
            // Capsule center is offset from bone origin (joint) along the segment direction.
            // Capsule half-length is usually clamped to the current pose segment distance.
            // Anatomical hinges keep their profile length instead; ORZ-style death poses can
            // collapse the observed knee/elbow segment and bake a fake short limb into physics.
            var massByBone = !genericSkeleton
                ? BuildMassBudget(skeletonProfile, BoneDefs, nameToIndex, skeletonProfile.MassBudget.TotalMass)
                : null;
            float resolvedTotalMass = 0f; // Tier D: sum of all enabled bodies' effective mass.
            float requiredRigLift = 0f;
            float initialMeshPenetration = 0f;
            string initialMeshPenetrationBone = string.Empty;

            // Does the bone have a child away from it, so that its segment has a direction?
            bool HasChildApart(Span<BoneQs> bones, string name, int bone, Vector3 position)
            {
                if (boneToFirstChild.TryGetValue(name, out var first))
                    return boneWorldPositions.TryGetValue(first, out var at) && Vector3.Distance(at, position) > 0.01f;
                if (!skelFirstChild.TryGetValue(bone, out var index) || index >= skel.BoneCount) return false;
                var t = bones[index].Translation;
                return Vector3.Distance(ctx.ModelToWorld(new Vector3(t.X, t.Y, t.Z)), position) > 0.01f;
            }

            // A soft body that hangs from another one apart from it, or carries one, is a link of a chain: it dangles.
            foreach (var def in BoneDefs)
                if (def.SoftBody && def.ParentName != null && defByName.TryGetValue(def.ParentName, out var link) && link.SoftBody &&
                    boneWorldPositions.TryGetValue(def.Name, out var at) && boneWorldPositions.TryGetValue(def.ParentName, out var from) &&
                    Vector3.Distance(at, from) > 0.01f)
                {
                    softChainLinks.Add(def.Name);
                    softChainLinks.Add(def.ParentName);
                }

            foreach (var def in BoneDefs)
            {
                if (!nameToIndex.TryGetValue(def.Name, out var boneIdx)) continue;
                if (!boneWorldPositions.TryGetValue(def.Name, out var boneWorldPos)) continue;
                var boneWorldRot = boneWorldRotations[def.Name];

                Vector3 capsuleCenter;
                float segmentHalfLength;
                var ragdollShapeScale = CollisionScale(ctx.RootScale);
                float effectiveHalfLength = ResolveBodyHalfLength(def) * ragdollShapeScale;
                // A limb with a thickness of its own reaches from its joint to the next one, whatever the race's bones
                // measure: a fixed length left the far half of a long arm without a body, and other limbs went through it.
                var limbLength = def.LimbThickness > 0f && boneToFirstChild.TryGetValue(def.Name, out var limbEnd)
                    ? joints.ReferenceDistance(def.Name, limbEnd) * ragdollShapeScale : 0f;
                if (limbLength > 0f) effectiveHalfLength = limbLength * 0.5f;
                Quaternion capsuleWorldRot;
                var fittedShapeCenterOffset = Vector3.Zero;
                var preserveAnatomicalLength = def.Joint == JointType.Hinge;
                var useStructuralMeshFit = structuralMeshFits.TryGetValue(def.Name, out var structuralMeshFit) && structuralMeshFit != null;

                if (useStructuralMeshFit && structuralMeshFit != null)
                {
                    var worldAxis = NormalizeOrFallback(Vector3.Transform(
                        structuralMeshFit.AxisBoneLocal, boneWorldRot), Vector3.UnitY);
                    var worldOffset = Vector3.Transform(
                        structuralMeshFit.CenterBoneLocal * ragdollShapeScale, boneWorldRot);
                    // The frame the fit was measured in (StructuralMeshFitter.TryFit): the bone's own Z, whatever the
                    // definition's SectionAxis says.
                    capsuleWorldRot = CreateCapsuleRotation(worldAxis, boneWorldRot);
                    if (structuralMeshFit.RollRadians != 0f)
                    {
                        // Reapply the fit-time PCA roll correction on top of the fresh bone-roll frame
                        // (composed the same way it was measured: base rotation, then roll around its
                        // own local long axis) — see StructuralMeshFitter.TryFit.
                        capsuleWorldRot = Quaternion.Normalize(capsuleWorldRot *
                            Quaternion.CreateFromAxisAngle(Vector3.UnitY, structuralMeshFit.RollRadians));
                    }
                    capsuleCenter = boneWorldPos + worldOffset;
                    segmentHalfLength = 0f;
                    effectiveHalfLength = structuralMeshFit.HalfLength * ragdollShapeScale;
                    fittedShapeCenterOffset = Vector3.Transform(
                        worldOffset, Quaternion.Inverse(capsuleWorldRot));
                }
                else if (def.HasMeshFit)
                {
                    // The fit lives in unscaled model space. Apply the actor's real (possibly
                    // non-uniform) scale before rotating it into world space. The body is centered on
                    // the fitted vertex cluster rather than halfway toward an unrelated rig child.
                    var scaledAxis = def.MeshFitAxisModel * ctx.RootScale;
                    var worldAxis = Vector3.Transform(
                        NormalizeOrFallback(scaledAxis, Vector3.UnitY), ctx.RootRotation);
                    var scaledOffset = def.MeshFitCenterModelOffset * ctx.RootScale;
                    var worldOffset = Vector3.Transform(scaledOffset, ctx.RootRotation);

                    capsuleWorldRot = CreateCapsuleRotation(worldAxis, boneWorldRot, def.SectionAxis);
                    capsuleCenter = boneWorldPos + worldOffset;
                    segmentHalfLength = 0f;
                    fittedShapeCenterOffset = Vector3.Transform(
                        worldOffset, Quaternion.Inverse(capsuleWorldRot));
                }
                else if (!HasChildApart(pose, def.Name, boneIdx, boneWorldPos) &&
                         TryGetSoftTissueForward(skeletonProfile, def, joints, boneWorldRot, out var softForward))
                {
                    capsuleCenter = boneWorldPos + effectiveHalfLength * softForward;
                    segmentHalfLength = effectiveHalfLength;
                    capsuleWorldRot = CreateCapsuleRotation(softForward, boneWorldRot, def.SectionAxis);
                }
                else if (boneToFirstChild.TryGetValue(def.Name, out var childName) &&
                    boneWorldPositions.TryGetValue(childName, out var childWorldPos))
                {
                    var segment = childWorldPos - boneWorldPos;
                    var segLen = segment.Length();

                    if (segLen > 0.01f)
                    {
                        // Clamp capsule half-length so the capsule doesn't extend past the
                        // child bone. Without this, bent-limb poses create overlapping capsules
                        // (e.g., shin capsule overshoots the foot when the knee is bent).
                        // Use 45% of segment length (not 50% minus radius) to preserve capsule
                        // elongation for rotational stability — near-spheres lose orientation.
                        var maxHalf = MathF.Max(0.02f, segLen * (limbLength > 0f ? 0.5f : 0.45f));
                        if (!preserveAnatomicalLength && effectiveHalfLength > maxHalf)
                        {
                            log.Info($"[Ragdoll Init] '{def.Name}' capsule clamped: halfLen {effectiveHalfLength:F3} -> {maxHalf:F3} (segLen={segLen:F3})");
                            effectiveHalfLength = maxHalf;
                        }
                        else if (preserveAnatomicalLength && effectiveHalfLength > maxHalf && settings.RagdollVerboseLog)
                        {
                            log.Info($"[Ragdoll Init] '{def.Name}' kept anatomical halfLen {effectiveHalfLength:F3} despite pose segLen={segLen:F3}");
                        }

                        var segDir = segment / segLen;
                        capsuleCenter = boneWorldPos + effectiveHalfLength * segDir;
                        segmentHalfLength = effectiveHalfLength;
                        capsuleWorldRot = CreateCapsuleRotation(segment, boneWorldRot, def.SectionAxis);
                    }
                    else
                    {
                        // Degenerate (co-located bones like the pelvis and the lower spine): keep at bone position
                        capsuleCenter = boneWorldPos;
                        segmentHalfLength = 0f;
                        capsuleWorldRot = boneWorldRot;
                    }
                }
                else if (skelFirstChild.TryGetValue(boneIdx, out var skelChildIdx) &&
                         skelChildIdx < skel.BoneCount)
                {
                    // Leaf bone in BoneDefs but has a child in the full skeleton (e.g.,
                    // forearm → hand, calf → toe).
                    // Use bone→skelChild direction for capsule orientation so the capsule
                    // extends along the actual limb, not along the parent segment.
                    ref var childMt = ref pose[skelChildIdx];
                    var childModelPos = new Vector3(childMt.Translation.X, childMt.Translation.Y, childMt.Translation.Z);
                    var skelChildWorldPos = ctx.ModelToWorld(childModelPos);
                    var toSkelChild = skelChildWorldPos - boneWorldPos;
                    var toSkelChildLen = toSkelChild.Length();

                    if (toSkelChildLen > 0.01f)
                    {
                        var maxHalf = MathF.Max(0.02f, toSkelChildLen * 0.45f);
                        if (!preserveAnatomicalLength && effectiveHalfLength > maxHalf)
                        {
                            log.Info($"[Ragdoll Init] '{def.Name}' leaf capsule clamped: halfLen {effectiveHalfLength:F3} -> {maxHalf:F3} (segLen={toSkelChildLen:F3})");
                            effectiveHalfLength = maxHalf;
                        }
                        else if (preserveAnatomicalLength && effectiveHalfLength > maxHalf && settings.RagdollVerboseLog)
                        {
                            log.Info($"[Ragdoll Init] '{def.Name}' kept anatomical leaf halfLen {effectiveHalfLength:F3} despite pose segLen={toSkelChildLen:F3}");
                        }

                        var dir = toSkelChild / toSkelChildLen;
                        capsuleCenter = boneWorldPos + effectiveHalfLength * dir;
                        segmentHalfLength = effectiveHalfLength;
                        capsuleWorldRot = CreateCapsuleRotation(toSkelChild, boneWorldRot, def.SectionAxis);
                    }
                    else
                    {
                        capsuleCenter = boneWorldPos;
                        segmentHalfLength = 0f;
                        capsuleWorldRot = boneWorldRot;
                    }
                }
                else if (def.ParentName != null &&
                         boneWorldPositions.TryGetValue(def.ParentName, out var parentForLeafWorldPos))
                {
                    // Leaf bone with no children in either BoneDefs or skeleton, but with
                    // a parent in BoneDefs (e.g., terminal skirt C-tier under chained
                    // parenting). Use parent→bone direction so the capsule extends along
                    // the chain instead of inheriting the rest-pose rotation, which for
                    // some radial slots points upward and produces "skirt floats in air".
                    var fromParent = boneWorldPos - parentForLeafWorldPos;
                    var fromParentLen = fromParent.Length();
                    if (fromParentLen > 0.01f)
                    {
                        var dir = fromParent / fromParentLen;
                        capsuleCenter = boneWorldPos + effectiveHalfLength * dir;
                        segmentHalfLength = effectiveHalfLength;
                        capsuleWorldRot = CreateCapsuleRotation(fromParent, boneWorldRot, def.SectionAxis);
                    }
                    else
                    {
                        capsuleCenter = boneWorldPos;
                        segmentHalfLength = 0f;
                        capsuleWorldRot = boneWorldRot;
                    }
                }
                else
                {
                    // True root with no parent: keep at bone position
                    capsuleCenter = boneWorldPos;
                    segmentHalfLength = 0f;
                    capsuleWorldRot = boneWorldRot;
                }

                // Preserve the handoff pose; joint zero and bounds come from the fixed anatomical frame.

                var capsuleToBoneOffset = Quaternion.Normalize(
                    Quaternion.Inverse(capsuleWorldRot) * boneWorldRot);

                var meshGeometry = structuralMeshFit ?? new StructuralMeshFitter.Fit();
                var useStructuralMeshGeometry = useStructuralMeshFit;
                var runtimeColliderShape = def.ColliderShape;
                float shapeRadius;
                float shapeHalfLength;
                var shapeBoxHalfExtents = Vector3.Zero;
                if (useStructuralMeshGeometry && meshGeometry.UseBox)
                {
                    runtimeColliderShape = RagdollColliderShape.Box;
                    shapeBoxHalfExtents = new Vector3(
                        meshGeometry.RadiusX * ragdollShapeScale,
                        effectiveHalfLength,
                        meshGeometry.RadiusZ * ragdollShapeScale);
                    shapeRadius = MathF.Min(shapeBoxHalfExtents.X, shapeBoxHalfExtents.Z);
                    shapeHalfLength = effectiveHalfLength;
                }
                else if (useStructuralMeshGeometry)
                {
                    runtimeColliderShape = RagdollColliderShape.Capsule;
                    shapeRadius = meshGeometry.RadiusX * ragdollShapeScale;
                    shapeHalfLength = effectiveHalfLength;
                }
                else if (limbLength > 0f)
                {
                    // Round, as an arm is: it lies on whichever side it comes down on, and is as thick there as the skin.
                    runtimeColliderShape = RagdollColliderShape.Capsule;
                    var least = ResolveBoxHalfExtents(def, 0f);
                    shapeRadius = MathF.Max(def.LimbThickness * limbLength, MathF.Min(least.X, least.Z) * ragdollShapeScale);
                    // Its round ends reach half their radius past the joints.
                    shapeHalfLength = MathF.Max(0.01f, effectiveHalfLength - shapeRadius * 0.5f);
                }
                else if (def.ColliderShape == RagdollColliderShape.Box)
                {
                    runtimeColliderShape = RagdollColliderShape.Box;
                    shapeBoxHalfExtents = ResolveBoxHalfExtents(def, ResolveBodyHalfLength(def)) * ragdollShapeScale;
                    shapeRadius = MathF.Min(shapeBoxHalfExtents.X, shapeBoxHalfExtents.Z);
                    shapeHalfLength = shapeBoxHalfExtents.Y;
                }
                else
                {
                    runtimeColliderShape = RagdollColliderShape.Capsule;
                    shapeRadius = def.CapsuleRadius * ragdollShapeScale;
                    shapeHalfLength = effectiveHalfLength;
                }

                var effectiveMass = ResolveBoneMass(skeletonProfile, def, massByBone);
                resolvedTotalMass += effectiveMass;
                TypedIndex shapeIndex = default;
                BodyInertia bodyInertia = default;
                BodyMeshGeometry? meshVolume = null;
                MeshCollisionLodResult? meshLod = null;
                if (bodyMeshVolumes.TryGetValue(boneIdx, out var worldMesh) &&
                    meshVolumes.TryCreateBodyMesh(def.Name, worldMesh, boneWorldPos, capsuleWorldRot, effectiveMass,
                        out shapeIndex, out bodyInertia, out var meshCenter, out var localMesh, out meshLod))
                {
                    meshVolume = localMesh;
                    runtimeColliderShape = RagdollColliderShape.Mesh;
                    capsuleCenter = meshCenter;
                    segmentHalfLength = 0f;
                    fittedShapeCenterOffset = Vector3.Transform(meshCenter - boneWorldPos,
                        Quaternion.Inverse(capsuleWorldRot));
                    // Bounds are compatibility broad-phase metadata only. Contact and support use
                    // the exact local triangle surface, never this capsule envelope.
                    localMesh.Bounds(Vector3.Zero, Quaternion.Identity, out var minMesh, out var maxMesh);
                    var envelope = Vector3.Max(Vector3.Abs(minMesh), Vector3.Abs(maxMesh));
                    shapeRadius = new Vector2(envelope.X, envelope.Z).Length();
                    shapeHalfLength = envelope.Y;
                    shapeBoxHalfExtents = envelope;
                }

                // The torso and thighs collide with a hull fitted to the character's own surface. The
                // box or capsule measured above stays as the body's envelope for everything that asks
                // about its rough size; contact, centre of mass and inertia come from the hull.
                Vector3[]? hullCorners = null;
                Vector3[]? hullEdges = null;
                if (meshVolume == null && useStructuralMeshGeometry && meshGeometry.HullPoints != null &&
                    structuralFit.TryCreateHull(meshGeometry.HullPoints, ragdollShapeScale, out var hull, out var hullCenter,
                        out var createdCorners, out var createdEdges))
                {
                    hullCorners = createdCorners;
                    hullEdges = createdEdges;
                    shapeIndex = simulation.Shapes.Add(hull);
                    bodyInertia = hull.ComputeInertia(effectiveMass);
                    capsuleCenter = boneWorldPos + Vector3.Transform(hullCenter, capsuleWorldRot);
                    segmentHalfLength = 0f;
                    fittedShapeCenterOffset = hullCenter;
                    if (runtimeColliderShape == RagdollColliderShape.Box)
                    {
                        Vector3 minCorner = new(float.MaxValue), maxCorner = new(float.MinValue);
                        foreach (var corner in hullCorners)
                        {
                            minCorner = Vector3.Min(minCorner, corner);
                            maxCorner = Vector3.Max(maxCorner, corner);
                        }
                        shapeBoxHalfExtents = (maxCorner - minCorner) * 0.5f;
                        shapeRadius = MathF.Min(shapeBoxHalfExtents.X, shapeBoxHalfExtents.Z);
                        shapeHalfLength = shapeBoxHalfExtents.Y;
                    }
                }

                // Clamp body center above ground so bodies don't start underground.
                // Underground capsules cause explosive ground-collision forces in the first
                // frames. Lift just enough so the capsule bottom (center - extent - radius)
                // is at the ground plane.
                // Accumulate one common lift from the actual runtime shapes. Translating the whole rig
                // together avoids preloading joints even when mesh-derived body centers are asymmetric.
                float bodyBottomExtent;
                if (meshVolume != null)
                {
                    bodyBottomExtent = capsuleCenter.Y - meshVolume.Bottom(capsuleCenter, capsuleWorldRot);
                    var penetration = groundY + bodyBottomExtent - capsuleCenter.Y;
                    if (penetration > initialMeshPenetration)
                    {
                        initialMeshPenetration = penetration;
                        initialMeshPenetrationBone = def.Name;
                    }
                }
                else if (hullCorners != null)
                {
                    bodyBottomExtent = 0f;
                    foreach (var corner in hullCorners)
                        bodyBottomExtent = MathF.Max(bodyBottomExtent, -Vector3.Transform(corner, capsuleWorldRot).Y);
                }
                else if (runtimeColliderShape == RagdollColliderShape.Box)
                {
                    var xAxis = Vector3.Transform(Vector3.UnitX, capsuleWorldRot);
                    var yAxis = Vector3.Transform(Vector3.UnitY, capsuleWorldRot);
                    var zAxis = Vector3.Transform(Vector3.UnitZ, capsuleWorldRot);
                    bodyBottomExtent = MathF.Abs(xAxis.Y) * shapeBoxHalfExtents.X +
                                       MathF.Abs(yAxis.Y) * shapeBoxHalfExtents.Y +
                                       MathF.Abs(zAxis.Y) * shapeBoxHalfExtents.Z;
                }
                else
                {
                    var yAxis = Vector3.Transform(Vector3.UnitY, capsuleWorldRot);
                    bodyBottomExtent = MathF.Abs(yAxis.Y) * shapeHalfLength + shapeRadius;
                }
                var minCenterY = groundY + bodyBottomExtent + 0.005f; // 5mm clearance
                // Contact-disabled Soft Tissue bodies are inertial drivers, not ground colliders.
                // Lifting those bodies independently deforms the skinned region at activation and made
                // an oversized proxy visible even though NarrowPhase correctly rejected its contacts.
                if ((!def.SoftBody || settings.RagdollSoftTissueCollision) && capsuleCenter.Y < minCenterY)
                {
                    // Collect the worst penetration. After all bodies exist, translate the entire rig
                    // and every joint anchor by one common offset so no joint is preloaded.
                    requiredRigLift = MathF.Max(requiredRigLift, minCenterY - capsuleCenter.Y);
                }

                // Tier D — resolve effective mass (anthropometric fraction x body mass, or
                // the hand-picked Mass when the toggle is off / bone not in the table).
                // Kept alongside the body so callers can ask for the volume the physics is actually
                // using (see TryGetBoneCapsule) rather than re-deriving it from the defs.
                var shapeCenterOffset = fittedShapeCenterOffset;
                if (meshVolume != null || hullCorners != null)
                {
                    // Shape and inertia were constructed and recentred together above.
                }
                else if (runtimeColliderShape == RagdollColliderShape.Box)
                {
                    var box = new Box(
                        shapeBoxHalfExtents.X * 2f,
                        shapeBoxHalfExtents.Y * 2f,
                        shapeBoxHalfExtents.Z * 2f);
                    shapeIndex = simulation.Shapes.Add(box);
                    bodyInertia = box.ComputeInertia(effectiveMass);
                }
                else
                {
                    var capsule = new Capsule(shapeRadius, shapeHalfLength * 2f);
                    shapeIndex = simulation.Shapes.Add(capsule);
                    bodyInertia = capsule.ComputeInertia(effectiveMass);
                }

                bodyInertia = ApplyLimbInertia(
                    bodyInertia, def, meshVolume != null || useStructuralMeshGeometry || def.HasMeshFit || limbLength > 0f);
                if (def.SoftBody && meshVolume == null && !softChainLinks.Contains(def.Name))
                    SoftTissue.SpreadInertia(ref bodyInertia, Vector3.Distance(capsuleCenter, boneWorldPos));

                // Allow sleeping even with settle collision; external kinematic colliders can wake
                // the corpse on contact, while permanent awake bodies keep solving tiny jitter.
                var sleepThreshold = RagdollSleepThreshold;
                var bodyDesc = BodyDescription.CreateDynamic(
                    new RigidPose(capsuleCenter, capsuleWorldRot),
                    bodyInertia,
                    new CollidableDescription(shapeIndex, 0.04f),
                    new BodyActivityDescription(sleepThreshold));

                var bodyHandle = simulation.Bodies.Add(bodyDesc);

                if (def.SoftBody)
                    softBodyBodyHandles.Add(bodyHandle.Value);

                // Seed the body with the velocity the death animation was carrying at handoff, so an
                // in-motion animation flows continuously into physics instead of freezing at rest.
                if (handoffSeedVel.TryGetValue(def.Name, out var seed))
                {
                    var maxLin = ctx.ActiveClassProfile.ClassConstants.MaxLinearVelocity;
                    var maxAng = ctx.ActiveClassProfile.ClassConstants.MaxAngularVelocity;
                    var br = simulation.Bodies.GetBodyReference(bodyHandle);
                    var centerVelocity = seed.Lin;
                    if (meshVolume != null)
                        centerVelocity += Vector3.Cross(seed.Ang, capsuleCenter - boneWorldPos);
                    br.Velocity.Linear = ClampVectorLength(centerVelocity, maxLin);
                    br.Velocity.Angular = ClampVectorLength(seed.Ang, maxAng);
                }

                // Resolve the constraint parent by walking up the config parent chain to
                // the nearest ancestor that actually exists in this skeleton. On a complete
                // human skeleton the direct parent always resolves, so this matches on the
                // first step and behaves identically to a direct lookup. On monster skeletons
                // that lack intermediate bones (e.g. no neck bone between chest and head),
                // this keeps the leaf bone attached to its nearest present ancestor instead of
                // orphaning it into an unconstrained free body that drifts away from the corpse.
                int parentBoneIdx = -1;
                var ancestorName = def.ParentName;
                while (ancestorName != null)
                {
                    if (nameToIndex.TryGetValue(ancestorName, out var pIdx))
                    {
                        parentBoneIdx = pIdx;
                        if (ancestorName != def.ParentName)
                            log.Info($"[Ragdoll Init] '{def.Name}' parent '{def.ParentName}' missing; attached to ancestor '{ancestorName}'");
                        break;
                    }

                    ancestorName = defByName.TryGetValue(ancestorName, out var ancestorDef)
                        ? ancestorDef.ParentName
                        : null;
                }

                ragdollBones.Add(new RagdollBone
                {
                    BoneIndex = boneIdx,
                    ParentBoneIndex = parentBoneIdx,
                    BodyHandle = bodyHandle,
                    Name = def.Name,
                    CapsuleToBoneOffset = capsuleToBoneOffset,
                    SegmentHalfLength = segmentHalfLength,
                    CapsuleRadius = shapeRadius,
                    CapsuleHalfLength = shapeHalfLength,
                    ColliderShape = runtimeColliderShape,
                    BoxHalfExtents = shapeBoxHalfExtents,
                    ShapeCenterOffset = shapeCenterOffset,
                    HullCorners = hullCorners,
                    HullEdges = hullEdges,
                    MeshGeometry = meshVolume,
                    MeshLod = meshLod,
                    Mass = effectiveMass,
                });


                // Log initial state for diagnostics
                if (settings.RagdollVerboseLog)
                {
                    var logCapsuleY = Vector3.Transform(Vector3.UnitY, capsuleWorldRot);
                    log.Info($"[Ragdoll Init] '{def.Name}' idx={boneIdx} " +
                             $"bonePos=({boneWorldPos.X:F3},{boneWorldPos.Y:F3},{boneWorldPos.Z:F3}) " +
                             $"capsuleCenter=({capsuleCenter.X:F3},{capsuleCenter.Y:F3},{capsuleCenter.Z:F3}) " +
                             $"shape={runtimeColliderShape} meshGeometry={useStructuralMeshGeometry} hull={(hullCorners?.Length ?? 0)} " +
                             $"radius={shapeRadius:F3} segHalf={segmentHalfLength:F3} bodyHalfY={shapeHalfLength:F3} " +
                             $"capsuleY=({logCapsuleY.X:F3},{logCapsuleY.Y:F3},{logCapsuleY.Z:F3})");
                }
            }

            return new BodyBuildResult(resolvedTotalMass, requiredRigLift, initialMeshPenetration, initialMeshPenetrationBone);
        }

        /// <summary>The startup correction for mesh bodies that start below the ground: the whole rig and its joint
        /// anchors are lifted together.</summary>
        internal void ApplyStartupLift(in BodyBuildResult bodies, BonePoses poses, float terrainCorrection)
        {
            var simulation = ctx.Simulation!;
            var boneWorldPositions = poses.WorldPositions;
            var initialMeshPenetration = bodies.InitialMeshPenetration;
            var initialMeshPenetrationBone = bodies.InitialMeshPenetrationBone;
            var requiredRigLift = bodies.RequiredRigLift;

            // Only a measured uphill overlap may shift proxies. Large proxy lifts fight Follow.
            var startupLift = MathF.Max(terrainCorrection,
                initialMeshPenetration > 0f ? initialMeshPenetration + 0.005f : 0f);
            if (startupLift > 0f)
            {
                // Ordinary corrections are centimetres. Cap corrupt/remote terrain samples so one bad
                // ray cannot teleport the corpse; residual overlap is handled by damped contact recovery.
                var lift = MathF.Min(startupLift, 0.35f);
                var offset = Vector3.UnitY * lift;
                foreach (var rb in ragdollBones)
                {
                    var body = simulation.Bodies.GetBodyReference(rb.BodyHandle);
                    body.Pose.Position += offset;
                    body.UpdateBounds();
                }
                var liftedNames = new List<string>(boneWorldPositions.Keys);
                foreach (var name in liftedNames)
                    boneWorldPositions[name] += offset;
                log.Info($"[Ragdoll Init] uniformly lifted rig by {lift:F3}m (requested {startupLift:F3}m; deepest mesh='{initialMeshPenetrationBone}').");
            }
            else if (requiredRigLift > 0f)
            {
                log.Info($"[Ragdoll Init] proxy ground penetration {requiredRigLift:F3}m left to contact recovery.");
            }
        }

        /// <summary>Pass 3: each joint's own constraints, the connected pairs and the soft-tissue leashes.</summary>
        internal void CreateJoints(RagdollBoneDef[] BoneDefs, BonePoses poses,
            Dictionary<string, BindPoseHingeFrame> bindPoseHingeFrames, HashSet<(int, int)>? connectedPairs,
            LimbRootRelief? rootRelief)
        {
            var simulation = ctx.Simulation!;
            var boneWorldPositions = poses.WorldPositions;
            var boneWorldRotations = poses.WorldRotations;

            // --- Pass 3: Add constraints between connected bones ---
            // One invariant anatomical topology: positional sockets own pivots; passive angular
            // constraints own allowed coordinates and bounds; finite motors provide only friction.
            var boneIdxToBodyHandle = new Dictionary<int, BodyHandle>();
            foreach (var rb in ragdollBones)
                boneIdxToBodyHandle[rb.BoneIndex] = rb.BodyHandle;

            // One structural stiffness for fall, contact and grab. Keeping this above 45 Hz removes
            // visible anchor sag without retuning the rig when an external grab begins.
            var jointSpring = new SpringSettings(RagdollTuning.JointSpringFrequency, 1.5f);
            // Foot positional joint is firmer than the body default: it absorbs the hardest
            // ground-impact impulses and otherwise rubber-bands first.
            var footJointSpring = new SpringSettings(RagdollTuning.FootJointSpringFrequency, 1.5f);
            // The shoulder girdle has two positional links (chest->clavicle->upper arm). At the
            // generic stiffness both links can stretch in the same direction, making a loaded arm look
            // detached even though neither individual error is dramatic. Foot joints already prove
            // 60 Hz is stable at this solver cadence, so apply the same floor locally to the girdle.
            var shoulderJointSpring = new SpringSettings(
                MathF.Max(60f, RagdollTuning.JointSpringFrequency), 1.5f);
            var limitSpring = new SpringSettings(RagdollTuning.LimitSpringFrequency, 1);
            // Tier C (swing) — soft-edge spring for BALL swing limits: low frequency +
            // overdamped, so a joint sliding into its range edge decelerates and settles
            // instead of pinning on a hard 90 Hz wall at the extreme angle. Hinges keep
            // the hard wall (a soft knee fold-stop reads as hyperextension).
            var ballSwingSpring = new SpringSettings(RagdollTuning.SoftLimitFrequency, RagdollTuning.SoftLimitDamping);
            var motorDamping = 0.01f;

            // Every joint's anatomical axes come from its own parent bone (JointModel.ResolveJointFrame, per
            // joint below): the skeleton's forward / up / lateral axes turned by how far the parent bone is
            // from its reference orientation, baked into the PARENT body's local frame so they tumble with the
            // body. Not the character's facing, and not each limb's death pose.
            joints.BeginRig();
            var boneNameByIndex = new Dictionary<int, string>(ragdollBones.Count);
            foreach (var rb in ragdollBones)
                boneNameByIndex[rb.BoneIndex] = rb.Name;

            // BEPU's TwistLimit measurement degenerates once a ball joint's swing exceeds ~90
            // degrees. Keep the full configured swing cone and skip twist limits on wide joints.
            const float ballJointMaxSwing = 1.40f;

            for (int i = 0; i < ragdollBones.Count; i++)
            {
                var rb = ragdollBones[i];
                if (rb.ParentBoneIndex < 0) continue;
                if (!boneIdxToBodyHandle.TryGetValue(rb.ParentBoneIndex, out var parentHandle)) continue;

                // When self-collision is enabled, exclude nearby pairs (1-2 hops). A moving limb
                // (the swing arc of an active fall, not just a resting pose) can sweep a 2-hop
                // neighbor — foot into thigh, toe into shin — and that contact fights the joint
                // constraints connecting them, which a resting corpse never triggers.
                if (connectedPairs != null)
                {
                    // Exclude direct parent-child (they share a joint anchor)
                    var lo = Math.Min(rb.BodyHandle.Value, parentHandle.Value);
                    var hi = Math.Max(rb.BodyHandle.Value, parentHandle.Value);
                    connectedPairs.Add((lo, hi));

                    // Also exclude grandparent (2 hops) — nearby bodies in the chain would
                    // cause collision forces that stretch the spring constraints between them.
                    var parentRb = ragdollBones.Find(r => r.BoneIndex == rb.ParentBoneIndex);
                    if (parentRb.ParentBoneIndex >= 0 && boneIdxToBodyHandle.TryGetValue(parentRb.ParentBoneIndex, out var grandparentHandle))
                    {
                        // The upper arm reaches across the body: it does meet the chest, away from the shoulder.
                        if (rootRelief != null && IsUpperArmBone(skeletonProfile, rb.Name))
                            rootRelief.Add(rb.BodyHandle.Value, grandparentHandle.Value, rb.CapsuleHalfLength);
                        else
                        {
                            lo = Math.Min(rb.BodyHandle.Value, grandparentHandle.Value);
                            hi = Math.Max(rb.BodyHandle.Value, grandparentHandle.Value);
                            connectedPairs.Add((lo, hi));
                        }
                    }
                }

                // Find the bone definition for this bone
                RagdollBoneDef boneDef = default;
                (ConstraintHandle Handle, SwingLimit Limit)? softCone = null;
                foreach (var def in BoneDefs)
                    if (def.Name == rb.Name) { boneDef = def; break; }

                // Joint anchor is at the child bone's world position
                var anchorWorld = boneWorldPositions[rb.Name];

                var childBodyRef = simulation.Bodies.GetBodyReference(rb.BodyHandle);
                var parentBodyRef = simulation.Bodies.GetBodyReference(parentHandle);

                // Local anchor offsets (world anchor → each body's local space)
                var childLocalAnchor = Vector3.Transform(
                    anchorWorld - childBodyRef.Pose.Position,
                    Quaternion.Inverse(childBodyRef.Pose.Orientation));
                var parentLocalAnchor = Vector3.Transform(
                    anchorWorld - parentBodyRef.Pose.Position,
                    Quaternion.Inverse(parentBodyRef.Pose.Orientation));

                // Segment direction along the child body's capsule axis (used for swing/twist/hinge).
                // This is the direction the limb extends in, NOT the direction from parent body
                // center to anchor (which is wrong for branching joints like shoulders where
                // the parent body is the chest and the child branches off to the side).
                var segDirWorld = Vector3.Transform(Vector3.UnitY, childBodyRef.Pose.Orientation);
                if (segDirWorld.LengthSquared() < 0.001f)
                    segDirWorld = Vector3.UnitY;
                var parentSegDir = Vector3.Transform(Vector3.UnitY, parentBodyRef.Pose.Orientation);
                if (parentSegDir.LengthSquared() < 0.001f)
                    parentSegDir = Vector3.UnitY;

                // The joint's anatomical frame: the parent bone's own forward / up / lateral axes and the
                // child's rest on it, wherever the body is pointing.
                var frame = joints.ResolveJointFrame(rb.Name,
                    boneNameByIndex.TryGetValue(rb.ParentBoneIndex, out var parentBoneName) ? parentBoneName : null,
                    boneWorldRotations, segDirWorld, anchorWorld);

                // --- Positional + angular constraint ---
                // SoftBody bones are never hinges even when their config says so (breast bones shipped
                // with JointType=1): the hinge path would ignore their soft spring settings and
                // strap knee-style swing/twist limits onto them. They take the ball path below,
                // where the SoftBody BallSocket + AngularServo split actually applies.
                if ((boneDef.Joint == JointType.Hinge || IsToeBone(skeletonProfile, rb.Name)) && !boneDef.SoftBody)
                {
                    var toeHinge = IsToeBone(skeletonProfile, rb.Name);
                    Vector3 hingeAxisWorld;
                    Vector3 flexionDirectionWorld;
                    if (bindPoseHingeFrames.TryGetValue(rb.Name, out var kneeBindFrame))
                    {
                        // Bind-pose-derived axis (see BuildBindPoseHingeFrames): pose-independent,
                        // reapplied through the bone's LIVE skeleton rotation every activation.
                        var boneWorldRot = boneWorldRotations[rb.Name];
                        hingeAxisWorld = NormalizeOrFallback(
                            Vector3.Transform(kneeBindFrame.AxisBoneLocal, boneWorldRot), Vector3.UnitX);
                        flexionDirectionWorld = NormalizeOrFallback(
                            Vector3.Transform(kneeBindFrame.FlexionBoneLocal, boneWorldRot), frame.Forward);
                    }
                    else if (toeHinge)
                    {
                        hingeAxisWorld = NormalizeOrFallback(ProjectOntoPlane(
                            Vector3.Transform(Vector3.UnitX, childBodyRef.Pose.Orientation), segDirWorld), Vector3.UnitX);
                        flexionDirectionWorld = NormalizeOrFallback(Vector3.Cross(hingeAxisWorld, parentSegDir), frame.Forward);
                    }
                    else
                    {
                        // A hinge the profile lists no reference-pose frame for: the fold direction is the
                        // parent bone's own forward (knee: backward), from the joint's frame.
                        hingeAxisWorld = joints.ComputeProfileHingeAxis(
                            boneDef.AnatomicalRole, parentSegDir, segDirWorld, childBodyRef.Pose.Orientation, frame.Forward);
                        flexionDirectionWorld = joints.ComputeHingeForward(
                            boneDef.AnatomicalRole, hingeAxisWorld, parentSegDir, segDirWorld, frame.Forward);
                    }
                    // Biomechanics: both hinges of a split knee turn about the one knee axis (Ragdoll.BioKnee.cs).
                    var bioKnee = joints.TryBioKneeAxis(rb.Name, boneDef.AnatomicalRole, out var bioKneeAxis);
                    if (bioKnee)
                        hingeAxisWorld = bioKneeAxis;
                    var elbowHinge = boneDef.AnatomicalRole == SkeletonBoneRole.Elbow || IsForearmBone(skeletonProfile, rb.Name);
                    if (elbowHinge)
                    {
                        // An elbow bent at hand-off hinges in the plane it is bent in; the axis found above
                        // is only its reference for a nearly straight arm (ResolveElbowHingeAxis). The fold
                        // direction, which the hyperextension wall below is measured against, rides the
                        // upper arm: Cross(axis, upper arm) does not move when the forearm turns about the
                        // axis. A direction carried by the forearm does (the wall then started the same
                        // ~77 degrees from the forearm whatever the bend, and the elbow could not open).
                        hingeAxisWorld = joints.ResolveElbowHingeAxis(hingeAxisWorld, parentSegDir, segDirWorld);
                        flexionDirectionWorld = NormalizeOrFallback(
                            Vector3.Cross(hingeAxisWorld, parentSegDir), flexionDirectionWorld);
                    }
                    var hingeAxisLocalChild = NormalizeOrFallback(Vector3.Transform(
                        hingeAxisWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)), Vector3.UnitX);
                    var hingeAxisLocalParent = NormalizeOrFallback(Vector3.Transform(
                        hingeAxisWorld, Quaternion.Inverse(parentBodyRef.Pose.Orientation)), Vector3.UnitX);

                    // Position is owned by one joint at the anatomical pivot. Its stiffness never changes
                    // for grab/carry; the same load path is used in every physical state.
                    var hingeBallSocket = new BallSocket
                    {
                        LocalOffsetA = childLocalAnchor,
                        LocalOffsetB = parentLocalAnchor,
                        SpringSettings = toeHinge ? footJointSpring : jointSpring,
                    };
                    simulation.Solver.Add(rb.BodyHandle, parentHandle, hingeBallSocket);

                    var alignmentSpring = new SpringSettings(
                        RagdollTuning.JointSpringFrequency, 2f);
                    // Signed hinge boundaries stay firm and passive. Soft swing limits are deliberately
                    // ball-only; applying them here would soften knee hyperextension.
                    var passiveLimitSpring = new SpringSettings(RagdollTuning.LimitSpringFrequency, 1.5f);
                    var bioElbow = false;
                    if (elbowHinge)
                    {
                        // Biomechanics: the elbow's bounds about the reference pose (Ragdoll.Joints.cs, AddBioElbow) in
                        // place of the swivel hinge on the hand-off bend plane and its two walls.
                        bioElbow = joints.AddBioElbow(rb.Name, rb.BodyHandle, parentHandle);
                        if (!bioElbow)
                        {
                            // The elbow is a two-coordinate joint in this one-bone forearm rig: flexion
                            // around the upper-arm hinge plus pronation/supination around the forearm.
                            // AngularSwivelHinge removes only varus/valgus and leaves those two real axes.
                            var forearmAxisLocalChild = NormalizeOrFallback(Vector3.Transform(
                                segDirWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)), Vector3.UnitY);
                            simulation.Solver.Add(rb.BodyHandle, parentHandle,
                                new AngularSwivelHinge
                                {
                                    LocalSwivelAxisA = forearmAxisLocalChild,
                                    LocalHingeAxisB = hingeAxisLocalParent,
                                    SpringSettings = alignmentSpring,
                                });
    
                            // Hyperextension wall: at straight the forearm is 90 degrees from the flexion
                            // direction; only a small excursion to the wrong side is legal.
                            var flexionLocalParent = NormalizeOrFallback(Vector3.Transform(
                                flexionDirectionWorld, Quaternion.Inverse(parentBodyRef.Pose.Orientation)), Vector3.UnitZ);
                            var forearmLocalChild = NormalizeOrFallback(Vector3.Transform(
                                segDirWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)), Vector3.UnitY);
                            var extensionLimit = new SwingLimit
                            {
                                AxisLocalA = forearmLocalChild,
                                AxisLocalB = flexionLocalParent,
                                // An elbow handed over bent starts inside the wall by construction (its bend
                                // is flexion about the axis taken from it). A nearly straight one keeps its
                                // reference axis, and an animation may pose it a few degrees past straight:
                                // the wall opens to hold that start pose (ContainStart), never more.
                                MaximumSwingAngle = joints.ContainStart($"{rb.Name} extension", DegreesToRadians(95f), segDirWorld, flexionDirectionWorld),
                                SpringSettings = passiveLimitSpring,
                            };
                            var extensionHandle = simulation.Solver.Add(rb.BodyHandle, parentHandle, extensionLimit);
                            joints.AddSwingStressMonitor(new SwingStressMonitor
                            {
                                Bone = rb.Name,
                                Child = rb.BodyHandle,
                                Parent = parentHandle,
                                AxisLocalChild = extensionLimit.AxisLocalA,
                                AxisLocalParent = extensionLimit.AxisLocalB,
                                LimitAngle = extensionLimit.MaximumSwingAngle,
                            });
    
                            // Flexion wall, measured directly between the upper-arm and forearm axes.
                            var parentSegmentLocal = NormalizeOrFallback(Vector3.Transform(
                                parentSegDir, Quaternion.Inverse(parentBodyRef.Pose.Orientation)), Vector3.UnitY);
                            var flexionLimit = new SwingLimit
                            {
                                AxisLocalA = forearmLocalChild,
                                AxisLocalB = parentSegmentLocal,
                                MaximumSwingAngle = DegreesToRadians(140f),
                                SpringSettings = passiveLimitSpring,
                            };
                            simulation.Solver.Add(rb.BodyHandle, parentHandle, flexionLimit);
                        }

                        // A single, conservative pronation/supination coordinate. The wrist does not
                        // receive another axial degree of freedom, preventing candy-wrapper twisting.
                        // Biomechanics: the forearm's anatomical pronation and supination from the reference pose
                        // (Ragdoll.Joints.cs, TryAddForearmTwist); otherwise +-65 degrees about the hand-off pose.
                        if (!joints.TryAddForearmTwist(rb.Name, rb.BodyHandle, parentHandle, hingeAxisWorld))
                        {
                            var axialBasis = CreateTwistBasis(segDirWorld, hingeAxisWorld);
                            simulation.Solver.Add(rb.BodyHandle, parentHandle,
                                new TwistLimit
                                {
                                    LocalBasisA = Quaternion.Normalize(
                                        Quaternion.Inverse(childBodyRef.Pose.Orientation) * axialBasis),
                                    LocalBasisB = Quaternion.Normalize(
                                        Quaternion.Inverse(parentBodyRef.Pose.Orientation) * axialBasis),
                                    MinimumAngle = DegreesToRadians(-65f),
                                    MaximumAngle = DegreesToRadians(65f),
                                    SpringSettings = passiveLimitSpring,
                                });
                        }
                    }
                    else
                    {
                        // Knee: one true rotational degree of freedom. AngularHinge owns the plane;
                        // TwistLimit owns the signed interval. There is no target angle and therefore
                        // no source that can pump a suspended shin toward straight.
                        // Biomechanics: the long shin also turns about its own axis (the screw-home, its stop
                        // and wall in Ragdoll.BioKnee.cs): a swivel hinge, whose swivel axis is the shin as handed
                        // over, made perpendicular to the knee axis so the first step moves nothing.
                        var swivelAxisWorld = segDirWorld - hingeAxisWorld * Vector3.Dot(segDirWorld, hingeAxisWorld);
                        if (bioKnee && swivelAxisWorld.LengthSquared() > 1e-4f && joints.BioKneeSwivels(rb.Name, boneDef.AnatomicalRole))
                            simulation.Solver.Add(rb.BodyHandle, parentHandle,
                                new AngularSwivelHinge
                                {
                                    LocalSwivelAxisA = NormalizeOrFallback(Vector3.Transform(
                                        Vector3.Normalize(swivelAxisWorld), Quaternion.Inverse(childBodyRef.Pose.Orientation)), Vector3.UnitY),
                                    LocalHingeAxisB = hingeAxisLocalParent,
                                    SpringSettings = alignmentSpring,
                                });
                        else
                            simulation.Solver.Add(rb.BodyHandle, parentHandle,
                                new AngularHinge
                                {
                                    LocalHingeAxisA = hingeAxisLocalChild,
                                    LocalHingeAxisB = hingeAxisLocalParent,
                                    SpringSettings = alignmentSpring,
                                });

                        // Biomechanics: the knee's bounds act on the whole knee instead of on each hinge, and it
                        // has no fold stop and no straightening servo (Ragdoll.BioKnee.cs).
                        if (bioKnee)
                            joints.AddBioKneeBounds(rb.Name, boneDef.AnatomicalRole, rb.BodyHandle, parentHandle, passiveLimitSpring);
                        else
                        {
                            // TwistLimit measures parent B relative to child A. Reversing the measurement
                            // axis makes anatomical flexion positive for the axis convention above.
                            var childFlexionBasis = CreateTwistBasis(-hingeAxisWorld, segDirWorld);
                            var parentFlexionBasis = CreateTwistBasis(-hingeAxisWorld, parentSegDir);
                            simulation.Solver.Add(rb.BodyHandle, parentHandle,
                                new TwistLimit
                                {
                                    LocalBasisA = Quaternion.Normalize(
                                        Quaternion.Inverse(childBodyRef.Pose.Orientation) * childFlexionBasis),
                                    LocalBasisB = Quaternion.Normalize(
                                        Quaternion.Inverse(parentBodyRef.Pose.Orientation) * parentFlexionBasis),
                                    MinimumAngle = DegreesToRadians(toeHinge ? -10f : -5f),
                                    MaximumAngle = DegreesToRadians(toeHinge ? 45f : 145f),
                                    SpringSettings = passiveLimitSpring,
                                });
                        }
                    }

                    // Tier C — the anatomical flexion range of this hinge (knee/elbow; a no-op for the toe,
                    // whose SwingMinLimit defaults to "off"; the passive rest below is the knee's alone,
                    // see HasPassiveHingeRest): with the
                    // RagdollAnatomicalRom Advanced Filter on it is the fold-stop's cap. The signed interval
                    // about the hinge axis (which side is flexion, where hyperextension stops) is the joint's
                    // own limit above, always on.
                    JointRom hingeRom = default;
                    bool hasHingeRom = settings.RagdollAnatomicalRom &&
                        (boneDef.AnatomicalRole == SkeletonBoneRole.Knee || boneDef.AnatomicalRole == SkeletonBoneRole.Elbow) &&
                        TryGetAnatomicalRom(skeletonProfile, rb.Name, out hingeRom);

                    if (!bioKnee && !bioElbow)
                    {
                        joints.AddAnatomicalHingeFoldStop(rb.BodyHandle, parentHandle, childBodyRef, parentBodyRef,
                            boneDef, hingeAxisWorld, parentSegDir, segDirWorld, passiveLimitSpring,
                            hasHingeRom ? hingeRom.FlexionMax : (float?)null);
                        joints.AddAnatomicalHingeRestBias(rb.BodyHandle, parentHandle, childBodyRef, parentBodyRef,
                            boneDef, hingeAxisWorld, parentSegDir, segDirWorld);
                    }

                    if (settings.RagdollVerboseLog)
                        log.Info($"[Ragdoll Joint] '{rb.Name}' passive signed joint axis=({hingeAxisWorld.X:F2},{hingeAxisWorld.Y:F2},{hingeAxisWorld.Z:F2})");
                }
                else
                {

                    // BallSocket: positional connection
                    // Soft bodies use low frequency + low damping for jiggle
                    var ballSocket = new BallSocket
                    {
                        LocalOffsetA = childLocalAnchor,
                        LocalOffsetB = parentLocalAnchor,
                        SpringSettings = boneDef.SoftBody
                            ? new SpringSettings(boneDef.SoftSpringFreq, boneDef.SoftSpringDamp)
                            : boneDef.AnatomicalRole == SkeletonBoneRole.Foot
                                ? footJointSpring
                                : (IsClavicleBone(skeletonProfile, rb.Name) || IsUpperArmBone(skeletonProfile, rb.Name))
                                    ? shoulderJointSpring
                                : jointSpring,
                    };
                    // A jiggle joint is soft on purpose — firming it up for a carry would just make the
                    // chest rigid.
                    simulation.Solver.Add(rb.BodyHandle, parentHandle, ballSocket);

                    // Feet went through this two-axis swivel-hinge frame briefly; reverted back to
                    // the generic ball cone below (see the else branch) — under a hard landing
                    // impulse the extra rigid coupling fought the solver and showed up as ankle
                    // stretch/distortion. Wrists keep it; there was no report of a wrist problem.
                    var isDistalFrame = IsHandBone(skeletonProfile, rb.Name);
                    if (isDistalFrame)
                    {
                        var longAxisWorld = NormalizeOrFallback(segDirWorld, Vector3.UnitY);
                        var transverseWorld = ProjectOntoPlane(
                            Vector3.Transform(Vector3.UnitX, childBodyRef.Pose.Orientation), longAxisWorld);
                        transverseWorld = NormalizeOrFallback(transverseWorld,
                            joints.ComputeFallbackBallTwistReference(longAxisWorld));
                        var secondTransverseWorld = NormalizeOrFallback(
                            Vector3.Cross(longAxisWorld, transverseWorld), Vector3.UnitZ);
                        var swivelWorld = secondTransverseWorld;
                        var hingeWorld = transverseWorld;

                        simulation.Solver.Add(rb.BodyHandle, parentHandle,
                            new AngularSwivelHinge
                            {
                                LocalSwivelAxisA = NormalizeOrFallback(Vector3.Transform(
                                    swivelWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)), Vector3.UnitZ),
                                LocalHingeAxisB = NormalizeOrFallback(Vector3.Transform(
                                    hingeWorld, Quaternion.Inverse(parentBodyRef.Pose.Orientation)), Vector3.UnitX),
                                SpringSettings = new SpringSettings(
                                    RagdollTuning.JointSpringFrequency, 2f),
                            });

                        // The swivel-hinge also accepts an inverted transverse axis. Keep the
                        // hand's transverse normal in its original forearm-relative hemisphere
                        // so axial flipping cannot hide from the longitudinal swing cone.
                        // The 80-degree cap leaves room for the full 55-degree wrist bend.
                        simulation.Solver.Add(rb.BodyHandle, parentHandle,
                            new SwingLimit
                            {
                                AxisLocalA = NormalizeOrFallback(Vector3.Transform(
                                    secondTransverseWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)), Vector3.UnitZ),
                                AxisLocalB = NormalizeOrFallback(Vector3.Transform(
                                    secondTransverseWorld, Quaternion.Inverse(parentBodyRef.Pose.Orientation)), Vector3.UnitZ),
                                MaximumSwingAngle = DegreesToRadians(80f),
                                SpringSettings = new SpringSettings(
                                    RagdollTuning.JointSpringFrequency, 2f),
                            });

                        // Limit the two permitted bend axes as a compact reach cone.
                        var childLongLocal = NormalizeOrFallback(Vector3.Transform(
                            longAxisWorld, Quaternion.Inverse(childBodyRef.Pose.Orientation)), Vector3.UnitY);
                        var parentReferenceLocal = NormalizeOrFallback(Vector3.Transform(
                            longAxisWorld, Quaternion.Inverse(parentBodyRef.Pose.Orientation)), Vector3.UnitY);
                        var distalSwing = new SwingLimit
                        {
                            AxisLocalA = childLongLocal,
                            AxisLocalB = parentReferenceLocal,
                            MaximumSwingAngle = DegreesToRadians(55f),
                            SpringSettings = ballSwingSpring,
                        };
                        var distalSwingHandle = simulation.Solver.Add(rb.BodyHandle, parentHandle, distalSwing);
                        joints.RecordSwingLimit(rb.Name, distalSwingHandle, distalSwing);
                        joints.AddSwingStressMonitor(new SwingStressMonitor
                        {
                            Bone = rb.Name,
                            Child = rb.BodyHandle,
                            Parent = parentHandle,
                            AxisLocalChild = distalSwing.AxisLocalA,
                            AxisLocalParent = distalSwing.AxisLocalB,
                            LimitAngle = distalSwing.MaximumSwingAngle,
                        });
                    }
                    else
                    {
                        // Generic ball joints retain their configured cone. Shoulder/clavicle edges use
                        // the firm boundary because the whole arm can otherwise hold them far outside it.
                        // Tier C (swing), only while the RagdollAnatomicalRom Advanced Filter is on:
                        //  - a joint with a range-of-motion entry (hips, shoulders, the spine chain) gets
                        //    DIRECTIONAL anatomical limits below — a symmetric cone cannot hold flexion 95° /
                        //    abduction 45° / adduction 25° at once (hip splay);
                        //  - the other joints of the trunk and the limb roots (clavicle, spine, neck, head) keep
                        //    their configured cone and twist range, but measured from the joint's REST on its
                        //    parent (the reference pose), not from the pose the body happened to be handed over in.
                        //  - the ankle keeps its range around the hand-off pose: the ground, not the shin, decides
                        //    where a planted foot points, and a range fixed on the shin makes a straight leg under
                        //    load buckle sideways at the knee instead of folding (measured, RAGDOLL_JOINT_MODEL.md).
                        // Both read the joint's frame, so they hold in any body orientation. Cloth, soft tissue
                        // and weapon bones have no anatomical rest: the pose they hang in is theirs.
                        JointRom swingRom = default;
                        var hasSwingRom = settings.RagdollAnatomicalRom &&
                            (boneDef.AnatomicalRole == SkeletonBoneRole.Hip ||
                             boneDef.AnatomicalRole == SkeletonBoneRole.Spine ||
                             boneDef.AnatomicalRole == SkeletonBoneRole.Shoulder) &&
                            TryGetAnatomicalRom(skeletonProfile, rb.Name, out swingRom);
                        var restReferenced = settings.RagdollAnatomicalRom && !hasSwingRom && frame.FromReferencePose &&
                            (boneDef.AnatomicalRole == SkeletonBoneRole.Hip ||
                             boneDef.AnatomicalRole == SkeletonBoneRole.Spine ||
                             boneDef.AnatomicalRole == SkeletonBoneRole.Shoulder ||
                             boneDef.AnatomicalRole == SkeletonBoneRole.Head);
                        if (hasSwingRom && boneDef.AnatomicalRole == SkeletonBoneRole.Hip)
                            joints.RegisterHip(rb.Name, rb.BodyHandle, parentHandle, frame);
                        var hipKneecapCaps = hasSwingRom && boneDef.AnatomicalRole == SkeletonBoneRole.Hip;

                        if (boneDef.SwingLimit > 0)
                        {
                            var axisChildLocal = Vector3.Transform(segDirWorld,
                                Quaternion.Inverse(childBodyRef.Pose.Orientation));
                            var axisParentLocal = Vector3.Transform(segDirWorld,
                                Quaternion.Inverse(parentBodyRef.Pose.Orientation));
                            // Neck/head get the same hard wall as the shoulder girdle: their swing cone
                            // is narrow (~14°) by design, and on the soft spring the head can overshoot
                            // it under a fast torso motion and visibly lag/float before snapping back —
                            // a hard wall stops it right at the limit instead.
                            var coneSpring = IsClavicleBone(skeletonProfile, rb.Name) || IsUpperArmBone(skeletonProfile, rb.Name) ||
                                              rb.Name == skeletonProfile.Landmarks.Neck || rb.Name == skeletonProfile.Landmarks.Head
                                ? limitSpring
                                : ballSwingSpring;

                            var effectiveCone = boneDef.SwingLimit;
                            var neutralCone = effectiveCone;
                            // Biomechanics: the passive curves shape the spine's range; its walls only catch what they cannot hold.
                            if (joints.TrySpinalWalls(rb.Name, out var spinalCone, out _))
                                effectiveCone = neutralCone = MathF.Max(effectiveCone, spinalCone);
                            var coneAxisParentLocal = axisParentLocal;
                            if (hasSwingRom)
                            {
                                effectiveCone = MathF.Max(effectiveCone, MathF.Max(
                                    MathF.Max(swingRom.FlexionMax, swingRom.ExtensionMax),
                                    MathF.Max(swingRom.AbductionMax, swingRom.AdductionMax)));

                                // The directional caps below own the real anatomical shape; this
                                // bounding cone becomes a hard wall (not a soft suggestion around the
                                // death pose). Its axis is the joint's neutral on the parent: for a
                                // symmetric range the segment's rest direction; for a directional one the
                                // anatomical position the clinical angles are measured from, the limb
                                // hanging along the parent's own down.
                                var anatConeAxis = JointModel.IsSymmetricSwing(swingRom) ? frame.RestSegment : -frame.Up;
                                neutralCone = effectiveCone;
                                effectiveCone = joints.ContainStart($"{rb.Name} cone", effectiveCone, segDirWorld, anatConeAxis);
                                coneAxisParentLocal = Vector3.Normalize(Vector3.Transform(
                                    anatConeAxis, Quaternion.Inverse(parentBodyRef.Pose.Orientation)));
                                coneSpring = limitSpring;
                            }
                            else if (restReferenced)
                            {
                                effectiveCone = joints.ContainStart($"{rb.Name} cone", effectiveCone, segDirWorld, frame.RestSegment);
                                coneAxisParentLocal = Vector3.Normalize(Vector3.Transform(
                                    frame.RestSegment, Quaternion.Inverse(parentBodyRef.Pose.Orientation)));
                            }

                            var swingLimit = new SwingLimit
                            {
                                AxisLocalA = axisChildLocal,
                                AxisLocalB = coneAxisParentLocal,
                                MaximumSwingAngle = effectiveCone,
                                SpringSettings = coneSpring,
                            };
                            var swingHandle = joints.AddRecoverableSwing(rb.Name, rb.BodyHandle, parentHandle, neutralCone, swingLimit, true);
                            joints.RecordSwingLimit(rb.Name, swingHandle, swingLimit);
                            softCone = (swingHandle, swingLimit);
                            joints.AddSwingStressMonitor(new SwingStressMonitor
                            {
                                Bone = rb.Name,
                                Child = rb.BodyHandle,
                                Parent = parentHandle,
                                AxisLocalChild = axisChildLocal,
                                AxisLocalParent = coneAxisParentLocal,
                                LimitAngle = effectiveCone,
                            });

                            // Anatomical boundary caps are WALLS (hard limitSpring): riding them on the
                            // soft-edge spring let body weight shove the legs 40° past every limit.
                            if (hasSwingRom)
                                joints.AddDirectionalSwingLimits(rb.Name, rb.BodyHandle, parentHandle,
                                    childBodyRef, parentBodyRef, segDirWorld, frame, swingRom,
                                    ballSwingSpring, limitSpring);

                            // Hip axial rotation: capped via the kneecap-facing axis (below), which
                            // stays valid at any flexion — see AddKneecapFacingLimits.
                            // Biomechanics: those caps admit a kneecap turned to face backwards; the turn itself has a
                            // stop measured from the reference pose (Ragdoll.Joints.cs, AddHipRotationStop).
                            if (hipKneecapCaps)
                            {
                                joints.AddKneecapFacingLimits(rb.Name, rb.BodyHandle, parentHandle,
                                    childBodyRef, parentBodyRef, frame, limitSpring);
                                joints.AddHipRotationStop(rb.Name, rb.BodyHandle, parentHandle, frame, limitSpring);
                            }

                            // Ankle dorsiflexion wall. The symmetric cone above treats "sole tips up
                            // toward the shin" and "toes point down away from the shin" as equally
                            // legal, but real dorsiflexion (~20°) is far more restricted than
                            // plantarflexion (~45°) — this is what let the foot fold up flush against
                            // the shin. Always on (not the RagdollAnatomicalRom Advanced Filter): at
                            // neutral standing the foot axis is ~90° from the shin's own down axis;
                            // dorsiflexing swings the foot axis TOWARD "up" (away from "down", angle
                            // increases past 90°), plantarflexing swings it TOWARD "down" (angle
                            // decreases, unaffected by this wall). One-sided by construction.
                            if (boneDef.AnatomicalRole == SkeletonBoneRole.Foot)
                            {
                                var dorsiflexionMax = TryGetAnatomicalRom(skeletonProfile, rb.Name, out var footRom)
                                    ? footRom.FlexionMax
                                    : DegreesToRadians(20f);
                                var shinDownLocalParent = Vector3.Normalize(Vector3.Transform(
                                    parentSegDir, Quaternion.Inverse(parentBodyRef.Pose.Orientation)));
                                var dorsiflexionLimit = new SwingLimit
                                {
                                    AxisLocalA = axisChildLocal,
                                    AxisLocalB = shinDownLocalParent,
                                    MaximumSwingAngle = MathF.PI / 2f + dorsiflexionMax,
                                    SpringSettings = limitSpring,
                                };
                                simulation.Solver.Add(rb.BodyHandle, parentHandle, dorsiflexionLimit);
                                joints.AddSwingStressMonitor(new SwingStressMonitor
                                {
                                    Bone = rb.Name,
                                    Child = rb.BodyHandle,
                                    Parent = parentHandle,
                                    AxisLocalChild = axisChildLocal,
                                    AxisLocalParent = shinDownLocalParent,
                                    LimitAngle = dorsiflexionLimit.MaximumSwingAngle,
                                });
                            }
                        }

                        // C2: when ROM is on, take the axial range from the anatomical table (correct
                        // clinical asymmetry); otherwise use the hand-set boneDef twist values.
                        var ballTwistMin = boneDef.TwistMinAngle;
                        var ballTwistMax = boneDef.TwistMaxAngle;
                        if (settings.RagdollAnatomicalRom && TryGetAnatomicalRom(skeletonProfile, rb.Name, out var ballRom))
                        {
                            ballTwistMin = ballRom.AxialMin;
                            ballTwistMax = ballRom.AxialMax;
                        }
                        // Biomechanics: the passive curves shape the spine's twist; its walls only catch what they cannot hold
                        // (widened after the anatomical range, so a profile's range for a spinal joint does not narrow them).
                        if (joints.TrySpinalWalls(rb.Name, out _, out var spinalTwist))
                        {
                            ballTwistMin = MathF.Min(ballTwistMin, -spinalTwist);
                            ballTwistMax = MathF.Max(ballTwistMax, spinalTwist);
                        }
                        // Hips with ROM: the kneecap-facing caps above replace this TwistLimit — its
                        // measurement degenerates past ~90° of swing, exactly in the kicked-up poses
                        // where a corpse thigh would otherwise spin freely.
                        if ((ballTwistMin != 0 || ballTwistMax != 0) &&
                            !hipKneecapCaps &&
                            boneDef.SwingLimit <= ballJointMaxSwing)
                        {
                            var refDir = joints.ComputeAnatomicalBallTwistReference(segDirWorld, parentSegDir);
                            var twistBasis = CreateTwistBasis(segDirWorld, refDir);
                            // The parent's side of the measurement. Off the anatomical range of motion it is
                            // the same basis, so zero twist is the hand-off pose. On it, zero twist is the
                            // joint's rest: the child's basis turned back to where it sits in the reference
                            // pose on the parent, and the range opened if the hand-off twist is outside it.
                            var originalMin = ballTwistMin;
                            var originalMax = ballTwistMax;
                            var parentTwistBasis = twistBasis;
                            if ((hasSwingRom || restReferenced) && frame.FromReferencePose)
                            {
                                parentTwistBasis = Quaternion.Normalize(Quaternion.Inverse(frame.RestToLive) * twistBasis);
                                joints.ContainStartTwist($"{rb.Name} twist",
                                    JointModel.MeasureTwist(twistBasis, parentTwistBasis), ref ballTwistMin, ref ballTwistMax);
                            }
                            joints.AddRecoverableTwist(rb.Name, rb.BodyHandle, parentHandle, originalMin, originalMax,
                                new TwistLimit
                                {
                                    LocalBasisA = Quaternion.Normalize(
                                        Quaternion.Inverse(childBodyRef.Pose.Orientation) * twistBasis),
                                    LocalBasisB = Quaternion.Normalize(
                                        Quaternion.Inverse(parentBodyRef.Pose.Orientation) * parentTwistBasis),
                                    MinimumAngle = ballTwistMin,
                                    MaximumAngle = ballTwistMax,
                                    SpringSettings = limitSpring,
                                });
                        }
                    }
                }

                // Angular constraint: soft bodies use AngularServo (spring return to the rest shape),
                // rigid bodies use AngularMotor (velocity damping only).
                if (boneDef.SoftBody)
                {
                    // Target the ASSEMBLY-TIME relative orientation (same convention as the Ankle
                    // Weld above), not Identity: the child capsule is aligned along parent→bone
                    // while the parent capsule follows its own segment, so an Identity target
                    // would wrench the soft bone toward the parent's orientation the instant the
                    // ragdoll fires — a visible twist snap on activation. Soft tissue eases from there to
                    // its reference pose (Ragdoll.SoftTissueShape.cs).
                    var servo = new AngularServo
                    {
                        TargetRelativeRotationLocalA = Quaternion.Normalize(
                            Quaternion.Inverse(childBodyRef.Pose.Orientation) * parentBodyRef.Pose.Orientation),
                        // Finite force cap (was float.MaxValue): the spring settings define the
                        // stiffness; the cap only saturates when the servo FIGHTS another
                        // constraint (SwingLimit at the cone edge), where unlimited torque on a
                        // centimeter-scale body is exactly what flings it.
                        ServoSettings = new ServoSettings(float.MaxValue, 0f, 100f),
                        SpringSettings = new SpringSettings(softChainLinks.Contains(rb.Name)
                            ? boneDef.SoftServoFreq
                            : SoftTissue.ServoFrequency(boneDef.SoftServoFreq, childBodyRef.LocalInertia, childLocalAnchor),
                            boneDef.SoftServoDamp),
                    };

                    // The joint also leashes the body: a diverging one is snapped back to its anchor
                    // instead of dragging its skin off-screen.
                    softTissue.AddJoint(rb.Name, parentBoneName, rb.BodyHandle, parentHandle, childLocalAnchor, parentLocalAnchor,
                        frame, servo, simulation.Solver.Add(rb.BodyHandle, parentHandle, servo), softCone);
                }
                else
                {
                    // Friction, not a weld — see JointFrictionFraction.
                    var motor = new AngularMotor
                    {
                        TargetVelocityLocalA = Vector3.Zero,
                        Settings = new MotorSettings(joints.ResolveJointFriction(rb), motorDamping),
                    };
                    joints.RecordMotor(rb.Name,
                        simulation.Solver.Add(rb.BodyHandle, parentHandle, motor), motor, rb.BodyHandle, parentHandle);
                }
            }
        }

        // === Heavy body: limb inertia ===
        //
        // This is the lever that mass is NOT. Gravity's torque on a limb scales with its mass, and the
        // limb's resistance to being turned scales with its mass too — they cancel exactly, so multiplying
        // the whole rig's mass moves it not one bit differently. That is the entire answer to why turning
        // the mass up never did anything. Inertia is a different quantity: raise it and a limb takes longer
        // to spin up and longer to stop, which is the whole visual signature of weight. An oak door and a
        // cardboard one of the same size swing quite differently.
        //
        // But the correction has to be ANISOTROPIC, and the first attempt at this was not — it scaled the
        // whole tensor by 2.5, and that is where the syrupy, stiff feel came from.
        //
        // Inertia goes as the square of the radius, so the error in these capsules is not spread evenly:
        //   - About the limb's own LONG axis (a shin barrel-rolling about itself) inertia is governed almost
        //     entirely by the radius. Ours is 35mm where a real shin is nearer 60mm — an underestimate of
        //     roughly threefold. A capsule is very nearly a line about this axis, so it barrel-rolls for
        //     almost nothing: exactly the twitchiness that reads as weightless.
        //   - About the TRANSVERSE axes (the shin swinging end-over-end about the knee) inertia is dominated
        //     by the limb's LENGTH, which the model gets right. That number was already close to correct.
        //
        // Slowing the transverse axes by 2.5 therefore did not add weight; it added treacle, and it did it
        // on precisely the swings a body's weight is read from. Fix the axis that is wrong and leave the one
        // that is right.
        private const float LimbInertiaLongAxis = 3f;      // barrel-roll: badly underestimated
        private const float LimbInertiaTransverse = 1.2f;  // end-over-end: already about right

        /// <summary>
        /// Both the capsule and the box shapes here are built with their LOCAL Y along the bone segment (see
        /// CreateCapsuleRotation), so Y is the long axis and X/Z are the transverse ones — and for these
        /// shapes the tensor is diagonal in that frame, which is what makes this clean.
        /// </summary>
        private BodyInertia ApplyLimbInertia(
            BodyInertia inertia,
            in RagdollBoneDef def,
            bool geometryIsMeshDerived)
        {
            if (geometryIsMeshDerived) return inertia;

            // This Advanced Filter only corrects deterministic fallback volumes whose thin radius
            // underestimates long-axis inertia. A mesh-derived shape already computed inertia from the
            // visible geometry; applying this again would double-correct it. Applying
            // the same local-Y tensor change to pelvis, spine, head, palms, fingers, cloth and soft
            // tissue would give unrelated shapes a made-up preferred axis.
            var name = SideStrippedBoneName(skeletonProfile, def.Name);
            var isLongLimb = skeletonProfile.Classes.LongLimbRoots.Matches(name);
            if (!isLongLimb)
                return inertia;

            // The solver stores the INVERSE tensor, so scaling inertia up means scaling this down.
            var longAxis = 1f / MathF.Max(0.01f, LimbInertiaLongAxis);
            var transverse = 1f / MathF.Max(0.01f, LimbInertiaTransverse);

            inertia.InverseInertiaTensor.XX *= transverse;
            inertia.InverseInertiaTensor.YY *= longAxis;
            inertia.InverseInertiaTensor.ZZ *= transverse;
            // Off-diagonals are zero for these shapes in their own frame; scale them with the transverse
            // terms anyway so a future non-diagonal shape degrades sensibly rather than silently.
            inertia.InverseInertiaTensor.YX *= transverse;
            inertia.InverseInertiaTensor.ZX *= transverse;
            inertia.InverseInertiaTensor.ZY *= transverse;
            return inertia;
        }

        // a6-12
        /// <summary>Simulation teardown: the set of soft-tissue bodies.</summary>
        internal void Teardown() => ClearSoftBodies();

        /// <summary>A new rig: no soft-tissue bodies yet.</summary>
        internal void ClearSoftBodies()
        {
            softBodyBodyHandles.Clear();
            softChainLinks.Clear();
        }
    }
}
