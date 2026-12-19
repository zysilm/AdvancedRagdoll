// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Recording;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    /// <summary>A character's body as capsules, as fixed data (which segments, how thick, whether they count only while
    /// its own ragdoll moves it), built once per skeleton.</summary>
    private sealed class BodyVolumeTemplate
    {
        public nint Draw;
        public int BoneCount;
        public Vector3 Scale;
        public int Count;
        public (int Bone, int Parent, float HalfLength, float Radius, float Center, bool OnlyDown)[] Segments = Array.Empty<(int, int, float, float, float, bool)>();
        public string?[] Names = Array.Empty<string?>();
        /// <summary>Where the capsules were when they were last posed: a sphere around them (its centre from the root), and
        /// when that was. Radius 0: never yet.</summary>
        public Vector3 Middle;
        public float Radius, PosedAt;
    }

    /// <summary>
    /// The bodies a waiting ragdoll may fall onto: every character the host lets it collide with (its selected NPCs and
    /// extra collision actors), the local player, and every character with a ragdoll (the pose board), so a ragdoll made
    /// without collision targets still sees the bodies on the ground. Each is given as the capsules of its body, without
    /// cloth, tail, weapons, hands and feet (<see cref="CharacterColliders.DescribeVolume"/>), posed by its own ragdoll's
    /// published pose when physics drives it, by its animation otherwise.
    /// <para>Cost: the candidates are listed a few times a second; every frame each one is only checked for being alive
    /// and for its distance, and bones are read for those within reach alone (others: a few times a second).</para>
    /// </summary>
    private sealed class NearBodySource : IHostNearBodies
    {
        // Seconds between two listings of the candidates. A character that appears in between is seen this much later; one
        // that disappears is caught by the liveness check of every frame.
        private const float ListInterval = 0.25f;
        // A root farther away than this is never near (the distance at which a started ragdoll parks a character's
        // colliders too), so a character's bones are first read when it comes this close.
        private const float FirstReadDistance = NpcCollisionUpdateRadius;
        // An animated character is posed at least every ListInterval; in between, its volume can have moved this far from
        // where it was relative to its root (2 m/s; the fastest fall recorded averages less over that time).
        private const float ReachMargin = 0.5f;
        // Around the bones of a ragdoll (whose bounds are this frame's): the thickest capsule.
        private const float ThicknessMargin = 0.2f;

        private readonly SimulationContext ctx;
        private readonly IHostColliders colliders;
        private readonly IHostPoseBoard board;
        private readonly CharacterColliders characterColliders;
        private readonly List<BoardActor> candidates = new();
        private readonly List<BoardActor> boardActors = new();
        private readonly List<ColliderCandidate> selected = new();
        private readonly Dictionary<nint, BodyVolumeTemplate> templates = new();
        private IReadOnlyList<nint>? extras;
        private float nextListing;

        internal NearBodySource(SimulationContext ctx, IHostColliders colliders, IHostPoseBoard board,
            CharacterColliders characterColliders)
        {
            this.ctx = ctx;
            this.colliders = colliders;
            this.board = board;
            this.characterColliders = characterColliders;
        }

        /// <summary>Seconds since the activation (the ragdoll sets it before every read).</summary>
        internal float Elapsed;

        /// <summary>Forgets every other character (addresses are only good while they were just listed).</summary>
        internal void Reset()
        {
            candidates.Clear();
            templates.Clear();
            extras = null;
            nextListing = 0f;
        }

        private void List()
        {
            candidates.Clear();
            boardActors.Clear();
            // Ragdolls first: their entry carries the entity id, which tells a reused address from the character.
            if (!board.ListActors(boardActors)) return;
            foreach (var actor in boardActors) Add(actor.Actor, actor.Entity);
            Add(ctx.Actors.LocalPlayer, 0);
            if (!colliders.HasSelector) return;
            selected.Clear();
            colliders.GetSelectedNpcs(selected);
            foreach (var npc in selected)
                if (npc.HasCharacter) Add(npc.Address, 0);
            // Listed once per activation: the host builds this list anew on every call.
            extras ??= colliders.GetExtraColliders();
            for (var i = 0; i < extras.Count; i++) Add(extras[i], 0);

            void Add(nint actor, uint entity)
            {
                if (actor == 0 || actor == ctx.TargetCharacterAddress) return;
                foreach (var known in candidates)
                    if (known.Actor == actor) return;
                candidates.Add(new BoardActor(actor, entity));
            }
        }

        public int Read(Vector3 center, float radius, List<NearBody> into)
        {
            if (Elapsed >= nextListing)
            {
                List();
                nextListing = Elapsed + ListInterval;
            }
            var count = 0;
            for (var i = 0; i < candidates.Count; i++)
            {
                var (actor, entity) = candidates[i];
                // Before anything is read from it: a despawned character's address is not to be touched.
                if (!ctx.Actors.IsAlive(actor, entity)) continue;
                templates.TryGetValue(actor, out var template);
                var driven = board.TryRead(actor, out var published);
                if (driven)
                {
                    var scale = template?.Scale ?? (ctx.TryGetVisualScale(actor, out var drawn) ? drawn : published.Root.Scale);
                    published.ModelBounds(out var middle, out var extent);
                    var at = NpcModelToWorld(middle, published.Root.Position, published.Root.Rotation, scale);
                    var reach = radius + (extent + ThicknessMargin) * CollisionScale(scale);
                    if (!(Vector3.DistanceSquared(at, center) <= reach * reach)) continue;
                }
                else
                {
                    var at = ctx.Actors.GetPosition(actor, ActorSite.ColliderRoot);
                    if (!(Vector3.DistanceSquared(at, center) <= FirstReadDistance * FirstReadDistance)) continue;
                    if (template is { Radius: > 0f } && Elapsed - template.PosedAt < ListInterval)
                    {
                        var reach = radius + template.Radius + ReachMargin;
                        if (Vector3.DistanceSquared(at + template.Middle, center) > reach * reach) continue;
                    }
                }

                IHostSkeleton? skel = null;
                if (!driven || template == null)
                {
                    skel = ctx.Skeletons.TryGetSkeleton(actor);
                    if (skel == null || !skel.HasRoot) continue;
                    if (template == null || template.Draw != skel.DrawIdentity || template.BoneCount != skel.BoneCount)
                    {
                        templates[actor] = template = new BodyVolumeTemplate();
                        characterColliders.DescribeVolume(skel, template);
                    }
                    template.Scale = ctx.GetCharacterScale(actor, skel);
                }
                if (template!.Count == 0) continue;

                if (into.Count <= count) into.Add(new NearBody());
                var body = into[count];
                body.Actor = actor;
                body.Ragdoll = driven;
                var root = driven ? published.Root : skel!.Root;
                ReadOnlySpan<BoneQs> pose = driven ? published.Pose.AsSpan(0, published.Count) : skel!.ModelPose;
                template.PosedAt = Elapsed;
                if (Pose(template, root, pose, center, radius, body)) count++;
            }
            return count;
        }

        public string? BoneName(nint actor, int bone)
        {
            if (!templates.TryGetValue(actor, out var template)) return null;
            for (var i = 0; i < template.Count; i++)
                if (template.Segments[i].Bone == bone) return template.Names[i];
            return null;
        }

        /// <summary>The template's capsules in this pose (as TrackCharacterColliders places the colliders); true when one
        /// of them reaches into the sphere.</summary>
        private static bool Pose(BodyVolumeTemplate template, RootTransform root, ReadOnlySpan<BoneQs> pose,
            Vector3 center, float radius, NearBody body)
        {
            body.Reserve(template.Count);
            body.Count = 0;
            var near = false;
            var thickness = CollisionScale(template.Scale);
            var min = new Vector3(float.MaxValue);
            var max = new Vector3(float.MinValue);
            var thickest = 0f;
            for (var i = 0; i < template.Count; i++)
            {
                ref var s = ref template.Segments[i];
                if (s.OnlyDown && !body.Ragdoll) continue;
                if (s.Bone >= pose.Length || s.Parent >= pose.Length) continue;
                var p = pose[s.Parent].Translation;
                var c = pose[s.Bone].Translation;
                var from = NpcModelToWorld(new Vector3(p.X, p.Y, p.Z), root.Position, root.Rotation, template.Scale);
                var to = NpcModelToWorld(new Vector3(c.X, c.Y, c.Z), root.Position, root.Rotation, template.Scale);
                var length = Vector3.Distance(from, to);
                if (!float.IsFinite(length)) continue;
                var axis = length > 0.01f ? (to - from) / length : Vector3.Zero;
                var middle = from + axis * (length * s.Center);
                var half = axis * (s.HalfLength * thickness);
                ref var capsule = ref body.Capsules[body.Count++];
                capsule.A = middle - half;
                capsule.B = middle + half;
                capsule.Radius = s.Radius * thickness;
                capsule.Bone = s.Bone;
                var extent = s.HalfLength * thickness + capsule.Radius;
                min = Vector3.Min(min, Vector3.Min(capsule.A, capsule.B));
                max = Vector3.Max(max, Vector3.Max(capsule.A, capsule.B));
                thickest = MathF.Max(thickest, capsule.Radius);
                near |= Vector3.DistanceSquared(middle, center) <= (radius + extent) * (radius + extent);
            }
            if (body.Count > 0)
            {
                template.Middle = (min + max) * 0.5f - root.Position;
                template.Radius = (max - min).Length() * 0.5f + thickest;
            }
            return near;
        }
    }
}
