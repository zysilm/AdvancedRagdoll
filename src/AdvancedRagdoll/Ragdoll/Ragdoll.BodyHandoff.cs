// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    private readonly BodyHandoff bodyHandoff;
    private readonly IHostNearBodies? nearBodies;
    private readonly NearBodySource? liveNearBodies;
    // The character this activation's physics started on; 0 = it started for another reason.
    private nint bodyHandoffOnto;

    // The same automatic waits as the terrain handoff: physics starts when the dying body is coming down on another
    // character, instead of letting the animation carry it through.
    private bool ApproachingBody(float dt)
    {
        if (GroundContact.ClampMode(settings.GroundContactMode) == GroundContactMode.Disabled) return false;
        // With character collision off the started ragdoll would fall through the other body just as the animation does.
        if (nearBodies == null || !settings.NpcCollisionActive) return false;
        if (!handoffSampleValid || handoffPrevPos == null || dt < .001f || dt > .1f) return false;
        var skel = skeletons.TryGetSkeleton(targetCharacterAddress);
        if (skel == null || !skel.HasRoot || skel.BoneCount != handoffPrevCount) return false;
        var previous = new RootTransform(handoffSkelPos, handoffSkelRot, handoffSkelScale);
        if (!bodyHandoff.ReadParts(skel, GetCharacterScale(targetCharacterAddress, skel), handoffPrevPos, previous,
                out var center, out var radius))
            return false;
        if (liveNearBodies != null) liveNearBodies.Elapsed = elapsed;
        var count = nearBodies.Read(center, radius, bodyHandoff.Others);
        if (count > 0 && rec != null) recorder.NearBodies(bodyHandoff.Others, count);
        if (!bodyHandoff.Decide(dt, count, out var hit)) return false;

        bodyHandoffOnto = hit.Onto;
        log.Info($"Ragdoll: body handoff actor=0x{targetCharacterAddress:X} onto=0x{hit.Onto:X} " +
                 $"({(hit.Ragdoll ? "ragdoll" : "animated")}) bone={hit.Part} " +
                 $"other={nearBodies.BoneName(hit.Onto, hit.Bone) ?? $"#{hit.Bone}"} depth={hit.Depth:F3}m " +
                 $"approach={hit.Approach:F2}m/s gap={hit.Gap:F3}m drop={hit.Drop:P0} start={elapsed:F3}s");
        return true;
    }

    /// <summary>The character a body handoff started on is a collider of this ragdoll, also when the ragdoll was made
    /// without collision targets: or the body would start early only to fall through it.</summary>
    private void BuildBodyHandoffCollider()
    {
        if (bodyHandoffOnto == nint.Zero || !settings.NpcCollisionActive) return;
        // Both are ragdolls whose animation may be frozen mid-fall: whoever collides with them uses the published pose.
        host.PoseBoard?.FollowColliders(targetCharacterAddress);
        host.PoseBoard?.FollowColliders(bodyHandoffOnto);
        foreach (var state in npcCollisionStates)
            if (state.NpcAddress == bodyHandoffOnto) return;
        var scale = settings.RagdollNpcCollisionScale;
        BuildCharacterCollision(bodyHandoffOnto, "body landed on", scale,
            settings.RagdollNpcCollisionAutoSize ? NpcDefaultBoneRadius : NpcDefaultBoneRadius * scale);
    }

    /// <summary>
    /// Whether a body whose death animation still plays is coming down on another character. Pure over what it is given
    /// each frame: the target's pose now and the frame before, and the capsules of the characters near it
    /// (<see cref="IHostNearBodies"/>, recorded), so a replay decides the same.
    /// <para>Measured on 65 recorded deaths: the hips stay within 7 % of
    /// their standing height while the stance sways and blends, drop to the knees (50 %) in 0.3 s at up to 2.9 m/s,
    /// stay there for 1-1.5 s, and topple with head, chest and hips at 0.5-2.9 m/s. The limits below were checked by
    /// playing those deaths next to a lying and a standing dressed body at 20 000 places around them: 93 % of the falls
    /// that went 5 cm or more into the parts that count start, half of them 0.08 s or more before they are that deep, and
    /// 2 % of those that never touch them.</para>
    /// </summary>
    private sealed class BodyHandoff
    {
        // How far ahead contact is predicted: the terrain handoff's look-ahead. Physics then starts 0-4 frames before the
        // animation would touch, so the contact solver meets the body at its surface, not inside it.
        private const float LookAhead = 0.075f;          // s
        // The collapse has begun once the hips are this much lower than they stood. Twice the sway of the stance
        // (7 % at most), and passed within 0.1 s of the first real drop. Until then nothing starts: in a crowd the
        // bodies touch all the time.
        private const float CollapseDrop = 0.15f;
        // Thighs and upper arms count from here: between the sway and the knees (50 %), so a body that has gone down to
        // its knees on another one starts, and one that only dips or bows does not.
        private const float LimbDrop = 1f / 3f;
        // Reading the others starts here, below CollapseDrop, so their motion and any overlap from before the collapse
        // are known by the time it counts; until then a waiting body costs nothing.
        private const float ReadDrop = 0.05f;
        // A thigh or upper arm must come down ON the other body: the direction of contact points at least this much
        // downward (30 degrees below level). Beside somebody the arms swing into them sideways at full speed.
        private const float LimbDownward = 0.5f;
        // The part must itself move toward the other body, along the contact direction, at least this fast (and no
        // slower relative to it). Kneeling bodies drift at up to 0.2 m/s; a toppling part is over 0.5 m/s by the time it
        // has moved its own thickness. A part sliding along the other body has nearly none of its speed in this direction.
        private const float MinimumApproach = 0.3f;      // m/s
        // How deep the part is predicted to press in. The capsules stand for flesh that gives by a couple of
        // centimetres, and at a fast fall one frame is 4 cm: less than this is a graze.
        private const float CoreDepth = 0.04f;           // m
        private const float LimbDepth = 0.06f;           // m
        // On top of an overlap that was already there when the collapse began (died standing in the crowd, or on a
        // corpse): clearly deeper than that.
        private const float OverlapExtraDepth = 0.04f;   // m
        // Bodies farther apart than this have separated: an overlap from before counts as a new contact afterwards.
        private const float SeparatedGap = 0.02f;        // m
        // A faster point is an animation blend or a teleport, not a fall (the terrain handoff's limit).
        private const float MaximumSpeed = 15f;          // m/s
        // How far around the parts other characters are looked for: what a part can cover within the look-ahead at the
        // fastest fall recorded (2.9 m/s), doubled.
        private const float SearchMargin = 0.45f;        // m

        private struct Part
        {
            public string Name;
            public int Bone, End;
            public float Along, Radius;                  // share of the bone-to-end segment; unscaled radius
            public bool Core;
            public Vector3 A, B, PreviousA, PreviousB;
            public float Thickness;                      // radius as drawn
            public bool Valid;
        }

        private sealed class Track
        {
            public int Frame = -2;
            public int Count;
            public BodyCapsule[] Previous = Array.Empty<BodyCapsule>();
            public float[] Overlap = Array.Empty<float>();
        }

        internal readonly struct Hit
        {
            public nint Onto { get; init; }
            public bool Ragdoll { get; init; }
            public string Part { get; init; }
            public int Bone { get; init; }
            public float Depth { get; init; }
            public float Gap { get; init; }
            public float Approach { get; init; }
            public float Drop { get; init; }
        }

        private readonly SimulationContext ctx;
        private Part[]? parts;
        private int partsBoneCount, pelvis;
        private readonly Dictionary<nint, Track> tracks = new();
        private int frame;
        private float standingHeight, drop;
        private bool reading, collapsing;

        /// <summary>The characters near the target this frame (reused objects).</summary>
        internal readonly List<NearBody> Others = new();

        internal BodyHandoff(SimulationContext ctx) { this.ctx = ctx; }

        internal void Reset()
        {
            parts = null;
            tracks.Clear();
            frame = 0;
            standingHeight = drop = 0f;
            reading = collapsing = false;
        }

        // Head, chest and hips (the trunk between the last two is split in the middle), and the upper limb segments. Feet,
        // shins, hands and forearms are not looked at: they never start it. Radii as the terrain handoff's probes; the
        // thigh and upper arm between those of the trunk and of the lower limb.
        private void ResolveParts(IHostSkeleton skel)
        {
            var l = ctx.Profile.Landmarks;
            partsBoneCount = skel.BoneCount;
            pelvis = ResolveBoneIndex(skel, l.Pelvis);
            var chest = ResolveBoneIndex(skel, l.Chest);
            Part Make(string name, int bone, int end, float along, float radius, bool core) =>
                new() { Name = name, Bone = bone, End = end, Along = along, Radius = radius, Core = core };
            var head = ResolveBoneIndex(skel, l.Head);
            // The thigh nearly to the knee: dropping to the knees on a trunk (20 cm thick) starts it, kneeling on a limb
            // or beside one (under 12 cm) does not reach it. The upper arm without the elbow, which moves with the forearm.
            // The knee: the short segment below it, or the lower leg on a skeleton without one.
            string KneeEnd(bool left) => l.Shin.For(left).Length > 0 ? l.Shin.For(left) : l.Calf.For(left);
            Part Limb(string name, string end, float along, float radius) =>
                Make(name, ResolveBoneIndex(skel, name), ResolveBoneIndex(skel, end), along, radius, false);
            parts =
            [
                Make(l.Head, head, head, 0f, .105f, true),
                Make(l.Chest, chest, pelvis, .5f, .125f, true),
                Make(l.Pelvis, pelvis, chest, .5f, .105f, true),
                Limb(l.Thigh.Left, KneeEnd(true), .85f, .075f), Limb(l.Thigh.Right, KneeEnd(false), .85f, .075f),
                Limb(l.UpperArm.Left, l.Forearm.Left, .7f, .05f), Limb(l.UpperArm.Right, l.Forearm.Right, .7f, .05f),
            ];
        }

        /// <summary>The target's parts now and the frame before, and a sphere that holds them. False while it still
        /// stands, and without hips (an unknown skeleton: there is no telling whether it has collapsed).</summary>
        internal bool ReadParts(IHostSkeleton skel, Vector3 scale, Vector3[] previousPose, RootTransform previousRoot,
            out Vector3 center, out float radius)
        {
            center = default;
            radius = 0f;
            frame++;
            if (parts == null || partsBoneCount != skel.BoneCount) ResolveParts(skel);
            if (pelvis < 0) return false;
            var root = skel.Root;
            var pose = skel.ModelPose;
            var height = pose[pelvis].Translation.Y * scale.Y;
            if (!float.IsFinite(height)) return false;
            standingHeight = MathF.Max(standingHeight, height);
            drop = standingHeight > 0.05f ? 1f - height / standingHeight : 0f;
            reading |= drop >= ReadDrop;
            collapsing |= drop >= CollapseDrop;
            if (!reading) return false;

            var min = new Vector3(float.MaxValue);
            var max = new Vector3(float.MinValue);
            var thickest = 0f;
            for (var i = 0; i < parts!.Length; i++)
            {
                ref var part = ref parts[i];
                part.Valid = part.Bone >= 0 && part.End >= 0;
                if (!part.Valid) continue;
                var a = pose[part.Bone].Translation;
                var b = pose[part.End].Translation;
                part.A = NpcModelToWorld(new Vector3(a.X, a.Y, a.Z), root.Position, root.Rotation, scale);
                part.B = Vector3.Lerp(part.A,
                    NpcModelToWorld(new Vector3(b.X, b.Y, b.Z), root.Position, root.Rotation, scale), part.Along);
                part.PreviousA = NpcModelToWorld(previousPose[part.Bone], previousRoot.Position, previousRoot.Rotation, previousRoot.Scale);
                part.PreviousB = Vector3.Lerp(part.PreviousA,
                    NpcModelToWorld(previousPose[part.End], previousRoot.Position, previousRoot.Rotation, previousRoot.Scale), part.Along);
                part.Thickness = part.Radius * scale.Y;
                part.Valid = float.IsFinite(part.A.LengthSquared() + part.B.LengthSquared() +
                                            part.PreviousA.LengthSquared() + part.PreviousB.LengthSquared());
                if (!part.Valid) continue;
                min = Vector3.Min(min, Vector3.Min(part.A, part.B));
                max = Vector3.Max(max, Vector3.Max(part.A, part.B));
                thickest = MathF.Max(thickest, part.Thickness);
            }
            if (!(min.X <= max.X)) return false;
            center = (min + max) * 0.5f;
            radius = (max - min).Length() * 0.5f + thickest + SearchMargin;
            return true;
        }

        /// <summary>This frame's answer, from the parts just read and the first <paramref name="count"/> of
        /// <see cref="Others"/>; the hit is the part that will be deepest in another body.</summary>
        internal bool Decide(float dt, int count, out Hit hit)
        {
            hit = default;
            var deepest = float.NegativeInfinity;
            for (var i = 0; i < count; i++)
            {
                var other = Others[i];
                if (!tracks.TryGetValue(other.Actor, out var track))
                {
                    tracks[other.Actor] = track = new Track { Overlap = new float[parts!.Length] };
                }
                // Its own motion needs the frame before; without one (it just came near, or was rebuilt) it counts as still.
                var known = track.Frame == frame - 1 && track.Count == other.Count;
                var first = track.Frame < 0;
                for (var p = 0; p < parts!.Length; p++)
                {
                    ref var part = ref parts[p];
                    if (!part.Valid) continue;
                    Examine(part, other, known ? track.Previous : null, dt, out var contact);
                    // The overlap that was there when the collapse began is not a contact, until the two have separated.
                    if (!collapsing || first) track.Overlap[p] = MathF.Max(0f, -contact.NearestGap);
                    // The other one just went down (or got up) and its forearms and shins count from now on: where they
                    // already overlap is no landing on them.
                    else if (track.Count != other.Count) track.Overlap[p] = MathF.Max(track.Overlap[p], -contact.NearestGap);
                    else if (contact.NearestGap > SeparatedGap) track.Overlap[p] = 0f;
                    if (!collapsing || (!part.Core && drop < LimbDrop)) continue;
                    var allowed = track.Overlap[p] > 0f ? track.Overlap[p] + OverlapExtraDepth : 0f;
                    var pressed = contact.Depth - allowed;
                    if (pressed < (part.Core ? CoreDepth : LimbDepth) || pressed <= deepest) continue;
                    deepest = pressed;
                    hit = new Hit
                    {
                        Onto = other.Actor, Ragdoll = other.Ragdoll, Part = part.Name, Bone = contact.Bone,
                        Depth = contact.Depth, Gap = contact.Gap, Approach = contact.Approach, Drop = drop,
                    };
                }
                if (track.Previous.Length < other.Count) track.Previous = new BodyCapsule[Math.Max(24, other.Count)];
                Array.Copy(other.Capsules, track.Previous, other.Count);
                track.Count = other.Count;
                track.Frame = frame;
            }
            return deepest > float.NegativeInfinity;
        }

        private struct Contact
        {
            /// <summary>Surface distance to the nearest capsule of the other body now (negative: overlap).</summary>
            public float NearestGap;
            /// <summary>The deepest predicted contact the part approaches (below zero: none), the gap to that capsule now
            /// and the part's own speed toward it.</summary>
            public float Depth, Gap, Approach;
            public int Bone;
        }

        private static void Examine(in Part part, NearBody other, BodyCapsule[]? previous, float dt, out Contact contact)
        {
            contact = new Contact { NearestGap = float.PositiveInfinity, Depth = float.NegativeInfinity };
            var velocityA = (part.A - part.PreviousA) / dt;
            var velocityB = (part.B - part.PreviousB) / dt;
            var plausible = velocityA.LengthSquared() <= MaximumSpeed * MaximumSpeed &&
                            velocityB.LengthSquared() <= MaximumSpeed * MaximumSpeed;
            for (var i = 0; i < other.Count; i++)
            {
                ref var capsule = ref other.Capsules[i];
                // Most pairs are far apart: their middles say so without the closest points.
                var range = (Vector3.Distance(part.A, part.B) + Vector3.Distance(capsule.A, capsule.B)) * 0.5f +
                            part.Thickness + capsule.Radius + SearchMargin;
                if (Vector3.DistanceSquared(part.A + part.B, capsule.A + capsule.B) > 4f * range * range) continue;
                var distance = ClosestPoints(part.A, part.B, capsule.A, capsule.B, out var s, out var t, out var apart);
                var gap = distance - part.Thickness - capsule.Radius;
                if (!float.IsFinite(gap)) continue;
                contact.NearestGap = MathF.Min(contact.NearestGap, gap);
                if (!plausible || gap > SearchMargin) continue;

                Vector3 otherA = default, otherB = default;
                if (previous != null)
                {
                    otherA = (capsule.A - previous[i].A) / dt;
                    otherB = (capsule.B - previous[i].B) / dt;
                    if (!(otherA.LengthSquared() <= MaximumSpeed * MaximumSpeed && otherB.LengthSquared() <= MaximumSpeed * MaximumSpeed))
                        otherA = otherB = default;
                }
                // Toward the other body: its own motion (a character walking or striking into a kneeling body does not
                // start it) and relative to it (a body falling away from under it does not either).
                var toward = distance > 1e-4f ? -apart / distance : -Vector3.UnitY;
                if (!part.Core && toward.Y > -LimbDownward) continue;
                var own = Vector3.Lerp(velocityA, velocityB, s);
                var approach = Vector3.Dot(own, toward);
                if (approach < MinimumApproach ||
                    Vector3.Dot(own - Vector3.Lerp(otherA, otherB, t), toward) < MinimumApproach) continue;

                // Half way and at the end of the look-ahead: a fast part could be past a thin limb by then.
                var depth = MathF.Max(DepthIn(LookAhead * 0.5f, part, capsule), DepthIn(LookAhead, part, capsule));
                if (depth <= contact.Depth) continue;
                contact.Depth = depth;
                contact.Gap = gap;
                contact.Approach = approach;
                contact.Bone = capsule.Bone;

                float DepthIn(float time, in Part p, in BodyCapsule c) => p.Thickness + c.Radius -
                    ClosestPoints(p.A + velocityA * time, p.B + velocityB * time, c.A + otherA * time, c.B + otherB * time,
                        out _, out _, out _);
            }
        }

        /// <summary>Distance between two segments; <paramref name="s"/> and <paramref name="t"/> are the closest points'
        /// places on them and <paramref name="apart"/> leads from the second to the first.</summary>
        private static float ClosestPoints(Vector3 a0, Vector3 a1, Vector3 b0, Vector3 b1, out float s, out float t, out Vector3 apart)
        {
            var d1 = a1 - a0;
            var d2 = b1 - b0;
            var r = a0 - b0;
            var a = d1.LengthSquared();
            var e = d2.LengthSquared();
            var f = Vector3.Dot(d2, r);
            const float tiny = 1e-9f;
            if (a <= tiny && e <= tiny) s = t = 0f;
            else if (a <= tiny) { s = 0f; t = Math.Clamp(f / e, 0f, 1f); }
            else
            {
                var c = Vector3.Dot(d1, r);
                if (e <= tiny) { t = 0f; s = Math.Clamp(-c / a, 0f, 1f); }
                else
                {
                    var b = Vector3.Dot(d1, d2);
                    var denominator = a * e - b * b;
                    s = denominator > tiny ? Math.Clamp((b * f - c * e) / denominator, 0f, 1f) : 0.5f;
                    t = (b * s + f) / e;
                    if (t < 0f) { t = 0f; s = Math.Clamp(-c / a, 0f, 1f); }
                    else if (t > 1f) { t = 1f; s = Math.Clamp((b - c) / a, 0f, 1f); }
                }
            }
            apart = a0 + d1 * s - (b0 + d2 * t);
            return apart.Length();
        }
    }
}
