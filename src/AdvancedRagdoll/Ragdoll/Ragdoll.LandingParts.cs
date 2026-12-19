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
    /// <summary>What a segment (parent bone to bone) of another character is to a body falling on it.</summary>
    private enum LandingPart : byte
    {
        /// <summary>Not body: cloth, tail, weapons, hands, feet, hair, ears, accessories, helper bones.</summary>
        None,
        /// <summary>Hips to head, with the shoulders and the hips' sides.</summary>
        Trunk,
        /// <summary>Upper arms and thighs.</summary>
        UpperLimb,
        /// <summary>Forearms and shins: they count on a character that is down, not on one that stands and swings them.</summary>
        LowerLimb,
    }

    /// <summary>
    /// Which segments of a skeleton the body handoff counts (Ragdoll.BodyHandoff.cs). Found from the profile's landmarks:
    /// the segments between two of them, whatever bones lie on the way, so everything that merely hangs on the body
    /// is left out without being named.
    /// </summary>
    private static class LandingParts
    {
        // Without landmarks: a segment belongs to the trunk when at least this share of all the skeleton's length hangs
        // on it. A tail, a weapon, a leg or a wing carries less; the spine carries the limbs and the neck.
        private const float TrunkShare = 0.25f;
        // Nothing carries that much when everything starts at one bone (a machine, a blob): then what is attached to that
        // bone and carries at least this share.
        private const float HubShare = 0.1f;

        internal static LandingPart[] Classify(IHostSkeleton skel, SkeletonProfile profile)
        {
            var count = Math.Min(skel.BoneCount, skel.ParentCount);
            var parts = new LandingPart[count];
            if (!FromLandmarks(skel, profile.Landmarks, parts)) FromTopology(skel, profile.Classes, parts);
            return parts;
        }

        private static bool FromLandmarks(IHostSkeleton skel, SkeletonLandmarks l, LandingPart[] parts)
        {
            // What the segments that lead on from a landmark are; the hands, feet and toes lead nowhere.
            var from = new Dictionary<int, LandingPart>();
            var to = new List<int>();
            void Mark(string name, LandingPart part)
            {
                var bone = ResolveBoneIndex(skel, name);
                if (bone < 0 || bone >= parts.Length) return;
                from[bone] = part;
                to.Add(bone);
            }
            foreach (var name in new[] { l.Pelvis, l.BellyFollow, l.LowerSpine, l.MidSpine, l.Chest, l.Neck, l.Head, l.Clavicle.Left, l.Clavicle.Right })
                Mark(name, LandingPart.Trunk);
            foreach (var name in new[] { l.UpperArm.Left, l.UpperArm.Right, l.Thigh.Left, l.Thigh.Right })
                Mark(name, LandingPart.UpperLimb);
            foreach (var name in new[] { l.Forearm.Left, l.Forearm.Right, l.Shin.Left, l.Shin.Right, l.Calf.Left, l.Calf.Right })
                Mark(name, LandingPart.LowerLimb);
            foreach (var name in new[] { l.Hand.Left, l.Hand.Right, l.Foot.Left, l.Foot.Right })
                Mark(name, LandingPart.None);

            // The belly helper sits on the hips, but a ragdoll leaves it hanging in the air where they were: no segment
            // from it is body.
            var belly = ResolveBoneIndex(skel, l.BellyFollow);
            var trunk = false;
            foreach (var end in to)
            {
                var start = skel.Parent(end);
                for (var guard = 0; start >= 0 && !from.ContainsKey(start) && guard < parts.Length; guard++) start = skel.Parent(start);
                if (start < 0 || from[start] == LandingPart.None) continue;
                for (var bone = end; bone != start; bone = skel.Parent(bone))
                    if (belly < 0 || skel.Parent(bone) != belly) parts[bone] = from[start];
                trunk |= from[start] == LandingPart.Trunk;
            }
            return trunk;
        }

        private static void FromTopology(IHostSkeleton skel, SkeletonBoneClasses classes, LandingPart[] parts)
        {
            // Length of everything from a segment outward; cloth and weapons do not count.
            var carried = new float[parts.Length];
            var total = 0f;
            for (var bone = parts.Length - 1; bone > 0; bone--)
            {
                var parent = skel.Parent(bone);
                // Bones come after their parents; anything else is no chain to follow.
                if (parent < 0 || parent >= bone || IsRootMarker(skel, parent)) continue;
                var name = bone < skel.BoneNameCount ? skel.BoneName(bone) : null;
                if (name != null && (classes.Cloth.Matches(name) || classes.Weapon.Matches(name))) { carried[bone] = 0f; continue; }
                var length = SegmentLength(skel, parent, bone);
                if (!float.IsFinite(length)) continue;
                total += length;
                carried[bone] += length;
                carried[parent] += carried[bone];
            }
            var any = false;
            for (var bone = 1; bone < parts.Length; bone++)
            {
                var parent = skel.Parent(bone);
                if (total > 0f && carried[bone] >= total * TrunkShare && !IsRootMarker(skel, parent) &&
                    SegmentLength(skel, parent, bone) >= NpcMinSegmentLength)
                {
                    parts[bone] = LandingPart.Trunk;
                    any = true;
                }
            }
            if (any || total <= 0f) return;

            // The bone most of the skeleton hangs on, as far out as that holds.
            var hub = 0;
            for (var bone = 1; bone < parts.Length; bone++)
                if (carried[bone] >= total * 0.5f) hub = bone;
            var largest = -1;
            for (var bone = 1; bone < parts.Length; bone++)
            {
                if (carried[bone] <= 0f || skel.Parent(bone) != hub) continue;
                if (largest < 0 || carried[bone] > carried[largest]) largest = bone;
                if (carried[bone] >= total * HubShare) parts[bone] = LandingPart.Trunk;
            }
            if (largest >= 0) parts[largest] = LandingPart.Trunk;
        }

        /// <summary>The skeleton's root on the floor: the segment from it to the hips runs through empty air.</summary>
        internal static bool IsRootMarker(IHostSkeleton skel, int bone)
        {
            var at = skel.ModelPose[bone].Translation;
            return skel.Parent(bone) < 0 && new Vector3(at.X, at.Y, at.Z).Length() < 0.01f;
        }

        internal static float SegmentLength(IHostSkeleton skel, int parent, int bone)
        {
            var a = skel.ModelPose[parent].Translation;
            var b = skel.ModelPose[bone].Translation;
            return Vector3.Distance(new Vector3(a.X, a.Y, a.Z), new Vector3(b.X, b.Y, b.Z));
        }
    }
}
