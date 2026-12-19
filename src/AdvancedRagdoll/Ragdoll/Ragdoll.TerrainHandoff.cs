// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;
using AdvancedRagdoll.Recording;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    private (int Index, float Radius, string Name)[]? terrainProbes;
    private float terrainLift;
    private int terrainSamples, terrainMisses;
    private int terrainRejected, terrainFallbacks, terrainWeakNormals;
    private string TerrainStats() => $"terrain samples={terrainSamples} misses={terrainMisses} " +
        $"rejected={terrainRejected} longRays={terrainFallbacks} weakNormals={terrainWeakNormals}";
    private float minimumClearance;
    private string? closestBone;

    // Predict only during automatic waits. Sample at the moving bone's destination,
    // not just under the feet. Preserve the previous pose for the velocity handoff.
    private bool ApproachingTerrain(float dt)
    {
        var mode = GroundContact.ClampMode(settings.GroundContactMode);
        if (mode == GroundContactMode.Disabled) return false;
        if (!handoffSampleValid || handoffPrevPos == null || dt < .001f || dt > .1f) return false;
        var skel = skeletons.TryGetSkeleton(targetCharacterAddress);
        if (skel == null || !skel.HasRoot || skel.BoneCount != handoffPrevCount)
        {
            terrainProbes = null;
            return false;
        }
        var root = skel.Root;
        var scale = GetCharacterScale(targetCharacterAddress, skel);
        if (terrainProbes == null)
        {
            var l = skeletonProfile.Landmarks;
            (int, float, string) Probe(string name, float radius) => (ResolveBoneIndex(skel, name), radius, name);
            terrainProbes = [
                Probe(l.Head, .105f), Probe(l.Chest, .125f), Probe(l.Pelvis, .105f),
                Probe(l.Hand.Left, .035f), Probe(l.Hand.Right, .035f),
                Probe(l.Forearm.Left, .05f), Probe(l.Forearm.Right, .05f),
                Probe(l.Shin.Left, .06f), Probe(l.Shin.Right, .06f)
            ];
        }

        bool Floor(Vector3 point, float reference, out float height)
        {
            height = reference;
            var origin = new Vector3(point.X, reference + 1.1f, point.Z);
            if (!world.Raycast(RaycastSite.HandoffTerrain, origin, -Vector3.UnitY, 1.6f, out var hit))
            {
                terrainFallbacks++;
                origin.Y = reference + TerrainRaycastStartYOffset;
                if (!world.Raycast(RaycastSite.HandoffTerrain, origin, -Vector3.UnitY, TerrainRaycastDistance, out hit))
                {
                    terrainMisses++;
                    return false;
                }
            }
            // A vertical hit can have a valid position without a usable normal.
            // Keep the near-floor band even on the rig builder's longer ray.
            if (!float.IsFinite(hit.Point.Y) || hit.Point.Y < reference - .5f || hit.Point.Y > reference + 1.1f)
            {
                terrainRejected++;
                return false;
            }
            if (!float.IsFinite(hit.Normal.Y) || MathF.Abs(hit.Normal.Y) < .45f)
            {
                terrainWeakNormals++;
                var n = Vector3.Cross(hit.V2 - hit.V1, hit.V3 - hit.V1);
                if (n.LengthSquared() > 1e-12f && MathF.Abs(Vector3.Normalize(n).Y) < .45f)
                {
                    terrainRejected++;
                    return false;
                }
            }
            height = hit.Point.Y;
            return true;
        }

        var pose = skel.ModelPose;
        var floor = root.Position.Y;
        string? contact = null;
        var worst = float.PositiveInfinity;
        var rise = 0f;
        foreach (var (index, radius, name) in terrainProbes)
        {
            if ((uint)index >= (uint)handoffPrevCount) continue;
            var t = pose[index].Translation;
            var now = root.Position + Vector3.Transform(new Vector3(t.X, t.Y, t.Z) * scale, root.Rotation);
            var prev = handoffSkelPos + Vector3.Transform(handoffPrevPos[index] * handoffSkelScale, handoffSkelRot);
            var velocity = (now - prev) / dt;
            if (!float.IsFinite(velocity.LengthSquared()) || velocity.LengthSquared() > 225f) continue;
            var extent = radius * scale.Y;
            var bottom = now - Vector3.UnitY * extent;
            var future = bottom + velocity * .075f;
            if (MathF.Min(bottom.Y, future.Y) > floor + 1f) continue;
            if (!Floor(bottom, floor, out var here)) continue;
            terrainSamples++;
            var gap = bottom.Y - here;
            if (gap < minimumClearance)
            {
                minimumClearance = gap;
                closestBone = name;
            }
            var ahead = here;
            if (MathF.Abs(future.X - bottom.X) + MathF.Abs(future.Z - bottom.Z) > .01f &&
                !Floor(future, floor, out ahead)) ahead = here;
            // A planted knee or palm can graze the floor in a normal pose. Give the
            // smaller limb proxies more tolerance than the head and torso on flat ground.
            var uphill = ahead - floor >= .05f && future.Y <= ahead && future.Y - ahead < gap;
            var head = name == skeletonProfile.Landmarks.Head;
            var chest = name == skeletonProfile.Landmarks.Chest;
            // Relaxed: only what has clearly sunk in, not what is about to touch or grazes. The death animations lay
            // the body on flat ground by themselves, a few centimetres deep.
            var crossing = mode switch
            {
                GroundContactMode.SlopesOnly => false,
                GroundContactMode.Relaxed => (head || chest) && gap < -.05f,
                _ => head || chest
                    ? gap < -.02f || (gap <= (head ? .04f : .02f) && velocity.Y < -.05f && future.Y < ahead - .025f)
                    : gap < -.035f,
            };
            if (!uphill && !crossing) continue;
            terrainLift = MathF.Max(terrainLift, Math.Clamp(-gap, 0f, .025f));
            if (gap >= worst) continue;
            worst = gap;
            contact = name;
            rise = here - floor;
        }
        if (contact == null) return false;
        log.Info($"Ragdoll: terrain handoff actor=0x{targetCharacterAddress:X} bone={contact} gap={worst:F3}m " +
                 $"rise={rise:F3}m start={elapsed:F3}s correction={terrainLift:F3}m mode={mode} {TerrainStats()}");
        return true;
    }
}
