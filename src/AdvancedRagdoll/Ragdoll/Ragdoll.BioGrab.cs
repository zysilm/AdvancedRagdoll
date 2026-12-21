// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

// Biomechanics: grabs (the arithmetic is Rig/GripMechanics.cs). Grips.Drive works out every grip's target, hands them to
// ShareBioGrips once per step, then shapes each grip's servo with ShapeBioGrip before submitting it; Grips.Remove asks
// ReleaseBioGrip whether the hand opens over a moment instead of at once, and StepBioReleases opens it.
//
//   one grabber      the grips share one force budget (the strongest grip's, as before) by what each needs
//   the reel         the pull from where the bone lay to the hand never asks the body for more acceleration than that
//                    budget can give it after carrying its weight
//   reach            two targets further apart (or closer) than the chain of bones between the two grips allows are
//                    pulled back onto what the chain can reach, instead of stretching the joints
//   coupling         each grip is a critically damped spring-damper sized on the mass it drives (its share of the
//                    body), not a 120 Hz pin on the one light body it holds; bounded by its share of the budget, so a
//                    body that is blocked lags behind the hand
//   slip             a grip saturated for a while slides along its bone towards the pull, within the bone
//   release          the hand opens over GripReleaseSeconds: the load leaves the joints gradually, so the stretch they
//                    carried does not spring back as a jump (the body leaves with the speed it had)
//
// The grip itself is a point (OneBodyLinearServo): it pins no orientation; the body turns freely about the held point.
// Nothing here runs unless HostSettings.Biomechanics is on and a grip is held (or opening).
public unsafe partial class Ragdoll
{
    private sealed partial class Grips
    {
        private readonly record struct BioGripShare(bool Active, float Total);

        /// <summary>A hand opens over this long (seconds). Guess: of the order of a voluntary finger extension
        /// (about 0.1 s; from memory).</summary>
        private const float GripReleaseSeconds = .1f;

        /// <summary>The weakest acceleration a reel is ever planned with (m/s^2), for a budget that can barely carry the
        /// body. Guess.</summary>
        private const float MinimumReelAcceleration = 1f;

        private sealed class BioGrip
        {
            public float Cap = -1f;           // force cap (N), following the demand
            public float SaturatedSeconds;
            public float ReelSeconds = -1f;   // < 0: not planned yet
            public float ReelElapsed;
            public float Frequency, Damping;  // the coupling as handed to the constraint
            public Vector3 Target;            // what was submitted last
            public Vector3 TargetVelocity;    // how fast the hand moved it, for a release in motion
            public bool HasTarget;
        }

        private sealed class BioRelease
        {
            public ConstraintHandle Handle;
            public BodyHandle Body;
            public Vector3 Offset, Target, Velocity;
            public ServoSettings Servo;
            public SpringSettings Spring;
            public float Left;
        }

        private readonly Dictionary<GrabSlot, BioGrip> bioGrips = new();
        private readonly List<BioRelease> bioReleases = new();
        private readonly List<GrabSlot> bioActive = new();
        private readonly List<int> bioActiveIndex = new();
        private float[] bioDemand = new float[4], bioCaps = new float[4];
        private int bioLastCount;
        private float bioLogTimer, bioProjected, bioSlid;

        // Once per step, before any grip is submitted: the budget, the reel, the reach of the targets (in place), slip,
        // and each grip's coupling.
        private BioGripShare ShareBioGrips(List<Vector3> targets, float dt)
        {
            var simulation = ctx.Simulation;
            if (!ctx.Settings.Biomechanics || simulation == null) return default;

            bioActive.Clear();
            bioActiveIndex.Clear();
            var total = 0f;
            var index = 0;
            foreach (var slot in grabSlots.Values)
            {
                if (slot.ServoActive)
                {
                    bioActive.Add(slot);
                    bioActiveIndex.Add(index);
                    total = MathF.Max(total, slot.ServoSettings.MaximumForce);
                }
                index++;
            }
            // Forget grips that are gone.
            if (bioGrips.Count > bioActive.Count)
            {
                var stale = new List<GrabSlot>();
                foreach (var held in bioGrips.Keys)
                    if (!bioActive.Contains(held)) stale.Add(held);
                foreach (var held in stale) bioGrips.Remove(held);
            }
            var n = bioActive.Count;
            if (n == 0) return default;
            if (bioDemand.Length < n) { bioDemand = new float[n * 2]; bioCaps = new float[n * 2]; }

            var mass = MathF.Max(ctx.TotalMass, 1f);
            var substep = FixedTimestep / Math.Max(1, simulation.Solver.SubstepCount);
            var regrouped = n != bioLastCount;
            bioLastCount = n;

            for (var i = 0; i < n; i++)
            {
                var slot = bioActive[i];
                if (!bioGrips.TryGetValue(slot, out var grip)) bioGrips[slot] = grip = new BioGrip();
                if (regrouped || grip.Cap < 0) grip.Cap = total / n;

                // The reel: the stock pull-in takes GrabReelSeconds whatever the distance; here it takes at least as long
                // as the budget, after the body's weight, needs to move the whole body that far along a smoothstep (whose
                // peak acceleration is 6 D / T^2).
                if (grip.ReelSeconds < 0 && slot.ReelElapsed > dt + 1e-6f)
                {
                    // Taken before Biomechanics was switched on: its pull-in is the stock one, already under way or done.
                    grip.ReelSeconds = 0f;
                }
                else if (grip.ReelSeconds < 0)
                {
                    var distance = Vector3.Distance(slot.CapturePosition, slot.TargetPosition);
                    var acceleration = MathF.Max(MinimumReelAcceleration, total / mass - RagdollTuning.Gravity);
                    grip.ReelSeconds = MathF.Max(GrabReelSeconds, MathF.Sqrt(6f * distance / acceleration));
                    grip.ReelElapsed = 0f;
                }
                if (grip.ReelElapsed < grip.ReelSeconds)
                {
                    grip.ReelElapsed = MathF.Min(grip.ReelElapsed + dt, grip.ReelSeconds);
                    var u = grip.ReelElapsed / grip.ReelSeconds;
                    targets[bioActiveIndex[i]] = Vector3.Lerp(slot.CapturePosition, slot.TargetPosition, u * u * (3f - 2f * u));
                }

                // What the grip asked of its cap in the last step (the accumulated impulse is the last substep's).
                float applied;
                try { applied = simulation.Solver.GetAccumulatedImpulseMagnitude(slot.ConstraintHandle) / substep; }
                catch { applied = 0f; }
                bioDemand[i] = GripMechanics.Demand(applied, grip.Cap);
                grip.SaturatedSeconds = grip.Cap > 0 && applied >= GripMechanics.SaturatedFraction * grip.Cap
                    ? grip.SaturatedSeconds + dt : 0f;
            }

            // The budget by demand, followed smoothly (each step's caps add up to the budget, and so does their blend).
            GripMechanics.Share(bioDemand.AsSpan(0, n), total, bioCaps.AsSpan(0, n));
            for (var i = 0; i < n; i++)
            {
                var grip = bioGrips[bioActive[i]];
                grip.Cap = GripMechanics.Follow(grip.Cap, bioCaps[i], dt);
            }

            // Slip, before the reach is measured from the grip points.
            for (var i = 0; i < n; i++) SlipBioGrip(bioActive[i], bioGrips[bioActive[i]], targets[bioActiveIndex[i]], dt);

            // Reach: pairwise, twice over for three grips or more.
            if (n > 1)
            {
                for (var pass = 0; pass < (n > 2 ? 2 : 1); pass++)
                for (var i = 0; i < n; i++)
                for (var j = i + 1; j < n; j++)
                {
                    if (!TryChainReach(bioActive[i], bioActive[j], out var min, out var max)) continue;
                    var a = targets[bioActiveIndex[i]];
                    var b = targets[bioActiveIndex[j]];
                    var keep = max - (1f - GripMechanics.ReachFraction) * (max - min);
                    var moved = GripMechanics.Project(ref a, ref b, min, keep, .5f);
                    if (moved > 0f)
                    {
                        targets[bioActiveIndex[i]] = a;
                        targets[bioActiveIndex[j]] = b;
                        bioProjected = MathF.Max(bioProjected, moved);
                    }
                }
            }

            // The coupling: each grip drives its share of the body.
            for (var i = 0; i < n; i++)
            {
                var slot = bioActive[i];
                var grip = bioGrips[slot];
                var target = targets[bioActiveIndex[i]];
                if (grip.HasTarget && dt > 0f) grip.TargetVelocity = (target - grip.Target) / dt;
                grip.Target = target;
                grip.HasTarget = true;
                var body = simulation.Bodies.GetBodyReference(slot.BodyHandle);
                var offset = Vector3.Transform(slot.LocalOffset, body.Pose.Orientation);
                var effective = GripMechanics.EffectiveMass(body.LocalInertia.InverseMass, offset,
                    target - (body.Pose.Position + offset), axis => InverseMoment(body, axis));
                var (frequency, damping) = GripMechanics.Coupling(mass / n, effective);
                // Never stiffer than the caller asked for; a softer spring keeps the same damping force per speed.
                grip.Frequency = MathF.Min(frequency, slot.SpringSettings.Frequency);
                grip.Damping = grip.Frequency > 0f ? damping * frequency / grip.Frequency : damping;
            }

            bioLogTimer += dt;
            if (bioLogTimer >= 1f)
            {
                bioLogTimer = 0f;
                var caps = new System.Text.StringBuilder();
                for (var i = 0; i < n; i++)
                {
                    var grip = bioGrips[bioActive[i]];
                    caps.Append(i == 0 ? "" : ",").Append($"{grip.Cap:F0}N/{grip.Frequency:F0}Hz{(grip.SaturatedSeconds > 0 ? "*" : "")}");
                }
                ctx.Log.Info($"BioGrab: {n} grips, budget {total:F0} N, caps {caps}, targets pulled back up to {bioProjected * 100:F1} cm, slid {bioSlid * 100:F1} cm");
                bioProjected = 0f;
            }
            return new BioGripShare(true, total);
        }

        // Per grip, just before it is submitted.
        private void ShapeBioGrip(GrabSlot slot, BioGripShare share, ref ServoSettings servo, ref SpringSettings spring)
        {
            if (!share.Active || !bioGrips.TryGetValue(slot, out var grip)) return;
            servo = new ServoSettings(servo.MaximumSpeed, servo.BaseSpeed, MathF.Max(0f, grip.Cap));
            spring = new SpringSettings(grip.Frequency, grip.Damping);
        }

        // A grip saturated for longer than GripMechanics.SlipDelay slides along its bone (the body's long axis) towards
        // the pull, never past the bone's own segment.
        private void SlipBioGrip(GrabSlot slot, BioGrip grip, Vector3 target, float dt)
        {
            if (grip.SaturatedSeconds < GripMechanics.SlipDelay) return;
            var halfLength = 0f;
            foreach (var rb in ctx.Bodies)
                if (rb.BodyHandle.Value == slot.BodyHandle.Value) { halfLength = rb.SegmentHalfLength; break; }
            if (!(halfLength > 0f)) return;
            var body = ctx.Simulation!.Bodies.GetBodyReference(slot.BodyHandle);
            var axis = Vector3.Transform(Vector3.UnitY, body.Pose.Orientation);
            var pull = target - (body.Pose.Position + Vector3.Transform(slot.LocalOffset, body.Pose.Orientation));
            var length = pull.Length();
            if (length < 1e-4f) return;
            var along = Vector3.Dot(pull / length, axis);
            var next = GripMechanics.Slip(slot.LocalOffset.Y, along, grip.SaturatedSeconds, halfLength, dt);
            bioSlid += MathF.Abs(next - slot.LocalOffset.Y);
            slot.LocalOffset = new Vector3(slot.LocalOffset.X, next, slot.LocalOffset.Z);
        }

        // The distances two grips can take: the chain of bones between them (grip, joint centres up to the nearest
        // common body, back down to the other grip), as rigid links joined by ball joints.
        private bool TryChainReach(GrabSlot a, GrabSlot b, out float min, out float max)
        {
            min = max = 0f;
            var bodies = ctx.Bodies;
            var simulation = ctx.Simulation!;
            int Find(BodyHandle handle)
            {
                for (var i = 0; i < bodies.Count; i++)
                    if (bodies[i].BodyHandle.Value == handle.Value) return i;
                return -1;
            }
            int Parent(int i)
            {
                var parentBone = bodies[i].ParentBoneIndex;
                if (parentBone < 0) return -1;
                for (var k = 0; k < bodies.Count; k++)
                    if (bodies[k].BoneIndex == parentBone) return k;
                return -1;
            }
            var ia = Find(a.BodyHandle);
            var ib = Find(b.BodyHandle);
            if (ia < 0 || ib < 0) return false;
            Span<int> upA = stackalloc int[64];
            var na = 0;
            for (var x = ia; x >= 0 && na < upA.Length; x = Parent(x)) upA[na++] = x;
            var common = -1;
            var nb = 0;
            for (var x = ib; x >= 0 && nb < 64; x = Parent(x), nb++)
            {
                if (upA[..na].IndexOf(x) >= 0) { common = x; break; }
            }
            if (common < 0) return false;

            Vector3 Grip(GrabSlot slot)
            {
                var body = simulation.Bodies.GetBodyReference(slot.BodyHandle);
                return body.Pose.Position + Vector3.Transform(slot.LocalOffset, body.Pose.Orientation);
            }
            Vector3 Pivot(int i)
            {
                ctx.GetBonePoseFromBody(bodies[i], out var origin, out _, out _, out _);
                return origin;
            }
            Span<float> links = stackalloc float[130];
            var count = 0;
            Vector3 Walk(int from, Vector3 start, ref int linkCount, Span<float> into)
            {
                var last = start;
                for (var x = from; x != common && x >= 0; x = Parent(x))
                {
                    var pivot = Pivot(x);
                    if (linkCount < into.Length) into[linkCount++] = Vector3.Distance(last, pivot);
                    last = pivot;
                }
                return last;
            }
            var endA = Walk(ia, Grip(a), ref count, links);
            var endB = Walk(ib, Grip(b), ref count, links);
            if (count < links.Length) links[count++] = Vector3.Distance(endA, endB);
            (min, max) = GripMechanics.Reach(links[..count]);
            return max > 0f;
        }

        // Grips.Remove: under Biomechanics the hand opens over GripReleaseSeconds instead of at once.
        private bool ReleaseBioGrip(GrabSlot slot)
        {
            if (!ctx.Settings.Biomechanics || ctx.Simulation == null) return false;
            bioGrips.TryGetValue(slot, out var grip);
            bioReleases.Add(new BioRelease
            {
                Handle = slot.ConstraintHandle,
                Body = slot.BodyHandle,
                Offset = slot.LocalOffset,
                Target = grip?.Target ?? slot.TargetPosition,
                Velocity = grip?.TargetVelocity ?? Vector3.Zero,
                Servo = new ServoSettings(slot.ServoSettings.MaximumSpeed, slot.ServoSettings.BaseSpeed,
                    grip != null && grip.Cap >= 0 ? grip.Cap : slot.ServoSettings.MaximumForce),
                Spring = grip != null ? new SpringSettings(grip.Frequency, grip.Damping) : slot.SpringSettings,
                Left = GripReleaseSeconds,
            });
            bioGrips.Remove(slot);
            return true;
        }

        // Every step: the opening hands' force falls linearly to nothing, then their constraints go.
        private void StepBioReleases(float dt)
        {
            if (bioReleases.Count == 0) return;
            var simulation = ctx.Simulation;
            for (var i = bioReleases.Count - 1; i >= 0; i--)
            {
                var release = bioReleases[i];
                release.Left -= dt;
                // The opening hand carries on as it was moving.
                release.Target += release.Velocity * dt;
                try
                {
                    if (simulation == null) { bioReleases.RemoveAt(i); continue; }
                    if (release.Left <= 0f)
                    {
                        simulation.Solver.Remove(release.Handle);
                        bioReleases.RemoveAt(i);
                        continue;
                    }
                    var servo = release.Servo;
                    simulation.Solver.ApplyDescription(release.Handle, new OneBodyLinearServo
                    {
                        LocalOffset = release.Offset,
                        Target = release.Target,
                        ServoSettings = new ServoSettings(servo.MaximumSpeed, servo.BaseSpeed,
                            servo.MaximumForce * release.Left / GripReleaseSeconds),
                        SpringSettings = release.Spring,
                    });
                }
                catch (Exception ex)
                {
                    ctx.Log.Warning(ex, "Ragdoll: failed to open a releasing grip");
                    bioReleases.RemoveAt(i);
                }
            }
        }

        // Simulation teardown: the constraints go with the simulation.
        private void ForgetBioGrips()
        {
            bioGrips.Clear();
            bioReleases.Clear();
            bioLastCount = 0;
            bioLogTimer = bioProjected = bioSlid = 0f;
        }
    }
}
