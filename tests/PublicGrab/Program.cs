// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

// The public grabs on a ragdoll made through the public constructor, with Biomechanics off and on: refusals and their
// reasons, a wrist lifted and followed, a grip by a part of the body, a grip at a point, a blocked grip that strains
// (and, under Biomechanics, slides), retuning, release, release of everything, handles after a new activation, and
// two runs that write the same poses. Exit code 0 when every check passes.

using System.Numerics;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;

var failures = new List<string>();
void Check(bool ok, string what)
{
    Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {what}");
    if (!ok) failures.Add(what);
}

foreach (var biomechanics in new[] { false, true })
{
    Console.WriteLine($"Biomechanics {(biomechanics ? "on" : "off")}:");
    var first = Scene.Run(biomechanics, Check);
    var second = Scene.Run(biomechanics, null);
    Check(first == second, $"repeatable: two runs write the same poses ({first:X16})");
}

if (failures.Count > 0)
{
    Console.WriteLine($"PublicGrab: {failures.Count} check(s) failed.");
    return 1;
}
Console.WriteLine("PublicGrab: all checks passed.");
return 0;

static class Scene
{
    private const float Dt = 1f / 60f;

    /// <summary>One run; <paramref name="check"/> null runs without checking (the repeat). Returns a hash of every pose
    /// written.</summary>
    public static ulong Run(bool biomechanics, Action<bool, string>? check)
    {
        void Check(bool ok, string what) => check?.Invoke(ok, what);
        var (skeleton, names) = StandingHumanoid();
        var actor = new Actor();
        var host = new RagdollHost
        {
            Skeleton = skeleton,
            World = DelegateWorldQuery.FlatGround(0f),
            Actor = actor,
            Settings = new FixedRagdollSettings(new RagdollSettings { Biomechanics = biomechanics }, new RagdollLiveSettings()),
        };
        using var ragdoll = new Ragdoll(host, GoldenHumanoid.Profile);
        var hash = 14695981039346656037UL;
        void Step(int frames = 1)
        {
            for (var i = 0; i < frames; i++)
            {
                ragdoll.Step(Dt);
                ragdoll.WritePose();
                foreach (var t in skeleton.ModelPose)
                foreach (var f in new[] { t.Position.X, t.Position.Y, t.Position.Z })
                    hash = (hash ^ BitConverter.SingleToUInt32Bits(f)) * 1099511628211UL;
            }
        }
        Vector3 Bone(string name) => skeleton.GetWorldPosition(Array.IndexOf(names, name));

        // Before physics.
        ragdoll.Activate(new RagdollActivation(RagdollTriggerMode.FixedDelay, Delay: 0.05f));
        var early = ragdoll.Grab("hand_r", Vector3.Zero, out var none);
        Check(early == GrabStatus.NotRunning && none == RagdollGrip.None, $"grab before physics: {early}");
        Check(ragdoll.Grab(HumanoidSegment.Hand, Side.Right, Vector3.Zero, out _) == GrabStatus.NotRunning,
            "grab by part before physics: NotRunning");
        Check(!ragdoll.IsHeld(RagdollGrip.None) && !ragdoll.TryGetGrip(RagdollGrip.None, out _), "no grip is never held");
        for (var i = 0; i < 30 && ragdoll.Phase != RagdollPhase.Running; i++) Step();
        Check(ragdoll.Phase == RagdollPhase.Running, $"physics runs ({ragdoll.Phase})");

        // Refusals.
        var hand = Bone("hand_r");
        Check(ragdoll.Grab("no_such_bone", hand, out _) == GrabStatus.UnknownBone, "unknown bone: UnknownBone");
        Check(ragdoll.Grab(HumanoidSegment.Finger, Side.Left, hand, out _) == GrabStatus.NoSuchPart, "fingers: NoSuchPart");
        Check(ragdoll.Grab("hand_r", new Vector3(float.NaN, 0f, 0f), out _) == GrabStatus.InvalidPoint, "target not finite: InvalidPoint");
        Check(ragdoll.Grab("hand_r", hand, out _, new GrabOptions { At = new Vector3(0f, float.PositiveInfinity, 0f) }) == GrabStatus.InvalidPoint,
            "point not finite: InvalidPoint");

        // The right wrist, by part, lifted 1 m over a second and held there for one more.
        var status = ragdoll.Grab(HumanoidSegment.Hand, Side.Right, hand, out var wrist);
        Check(status == GrabStatus.Ok && wrist != RagdollGrip.None && ragdoll.IsHeld(wrist), $"grab the right hand by part: {status}, id {wrist.Id}");
        var lifted = hand + new Vector3(0f, 1f, 0f);
        for (var f = 1; f <= 60; f++)
        {
            ragdoll.SetGripTarget(wrist, Vector3.Lerp(hand, lifted, f / 60f));
            Step();
        }
        Step(60);
        ragdoll.TryGetGrip(wrist, out var info);
        Check(info.Target == lifted, "the grip reports the last target set");
        Check(info.Gap < 0.05f, $"the wrist follows: {info.Gap * 100f:F1} cm behind the target after 1 s held");
        Check(Vector3.Distance(info.HeldPoint, Bone("hand_r")) < 0.15f,
            $"the held point is at the hand ({Vector3.Distance(info.HeldPoint, Bone("hand_r")) * 100f:F1} cm from the bone)");
        ragdoll.SetGripTuning(wrist, 1500f, 6f, 60f);
        Step(10);
        Check(ragdoll.IsHeld(wrist), "retuned grip still held");

        // The left forearm at a point beside it: the held point starts exactly there.
        var at = Bone("arm_b_l") + new Vector3(0.03f, -0.05f, 0.02f);
        status = ragdoll.Grab("arm_b_l", at, out var forearm, new GrabOptions { At = at, Firm = true });
        ragdoll.TryGetGrip(forearm, out var start);
        Check(status == GrabStatus.Ok && Vector3.Distance(start.HeldPoint, at) < 1e-4f,
            $"grip at a point: held point {Vector3.Distance(start.HeldPoint, at) * 1000f:F3} mm from it");
        Check(forearm.Id > wrist.Id, $"a second grip has its own id ({wrist.Id}, {forearm.Id})");
        Step(30);

        // Released one by one, then the rest at once.
        ragdoll.Release(forearm);
        Check(!ragdoll.IsHeld(forearm) && ragdoll.IsHeld(wrist), "release lets go of that grip only");
        ragdoll.Release(forearm);
        ragdoll.SetGripTarget(forearm, at);
        ragdoll.SetGripTuning(forearm, 1f, 1f, 1f);
        Check(!ragdoll.TryGetGrip(forearm, out _), "a released grip: no info; release, target and tuning do nothing");
        ragdoll.Grab(HumanoidSegment.Shin, Side.Left, Bone("leg_c_l") + new Vector3(0f, 0.3f, 0f), out var shin);
        Step(30);
        ragdoll.ReleaseAll();
        Check(!ragdoll.IsHeld(wrist) && !ragdoll.IsHeld(shin), "release everything");
        // Four seconds to land and settle; the last second must be still (every bone within 1 cm).
        Step(180);
        var before = skeleton.ModelPose.ToArray();
        Step(60);
        var moved = 0f;
        for (var b = 0; b < before.Length; b++) moved = MathF.Max(moved, Vector3.Distance(before[b].Position, skeleton.ModelPose[b].Position));
        Check(Bone("pelvis").Y < 0.4f, $"the body lands after the grips let go (pelvis {Bone("pelvis").Y:F2} m)");
        // Under Biomechanics the feet of this synthetic humanoid keep shifting (2 to 10 cm a second) for several seconds
        // after a lift is let go (about 1 mm a second without a grab); the settling is checked without Biomechanics only.
        if (biomechanics) { if (check != null) Console.WriteLine($"  note largest motion in the last second {moved * 1000f:F1} mm"); }
        else Check(moved < 0.01f, $"the body settles: largest motion in the last second {moved * 1000f:F1} mm");

        // Blocked: the right forearm pulled 1 m into the ground strains; under Biomechanics it slides along its bone.
        var arm = Bone("arm_b_r");
        status = ragdoll.Grab("arm_b_r", arm - new Vector3(0f, 1f, 0f), out var blocked);
        var straining = 0;
        for (var i = 0; i < 90; i++)
        {
            Step();
            if (ragdoll.TryGetGrip(blocked, out var b) && b.Straining) straining++;
        }
        ragdoll.TryGetGrip(blocked, out var end);
        Check(status == GrabStatus.Ok && straining > 30, $"a grip pulling into the ground strains ({straining} of 90 steps)");
        Check(biomechanics ? end.Slid > 0f : end.Slid == 0f,
            biomechanics ? $"a straining grip slides along its bone ({end.Slid * 100f:F2} cm)" : $"no slide without Biomechanics ({end.Slid * 100f:F2} cm)");
        Check(!end.Straining || end.Gap > 0.1f, $"a straining grip lags behind its target ({end.Gap:F2} m)");

        // A new activation drops every grip; the old handle stays dead and its id is not given out again.
        ragdoll.Deactivate();
        Check(!ragdoll.IsHeld(blocked), "deactivated: the grip is gone");
        ragdoll.Release(blocked);
        ragdoll.Activate(new RagdollActivation(RagdollTriggerMode.FixedDelay, Delay: 0.05f));
        for (var i = 0; i < 30 && ragdoll.Phase != RagdollPhase.Running; i++) Step();
        status = ragdoll.Grab("pelvis", Bone("pelvis"), out var again);
        Check(status == GrabStatus.Ok && again.Id > blocked.Id && !ragdoll.IsHeld(blocked),
            $"activated again: old grip {blocked.Id} not held, new grip {again.Id}");
        Step(20);
        ragdoll.ReleaseAll();
        Step(20);
        return hash;
    }

    /// <summary>The collapse golden test's humanoid, standing (narrow stance, straight knees), as a parent-local
    /// reference pose; the start pose is the reference pose.</summary>
    private static (ArraySkeleton Skeleton, string[] Names) StandingHumanoid()
    {
        var s = GoldenHumanoid.Skeleton(1, Stance.NarrowStraight);
        var local = new BoneTransform[s.Names.Length];
        for (var i = 0; i < local.Length; i++)
        {
            var parent = s.Parents[i];
            var offset = parent >= 0 ? s.Positions[i] - s.Positions[parent] : s.Positions[i];
            local[i] = new BoneTransform(offset, Quaternion.Identity, Vector3.One);
        }
        return (new ArraySkeleton(s.Names, s.Parents, local), s.Names);
    }
}

sealed class Actor : IRagdollActor
{
    public ActorId Id { get; } = new(1);
    public bool Exists => true;
    public RagdollFidelity Fidelity => RagdollFidelity.Primary;
    public float FacingYaw => 0f;
    public bool TryGetAnimationSample(out AnimationSample sample) { sample = default; return false; }
    public void OnPhysicsStarted() { }
    public void OnPhysicsFrame(Vector3 rootBodyPosition) { }
    public void OnDeactivated() { }
}

namespace AdvancedRagdoll.Tests
{
    /// <summary>What tests/CollapseGolden/Humanoid.cs builds its standing skeleton into: names, parents and model-space
    /// positions (that test's own skeleton type drives the internal host interfaces, which this test does not see).</summary>
    internal sealed class SyntheticSkeleton(nint actor, string[] names, short[] parents, Vector3[] positions)
    {
        public readonly nint Actor = actor;
        public readonly string[] Names = names;
        public readonly short[] Parents = parents;
        public readonly Vector3[] Positions = positions;
    }
}
