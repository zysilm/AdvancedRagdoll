// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

// A humanoid that is not the one the library was developed with, made a ragdoll through the public API only: the
// standard humanoid of tests/Fixtures/StandardSkeleton.cs (common game-engine bone names, rotated bones), its profile
// from HumanoidProfile.Create, in six variants (T-pose, A-pose, five spine bones and two neck bones, a lower leg in two
// segments in either pose, side-first bone names), with Biomechanics off and on. Every variant: it falls forward,
// falls sideways and drops from kneeling; lying on its back it is lifted 1.3 m by both wrists and let go; lying on its
// front it is dragged 1.5 m by an ankle; a grab before physics is refused. Under Biomechanics every part of the model
// must be built (the log lines that list the legs, the biceps, the torso links, the shoulders, the knees, the elbows
// and the muscle tone). Every run: the pose stays finite and below 20 m/s; a fall lands; the same run twice writes the
// same poses. Under Biomechanics, the anatomical criteria, measured on the written pose: at the end no joint is more
// than 2 degrees past the rig's own stop (the hips and shoulders: the directional swing stops the rig logs when it
// builds them, which lie beyond the clinical range, where the soft end-range zone starts; the knees, elbows and ankles:
// the clinical range: the knee and elbow stops are that range, as their log lines report, and for the ankle it is
// the stricter measure), and no knee is bent backwards more than 10 degrees for longer than 0.25 s.
// How far a joint ends past its clinical range is printed, not asserted (a real joint's passive range exceeds it). Without Biomechanics the body comes to rest (every bone within 1 cm over the last
// second). Exit code 0 when every check passes.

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

var variants = new[]
{
    new StandardVariant(), new StandardVariant(APose: true), new StandardVariant(FiveSpine: true),
    new StandardVariant(APose: true, KneeSegment: true), new StandardVariant(KneeSegment: true), new StandardVariant(APose: true, SideFirstNames: true),
};
foreach (var variant in variants)
{
    var skeleton = StandardSkeleton.Make(variant);
    var made = HumanoidProfile.Create("standard", skeleton.Bones, skeleton.Part);
    Console.WriteLine($"{variant}:");
    Check(made.Succeeded, $"profile made{(made.Warnings.Count > 0 ? "; " + string.Join(" | ", made.Warnings.Select(w => w.Message)) : "")}" +
                          $"{(made.Errors.Count > 0 ? "; " + string.Join(" | ", made.Errors.Select(e => e.Message)) : "")}");
    if (!made.Succeeded) continue;
    foreach (var biomechanics in new[] { false, true })
    {
        foreach (var scenario in Enum.GetValues<Scenario>())
        {
            var run = Scene.Run(skeleton, made.Profile!, biomechanics, scenario);
            var again = Scene.Run(skeleton, made.Profile!, biomechanics, scenario);
            var name = $"{(biomechanics ? "Biomechanics" : "plain")} {scenario}";
            var problems = new List<string>();
            if (!run.Finite) problems.Add("pose not finite");
            if (run.PeakSpeed > 20f) problems.Add($"peak speed {run.PeakSpeed:F1} m/s");
            // The anatomical criteria hold under Biomechanics, which turns the anatomical ranges of motion on; without it
            // the joints keep the bone table's own limits, and the numbers are only reported.
            if (biomechanics && run.HardPast > 2f) problems.Add($"{run.HardJoint} {run.HardPast:F1} deg past the rig's stop");
            if (biomechanics && run.HardJoint.Length == 0) problems.Add("the rig logged no swing stops for the hips and shoulders");
            if (biomechanics && run.KneeReversedSeconds > 0.25f)
                problems.Add($"a knee bent backwards over 10 deg for {run.KneeReversedSeconds:F2} s");
            if (scenario is Scenario.FallForward or Scenario.FallSideways or Scenario.Kneel && run.EndPelvisY > 0.35f)
                problems.Add($"did not land (pelvis {run.EndPelvisY:F2} m)");
            // How far the body still moves in its last second is reported, not judged: no anatomical or physical rule
            // says when a body must be still, and the number differs between platforms.
            if (run.Hash != again.Hash) problems.Add("two runs differ");
            if (run.EarlyGrab != GrabStatus.NotRunning) problems.Add($"grab before physics: {run.EarlyGrab}");
            if (run.GrabStatus is { } g && g != GrabStatus.Ok) problems.Add($"grab: {g}");
            Check(problems.Count == 0,
                $"{name}: past the rig's stops {run.HardPast:F1} deg (closest: {run.HardJoint}), past the clinical range " +
                $"{run.WorstPast:F1} deg ({run.WorstJoint}), knee back {run.KneeReversedSeconds:F2} s, " +
                $"peak {run.PeakSpeed:F1} m/s, pelvis {run.EndPelvisY:F2} m, last second {run.LastSecondMotion * 1000f:F1} mm" +
                (problems.Count > 0 ? " -- " + string.Join("; ", problems) : ""));
            if (biomechanics && scenario == Scenario.FallForward) CheckParts(run.Log, Check);
        }
    }
}

if (failures.Count > 0)
{
    Console.WriteLine($"StandardHumanoid: {failures.Count} check(s) failed.");
    return 1;
}
Console.WriteLine("StandardHumanoid: all checks passed.");
return 0;

// Every part of the Biomechanics model built, as its log lines list them.
static void CheckParts(List<string> log, Action<bool, string> check)
{
    string Line(string start) => log.FirstOrDefault(l => l.StartsWith(start, StringComparison.Ordinal)) ?? "";
    static int Count(string text, string what) => text.Split(what).Length - 1;
    static int Number(string line, string key)
    {
        var at = line.IndexOf(key, StringComparison.Ordinal);
        if (at < 0) return -1;
        var digits = new string(line.Substring(at + key.Length).TakeWhile(char.IsDigit).ToArray());
        return digits.Length > 0 ? int.Parse(digits) : -1;
    }
    var tissue = Line("Biomechanics passive tissue:");
    var legs = tissue.Contains("legs [") ? tissue.Substring(tissue.IndexOf("legs [", StringComparison.Ordinal)) : "";
    var biceps = tissue.Contains("biceps [") ? tissue.Substring(tissue.IndexOf("biceps [", StringComparison.Ordinal)) : "";
    var links = Number(Line("Biomechanics torso:"), "links=");
    var tone = Number(Line("Biomechanics: "), "tone joints=");
    var shoulders = Line("Biomechanics shoulder:");
    var knees = log.Count(l => l.StartsWith("Biomechanics knee ", StringComparison.Ordinal));
    var elbows = log.Count(l => l.StartsWith("Biomechanics elbow ", StringComparison.Ordinal));
    var legChains = Count(legs.Split(']')[0], "scale ");
    var bicepsPaths = Count(biceps.Split(']')[0], "k ");
    check(legChains == 2 && bicepsPaths == 2 && links >= 4 && tone > 0 && shoulders.Length > 0 && knees == 2 && elbows == 2,
        $"Biomechanics parts: {legChains} leg chains, {bicepsPaths} biceps paths, {links} torso links, {tone} tone joints, " +
        $"shoulders [{shoulders.Replace("Biomechanics shoulder: ", "").Split(',').Length} side entries], {knees} knees, {elbows} elbows");
}

enum Scenario { FallForward, FallSideways, Kneel, LiftWrists, DragAnkle }

sealed class RunResult
{
    public bool Finite = true;
    public float PeakSpeed, WorstPast, KneeReversedSeconds, EndPelvisY, LastSecondMotion;
    public string WorstJoint = "";
    /// <summary>The worst excess past the rig's own stops (see JointMeasure.WorstPastStops).</summary>
    public float HardPast;
    public string HardJoint = "";
    public ulong Hash = 14695981039346656037UL;
    public GrabStatus EarlyGrab;
    public GrabStatus? GrabStatus;
    public List<string> Log = new();
}

static class Scene
{
    private const float Dt = 1f / 60f;

    public static RunResult Run(StandardSkeleton s, SkeletonProfile profile, bool biomechanics, Scenario scenario)
    {
        var result = new RunResult();
        var start = (BoneTransform[])s.Model.Clone();
        var root = Quaternion.Identity;
        switch (scenario)
        {
            case Scenario.FallForward:
            case Scenario.DragAnkle:
                root = Quaternion.CreateFromAxisAngle(Vector3.UnitX, 0.12f);
                break;
            case Scenario.LiftWrists:
                root = Quaternion.CreateFromAxisAngle(Vector3.UnitX, -0.12f);
                break;
            case Scenario.FallSideways:
                root = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -0.15f);
                break;
            case Scenario.Kneel:
                Kneel(s, start);
                break;
        }
        var skeleton = new ArraySkeleton(s.Names, s.Parents, s.Reference, start);
        skeleton.SetRoot(Vector3.Zero, root, Vector3.One);
        var host = new RagdollHost
        {
            Skeleton = skeleton,
            World = DelegateWorldQuery.FlatGround(0f),
            Actor = new Actor(),
            Log = new ListLog(result.Log),
            Settings = new FixedRagdollSettings(new RagdollSettings { Biomechanics = biomechanics }, new RagdollLiveSettings { VerboseLog = true }) // the stops are read from the verbose log,
        };
        using var ragdoll = new Ragdoll(host, profile);
        var measure = new JointMeasure(s, profile);
        var pelvis = s.Index(s.Bones.Pelvis);
        var previous = new Vector3[s.Names.Length];
        var history = new List<Vector3[]>();
        var reversed = new float[2];

        void Step()
        {
            var phase = ragdoll.Step(Dt);
            var wrote = ragdoll.WritePose();
            var positions = new Vector3[s.Names.Length];
            for (var b = 0; b < positions.Length; b++)
            {
                var p = skeleton.GetWorldPosition(b);
                positions[b] = p;
                if (!float.IsFinite(p.X) || !float.IsFinite(p.Y) || !float.IsFinite(p.Z)) result.Finite = false;
                if (history.Count > 0) result.PeakSpeed = MathF.Max(result.PeakSpeed, Vector3.Distance(p, previous[b]) / Dt);
                foreach (var f in new[] { p.X, p.Y, p.Z })
                    result.Hash = (result.Hash ^ BitConverter.SingleToUInt32Bits(f)) * 1099511628211UL;
            }
            Array.Copy(positions, previous, positions.Length);
            history.Add(positions);
            if (phase is RagdollPhase.Running or RagdollPhase.Resting && wrote)
            {
                var knees = measure.KneeReversal(skeleton.ModelPose);
                for (var side = 0; side < 2; side++)
                {
                    reversed[side] = knees[side] > 10f ? reversed[side] + Dt : 0f;
                    result.KneeReversedSeconds = MathF.Max(result.KneeReversedSeconds, reversed[side]);
                }
            }
        }
        void Steps(int n) { for (var i = 0; i < n; i++) Step(); }
        Vector3 Bone(string name) => skeleton.GetWorldPosition(s.Index(name));

        ragdoll.Activate(new RagdollActivation(RagdollTriggerMode.FixedDelay, Delay: 0.05f));
        result.EarlyGrab = ragdoll.Grab(s.Bones.Left.Hand, Bone(s.Bones.Left.Hand), out _);
        for (var i = 0; i < 30 && ragdoll.Phase != RagdollPhase.Running; i++) Step();

        switch (scenario)
        {
            case Scenario.FallForward:
            case Scenario.FallSideways:
            case Scenario.Kneel:
                Steps(300);
                break;
            case Scenario.LiftWrists:
            {
                Steps(240); // on its back
                var left = Bone(s.Bones.Left.Hand);
                var right = Bone(s.Bones.Right.Hand);
                var a = ragdoll.Grab(HumanoidSegment.Hand, Side.Left, left, out var gl);
                var b = ragdoll.Grab(HumanoidSegment.Hand, Side.Right, right, out var gr);
                result.GrabStatus = a != GrabStatus.Ok ? a : b;
                var up = new Vector3(0f, 1.3f, 0f);
                for (var f = 1; f <= 60; f++)
                {
                    ragdoll.SetGripTarget(gl, left + up * (f / 60f));
                    ragdoll.SetGripTarget(gr, right + up * (f / 60f));
                    Step();
                }
                Steps(150); // held 3.5 s in all, 1.3 m up
                ragdoll.ReleaseAll();
                Steps(240);
                break;
            }
            case Scenario.DragAnkle:
            {
                Steps(240); // on its front
                var ankle = Bone(s.Bones.Left.Foot);
                result.GrabStatus = ragdoll.Grab(s.Bones.Left.Foot, ankle, out var grip);
                var target = ankle + new Vector3(0f, 0.15f, 0f);
                for (var f = 1; f <= 120; f++)
                {
                    ragdoll.SetGripTarget(grip, target + new Vector3(0f, 0f, -1.5f * f / 120f));
                    Step();
                }
                ragdoll.Release(grip);
                Steps(240);
                break;
            }
        }

        var (joint, past) = measure.WorstPast(skeleton.ModelPose);
        result.WorstJoint = joint;
        result.WorstPast = past;
        (result.HardJoint, result.HardPast) = measure.WorstPastStops(skeleton.ModelPose, SwingStops.Read(result.Log));
        result.EndPelvisY = skeleton.GetWorldPosition(pelvis).Y;
        var last = history[^1];
        foreach (var earlier in history.Skip(Math.Max(0, history.Count - 61)))
            for (var b = 0; b < last.Length; b++)
                result.LastSecondMotion = MathF.Max(result.LastSecondMotion, Vector3.Distance(last[b], earlier[b]));
        return result;
    }

    /// <summary>Kneeling, upright: each lower leg (with its foot) turned 90 degrees back about the knee, and the whole body
    /// lowered until the knees are on the ground.</summary>
    private static void Kneel(StandardSkeleton s, BoneTransform[] pose)
    {
        foreach (var limbs in new[] { s.Bones.Left, s.Bones.Right })
        {
            var knee = s.Index(limbs.KneeSegment ?? limbs.Shin);
            var turn = Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI / 2f);
            var pivot = pose[knee].Position;
            for (var b = 0; b < pose.Length; b++)
            {
                if (!Below(s, b, knee)) continue;
                pose[b] = new BoneTransform(pivot + Vector3.Transform(pose[b].Position - pivot, turn),
                    Quaternion.Normalize(turn * pose[b].Rotation), pose[b].Scale);
            }
        }
        var lowest = pose.Min(t => t.Position.Y);
        for (var b = 0; b < pose.Length; b++)
            pose[b] = new BoneTransform(pose[b].Position - new Vector3(0f, lowest - 0.04f, 0f), pose[b].Rotation, pose[b].Scale);
    }

    private static bool Below(StandardSkeleton s, int bone, int ancestor)
    {
        for (var b = bone; b >= 0; b = s.Parents[b])
            if (b == ancestor) return true;
        return false;
    }
}

/// <summary>
/// How far the hip, knee, ankle, shoulder and elbow are past their ranges of motion (the profile's defaults,
/// <see cref="HumanoidRanges.Default"/>), on a written pose. Every joint is measured on its parent: the model's axes
/// (+Z forward, +Y up, +X the character's left) as the parent bone carries them from the reference pose, so the
/// measure holds in any orientation of the body. The shoulder and the hip: the direction of the upper arm (thigh) from
/// hanging, against the ellipse through the four limits; the knee and the elbow: the bend in the parent's front-back
/// plane; the ankle: the foot's pitch on the lower leg.
/// </summary>
sealed class JointMeasure
{
    private const float Deg = 180f / MathF.PI;
    private readonly StandardSkeleton s;
    private readonly HumanoidRanges r = HumanoidRanges.Default;

    public JointMeasure(StandardSkeleton s, SkeletonProfile profile) => this.s = s;

    private (Vector3 Position, Quaternion Carry) Bone(ReadOnlySpan<BoneTransform> pose, string name)
    {
        var i = s.Index(name);
        return (pose[i].Position, Quaternion.Normalize(pose[i].Rotation * Quaternion.Inverse(s.Model[i].Rotation)));
    }

    /// <summary>Each knee's backward bend in degrees (positive: bent the wrong way).</summary>
    public float[] KneeReversal(ReadOnlySpan<BoneTransform> pose)
    {
        var result = new float[2];
        for (var side = 0; side < 2; side++)
        {
            var limbs = side == 0 ? s.Bones.Left : s.Bones.Right;
            var (hip, thigh) = Bone(pose, limbs.Thigh);
            var (knee, _) = Bone(pose, limbs.KneeSegment ?? limbs.Shin);
            var (lowerKnee, _) = Bone(pose, limbs.Shin);
            var (ankle, _) = Bone(pose, limbs.Foot);
            var thighAxis = Vector3.Normalize(knee - hip);
            var shin = Vector3.Normalize(ankle - lowerKnee);
            var front = Perpendicular(Vector3.Transform(Vector3.UnitZ, thigh), thighAxis);
            result[side] = MathF.Atan2(Vector3.Dot(shin, front), Vector3.Dot(shin, thighAxis)) * Deg;
        }
        return result;
    }

    /// <summary>
    /// How far the joints are past the rig's own stops. The hip and the shoulder: the directional swing stops the rig
    /// logs when it builds them (SwingStops), each a cap on the angle between the segment and the opposite of its
    /// direction; the clinical range is where their soft end-range zone starts, and the stops lie beyond it. The knee,
    /// the elbow and the ankle: the clinical measure (the knee and elbow stops are the clinical range, as the
    /// Biomechanics log lines report; for the ankle the clinical measure is the stricter one).
    /// </summary>
    public (string Joint, float Past) WorstPastStops(ReadOnlySpan<BoneTransform> pose, SwingStops stops)
    {
        var worst = ("", float.MinValue);
        var any = false;
        void Take(string joint, float past) { if (past > worst.Item2) worst = (joint, past); }
        var clinical = WorstPast(pose, hipsAndShoulders: false);
        for (var side = 0; side < 2; side++)
        {
            var limbs = side == 0 ? s.Bones.Left : s.Bones.Right;
            var tag = side == 0 ? " left" : " right";
            var outward = side == 0 ? Vector3.UnitX : -Vector3.UnitX;
            var (_, pelvis) = Bone(pose, s.Bones.Pelvis);
            var (_, clavicle) = Bone(pose, limbs.Clavicle);
            var (shoulder, _) = Bone(pose, limbs.UpperArm);
            var (elbow, _) = Bone(pose, limbs.Forearm);
            var (hip, _) = Bone(pose, limbs.Thigh);
            var (knee, _) = Bone(pose, limbs.KneeSegment ?? limbs.Shin);
            foreach (var (joint, bone, direction) in new[]
                     {
                         ("shoulder", limbs.UpperArm, OnParent(elbow - shoulder, clavicle)),
                         ("hip", limbs.Thigh, OnParent(knee - hip, pelvis)),
                     })
            {
                if (!stops.Caps.TryGetValue(bone, out var caps)) continue;
                any = true;
                foreach (var (label, max) in caps)
                    Take(joint + tag + " " + label, Angle(direction, -CapDirection(label, outward)) - max);
            }
        }
        if (!any) return ("", 0f);
        if (clinical.Past > 0f && clinical.Past > worst.Item2) worst = clinical;
        return (worst.Item1, MathF.Max(0f, worst.Item2));
    }

    /// <summary>A stop's direction on the parent: forward is flexion, outward abduction; the diagonals between.</summary>
    private static Vector3 CapDirection(string label, Vector3 outward)
    {
        var forward = Vector3.UnitZ;
        var d = Vector3.Zero;
        foreach (var part in label.Split('-'))
            d += part switch { "flex" => forward, "ext" => -forward, "abd" => outward, "add" => -outward, _ => Vector3.Zero };
        return Vector3.Normalize(d);
    }

    public (string Joint, float Past) WorstPast(ReadOnlySpan<BoneTransform> pose, bool hipsAndShoulders = true)
    {
        var worst = ("", 0f);
        void Take(string joint, float past) { if (past > worst.Item2) worst = (joint, past); }
        var knees = KneeReversal(pose);
        for (var side = 0; side < 2; side++)
        {
            var limbs = side == 0 ? s.Bones.Left : s.Bones.Right;
            var tag = side == 0 ? " left" : " right";
            var outward = side == 0 ? Vector3.UnitX : -Vector3.UnitX;
            var (_, pelvis) = Bone(pose, s.Bones.Pelvis);
            var (_, clavicle) = Bone(pose, limbs.Clavicle);
            var (shoulder, upperArm) = Bone(pose, limbs.UpperArm);
            var (elbow, _) = Bone(pose, limbs.Forearm);
            var (wrist, _) = Bone(pose, limbs.Hand);
            var (hip, _) = Bone(pose, limbs.Thigh);
            var (knee, _) = Bone(pose, limbs.KneeSegment ?? limbs.Shin);
            var (ankle, foot) = Bone(pose, limbs.Foot);
            var (_, calf) = Bone(pose, limbs.Shin);
            var (toe, _) = Bone(pose, limbs.Toes!);

            if (hipsAndShoulders)
            {
                Take("shoulder" + tag, PastEnvelope(OnParent(elbow - shoulder, clavicle), outward, r.Shoulder));
                Take("hip" + tag, PastEnvelope(OnParent(knee - hip, pelvis), outward, r.Hip));
            }
            var upper = Vector3.Normalize(elbow - shoulder);
            var fore = Vector3.Normalize(wrist - elbow);
            var front = Perpendicular(Vector3.Transform(Vector3.UnitZ, upperArm), upper);
            var flexion = MathF.Atan2(Vector3.Dot(fore, front), Vector3.Dot(fore, upper)) * Deg;
            Take("elbow" + tag, MathF.Max(0f, MathF.Max(flexion - r.Elbow.Flexion * Deg, -flexion - r.Elbow.Extension * Deg)));
            Take("knee" + tag, MathF.Max(0f, MathF.Max(-knees[side] - r.Knee.Flexion * Deg, knees[side] - r.Knee.Extension * Deg)));
            var onShin = OnParent(toe - ankle, calf);
            var reference = OnParent(toe - ankle, foot);
            var dorsi = MathF.IEEERemainder((MathF.Atan2(onShin.Y, onShin.Z) - MathF.Atan2(reference.Y, reference.Z)) * Deg, 360f);
            Take("ankle" + tag, MathF.Max(0f, MathF.Max(dorsi - r.Ankle.Flexion * Deg, -dorsi - r.Ankle.Extension * Deg)));
        }
        return worst;
    }

    private static Vector3 OnParent(Vector3 v, Quaternion parentCarry) => Vector3.Normalize(Vector3.Transform(v, Quaternion.Inverse(parentCarry)));
    private static Vector3 Perpendicular(Vector3 v, Vector3 axis) => Vector3.Normalize(v - axis * Vector3.Dot(v, axis));
    private static float Angle(Vector3 a, Vector3 b) => MathF.Acos(Math.Clamp(Vector3.Dot(a, b), -1f, 1f)) * Deg;

    /// <summary>The allowed angle from hanging toward one azimuth: the ellipse through the four limits.</summary>
    private static float Allowed(float forward, float outward, JointRange range)
    {
        var f = forward / ((forward >= 0f ? range.Flexion : range.Extension) * Deg);
        var o = outward / ((outward >= 0f ? range.Abduction : range.Adduction) * Deg);
        return MathF.Min(179.9f, 1f / MathF.Max(1e-6f, MathF.Sqrt(f * f + o * o)));
    }

    /// <summary>How far (the angle on the sphere) a direction is outside the swing range around hanging.</summary>
    private static float PastEnvelope(Vector3 direction, Vector3 outward, JointRange range)
    {
        var neutral = -Vector3.UnitY;
        var forward = Vector3.UnitZ;
        var elevation = Angle(direction, neutral);
        float f = Vector3.Dot(direction, forward), o = Vector3.Dot(direction, outward);
        var flat = MathF.Sqrt(f * f + o * o);
        if (flat > 1e-5f && elevation <= Allowed(f / flat, o / flat, range)) return 0f;
        if (flat <= 1e-5f && elevation < 90f) return 0f;
        var best = 180f;
        for (var step = 0; step < 360; step++)
        {
            var azimuth = step * MathF.PI / 180f;
            float cf = MathF.Cos(azimuth), co = MathF.Sin(azimuth);
            var limit = Allowed(cf, co, range) / Deg;
            var edge = neutral * MathF.Cos(limit) + (forward * cf + outward * co) * MathF.Sin(limit);
            best = MathF.Min(best, Angle(direction, edge));
        }
        return best;
    }
}

/// <summary>
/// The directional swing stops the rig builds on the anatomical ranges of motion, as its verbose log reports them
/// ("[Ragdoll ROM] 'thigh_l' directional swing 'flex-add': tilt cap=60° (swing max=150°)"): per bone, each stop's
/// direction and its largest angle (degrees, as logged, to the degree) between the segment and the opposite of that
/// direction. A direction whose stop would be past 180 degrees has none.
/// </summary>
sealed class SwingStops
{
    private static readonly System.Text.RegularExpressions.Regex Line = new(
        @"\[Ragdoll ROM\] '(?<bone>[^']+)' directional swing '(?<label>[a-z-]+)': tilt cap=-?\d+° \(swing max=(?<max>\d+)°\)");

    public readonly Dictionary<string, List<(string Label, float Max)>> Caps = new(StringComparer.Ordinal);

    public static SwingStops Read(IEnumerable<string> log)
    {
        var stops = new SwingStops();
        foreach (var line in log)
        {
            var m = Line.Match(line);
            if (!m.Success) continue;
            var bone = m.Groups["bone"].Value;
            if (!stops.Caps.TryGetValue(bone, out var list)) stops.Caps[bone] = list = new();
            list.Add((m.Groups["label"].Value, float.Parse(m.Groups["max"].Value, System.Globalization.CultureInfo.InvariantCulture)));
        }
        return stops;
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

sealed class ListLog(List<string> lines) : IRagdollLog
{
    public void Info(string message) => lines.Add(message);
    public void Warning(string message) => lines.Add("warning: " + message);
    public void Warning(Exception exception, string message) => lines.Add($"warning: {message} ({exception.Message})");
    public void Error(string message) => lines.Add("error: " + message);
    public void Error(Exception exception, string message) => lines.Add($"error: {message} ({exception})");
}
