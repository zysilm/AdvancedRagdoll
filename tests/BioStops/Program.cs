// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The Biomechanics stops measured from the reference pose (src/AdvancedRagdoll/Ragdoll/Ragdoll.Joints.cs), on the
// synthetic humanoid of the contact golden test (Biomechanics on, passive tissue off so the stops alone hold), hung from a
// grab on the chest. Every angle is measured by the test on the written pose, from the reference pose.
//   1. Elbow (AddBioElbow): flexion about the reference pose's elbow axis carried by the upper arm, range -5..145
//      degrees (the profile's), and the forearm's lean off that plane at the reference carrying angle within 2 degrees.
//      Pushed with the load the stops are sized for (the body's weight at 0.1 m, m g 0.1 m), each bound holds within the
//      give of the stop's stiffness under that load plus 1.5 degrees (the stiffness is the load's sizing, capped at half
//      the substep rate on the light forearm): extension, flexion, sideways both ways. A start pose past a bound (30 degrees hyperextended, or leaning
//      30 degrees off the plane) is admitted: the first frame moves the forearm less than 1 degree; brought back and
//      pushed again, the bound stops at its anatomical value (ratchet).
//   2. Forearm (TryAddForearmTwist): pronation and supination, bent 90 degrees and turned by 10 N m each way, reach
//      the profile's -80..80 and stay within 3 degrees past it.
//   3. Hip (AddHipRotationStop): hanging and flexed 90 degrees, turned by 60 N m each way, within 3 degrees of the
//      profile's -40..40; flexed, the stop is what holds it (reached both ways).
// Run: dotnet run -c Release

using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Tests;
using BepuPhysics;

const float Deg = 180f / MathF.PI;
const nint Actor = 0x1001;
var profile = GoldenHumanoid.Profile;
var failures = 0;
void Check(bool ok, string line)
{
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {line}");
    if (!ok) failures++;
}

// === 1. The elbow =====================================================================================================
{
    var rom = profile.RangeOfMotion["arm_b"];
    float hi = rom.FlexionMax * Deg, lo = -rom.ExtensionMax * Deg;
    const float slack = 2f;
    // The give allowed under the load: what the stop's stiffness (the build line's k, the load's own sizing capped at half
    // the substep rate on the light forearm) gives under m g 0.1 m, plus 1.5 degrees.
    float Give(ElbowResult r) => r.Load / r.K * Deg + 1.5f;

    // (flex, side) torque multipliers of m g 0.1 m, per phase of 90 frames.
    var straight = RunElbow("pushed straight", _ => { }, new[] { (-1f, 0f) });
    Console.WriteLine($"     elbow pushed straight: theta {straight.MinTheta:F1} deg (reference {straight.StartTheta:F1}); {straight.Log}");
    Check(straight.MinTheta > lo - Give(straight), $"elbow: pushed into extension by m g 0.1 m ({straight.Load:F0} N m), theta {straight.MinTheta:F1} deg (bound {lo:F0}, within {Give(straight):F1})");

    var bent = RunElbow("pushed into flexion", _ => { }, new[] { (1f, 0f) });
    Check(bent.MaxTheta < hi + Give(bent) && bent.MaxTheta > hi - 5f, $"elbow: pushed into flexion, theta {bent.MaxTheta:F1} deg (bound {hi:F0}: reached, within {Give(bent):F1})");

    var side = RunElbow("pushed sideways", s => BendElbow(s, 60f, 0f), new[] { (0f, 1f), (0f, -1f) });
    Check(side.PhaseMaxLean[0] < slack + Give(side) && -side.PhaseMinLean[1] < slack + Give(side),
        $"elbow: bent 60 and pushed sideways, the forearm leaves its carrying angle by {side.PhaseMaxLean[0]:F1} / {side.PhaseMinLean[1]:F1} deg (slack {slack:F0}, within {Give(side):F1})");

    var hyper = RunElbow("handed over hyperextended", s => BendElbow(s, -30f, 0f), new[] { (0f, 0f), (1f, 0f), (-1f, 0f) });
    Console.WriteLine($"     elbow handed over at {hyper.StartTheta:F1} deg: first frame {hyper.FirstMove:F2} deg, bent to {hyper.PhaseMaxTheta[1]:F1}, straightened to {hyper.PhaseMinTheta[2]:F1}");
    Check(hyper.FirstMove < 1f, $"elbow ratchet: handed over {hyper.StartTheta:F0} deg hyperextended, the first frame moved it {hyper.FirstMove:F2} deg");
    Check(hyper.PhaseMinTheta[2] > lo - Give(hyper), $"elbow ratchet: bent and pushed straight again, it stops at {hyper.PhaseMinTheta[2]:F1} deg (bound {lo:F0}, within {Give(hyper):F1})");

    var leaning = RunElbow("handed over leaning", s => BendElbow(s, 60f, 30f), new[] { (0f, 0f), (0f, -1f), (0f, 1f) });
    Console.WriteLine($"     elbow handed over leaning {leaning.StartLean:F1} deg: first frame {leaning.FirstMove:F2} deg, back to {leaning.PhaseMinLean[1]:F1}, out again to {leaning.PhaseMaxLean[2]:F1}");
    Check(leaning.FirstMove < 1f, $"elbow ratchet: handed over leaning {leaning.StartLean:F0} deg, the first frame moved it {leaning.FirstMove:F2} deg");
    Check(leaning.PhaseMaxLean[2] < slack + Give(leaning), $"elbow ratchet: pushed back and out again, it leans {leaning.PhaseMaxLean[2]:F1} deg (slack {slack:F0}, within {Give(leaning):F1})");
}

// === 2 and 3. The forearm's and the hip's axial stops =================================================================
{
    var forearmRange = profile.RangeOfMotion["arm_b"].AxialMax * Deg;
    // 10 N m: above a living adult's pronation or supination strength (some 6 to 10 N m, from memory).
    var f = RunAxial("forearm bent 90", s => BendElbow(s, 90f, 0f), "arm_b_l", "arm_a_l", 10f);
    Console.WriteLine($"     forearm bent 90: {f.Max:F1} / {f.Min:F1} deg");
    Check(f.Max < forearmRange + 3f && -f.Min < forearmRange + 3f && f.Max > forearmRange - 5f && -f.Min > forearmRange - 5f,
        $"forearm stop at 90 deg flexion: turned {f.Max:F1} and {f.Min:F1} deg by 10 N m (range {forearmRange:F0}: reached, within 3)");

    var hipRange = profile.RangeOfMotion["leg_a"].AxialMax * Deg;
    foreach (var flexion in new[] { 0f, 90f })
    {
        var r = RunAxial($"hip at {flexion:F0}", s => Swing(s, "leg_a_l", new[] { "leg_a_l", "leg_b_l", "leg_c_l", "leg_d_l", "leg_e_l" }, flexion),
            "leg_a_l", "pelvis", 60f);
        Console.WriteLine($"     hip at {flexion:F0} deg flexion: {r.Max:F1} / {r.Min:F1} deg");
        // Hanging, the kneecap-facing caps may hold it before the stop.
        Check(r.Max < hipRange + 3f && -r.Min < hipRange + 3f && (flexion == 0f || (r.Max > hipRange - 5f && -r.Min > hipRange - 5f)),
            $"hip stop at {flexion:F0} deg flexion: turned {r.Max:F1} and {r.Min:F1} deg by 60 N m (range {hipRange:F0}, within 3)");
        Check(r.FirstMove < 1f, $"hip stop at {flexion:F0}: the first frame turned it {r.FirstMove:F2} deg");
    }
}
Console.WriteLine(failures == 0 ? "PASS" : $"FAILED ({failures})");
return failures == 0 ? 0 : 1;

// --- The rig ------------------------------------------------------------------------------------------------------------

// The humanoid in its reference pose (the model pose, identity rotations), posed, handed over at 2 m and hung from a grab
// on the chest; calls step(ragdoll, frame) every frame the simulation is ready, for up to the given frames.
void Run(string name, Action<SyntheticSkeleton> pose, Func<Ragdoll, SyntheticSkeleton, IRagdollStepExtensionLike?> attach,
    Func<Ragdoll, SyntheticSkeleton, int, bool> step, Output output, int frames)
{
    var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    skeleton.Reference = ParentRelative(skeleton);
    pose(skeleton);
    skeleton.RootTransform = new RootTransform(new Vector3(0f, 2f, 0f), Quaternion.Identity, Vector3.One);
    var skeletons = new SyntheticSkeletons();
    skeletons.ByActor[Actor] = skeleton;
    var clock = new ManualClock();
    using var ragdoll = new Ragdoll(new RagdollHostServices
    {
        Skeletons = skeletons,
        World = new SyntheticWorld((_, _) => 0f),
        Actors = new SyntheticActors(skeletons),
        Colliders = new SyntheticColliders(output),
        Settings = new BiomechanicsSettings(),
        Log = new OutputLog(output),
        Clock = clock,
        Random = new SeededRandom(output, 5),
        Scheduler = new InlineScheduler(),
        Build = new RagdollBuildInfo(false, true, "bio-stops"),
    }, NoCollapseProfiles.Instance, profile);
    ragdoll.PassiveTissueOff = true;
    ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);
    int? grab = null;
    var frame = 0;
    for (var tick = 0; tick < frames + 200 && frame < frames; tick++)
    {
        clock.Now += (long)MathF.Round(clock.Frequency / 60f);
        if (ragdoll.IsSimulationReady && grab == null && ragdoll.GetBodyWorldPosition("spine_c") is { } chest)
            grab = ragdoll.CreateGrabConstraint("spine_c", chest);
        ragdoll.OnRenderFrame();
        if (!ragdoll.IsSimulationReady || grab == null || Sim(ragdoll) is null) continue;
        if (frame == 0 && attach(ragdoll, skeleton) is { } e) ragdoll.AddExtension(e.Extension);
        if (!step(ragdoll, skeleton, frame++)) break;
    }
    foreach (var line in output.Problems) Console.WriteLine($"     {name}: {line}");
}

// The elbow pushed in phases of 90 frames by (flex, side) x m g 0.1 m; theta and the lean off the carrying angle
// (degrees) from the written pose, about the reference elbow axis the upper arm carries.
ElbowResult RunElbow(string name, Action<SyntheticSkeleton> pose, (float Flex, float Side)[] phases)
{
    var output = new Output();
    var result = new ElbowResult
    {
        PhaseMinTheta = Enumerable.Repeat(float.PositiveInfinity, phases.Length).ToArray(),
        PhaseMaxTheta = Enumerable.Repeat(float.NegativeInfinity, phases.Length).ToArray(),
        PhaseMinLean = Enumerable.Repeat(float.PositiveInfinity, phases.Length).ToArray(),
        PhaseMaxLean = Enumerable.Repeat(float.NegativeInfinity, phases.Length).ToArray(),
    };
    var reference = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    var upperReference = Segment(reference, "arm_a_l", "arm_b_l");
    var forearmReference = Segment(reference, "arm_b_l", "hand_l");
    var n = BioKneeGeometry.KneeAxis(upperReference, -Vector3.UnitZ);
    BioKneeGeometry.Frame(n, upperReference, out var t0, out var f0);
    var carrying = BioKneeGeometry.Lean(forearmReference, n);
    var push = new ElbowPush();
    float previousTheta = float.NaN, previousLean = float.NaN;
    Run(name, pose, (ragdoll, skeleton) =>
    {
        push.Upper = Handle(ragdoll, "arm_a_l")!.Value;
        push.Forearm = Handle(ragdoll, "arm_b_l")!.Value;
        push.Torque = TotalMass(ragdoll) * 9.81f * 0.1f;
        // The elbow axis in world at hand-off: the model axis turned by the upper arm's pose (the root does not turn).
        push.N0 = Vector3.Transform(n, skeleton.Pose[skeleton.Index("arm_a_l")].Rotation);
        return push;
    }, (ragdoll, skeleton, frame) =>
    {
        var sim = Sim(ragdoll)!;
        if (frame == 0) push.Upper0 = sim.Bodies.GetBodyReference(push.Upper).Pose.Orientation;
        var phase = Math.Min(frame / 90, phases.Length - 1);
        (push.Flex, push.Side) = phases[phase];
        push.Active = true;
        // The forearm's direction in the upper arm's reference frame.
        var upper = skeleton.Pose[skeleton.Index("arm_a_l")].Rotation;
        var fore = skeleton.Pose[skeleton.Index("arm_b_l")].Rotation;
        var s = Vector3.Transform(Vector3.Transform(forearmReference, fore), Quaternion.Inverse(upper));
        var theta = BioKneeGeometry.Theta(s, t0, f0) * Deg;
        var lean = (BioKneeGeometry.Lean(s, n) - carrying) * Deg;
        if (frame == 0) { result.StartTheta = theta; result.StartLean = lean; }
        if (frame == 1) result.FirstMove = MathF.Max(MathF.Abs(theta - previousTheta), MathF.Abs(lean - previousLean));
        previousTheta = theta;
        previousLean = lean;
        result.MinTheta = MathF.Min(result.MinTheta, theta);
        result.MaxTheta = MathF.Max(result.MaxTheta, theta);
        result.PhaseMinTheta[phase] = MathF.Min(result.PhaseMinTheta[phase], theta);
        result.PhaseMaxTheta[phase] = MathF.Max(result.PhaseMaxTheta[phase], theta);
        result.PhaseMinLean[phase] = MathF.Min(result.PhaseMinLean[phase], lean);
        result.PhaseMaxLean[phase] = MathF.Max(result.PhaseMaxLean[phase], lean);
        return true;
    }, output, 90 * phases.Length);
    result.Log = string.Join(" | ", output.ElbowLines.Where(l => l.Contains("arm_b_l")));
    result.Load = push.Torque;
    var k = System.Text.RegularExpressions.Regex.Match(result.Log, @"\(k (\d+) N m/rad\)");
    result.K = k.Success ? float.Parse(k.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture) : float.NaN;
    return result;
}

// The child turned about its own axis against the parent by the torque, 90 frames each way; the largest twist each way
// (degrees) from the reference pose about the child's reference direction, and the first frame's.
(float Max, float Min, float FirstMove) RunAxial(string name, Action<SyntheticSkeleton> pose, string childBone, string parentBone, float torque)
{
    var output = new Output();
    var reference = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    var childIndex = reference.Index(childBone);
    var below = Array.IndexOf(reference.Parents, (short)childIndex);
    var segment = Vector3.Normalize(reference.ModelPosition(below) - reference.ModelPosition(childIndex));
    var push = new AxialPush { Torque = torque };
    float max = float.NegativeInfinity, min = float.PositiveInfinity, first = float.NaN;
    Run(name, pose, (ragdoll, _) =>
    {
        push.Child = Handle(ragdoll, childBone)!.Value;
        push.Parent = Handle(ragdoll, parentBone)!.Value;
        return push;
    }, (ragdoll, skeleton, frame) =>
    {
        push.Active = true;
        push.Phase = frame < 90 ? 0 : 1;
        var d = Quaternion.Normalize(Quaternion.Inverse(skeleton.Pose[skeleton.Index(parentBone)].Rotation) * skeleton.Pose[skeleton.Index(childBone)].Rotation);
        var along = d.X * segment.X + d.Y * segment.Y + d.Z * segment.Z;
        var twist = 2 * MathF.Atan2(along, d.W) * Deg;
        if (twist > 180f) twist -= 360f;
        if (twist < -180f) twist += 360f;
        if (float.IsNaN(first)) first = MathF.Abs(twist);
        max = MathF.Max(max, twist);
        min = MathF.Min(min, twist);
        return true;
    }, output, 180);
    return (max, min, first);
}

static Vector3 Segment(SyntheticSkeleton skeleton, string from, string to) =>
    Vector3.Normalize(skeleton.ModelPosition(skeleton.Index(to)) - skeleton.ModelPosition(skeleton.Index(from)));

// Bends the left elbow (forearm and hand about the elbow) by the given angle about the reference elbow axis (positive:
// flexion), then leans the forearm off the elbow's plane (about its own top, towards the axis).
static void BendElbow(SyntheticSkeleton skeleton, float flexionDegrees, float leanDegrees)
{
    var upper = Segment(skeleton, "arm_a_l", "arm_b_l");
    var n = BioKneeGeometry.KneeAxis(upper, -Vector3.UnitZ);
    var bones = new[] { "arm_b_l", "hand_l", "hand_end_l" }.Select(skeleton.Index).ToArray();
    var elbow = skeleton.Index("arm_b_l");
    Rotate(skeleton, elbow, bones, Quaternion.CreateFromAxisAngle(n, flexionDegrees / Deg));
    if (leanDegrees == 0f) return;
    var fore = Segment(skeleton, "arm_b_l", "hand_l");
    Rotate(skeleton, elbow, bones, Quaternion.CreateFromAxisAngle(Vector3.Normalize(Vector3.Cross(fore, n)), leanDegrees / Deg));
}

// Swings a bone and the bones below it forwards about its own top, by the given angle (towards the body's front, +Z).
static void Swing(SyntheticSkeleton skeleton, string top, string[] bones, float degrees)
{
    if (degrees == 0f) return;
    int t = skeleton.Index(top);
    var children = Array.ConvertAll(bones, skeleton.Index);
    var below = children.Length > 1 ? children[1] : t;
    var dir = Vector3.Normalize(skeleton.ModelPosition(below) - skeleton.ModelPosition(t));
    var axis = Vector3.Normalize(Vector3.Cross(dir, Vector3.UnitZ));
    Rotate(skeleton, t, children, Quaternion.CreateFromAxisAngle(axis, degrees / Deg));
}

static void Rotate(SyntheticSkeleton skeleton, int pivotBone, int[] bones, Quaternion turn)
{
    var pivot = skeleton.ModelPosition(pivotBone);
    foreach (var bone in bones)
    {
        var position = pivot + Vector3.Transform(skeleton.ModelPosition(bone) - pivot, turn);
        skeleton.Pose[bone] = new BoneQs
        {
            Translation = new Vector4(position, 0f),
            Rotation = Quaternion.Normalize(turn * skeleton.Pose[bone].Rotation),
            Scale = new Vector4(1f, 1f, 1f, 0f),
        };
    }
}

// The skeleton's model pose (identity rotations) as a parent-relative reference pose.
static BoneQs[] ParentRelative(SyntheticSkeleton skeleton)
{
    var reference = new BoneQs[skeleton.Pose.Length];
    for (var i = 0; i < reference.Length; i++)
    {
        var parent = skeleton.Parents[i];
        var local = parent >= 0 ? skeleton.ModelPosition(i) - skeleton.ModelPosition(parent) : skeleton.ModelPosition(i);
        reference[i] = new BoneQs { Translation = new Vector4(local, 0f), Rotation = Quaternion.Identity, Scale = new Vector4(1f, 1f, 1f, 0f) };
    }
    return reference;
}

static object Context(Ragdoll ragdoll) =>
    typeof(Ragdoll).GetField("ctx", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ragdoll)!;

static Simulation? Sim(Ragdoll ragdoll)
{
    var ctx = Context(ragdoll);
    return (Simulation?)ctx.GetType().GetField("Simulation", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ctx);
}

static float TotalMass(Ragdoll ragdoll)
{
    var ctx = Context(ragdoll);
    return (float)ctx.GetType().GetField("TotalMass", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ctx)!;
}

static BodyHandle? Handle(Ragdoll ragdoll, string bone)
{
    var ctx = Context(ragdoll);
    return (BodyHandle?)ctx.GetType().GetMethod("FindBodyHandle", BindingFlags.Instance | BindingFlags.NonPublic)!.Invoke(ctx, new object[] { bone });
}

internal sealed class ElbowResult
{
    public float StartTheta = float.NaN, StartLean, FirstMove, MinTheta = float.PositiveInfinity, MaxTheta = float.NegativeInfinity;
    public float[] PhaseMinTheta = Array.Empty<float>(), PhaseMaxTheta = Array.Empty<float>();
    public float[] PhaseMinLean = Array.Empty<float>(), PhaseMaxLean = Array.Empty<float>();
    public string Log = "";
    public float Load, K;
}

/// <summary>A step extension the run attaches.</summary>
internal interface IRagdollStepExtensionLike
{
    AdvancedRagdoll.Bepu.IRagdollStepExtension Extension { get; }
}

/// <summary>
/// A torque pair on the upper arm and the forearm every substep: Flex x Torque about the elbow axis as the upper arm
/// carries it (positive: flexion), Side x Torque about the axis that leans the forearm towards it.
/// </summary>
internal sealed class ElbowPush : AdvancedRagdoll.Bepu.IRagdollStepExtension, IRagdollStepExtensionLike
{
    public AdvancedRagdoll.Bepu.IRagdollStepExtension Extension => this;
    public bool Active;
    public BodyHandle Upper, Forearm;
    public Quaternion Upper0;
    public Vector3 N0;
    public float Torque, Flex, Side;

    public void OnSubstep(AdvancedRagdoll.Bepu.RagdollExtensionContext ctx, float dt, ref bool handled)
    {
        if (!Active || ctx.Simulation is not { } sim || (Flex == 0f && Side == 0f)) return;
        var upper = sim.Bodies.GetBodyReference(Upper);
        var forearm = sim.Bodies.GetBodyReference(Forearm);
        var n = Vector3.Normalize(Vector3.Transform(N0, upper.Pose.Orientation * Quaternion.Inverse(Upper0)));
        var f = Vector3.Transform(Vector3.UnitY, forearm.Pose.Orientation);
        var sideways = Vector3.Cross(f, n);
        var axis = Flex * n + (sideways.LengthSquared() > 1e-6f ? Side * Vector3.Normalize(sideways) : Vector3.Zero);
        var impulse = axis * Torque * dt;
        upper.Awake = forearm.Awake = true;
        forearm.ApplyAngularImpulse(impulse);
        upper.ApplyAngularImpulse(-impulse);
    }
}

/// <summary>A torque pair about the child's axis every substep, one way in phase 0 and the other in phase 1.</summary>
internal sealed class AxialPush : AdvancedRagdoll.Bepu.IRagdollStepExtension, IRagdollStepExtensionLike
{
    public AdvancedRagdoll.Bepu.IRagdollStepExtension Extension => this;
    public bool Active;
    public BodyHandle Child, Parent;
    public float Torque;
    public int Phase;

    public void OnSubstep(AdvancedRagdoll.Bepu.RagdollExtensionContext ctx, float dt, ref bool handled)
    {
        if (!Active || ctx.Simulation is not { } sim) return;
        var child = sim.Bodies.GetBodyReference(Child);
        var parent = sim.Bodies.GetBodyReference(Parent);
        var impulse = Vector3.Transform(Vector3.UnitY, child.Pose.Orientation) * (Phase == 0 ? Torque : -Torque) * dt;
        child.Awake = parent.Awake = true;
        child.ApplyAngularImpulse(impulse);
        parent.ApplyAngularImpulse(-impulse);
    }
}

/// <summary>Biomechanics on (with the anatomical range of motion it implies); everything else off.</summary>
internal sealed class BiomechanicsSettings : IHostSettingsSource
{
    public bool Refresh(HostSettings settings)
    {
        settings.Biomechanics = true;
        settings.RagdollAnatomicalRom = true;
        return false;
    }
}

/// <summary>What the linked host writes to: warnings, errors and the elbow's build line are kept.</summary>
internal sealed class Output
{
    public readonly List<string> Problems = new();
    public readonly List<string> ElbowLines = new();
    public void Line(string line)
    {
        if (line.StartsWith("RW", StringComparison.Ordinal) || line.StartsWith("RE", StringComparison.Ordinal)) Problems.Add(line);
        if (line.StartsWith("RI Biomechanics elbow", StringComparison.Ordinal)) ElbowLines.Add(line[3..]);
    }
    public static string F(float v) => BitConverter.SingleToUInt32Bits(v).ToString("X8");
    public static string V(Vector3 v) => $"{F(v.X)},{F(v.Y)},{F(v.Z)}";
    public static string Q(Quaternion q) => $"{F(q.X)},{F(q.Y)},{F(q.Z)},{F(q.W)}";
}
