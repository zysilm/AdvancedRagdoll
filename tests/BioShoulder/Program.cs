// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The Biomechanics shoulder and forearm (src/AdvancedRagdoll/Ragdoll/Ragdoll.Shoulder.cs, Rig/ShoulderRhythm.cs) on a
// full rig: the synthetic humanoid of the contact golden test (arms hanging in its reference pose; without the
// clavicle range of motion the golden profile gives it, as the game's profile has none), Biomechanics on, hung from a
// grab on the chest. The left hand is held by a grip whose target is swung slowly about the shoulder (4 s, then held
// 1 s), so the arm moves quasi-statically. W is the arm's gravity moment (straight, about the shoulder); the wall past
// the envelope rises with the slope S = W * EndRangeRate from W at the edge.
//   1. Extension: a torque pair between chest and upper arm, of a magnitude P raised over 3 s to 2 W and held 2 s,
//      turns the arm towards a direction 140 degrees up in the backward plane (the torque about u x target: the
//      gradient of P times the angle to the target, so the push itself is conservative). Past the envelope (extension
//      50 degrees; the library's half-space caps alone let the arm reach about 140) the wall holds it about
//      (2 W - W) / S out, gravity helping there; over the last half second the overstep must stay under that plus
//      5 degrees. W is the library's own (Ragdoll.ChainGravityMoment).
//   2. Rhythm: the hand lifted out to the side by a firm grip (its target swung 150 degrees): from 60 to 100 degrees of
//      elevation the clavicle lifts by 0.15 to 0.5 degree per degree (2:1 rhythm: a third). (The hanging arm's weight
//      first lowers the clavicle a little: the coupling's moment is bounded by the arm's own gravity moment.)
//   3. Ratchet: handed over with the arm 50 degrees behind overhead (far outside), the first frame moves it under
//      1 degree; afterwards it only comes back (the distance past the envelope never grows by more than 2 degrees).
//   4. The forearm first: a torque of 0.5 W twisting the free hand about the forearm turns the forearm past 20 degrees
//      before the upper arm, and the forearm stays within the elbow's hard limit (80 degrees from the reference pose)
//      plus 3 degrees.
//   5. Frame rate: test 1 at 30, 60 and 144 frames a second ends with the same overstep within 1 degree.
// Run: dotnet run -c Release
using System;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;
using AdvancedRagdoll.Tests;
using BepuPhysics;

const float Deg = 180f / MathF.PI;
const nint Actor = 0x1001;
var failures = 0;
void Check(bool ok, string line)
{
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {line}");
    if (!ok) failures++;
}

var profile = WithoutClavicleRange(GoldenHumanoid.Profile);
var rom = profile.RangeOfMotion["arm_a"];
var envelope = new ShoulderRhythm.Envelope(rom.FlexionMax, rom.ExtensionMax, rom.AbductionMax, rom.AdductionMax,
    ShoulderRhythm.DefaultHorizontalAdduction, ShoulderRhythm.DefaultHorizontalAbduction);

float extensionPast;
{
    var r = Run("extension push", Pose.Hanging, Drive.None, 0f, Push.Extension, 2f, 300);
    var bound = (2f * r.W - r.W) / r.Slope * Deg + 5f;
    Check(r.TailPast < bound, $"extension: pushed back with 2 W (W {r.W:F1} N m), the arm ends {r.TailPast:F1} deg past the envelope " +
                             $"(at most {r.MaxPast:F1}, elevation {r.MaxElevation:F0} deg; must stay under {bound:F1})");
    extensionPast = r.TailPast;
}
{
    var r = Run("lift to the side", Pose.Hanging, Drive.Abduction, 0f, Push.None, 0f, 300);
    float LiftAt(float e) => r.Rhythm.Where(x => MathF.Abs(x.Elevation - e) < 3f).Select(x => x.Lift).DefaultIfEmpty(float.NaN).Average();
    var ratio = (LiftAt(100) - LiftAt(60)) / 40f;
    Check(ratio is > 0.15f and < 0.5f, $"rhythm: from 60 to 100 deg of elevation the clavicle lifts {ratio:F2} deg per degree (2:1 gives 0.33)");
    Console.WriteLine($"     lift at elevation 60 / 90 / 120 / 150: " + string.Join(" / ", new[] { 60f, 90f, 120f, 150f }.Select(e =>
        r.Rhythm.Where(x => MathF.Abs(x.Elevation - e) < 3f).Select(x => x.Lift).DefaultIfEmpty(float.NaN).Average().ToString("F1"))) + " deg");
}
{
    var r = Run("start behind overhead", Pose.BehindOverhead, Drive.None, 0f, Push.None, 0f, 120);
    Check(r.StartPast > 30f, $"ratchet: handed over {r.StartPast:F0} deg past the envelope");
    Check(r.FirstMove < 1f, $"ratchet: the first frame moved the arm {r.FirstMove:F2} deg");
    Check(r.PastGrowth < 2f, $"ratchet: afterwards the overstep never grew more than {r.PastGrowth:F2} deg (it ended at {r.EndPast:F1})");
}
{
    var r = Run("hand twist", Pose.Hanging, Drive.None, 0f, Push.HandTwist, 0.5f, 120);
    Check(r.Forearm20 >= 0 && (r.Upper20 < 0 || r.Forearm20 < r.Upper20),
        $"forearm first: the twisted hand turned the forearm past 20 deg at frame {r.Forearm20}, the upper arm at {r.Upper20} " +
        $"(ending at {r.ForearmTwist:F0} and {r.UpperArmTwist:F0} deg)");
    // The hard limit under Biomechanics: pronation and supination of 80 degrees each way from the reference pose, the
    // pose this arm starts in (this rig's profile: the elbow's axial range, -80..80).
    Check(MathF.Abs(r.ForearmTwist) < 80f + 3f, $"the forearm stays within its hard limit ({r.ForearmTwist:F0} deg)");
}
{
    var ends = new List<float>();
    foreach (var fps in new[] { 30, 144 })
        ends.Add(Run($"extension push at {fps} fps", Pose.Hanging, Drive.None, 0f, Push.Extension, 2f, 300, fps).TailPast);
    var spread = MathF.Max(MathF.Abs(ends[0] - extensionPast), MathF.Abs(ends[1] - extensionPast));
    Check(spread < 1f, $"frame rate: the pushed arm ends {ends[0]:F2} / {extensionPast:F2} / {ends[1]:F2} deg past at 30 / 60 / 144 fps");
}

Console.WriteLine(failures == 0 ? "PASS" : $"FAILED ({failures})");
return failures == 0 ? 0 : 1;

// driveOfW: the hand grip's force limit as a multiple of W at the shoulder (0: the grab's default, firm).
Result Run(string name, Pose pose, Drive drive, float driveOfW, Push push, float pushOfW, int frames60, int fps = 60)
{
    var output = new Output();
    var skeleton = GoldenHumanoid.Skeleton(Actor, Stance.NarrowStraight);
    skeleton.Reference = ParentRelative(skeleton);
    if (pose == Pose.BehindOverhead)
    {
        // Elevation 130 in the backward plane: swing the hanging arm about the lateral axis, the hand going backward.
        var shoulder = skeleton.Index("arm_a_l");
        var hanging = Vector3.Normalize(skeleton.ModelPosition(skeleton.Index("arm_b_l")) - skeleton.ModelPosition(shoulder));
        var target = new Vector3(0, -MathF.Cos(130f / Deg), -MathF.Sin(130f / Deg));
        var turn = FromTo(hanging, target);
        Rotate(skeleton, shoulder, new[] { "arm_a_l", "arm_b_l", "hand_l", "hand_end_l" }.Select(skeleton.Index).ToArray(), turn);
    }
    skeleton.RootTransform = new RootTransform(new Vector3(0f, 2f, 0f), Quaternion.Identity, Vector3.One);
    var shoulderWorld = skeleton.ModelPosition(skeleton.Index("arm_a_l")) + new Vector3(0f, 2f, 0f);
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
        Build = new RagdollBuildInfo(false, true, "bio-shoulder"),
    }, NoCollapseProfiles.Instance, profile);
    ragdoll.Activate(Actor, 0.05f, RagdollTriggerMode.FixedDelay);

    var result = new Result();
    var pusher = new Pusher();
    ragdoll.AddExtension(pusher);
    int? grab = null;
    var frameDt = 1f / fps;
    var frames = (int)MathF.Round(frames60 * fps / 60f);
    Quaternion chest0 = default, clavicle0 = default, upper0 = default, fore0 = default;
    Vector3 arm0 = default, fore0Axis = default;
    var lastPast = float.NaN;
    int? hand = null;
    var hand0 = Vector3.Zero;
    var start = -1;
    for (var frame = 0; frame < 4000 && result.Frames < frames; frame++)
    {
        clock.Now += (long)MathF.Round(clock.Frequency * frameDt);
        if (ragdoll.IsSimulationReady && grab == null && ragdoll.GetBodyWorldPosition("spine_c") is { } chestPosition)
            grab = ragdoll.CreateGrabConstraint("spine_c", chestPosition);
        ragdoll.OnRenderFrame();
        if (!ragdoll.IsSimulationReady || grab == null || Sim(ragdoll) is not { } sim) continue;
        BodyReference Body(string bone) => sim.Bodies.GetBodyReference(Handle(ragdoll, bone)!.Value);
        if (!pusher.Active)
        {
            pusher.Chest = Handle(ragdoll, "spine_c")!.Value;
            pusher.Arm = Handle(ragdoll, "arm_a_l")!.Value;
            pusher.Forearm = Handle(ragdoll, "arm_b_l")!.Value;
            pusher.Hand = Handle(ragdoll, "hand_l")!.Value;
            pusher.Kind = push;
            chest0 = Body("spine_c").Pose.Orientation;
            pusher.Chest0 = chest0;
            clavicle0 = Body("clavicle_l").Pose.Orientation;
            upper0 = Body("arm_a_l").Pose.Orientation;
            fore0 = Body("arm_b_l").Pose.Orientation;
            arm0 = Vector3.Transform(Vector3.UnitY, upper0);
            fore0Axis = Vector3.Transform(Vector3.UnitY, fore0);
            result.W = (float)typeof(Ragdoll).GetMethod("ChainGravityMoment", BindingFlags.Instance | BindingFlags.NonPublic)!
                .Invoke(ragdoll, new object[] { new[] { "arm_a_l", "arm_b_l", "hand_l" } })!;
            result.Slope = result.W * PassiveTissue.EndRangeRate;
            pusher.Torque = pushOfW * result.W;
            pusher.Active = true;
        }
        result.Frames++;
        if (drive != Drive.None && hand == null && ragdoll.GetBodyWorldPosition("hand_l") is { } handPosition)
        {
            // The grip's force: driveOfW W at the shoulder over the hand's reach.
            hand0 = handPosition;
            var reach = Vector3.Distance(hand0, shoulderWorld);
            hand = driveOfW > 0
                ? ragdoll.CreateGrabConstraint("hand_l", hand0, 0, driveOfW * result.W / reach)
                : ragdoll.CreateGrabConstraint("hand_l", hand0);
            start = result.Frames;
        }
        if (hand is { } slot)
        {
            // Extension: about +X the hanging hand goes backward and up; abduction: about +Z it goes out to the left.
            var angle = MathF.Min(1f, (result.Frames - start) / (4f * fps)) * (drive == Drive.Extension ? 160f : 150f) / Deg;
            var axis = drive == Drive.Extension ? Vector3.UnitX : Vector3.UnitZ;
            ragdoll.UpdateGrabTarget(slot, shoulderWorld + Vector3.Transform(hand0 - shoulderWorld, Quaternion.CreateFromAxisAngle(axis, angle)));
        }
        var chestTurn = Quaternion.Normalize(Body("spine_c").Pose.Orientation * Quaternion.Inverse(chest0));
        var toChest = Quaternion.Conjugate(chestTurn);
        var u = Vector3.Normalize(Vector3.Transform(Vector3.Transform(Vector3.UnitY, Body("arm_a_l").Pose.Orientation), toChest));
        var past = envelope.SignedDistance(u, -Vector3.UnitY, Vector3.UnitZ, Vector3.UnitX, out _) * Deg;
        var elevation = MathF.Acos(Math.Clamp(-u.Y, -1f, 1f)) * Deg;
        if (float.IsNaN(result.StartPast))
        {
            result.StartPast = past;
            result.FirstMove = MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Transform(Vector3.UnitY, Body("arm_a_l").Pose.Orientation), arm0), -1f, 1f)) * Deg;
        }
        else if (!float.IsNaN(lastPast) && past > 0) result.PastGrowth = MathF.Max(result.PastGrowth, past - result.MinPastSoFar);
        result.MinPastSoFar = MathF.Min(result.MinPastSoFar, past);
        lastPast = past;
        result.MaxPast = MathF.Max(result.MaxPast, past);
        result.MaxElevation = MathF.Max(result.MaxElevation, elevation);
        result.EndElevation = elevation;
        result.EndPast = past;
        if (result.Frames > frames - 30 * fps / 60) result.TailPast = MathF.Max(result.TailPast, past);
        // The clavicle's lift: its turn on the chest about the axis that raises its outer end (+X out, +Y up).
        var clavicleTurn = Quaternion.Normalize(toChest * Body("clavicle_l").Pose.Orientation * Quaternion.Inverse(clavicle0));
        var lift = RotationVector(clavicleTurn).Z * Deg; // Cross(+X, +Y) = +Z
        result.Rhythm.Add((elevation, lift));
        var upperTurn = Quaternion.Normalize(Body("arm_a_l").Pose.Orientation * Quaternion.Inverse(upper0));
        var foreTurn = Quaternion.Normalize(Body("arm_b_l").Pose.Orientation * Quaternion.Inverse(fore0));
        result.UpperArmTwist = Twist(Quaternion.Normalize(toChest * upperTurn), arm0) * Deg;
        result.ForearmTwist = Twist(Quaternion.Normalize(Quaternion.Conjugate(upperTurn) * foreTurn), fore0Axis) * Deg;
        if (result.Forearm20 < 0 && MathF.Abs(result.ForearmTwist) > 20f) result.Forearm20 = result.Frames;
        if (result.Upper20 < 0 && MathF.Abs(result.UpperArmTwist) > 20f) result.Upper20 = result.Frames;
    }
    foreach (var line in output.Problems) Console.WriteLine($"     {name}: {line}");
    Console.WriteLine($"     {name}: {string.Join(" | ", output.ShoulderLines)}");
    return result;
}

static SkeletonProfile WithoutClavicleRange(SkeletonProfile source)
{
    var copy = (SkeletonProfile)System.Runtime.CompilerServices.RuntimeHelpers.GetUninitializedObject(typeof(SkeletonProfile));
    foreach (var property in typeof(SkeletonProfile).GetProperties(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic))
        if (property.CanWrite)
            property.SetValue(copy, property.GetValue(source));
    typeof(SkeletonProfile).GetProperty(nameof(SkeletonProfile.RangeOfMotion), BindingFlags.Instance | BindingFlags.NonPublic)!.SetValue(copy, source.RangeOfMotion.Remove("clavicle"));
    return copy;
}

static float Twist(Quaternion q, Vector3 axis)
{
    var along = q.X * axis.X + q.Y * axis.Y + q.Z * axis.Z;
    var t = 2 * MathF.Atan2(along, q.W);
    return t > MathF.PI ? t - 2 * MathF.PI : t < -MathF.PI ? t + 2 * MathF.PI : t;
}

static Vector3 RotationVector(Quaternion q)
{
    var v = new Vector3(q.X, q.Y, q.Z);
    if (q.W < 0) v = -v;
    var s = v.Length();
    return s < 1e-6f ? Vector3.Zero : v * (2 * MathF.Atan2(s, MathF.Abs(q.W)) / s);
}

static Quaternion FromTo(Vector3 a, Vector3 b)
{
    var axis = Vector3.Cross(a, b);
    var angle = MathF.Acos(Math.Clamp(Vector3.Dot(a, b), -1f, 1f));
    return axis.LengthSquared() < 1e-10f ? Quaternion.Identity : Quaternion.CreateFromAxisAngle(Vector3.Normalize(axis), angle);
}

static object Context(Ragdoll ragdoll) =>
    typeof(Ragdoll).GetField("ctx", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ragdoll)!;

static Simulation? Sim(Ragdoll ragdoll)
{
    var ctx = Context(ragdoll);
    return (Simulation?)ctx.GetType().GetField("Simulation", BindingFlags.Instance | BindingFlags.NonPublic)!.GetValue(ctx);
}

static BodyHandle? Handle(Ragdoll ragdoll, string bone)
{
    var ctx = Context(ragdoll);
    return (BodyHandle?)ctx.GetType().GetMethod("FindBodyHandle", BindingFlags.Instance | BindingFlags.NonPublic)!.Invoke(ctx, new object[] { bone });
}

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

internal enum Pose { Hanging, BehindOverhead }
internal enum Push { None, HandTwist, Extension }
internal enum Drive { None, Extension, Abduction }

internal sealed class Result
{
    public float W, Slope;
    public int Frames;
    public float StartPast = float.NaN, FirstMove, MaxPast = float.NegativeInfinity, MaxElevation, EndElevation, EndPast;
    public float PastGrowth, MinPastSoFar = float.PositiveInfinity, TailPast = float.NegativeInfinity;
    public float UpperArmTwist, ForearmTwist;
    public int Forearm20 = -1, Upper20 = -1;
    public List<(float Elevation, float Lift)> Rhythm = new();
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

/// <summary>What the linked host writes to: warnings, errors and the shoulder's build line are kept.</summary>
internal sealed class Output
{
    public readonly List<string> Problems = new();
    public readonly List<string> ShoulderLines = new();
    public void Line(string line)
    {
        if (line.StartsWith("RW", StringComparison.Ordinal) || line.StartsWith("RE", StringComparison.Ordinal)) Problems.Add(line);
        if (line.StartsWith("RI Biomechanics shoulder", StringComparison.Ordinal)) ShoulderLines.Add(line[3..]);
    }
    public static string F(float v) => BitConverter.SingleToUInt32Bits(v).ToString("X8");
    public static string V(Vector3 v) => $"{F(v.X)},{F(v.Y)},{F(v.Z)}";
    public static string Q(Quaternion q) => $"{F(q.X)},{F(q.Y)},{F(q.Z)},{F(q.W)}";
}

/// <summary>The push, once per substep, as a torque pair with the chest: on the left hand about the forearm's long axis
/// (constant), or on the left upper arm towards a direction 140 degrees up in the chest's backward plane (raised over
/// 3 s).</summary>
internal sealed class Pusher : AdvancedRagdoll.Bepu.IRagdollStepExtension
{
    public bool Active;
    public BodyHandle Chest, Arm, Forearm, Hand;
    public Quaternion Chest0;
    private float time;
    public Push Kind;
    public float Torque;

    public void OnSubstep(AdvancedRagdoll.Bepu.RagdollExtensionContext ctx, float dt, ref bool handled)
    {
        if (!Active || Kind == Push.None || ctx.Simulation is not { } sim) return;
        var chest = sim.Bodies.GetBodyReference(Chest);
        time += dt;
        var extension = Kind == Push.Extension;
        var target = sim.Bodies.GetBodyReference(extension ? Arm : Hand);
        var turn = Quaternion.Normalize(chest.Pose.Orientation * Quaternion.Inverse(Chest0));
        var goal = Vector3.Transform(new Vector3(0, -MathF.Cos(140f * MathF.PI / 180f), -MathF.Sin(140f * MathF.PI / 180f)), turn);
        var across = Vector3.Cross(Vector3.Transform(Vector3.UnitY, target.Pose.Orientation), goal);
        if (extension && across.LengthSquared() < 1e-8f) return;
        var axis = extension
            ? Vector3.Normalize(across)
            : Vector3.Transform(Vector3.UnitY, sim.Bodies.GetBodyReference(Forearm).Pose.Orientation);
        var impulse = axis * Torque * (extension ? MathF.Min(1f, time / 3f) : 1f) * dt;
        chest.Awake = true;
        target.Awake = true;
        target.ApplyAngularImpulse(impulse);
        chest.ApplyAngularImpulse(-impulse);
    }
}
