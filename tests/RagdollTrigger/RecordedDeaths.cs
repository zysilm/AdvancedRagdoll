using System.Numerics;
using AdvancedRagdoll;
using AdvancedRagdoll.Recording;

/// <summary>
/// Replays deaths recorded in the game (.rgdrec, made with the trigger's inputs: any mode but the fixed delay)
/// through the "stopped moving" trigger, frame by frame as the game gave them: the dominant animation, and the
/// pose of the body skeleton before physics, from which the movement of the main bones is measured as the
/// library does. Prints when the old rule (every bone, wall-clock speed, 0.06 m/s for 0.3 s) and the trigger
/// start physics, in frames of the death animation, and checks that the trigger starts it after the last
/// large motion of the death (never in its slow phase), within three animation frames of the body coming to
/// rest, and no later than the old rule. The recordings are the user's own and are not in the repository:
/// a missing one is skipped.
/// </summary>
internal static class RecordedDeaths
{
    private const float Fps = 30f;
    private const float MovingSpeed = 0.3f, StillSpeed = 0.03f;

    // The rigid bodies of the plugin's humanoid profile (enabled, not soft tissue), and its loose bones.
    private static readonly string[] BodyBones =
    {
        "j_kosi", "j_sebo_a", "j_sebo_b", "j_sebo_c", "j_kubi", "j_kao",
        "j_sk_b_a_l", "j_sk_b_a_r", "j_sk_f_a_l", "j_sk_f_a_r", "j_sk_s_a_l", "j_sk_s_a_r",
        "j_sk_b_b_l", "j_sk_b_b_r", "j_sk_f_b_l", "j_sk_f_b_r", "j_sk_s_b_l", "j_sk_s_b_r",
        "j_sk_b_c_l", "j_sk_b_c_r", "j_sk_f_c_l", "j_sk_f_c_r", "j_sk_s_c_l", "j_sk_s_c_r",
        "j_sako_l", "j_sako_r", "j_ude_a_l", "j_ude_a_r", "j_ude_b_l", "j_ude_b_r", "j_te_l", "j_te_r",
        "j_oya_a_l", "j_oya_a_r", "j_hito_a_l", "j_hito_a_r", "j_naka_a_l", "j_naka_a_r",
        "j_kusu_a_l", "j_kusu_a_r", "j_ko_a_l", "j_ko_a_r",
        "j_asi_a_l", "j_asi_a_r", "j_asi_b_l", "j_asi_b_r", "j_asi_c_l", "j_asi_c_r", "j_asi_d_l", "j_asi_d_r",
    };

    private static readonly string[] DigitTokens = { "oya", "hito", "naka", "kusu", "ko" };

    private static bool Loose(string name)
    {
        if (name.StartsWith("j_sk_") || name.StartsWith("j_mune") || name.StartsWith("j_buki")) return true;
        if (name.StartsWith("j_kami_") || name.StartsWith("j_ex_h")) return true;
        var parts = name.Split('_');
        if (parts.Any(p => DigitTokens.Contains(p))) return true;
        for (var i = 0; i < parts.Length - 1; i++)
            if (parts[i] == "asi" && (parts[i + 1] == "e" || DigitTokens.Contains(parts[i + 1]))) return true;
        return false;
    }

    private sealed class Frame
    {
        public float Dt, Elapsed, Time, Duration, Height;
        public long Animation;
        public bool HasAnimation, RecordedStart;
        public byte[]? Pose;
    }

    public static int Run(string[] paths)
    {
        var files = paths.SelectMany(p => Directory.Exists(p) ? Directory.GetFiles(p, "*.rgdrec") : new[] { p }).ToList();
        var failures = 0;
        foreach (var file in files)
        {
            if (!File.Exists(file))
            {
                Console.WriteLine($"Recorded death {Path.GetFileName(file)}: missing, skipped.");
                continue;
            }
            failures += Replay(file);
        }
        return failures;
    }

    private static int Replay(string file)
    {
        var name = Path.GetFileName(file);
        string?[]? names = null;
        var frames = new List<Frame>();
        Frame? current = null;
        float scale = 1f, delay = 0f;
        var recordedMode = -1;
        var anyAnimation = false;
        using (var reader = RagdollRecordingReader.Open(file))
        {
            foreach (var r in reader.ReadAll())
            {
                if (r.Type == RecordType.Activate) { delay = r[1].AsFloat; recordedMode = r[2].AsInt; }
                else if (r.Type == RecordType.SkeletonTopology && r[1].AsInt == 0 && names == null)
                {
                    names = new string?[r[6].Count];
                    for (var i = 0; i < names.Length; i++) names[i] = r[7 + i].AsString;
                }
                else if (r.Type == RecordType.RenderFrame)
                {
                    if (r[3].AsBool) break; // physics has started
                    current = new Frame { Dt = r[1].AsFloat, Elapsed = r[2].AsFloat };
                    frames.Add(current);
                }
                else if (r.Type == RecordType.SkeletonPose && current != null && r[1].AsInt == 0 && r[2].AsBool)
                {
                    scale = r[5].AsVector3.Y;
                    var partials = r[8].AsInt;
                    var k = 9;
                    for (var p = 0; p < partials; p++)
                    {
                        int part = r[k].AsInt, state = r[k + 1].AsInt;
                        k += 2;
                        if ((state & 3) == 0)
                        {
                            if (part == 0) current.Pose = r[k].Data;
                            k++;
                        }
                        else if (part == 0 && (state & 3) == 1)
                            current.Pose = frames.Count > 1 ? frames[^2].Pose : null; // unchanged since the record before
                    }
                }
                else if (r.Type == RecordType.TriggerInputs && current != null)
                {
                    current.HasAnimation = r[0].AsBool;
                    current.Animation = (long)r[1].AsULong;
                    current.Time = r[2].AsFloat;
                    current.Duration = r[3].AsFloat;
                    current.Height = r[5].AsFloat;
                    anyAnimation |= current.HasAnimation;
                }
                else if (r.Type == RecordType.Decision && current != null && r[0].AsString == "ShouldStartPhysics" && r[1].AsBool)
                    current.RecordedStart = true;
            }
        }
        if (names == null || !anyAnimation || frames.Count(f => f.Pose != null) < 30)
        {
            Console.WriteLine($"Recorded death {name}: no animation or pose recorded before physics, skipped.");
            return 0;
        }

        var failures = 0;
        void Check(bool ok, string what)
        {
            if (ok) return;
            failures++;
            Console.WriteLine($"   FAIL ({name}): {what}");
        }

        var bones = RagdollTrigger.MotionBones(names, BodyBones, Loose);
        Vector3 At(byte[] pose, int bone) => new(BitConverter.ToSingle(pose, bone * 48), BitConverter.ToSingle(pose, bone * 48 + 4), BitConverter.ToSingle(pose, bone * 48 + 8));

        // Per frame: the main bones' movement (as the library measures it), its speed by the animation clock,
        // and the old rule's speed (every bone, by the frame's time).
        var count = frames.Count;
        var movedMain = new float?[count];
        var speedMain = new float[count];
        var speedOld = new float?[count];
        for (var f = 1; f < count; f++)
        {
            speedMain[f] = float.NaN;
            byte[]? a = frames[f - 1].Pose, b = frames[f].Pose;
            if (a == null || b == null) continue;
            var main = bones.Select(i => Vector3.Distance(At(a, i), At(b, i)) * scale).ToArray();
            movedMain[f] = RagdollTrigger.BodyMovement(main);
            var step = frames[f].Time - frames[f - 1].Time;
            if (!(step > 1e-5f && step <= 0.25f)) step = frames[f].Dt;
            speedMain[f] = movedMain[f]!.Value / step;
            var all = Enumerable.Range(0, names.Length).Select(i => Vector3.Distance(At(a, i), At(b, i)) * scale).OrderBy(x => x).ToArray();
            speedOld[f] = frames[f].Dt > 1e-5f ? all[Math.Min(all.Length - 1, (int)(0.9f * all.Length))] / frames[f].Dt : null;
        }

        // The trigger.
        var trigger = new RagdollTrigger(RagdollTriggerMode.Still, delay);
        var fired = -1;
        for (var f = 0; f < count && fired < 0; f++)
        {
            var fr = frames[f];
            RagdollAnimationSample? animation = fr.HasAnimation ? new RagdollAnimationSample((nint)fr.Animation, fr.Time, fr.Duration) : null;
            if (trigger.Update(fr.Dt, fr.Elapsed, animation, fr.Height, movedMain[f]))
                fired = f;
        }

        // The old rule.
        var old = -1;
        {
            bool moved = false;
            float stillFor = 0f;
            for (var f = 1; f < count && old < 0; f++)
            {
                if (speedOld[f] is not { } s) continue;
                moved |= s >= MovingSpeed;
                stillFor = s <= 0.06f ? stillFor + frames[f].Dt : 0f;
                if (moved && stillFor >= 0.3f) old = f;
            }
        }
        var recorded = frames.FindIndex(f => f.RecordedStart);

        // The death's last large motion, the frame the body comes to rest after it, and its slow phase: the slowest
        // the main bones go between the first and the last large motion.
        var lastLarge = -1;
        for (var f = 1; f < count; f++) if (speedMain[f] >= MovingSpeed) lastLarge = f;
        var firstLarge = Array.FindIndex(speedMain, s => s >= MovingSpeed);
        var rest = -1;
        for (var f = lastLarge + 1; f < count && rest < 0; f++) if (speedMain[f] <= StillSpeed) rest = f;
        var slowest = float.PositiveInfinity;
        var slowestAt = -1;
        for (var f = Math.Max(firstLarge, 1); f < lastLarge; f++)
            if (frames[f].Time > 0.5f && speedMain[f] < slowest) { slowest = speedMain[f]; slowestAt = f; }

        string When(int f) => f < 0 ? "never (before physics started)" :
            $"t={frames[f].Time:F3} s (animation frame {frames[f].Time * Fps:F1}, {frames[f].Duration - frames[f].Time:F2} s before its end; {frames[f].Elapsed:F2} s after death)";
        var duration = frames.Last(f => f.HasAnimation).Duration;
        Console.WriteLine($"Recorded death {name}: recorded in mode {recordedMode}, death animation {duration:F2} s, {bones.Length} main bones of {names.Length}");
        Console.WriteLine($"   physics started in the game at  {When(recorded)}");
        Console.WriteLine($"   old rule (every bone, 0.06 m/s for 0.3 s): {When(old)}");
        Console.WriteLine($"   last large motion (>= 0.3 m/s): {When(lastLarge)}");
        Console.WriteLine($"   at rest (main bones <= 0.03 m/s): {When(rest)}");
        if (slowestAt >= 0)
            Console.WriteLine($"   slow phase: slowest {slowest:F3} m/s at {When(slowestAt)}");
        Console.WriteLine($"   trigger: {When(fired)}");
        if (fired >= 0 && old >= 0)
            Console.WriteLine($"   earlier than the old rule by {(frames[old].Time - frames[fired].Time) * Fps:F1} animation frames; {(frames[fired].Time - frames[rest].Time) * Fps:F1} after coming to rest");

        Check(fired >= 0, "the trigger did not start physics before the game did");
        if (fired < 0) return failures;
        Check(fired > lastLarge, "started before the death's last large motion (in its slow phase)");
        Check(slowestAt < 0 || fired > slowestAt, "started in the slow phase");
        Check(rest >= 0 && (frames[fired].Time - frames[rest].Time) * Fps <= 3f + 1e-3f, "more than three animation frames after the body came to rest");
        Check(old < 0 || fired <= old, "later than the old rule");
        Check(slowestAt < 0 || slowest > StillSpeed, $"the slow phase ({slowest:F3} m/s) is as slow as a body at rest: only the end window keeps it from starting there");
        return failures;
    }
}
