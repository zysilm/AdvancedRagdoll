// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The body handoff (src/AdvancedRagdoll/Ragdoll/Ragdoll.BodyHandoff.cs), offline: a made-up death with the timing and
// the speeds of the game's recorded ones (Act.Death) next to, on and against other bodies.
//
//   dotnet run -c Release             every check; exit code 0 = all passed
//   dotnet run -c Release -- --trace  also prints the death's kinematics
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.Tests;
using BepuPhysics;

const nint Dying = 0x1000, Other = 0x2000;
var failures = 0;
void Check(bool ok, string what)
{
    if (!ok) failures++;
    Console.WriteLine($"  {(ok ? "ok  " : "FAIL")} {what}");
}

if (args.Contains("--trace"))
{
    var b = new Body(Dying, Act.Death(), Vector3.Zero, 0);
    var names = new[] { "head", "spine_c", "pelvis", "leg_a_l", "leg_b_l", "arm_a_l", "hand_l", "leg_d_l" };
    Console.WriteLine("time  " + string.Join(" ", names.Select(n => $"{n,-21}")) + " (height, vertical speed, forward)");
    for (var f = 1; f < 210; f++)
    {
        var before = names.Select(b.World).ToArray();
        b.Animate(1 / 60f);
        if (f % 4 != 0) continue;
        Console.WriteLine($"{b.Time,5:F2} " + string.Join(" ", names.Select((n, i) =>
            $"{b.World(n).Y,5:F2} {(b.World(n).Y - before[i].Y) * 60,6:F2} {b.World(n).Z,6:F2}  ")));
    }
}

// ---------------------------------------------------------------- the runs

// One death. `others` sets the stage; the dying ragdoll steps before or after the others.
Run Play(Func<Stage, Act> others, bool handoff = true, RagdollTriggerMode mode = RagdollTriggerMode.Still, float delay = 10f,
    bool targets = true, bool collision = true, int fps = 60, bool first = false, float seconds = 7f, Action<Stage, float>? each = null,
    IHostNearBodies? near = null, float jitter = 0f, bool record = false, int ground = 0, float slope = 0f)
{
    var stage = new Stage(handoff) { GroundContact = ground, Slope = slope };
    var act = others(stage);
    // Other ragdolls come down and settle before this one dies.
    for (var i = 0; i < 90; i++) stage.Frame(1f / 60f);
    var settled = stage.Ragdolls.ToArray();
    var dying = stage.Add(new Body(Dying, act, Vector3.Zero, 0));
    var ragdoll = stage.MakeRagdoll(targets, collision, near);
    if (first) { stage.Ragdolls.Remove(ragdoll); stage.Ragdolls.Insert(0, ragdoll); }
    if (record) RagdollRecordingSession.Start();
    ragdoll.Activate(Dying, delay, mode);
    var run = new Run { Stage = stage, Ragdoll = ragdoll };
    var random = new Random(5);
    var watched = new[] { "head", "spine_c", "pelvis", "arm_b_l", "arm_b_r", "leg_b_l", "leg_b_r" };
    var last = new Vector3[watched.Length];
    var rise = 0f;
    stage.Bodies.TryGetValue(Other, out var other);
    for (var t = 0f; t < seconds;)
    {
        var dt = 1f / fps * (1f + jitter * ((float)random.NextDouble() - 0.5f));
        t += dt;
        each?.Invoke(stage, t);
        stage.Frame(dt);
        var speed = 0f;
        for (var i = 0; i < watched.Length; i++)
        {
            var at = dying.World(watched[i]);
            speed = MathF.Max(speed, Vector3.Distance(at, last[i]) / dt);
            last[i] = at;
        }
        // From the drop on: the first frames hold the jump into the pose.
        if (t > 1f) run.Drawn = MathF.Max(run.Drawn, speed);
        float trunk = other is { Alive: true } ? Geometry.Overlap(dying, other) : 0f, legs = 0f, overlap = trunk;
        if (other is { Alive: true }) overlap = MathF.Max(overlap, legs = Geometry.Legs(dying, other));
        if (!ragdoll.PhysicsStarted)
        {
            run.Before = MathF.Max(run.Before, overlap);
            rise = dying.World("spine_c").Y;
            continue;
        }
        if (float.IsNaN(run.Start))
        {
            run.Start = t;
            run.AtStart = trunk;
        }
        run.Peak = MathF.Max(run.Peak, Geometry.FastestBody(ragdoll));
        // A launch throws the trunk up (1 m/s carries it 5 cm).
        run.Lift = MathF.Max(run.Lift, (dying.World("spine_c").Y - rise) / dt);
        rise = dying.World("spine_c").Y;
        run.Height = rise;
        run.After = MathF.Max(run.After, overlap);
        run.End = overlap;
    }
    run.Ground = stage.Output.Lines.LastOrDefault(l => l.Contains("terrain handoff"))?[3..];
    run.Line = stage.Output.Lines.LastOrDefault(l => l.Contains("body handoff"))?[3..];
    run.Errors = stage.Output.Lines.Where(l => l.StartsWith("RE") || l.StartsWith("RW") && !l.Contains("not found")).ToList();
    if (record) RagdollRecordingSession.Stop();
    foreach (var r in stage.Ragdolls) r.Deactivate();
    return run;
}

// Somebody lying on its back, as a ragdoll that has come to rest; `across`: lying at a right angle to the fall.
Func<Stage, Act> OntoLying(float x, float z, float yaw, Act? death = null) => stage =>
{
    stage.Add(new Body(Other, Act.OnItsBack(), new Vector3(x, 0, z), yaw));
    stage.Targets.Add(Other);
    stage.MakeRagdoll().Activate(Other, 0f);
    return death ?? Act.Death();
};
Func<Stage, Act> Onto(Act act, float x, float z, float yaw, Act? death = null, bool inStep = false) => stage =>
{
    // The stage runs for 1.5 s before the death.
    stage.Add(new Body(Other, act, new Vector3(x, 0, z), yaw)).Time = inStep ? -1.5f : 0f;
    stage.Targets.Add(Other);
    return death ?? Act.Death();
};
Func<Stage, Act> OntoCreature(float x, float z, float length, Act? death = null) => stage =>
{
    stage.Add(new Body(Other, new Vector3(x, 0.04f, z), length));
    stage.Targets.Add(Other);
    return death ?? Act.Death();
};

var alone = Play(_ => Act.Death());
Console.WriteLine($"Alone: physics starts at {alone.Start:F2} s, peak body speed {alone.Peak:F2} m/s.");
Check(alone.Line == null, "nobody near: no body handoff");
Check(alone.Start == Play(_ => Act.Death(), handoff: false).Start, "nobody near: the same start with and without the body handoff");

// ---------------------------------------------------------------- starts early

Console.WriteLine();
Console.WriteLine("Falling onto somebody (old = the library without the body handoff; overlap = how deep trunk or legs are in the other body; chest = its height 7 s after the death)");
Console.WriteLine("  scene                             | start: old   new  earlier | overlap max: old   new | end: old   new | body m/s: old  new | drawn m/s: old  new | chest rises m/s: old  new | chest m: old  new");
void Early(string name, Func<Stage, Act> scene, string expectedParts, int fps = 60, bool targets = true, bool first = false, float least = 0.1f)
{
    var old = Play(scene, handoff: false, fps: fps, targets: targets, first: first);
    var now = Play(scene, fps: fps, targets: targets, first: first);
    var part = now.Line == null ? "none" : now.Line[(now.Line.IndexOf("bone=", StringComparison.Ordinal) + 5)..].Split(' ')[0];
    Console.WriteLine($"  {name,-33} | {old.Start,10:F2} {now.Start,5:F2} {old.Start - now.Start,8:F2} | " +
        $"{MathF.Max(old.Before, old.After) * 100,11:F1} {MathF.Max(now.Before, now.After) * 100,7:F1} cm | {old.End * 100,5:F1} {now.End * 100,5:F1} cm | " +
        $"{old.Peak,8:F2} {now.Peak,6:F2} | {old.Drawn,9:F2} {now.Drawn,6:F2} | {old.Lift,15:F2} {now.Lift,6:F2} | {old.Height,8:F2} {now.Height,5:F2}");
    if (now.Line != null) Console.WriteLine($"      {now.Line}");
    foreach (var error in now.Errors) Console.WriteLine($"      {error}");
    Check(expectedParts.Split('|').Contains(part) && old.Start - now.Start >= least, $"{name}: starts early on {expectedParts} (was {part})");
    Check(now.AtStart <= 0.08f, $"{name}: taken over at the surface, not inside ({now.AtStart * 100:F1} cm)");
    Check(MathF.Max(now.Before, now.After) <= MathF.Max(old.Before, old.After) + 0.01f && now.End <= MathF.Max(old.End, 0.08f), $"{name}: overlaps no deeper than before");
    Check(now.Peak <= MathF.Max(old.Peak, old.Drawn) * 1.25f && now.Drawn <= old.Drawn * (fps < 60 ? 1.4f : 1.25f) && now.Lift <= MathF.Max(old.Lift, 1f), $"{name}: no launch");
    Check(now.Errors.Count == 0, $"{name}: no warning");
}
foreach (var fps in new[] { 30, 60, 144 })
    Early($"chest on a body lying across {fps}fps", OntoLying(0.35f, 0.85f, 90f), "spine_c|head", fps);
Early("hips on a body lying across", OntoLying(0.3f, 0.4f, 90f), "pelvis|spine_c|leg_a_l|leg_a_r");
Early("lengthways on a body", OntoLying(0.05f, 1.2f, 0f), "spine_c|head|pelvis");
Early("on a body, no collision targets", OntoLying(0.35f, 0.85f, 90f), "spine_c|head", targets: false);
Early("on a body, steps first", OntoLying(0.35f, 0.85f, 90f), "spine_c|head", first: true);
// Its animation stopped while it stood; its ragdoll has fallen somewhere near. Only the pose board knows where.
Early("on a ragdoll frozen upright", stage =>
{
    var body = stage.Add(new Body(Other, Act.Standing(), new Vector3(0, 0, 0.85f), 90f));
    stage.Targets.Add(Other);
    var corpse = stage.MakeRagdoll();
    corpse.Activate(Other, 0f);
    for (var i = 0; i < 180; i++) stage.Frame(1f / 60f);
    Console.WriteLine($"      (it lies with its chest at {body.World("spine_c")}, its head at {body.World("head")})");
    return Act.Death();
}, "spine_c|head|pelvis|leg_a_l|leg_a_r|arm_a_l|arm_a_r");
Early("against somebody standing", Onto(Act.Standing(), 0.05f, 0.85f, 180f), "head|spine_c");
Early("against somebody's back", Onto(Act.Standing(), 0.1f, 0.6f, 0f), "head|spine_c");
var local = Play(s => { var act = Onto(Act.Standing(), 0.05f, 0.85f, 180f)(s); s.Targets.Clear(); s.Local = Other; return act; }, targets: false);
Check(local.Line != null, "the local player, seen by a ragdoll without collision targets");
Early("kneels down on a body", OntoLying(0.2f, 0.06f, 90f), "leg_a_l|leg_a_r|pelvis", least: 1.5f);

// ---------------------------------------------------------------- does not

Console.WriteLine();
Console.WriteLine("No early start");
void Late(string name, Func<Stage, Act> scene, bool touches = true, RagdollTriggerMode mode = RagdollTriggerMode.Still, float until = 99f,
    Action<Stage, float>? each = null, bool collision = true, float delay = 10f)
{
    foreach (var fps in new[] { 30, 60, 144 })
    {
        var old = Play(scene, handoff: false, fps: fps, mode: mode, each: each, collision: collision, delay: delay);
        var now = Play(scene, fps: fps, mode: mode, each: each, collision: collision, delay: delay);
        Check(now.Start == old.Start || now.Start > until,
            $"{name} {fps}fps: starts at {now.Start:F2} s (old {old.Start:F2}){(now.Line == null ? "" : " " + now.Line)}");
        if (now.Errors.Count > 0) Check(false, now.Errors[0]);
    }
}
// Where the feet, shins and hands of the death end up.
var lying = new Body(Dying, Act.Death(), Vector3.Zero, 0);
for (var i = 0; i < 240; i++) lying.Animate(1 / 60f);
Vector3 foot = lying.World("leg_d_l"), knee = lying.World("leg_b_l"), hand = lying.World("hand_l"), elbow = lying.World("arm_b_l");
var shin = (foot + knee) * 0.5f;
foreach (var (name, at) in new[] { ("a foot", foot), ("a shin", shin), ("a hand", hand), ("a forearm", (hand * 2 + elbow) / 3f) })
{
    Late($"{name} comes down on somebody", OntoCreature(at.X + 0.05f, at.Z, 0.12f));
    var apart = at - new Vector3(Math.Clamp(at.X, at.X - 0.01f, at.X + 0.11f), 0.04f, at.Z);
    Check(apart.Length() < 0.12f, $"{name} does touch it ({apart.Length() * 100:F0} cm between their middles)");
}
Late("somebody walks past, brushing", Onto(Act.Walking(new Vector3(0.36f, 0, -2.5f), new Vector3(0, 0, 1.4f)), 0, 0, 0));
Late("somebody walks past in front, brushing", Onto(Act.Walking(new Vector3(-2.2f, 0, 0.42f), new Vector3(1.4f, 0, 0)), 0, 0, 0));
Late("somebody walks into the kneeling body", Onto(Act.Walking(new Vector3(0.1f, 0, -3.2f), new Vector3(0, 0, 1.4f)), 0, 0, 0), until: 2.3f);
Late("somebody stands beside it", Onto(Act.Standing(), 0.42f, 0f, 0f));
Late("somebody dies beside it in step", Onto(Act.Death(), 0.42f, 0f, 0f, inStep: true));
Late("falls beside a body", OntoLying(0.55f, 1.2f, 0f));
Late("died in somebody's volume (behind)", Onto(Act.Standing(), 0.08f, -0.16f, 0f));
Late("died standing in a crowd, before it collapses", s =>
{
    for (var i = 0; i < 6; i++)
    {
        var a = i * MathF.PI / 3f;
        var actor = i == 0 ? Other : Other + i;
        s.Add(new Body(actor, Act.Standing(), new Vector3(MathF.Sin(a), 0, MathF.Cos(a)) * 0.22f, i * 60f + 180f));
        s.Targets.Add(actor);
    }
    return Act.Death();
}, until: 1.3f);
Late("a dip of the knees with a thigh on somebody (below a third)", OntoCreature(0.1f, 0.14f, 0.2f, Act.Death(0.55f, false)));
Late("fixed delay onto a body", OntoLying(0.35f, 0.85f, 90f), mode: RagdollTriggerMode.FixedDelay, delay: 3.6f);
Late("character collision off", OntoLying(0.35f, 0.85f, 90f), collision: false);
Late("the body under it despawns", OntoLying(0.35f, 0.85f, 90f), each: (s, t) => { if (t > 2.4f) { s.Bodies[Other].Alive = false; s.Ragdolls.RemoveAll(r => r.IsActive && r.PhysicsStarted && t < 2.5f); } });

// ---------------------------------------------------------------- what of the other body counts

Console.WriteLine();
Console.WriteLine("Parts of the other body");
var armsOut = new Act { Posture = t => new Posture { Shoulder = 55f + 25f * MathF.Sin(t * 6f), Elbow = 5f } };
// Somebody standing in front or beside, out of reach of the fall but for what hangs on it or sticks out.
void Hangs(string thing, string[] wears, Func<Body> make, Func<string, bool> thingBones)
{
    foreach (var fps in new[] { 30, 60, 144 })
    {
        float thingDeep = 0f, bodyDeep = 0f;
        Act Scene(Stage s)
        {
            s.Add(make().Wearing(wears));
            s.Targets.Add(Other);
            return Act.Death();
        }
        var old = Play(Scene, handoff: false, fps: fps);
        // How deep the animation would take the trunk into it, before physics.
        Play(Scene, handoff: false, fps: fps, seconds: old.Start - 0.02f, each: (s, _) =>
        {
            if (!s.Bodies.TryGetValue(Dying, out var falling)) return;
            var other = s.Bodies[Other];
            bodyDeep = MathF.Max(bodyDeep, Geometry.Deep(falling, other, b => !thingBones(b) && !b.StartsWith("leg_b") && !b.StartsWith("leg_c") && !b.StartsWith("leg_d") && !b.StartsWith("leg_e") && !b.StartsWith("hand")));
            thingDeep = MathF.Max(thingDeep, Geometry.Deep(falling, other, thingBones));
        });
        var now = Play(Scene, fps: fps);
        Check(now.Line == null && now.Start == old.Start && thingDeep >= 0.04f && bodyDeep < 0.02f,
            $"{thing} {fps}fps does not start it ({thingDeep * 100:F0} cm into it, {bodyDeep * 100:F0} cm into the body){(now.Line == null ? "" : " " + now.Line)}");
    }
}
Body At(Act act, float x, float z, float yaw) => new(Other, act, new Vector3(x, 0, z), yaw);
Hangs("a skirt", new[] { "skirt" }, () => At(Act.Standing(), 0.05f, 1.15f, 180f), b => b.StartsWith("skirt"));
Hangs("a holstered weapon", new[] { "weapon_hip" }, () => At(Act.Standing(), 0.05f, 1.15f, 180f), b => b.StartsWith("weapon"));
Hangs("a tail", new[] { "tail" }, () => At(Act.Standing(), 0.05f, 1.5f, 0f), b => b.StartsWith("tail"));
Hangs("a held weapon", new[] { "grip" }, () => At(Act.Standing(), 0.25f, 1.0f, 180f), b => b.StartsWith("grip"));
Hangs("a swinging hand", new[] { "wrist_helper" }, () => At(armsOut, 0.4f, 0.45f, -90f), b => b.StartsWith("hand") || b.StartsWith("wrist"));

// Lying, dressed, with only that part under the fall. Down: moved by its own ragdoll; otherwise an animation lays it there.
void Onto2(string name, Act lies, float x, float z, float yaw, bool down, string? part)
{
    foreach (var fps in new[] { 30, 60, 144 })
    {
        Act Scene(Stage s)
        {
            s.Add(At(lies, x, z, yaw).Wearing("skirt", "weapon_hip", "tail", "wrist_helper"));
            s.Targets.Add(Other);
            if (down) s.Board.Publish(Other, s.Bodies[Other].Root, s.Bodies[Other].Pose);
            if (down) s.Board.Join(Other, 0);
            return Act.Death();
        }
        var now = Play(Scene, fps: fps);
        var onto = now.Line == null ? null : now.Line[(now.Line.IndexOf("other=", StringComparison.Ordinal) + 6)..].Split(' ')[0];
        Check(part == null ? onto == null : onto != null && part.Split('|').Any(onto.StartsWith), $"{name} {fps}fps: {(part == null ? "no start" : "starts on " + part)} (was {onto ?? "none"})");
    }
}
var overhead = new Act { Posture = _ => new Posture { Lean = -90f, Knee = 5f, Shoulder = 175f } };
var elbowsUp = new Act { Posture = _ => new Posture { Lean = -90f, Knee = 5f, Shoulder = 90f, Elbow = 150f } };
foreach (var down in new[] { true, false })
{
    var how = down ? "down" : "not down";
    Onto2($"chest on a trunk, {how}", Act.OnItsBack(), 0.35f, 0.85f, 90f, down, "pelvis>|spine|clavicle|neck");
    Onto2($"chest on a thigh, {how}", Act.OnItsBack(), -0.25f, 0.85f, 90f, down, "leg_a");
    Onto2($"chest on an upper arm, {how}", elbowsUp, 0.42f, 0.65f, 90f, down, "arm_a|arm_b");
    Onto2($"chest on a shin, {how}", Act.OnItsBack(), -0.85f, 0.85f, 90f, down, down ? "leg_b|leg_c" : null);
    Onto2($"chest on a forearm, {how}", overhead, 1.0f, 0.85f, 90f, down, down ? "arm_b" : null);
}

foreach (var fps in new[] { 30, 60, 144 })
{
    Run Falls(bool belly) => Play(s =>
    {
        var lying = At(Act.OnItsBack(), 0.1f, 0.85f, 90f);
        s.Add(belly ? lying.WithBelly() : lying);
        s.Targets.Add(Other);
        s.Board.Publish(Other, s.Bodies[Other].Root, s.Bodies[Other].Pose);
        s.Board.Join(Other, 0);
        return Act.Death();
    }, fps: fps);
    Run plain = Falls(false), helper = Falls(true);
    Check(plain.Line != null && helper.Start == plain.Start, $"the belly helper left in the air above a lying body {fps}fps does not count: {helper.Start:F2} s (without it {plain.Start:F2})");
}

// ---------------------------------------------------------------- the setting

Console.WriteLine();
Console.WriteLine("GroundContactMode (start in seconds)");
foreach (var (number, mode) in new[] { (-5, GroundContactMode.Standard), (0, GroundContactMode.Standard), (1, GroundContactMode.Relaxed),
             (2, GroundContactMode.SlopesOnly), (3, GroundContactMode.Disabled), (4, GroundContactMode.Balanced), (99, GroundContactMode.Disabled) })
    Check(GroundContact.ClampMode(number) == mode, $"{number} is {mode}");
Check(GroundContact.Labels.SequenceEqual(new[] { "Standard", "Relaxed", "Only on slopes", "Disabled", "Balanced" }) &&
      GroundContact.Labels.Length == Enum.GetValues<GroundContactMode>().Length, "a label for each");
Check(new HostSettings().GroundContactMode == 0, "Standard unless set");

Act KneelingSinking(float depth)
{
    var act = Act.Death(topple: false);
    act.Sink = t => depth * Math.Clamp((t - 1.5f) / 0.3f, 0f, 1f);
    return act;
}
// The collapse run 1.4 times faster, so the body lies from 2.36 s; its sink rises by `rate` m/s from 2.3 s until it is `depth` deep.
Act EarlyLie(float depth, float rate)
{
    var act = Act.Death();
    var posture = act.Posture;
    act.Posture = t => posture(MathF.Min(t * 1.4f, 3.3f));
    act.KneelsFrom /= 1.4f;
    act.Sink = t => MathF.Min(depth, rate * MathF.Max(t - 2.3f, 0f));
    return act;
}
Act Sinking(float depth)
{
    var act = Act.Death();
    act.Sink = t => depth * Math.Clamp((t - 2.9f) / 0.4f, 0f, 1f);
    return act;
}
var onBody = OntoLying(0.35f, 0.85f, 90f);
foreach (var fps in new[] { 30, 60, 144 })
{
    Run[] Modes(Func<Stage, Act> scene, float slope = 0f) =>
        Enumerable.Range(0, 5).Select(m => Play(scene, fps: fps, ground: m, slope: slope)).ToArray();
    void Expect(string name, Run[] runs, string expected)
    {
        Console.WriteLine($"  {name} {fps}fps: " + string.Join("  ", runs.Select((r, m) => $"{GroundContact.Labels[m]} {r.Start:F2}")));
        if (runs[0].Ground != null) Console.WriteLine($"      {runs[0].Ground}");
        // G ground, B body, - neither: the animation plays out.
        var was = string.Concat(runs.Select(r => r.Ground != null ? 'G' : r.Line != null ? 'B' : '-'));
        Check(was == expected, $"{name} {fps}fps: {expected} (was {was})");
        for (var m = 0; m < 5; m++)
            Check(expected[m] == '-' ? runs[m].Start >= runs[3].Start : runs[m].Start < runs[3].Start, $"{name} {fps}fps: {GroundContact.Labels[m]} {(expected[m] == '-' ? "plays out" : "starts early")}");
        Check(runs.All(r => r.Errors.Count == 0), $"{name} {fps}fps: no warning");
    }
    Expect("flat floor, normal collapse", Modes(_ => Sinking(0.03f)), "G----");
    Expect("flat floor, chest sinks 9 cm", Modes(_ => Sinking(0.09f)), "GG--G");
    var slope = Modes(_ => Act.Death(), 0.3f);
    Expect("rising slope", slope, "GGG-G");
    Check(slope[0].Start == slope[1].Start && slope[1].Start == slope[2].Start && slope[2].Start == slope[4].Start, $"rising slope {fps}fps: the others on the same frame");
    var body = Modes(onBody);
    Expect("onto a body", body, "BBB-B");
    Check(body[0].Start == body[1].Start && body[1].Start == body[2].Start && body[2].Start == body[4].Start, $"onto a body {fps}fps: the others on the same frame");
    // Balanced: only the head or chest arriving starts it; a body that kneels or props itself on a hand or knee does not.
    Expect("kneeling, knees 8 cm in", Modes(_ => KneelingSinking(0.08f)), "-----");
    // Balanced: arrived and nearly still starts it; arriving while still going down fast does not, until it is 1.5 cm in.
    {
        var settled = Play(_ => EarlyLie(0.03f, 1f), fps: fps, ground: 4);
        var disabled = Play(_ => EarlyLie(0.03f, 1f), fps: fps, ground: 3);
        var enhanced = Play(_ => EarlyLie(0.03f, 1f), fps: fps, ground: 0);
        Console.WriteLine($"  early lying, head 3 cm up {fps}fps: Enhanced {enhanced.Start:F2}  Balanced {settled.Start:F2}  Disabled {disabled.Start:F2}");
        Check(settled.Ground != null && settled.Ground.Contains("mode=Balanced"), $"early lying {fps}fps: Balanced starts on the ground contact");
        Check(settled.Start < disabled.Start - 0.1f && settled.Start >= enhanced.Start, $"early lying {fps}fps: Balanced starts once the body is down and still, before the animation would");
        var fast = Play(_ => EarlyLie(0.045f, 0.6f), fps: fps, ground: 4);
        Console.WriteLine($"  still sinking at 0.6 m/s {fps}fps: Balanced {fast.Start:F2}");
        Check(fast.Ground != null && fast.Start >= 2.3f + 0.045f / 0.6f, $"early lying {fps}fps: still sinking fast, it waits until the sinking has stopped or is 1.5 cm deep");
    }
    Expect("flat floor, chest sinks 6 cm", Modes(_ => Sinking(0.06f)), "G---G");
    Check(body[3].Start == Play(onBody, handoff: false, fps: fps).Start, $"onto a body {fps}fps: Disabled starts when the library without the body handoff does");
}
var wild = Play(_ => Sinking(0.09f), ground: 99);
Check(wild.Ground == null && wild.Start == Play(_ => Sinking(0.09f), ground: 3).Start, "99 in the settings acts as Disabled");
Check(Play(_ => Sinking(0.03f), ground: -5).Start == Play(_ => Sinking(0.03f)).Start, "-5 in the settings acts as Standard");

// ---------------------------------------------------------------- recording

Console.WriteLine();
var folder = Path.Combine(Path.GetTempPath(), "BodyHandoffTest-" + Guid.NewGuid().ToString("N"));
Directory.CreateDirectory(folder);
try
{
    RagdollRecordingSession.Configure(folder, new OutputLog(new Output()));
    var scene = OntoLying(0.35f, 0.85f, 90f);
    var recorded = Play(scene, record: true);
    var file = Directory.GetFiles(folder, "*.rgdrec").Single();
    var records = new List<RagdollRecord>();
    using (var reader = RagdollRecordingReader.Open(file)) records.AddRange(reader.ReadAll());
    Console.WriteLine($"Recording: {records.Count(r => r.Type == RecordType.NearBodies)} frames with a body near, " +
        $"{records.Where(r => r.Type == RecordType.NearBodies).Sum(r => (long)r.PayloadBytes) / 1024} KiB of {new FileInfo(file).Length / 1024} KiB");
    var replayed = Play(scene, handoff: false, near: new RecordedBodies(records));
    Check(recorded.Line != null && replayed.Start == recorded.Start &&
          replayed.Line!.Split(" depth")[1] == recorded.Line!.Split(" depth")[1], $"the recorded volumes decide the same: {replayed.Line}");
}
finally { Directory.Delete(folder, true); }
for (var mode = 0; mode < 4; mode++)
{
    Directory.CreateDirectory(folder);
    try
    {
        RagdollRecordingSession.Configure(folder, new OutputLog(new Output()));
        Play(_ => Act.Death(), seconds: 0.5f, record: true, ground: mode);
        using var reader = RagdollRecordingReader.Open(Directory.GetFiles(folder, "*.rgdrec").Single());
        var snapshot = reader.ReadAll().First(r => r.Type == RecordType.ConfigSnapshot);
        var at = Array.FindIndex(snapshot.Values, v => v.Tag == ValueTag.String && v.AsString == nameof(HostSettings.GroundContactMode));
        Check(mode == 0 ? at < 0 && snapshot[0].Count == 68 : at > 0 && snapshot[at + 1].AsInt == mode && snapshot[0].Count == 70,
            $"GroundContactMode {mode} in the recording: {(at < 0 ? "absent (Standard, as in older recordings)" : snapshot[at + 1].AsInt)}");
    }
    finally { Directory.Delete(folder, true); }
}

// ---------------------------------------------------------------- cost

Console.WriteLine();
foreach (var (corpses, spread, what) in new[] { (30, 25f, "spread over 50 m"), (30, 2.5f, "all within 5 m") })
{
    (double Ms, long Bytes, int Frames) Measure(bool handoff)
    {
        var stage = new Stage(handoff);
        var random = new Random(3);
        for (var i = 0; i < corpses; i++)
        {
            var body = stage.Add(new Body(0x5000 + i, Act.OnItsBack(), new Vector3((float)random.NextDouble() - 0.5f, 0, (float)random.NextDouble() - 0.5f) * 2f * spread - new Vector3(0, 0.6f, 0), i * 40f, 100));
            stage.Board.Join(body.Actor, (uint)body.Actor);
        }
        var waiting = new List<Ragdoll>();
        for (var i = 0; i < 20; i++)
        {
            var body = stage.Add(new Body(0x8000 + i, Act.Death(topple: false), new Vector3(i % 5 - 2f, 0, i / 5 - 1.5f) * spread * 0.45f, 0f, 100));
            stage.Targets.Add(body.Actor);
            waiting.Add(stage.MakeRagdoll());
        }
        for (var i = 0; i < corpses; i++) stage.Targets.Add(0x5000 + i);
        for (var i = 0; i < 20; i++) waiting[i].Activate(0x8000 + i, 10f, RagdollTriggerMode.Still);
        long ticks = 0, bytes = 0;
        var frames = 0;
        // While they kneel, when the others are read every frame. The corpses lie a little below the floor:
        // near enough to be read and tested, but nobody lands on one and all wait on.
        for (var f = 0; f < 120; f++)
        {
            foreach (var body in stage.Bodies.Values) body.Animate(1 / 60f);
            for (var i = 0; i < corpses; i++) { var b = stage.Bodies[0x5000 + i]; stage.Board.Publish(b.Actor, b.Root, b.Pose); }
            stage.Clock.Now += stage.Clock.Frequency / 60;
            var before = GC.GetAllocatedBytesForCurrentThread();
            var started = Stopwatch.GetTimestamp();
            foreach (var ragdoll in waiting) ragdoll.OnRenderFrame();
            if (f < 96) continue; // before they are down nothing is read
            ticks += Stopwatch.GetTimestamp() - started;
            bytes += GC.GetAllocatedBytesForCurrentThread() - before;
            frames++;
        }
        if (waiting.Any(r => r.PhysicsStarted)) throw new Exception("started during the cost measurement");
        return (ticks * 1000.0 / Stopwatch.Frequency / frames, bytes / frames, frames);
    }
    Measure(true); Measure(false);
    var with = Enumerable.Range(0, 5).Select(_ => Measure(true)).MinBy(m => m.Ms);
    var without = Enumerable.Range(0, 5).Select(_ => Measure(false)).MinBy(m => m.Ms);
    Console.WriteLine($"Cost, 20 dying at once among {corpses} corpses {what}: {with.Ms - without.Ms:F3} ms a frame for all 20 " +
        $"({without.Ms:F3} -> {with.Ms:F3}), allocation {with.Bytes - without.Bytes} bytes a frame");
    Check(with.Ms - without.Ms < 1.5, "cheap enough");
    Check(with.Bytes - without.Bytes < 2000, "no per-frame allocation to speak of");
}

Console.WriteLine();
Console.WriteLine(failures == 0 ? "All checks passed." : $"{failures} check(s) failed.");
return failures == 0 ? 0 : 1;

internal sealed class Run
{
    public Stage Stage = null!;
    public Ragdoll Ragdoll = null!;
    public float Start = float.NaN, Peak, Lift, Drawn, Before, AtStart, After, End, Height;
    public string? Line, Ground;
    public List<string> Errors = new();
}

internal static class Geometry
{
    private static readonly PropertyInfo Simulation = typeof(Ragdoll).GetProperty("simulation", BindingFlags.Instance | BindingFlags.NonPublic)!;
    private static readonly PropertyInfo Bones = typeof(Ragdoll).GetProperty("ragdollBones", BindingFlags.Instance | BindingFlags.NonPublic)!;

    /// <summary>The speed of the fastest of the ragdoll's bodies now.</summary>
    public static float FastestBody(Ragdoll ragdoll)
    {
        if (Simulation.GetValue(ragdoll) is not Simulation sim) return 0f;
        var fastest = 0f;
        ref var set = ref sim.Bodies.ActiveSet;
        for (var i = 0; i < set.Count; i++)
        {
            if (sim.Bodies.GetBodyReference(set.IndexToHandle[i]).Kinematic) continue;
            fastest = MathF.Max(fastest, set.DynamicsState[i].Motion.Velocity.Linear.Length());
        }
        return fastest;
    }

    private static readonly (string A, string B, float Radius)[] Trunk = { ("pelvis", "spine_c", .105f), ("spine_c", "head", .09f) };
    private static readonly (string A, string B, float Radius)[] Whole =
    {
        ("pelvis", "spine_c", .10f), ("spine_c", "head", .08f), ("leg_a_l", "leg_b_l", .05f), ("leg_a_r", "leg_b_r", .05f),
        ("leg_b_l", "leg_d_l", .04f), ("leg_b_r", "leg_d_r", .04f), ("arm_a_l", "arm_b_l", .03f), ("arm_a_r", "arm_b_r", .03f),
    };

    /// <summary>How deep the trunk of one body is in another, measured on the poses that are drawn (independent of the
    /// library's own geometry).</summary>
    public static float Overlap(Body falling, Body other)
    {
        var deepest = 0f;
        foreach (var (a, b, radius) in Trunk)
            if (other.Index("pelvis") < 0) deepest = MathF.Max(deepest, radius + .03f - Distance(falling.World(a), falling.World(b), other.World(1), other.World(2)));
            else foreach (var (c, d, thickness) in Whole)
                deepest = MathF.Max(deepest, radius + thickness - Distance(falling.World(a), falling.World(b), other.World(c), other.World(d)));
        return deepest;
    }

    /// <summary>The same for the legs.</summary>
    public static float Legs(Body falling, Body other)
    {
        var deepest = 0f;
        if (other.Index("pelvis") < 0) return deepest;
        foreach (var (a, b, radius) in Whole.Where(w => w.A.StartsWith("leg")))
            foreach (var (c, d, thickness) in Whole)
                deepest = MathF.Max(deepest, radius + thickness - Distance(falling.World(a), falling.World(b), other.World(c), other.World(d)));
        return deepest;
    }

    /// <summary>How deep the trunk of one body is in the segments of another that end in the named bones.</summary>
    public static float Deep(Body falling, Body other, Func<string, bool> bones)
    {
        var deepest = 0f;
        for (var i = 2; i < other.Names.Length; i++)
            if (bones(other.Names[i]))
                foreach (var (a, b, radius) in Trunk)
                    deepest = MathF.Max(deepest, radius + .03f - Distance(falling.World(a), falling.World(b), other.World(other.Parents[i]), other.World(i)));
        return deepest;
    }

    private static float Distance(Vector3 a, Vector3 b, Vector3 c, Vector3 d)
    {
        var best = float.MaxValue;
        for (var i = 0; i <= 12; i++)
        {
            var p = Vector3.Lerp(a, b, i / 12f);
            var t = Math.Clamp(Vector3.Dot(p - c, d - c) / MathF.Max(1e-9f, (d - c).LengthSquared()), 0f, 1f);
            best = MathF.Min(best, Vector3.Distance(p, Vector3.Lerp(c, d, t)));
        }
        return best;
    }
}

/// <summary>Answers from a recording: the NearBodies record of each waiting frame, or nobody.</summary>
internal sealed class RecordedBodies : IHostNearBodies
{
    private readonly Queue<RagdollRecord?> frames = new();

    public RecordedBodies(List<RagdollRecord> records)
    {
        RagdollRecord? near = null;
        foreach (var record in records)
        {
            if (record.Type == RecordType.RenderFrame)
            {
                // It reads from the moment the body sags, when the corpse is near: the first record.
                if (near != null || frames.Count > 0) frames.Enqueue(near);
                near = null;
            }
            else if (record.Type == RecordType.NearBodies) near = record;
        }
    }

    public int Read(Vector3 center, float radius, List<NearBody> into) =>
        frames.TryDequeue(out var record) && record != null ? IHostNearBodies.ReadRecord(record, into) : 0;
}
