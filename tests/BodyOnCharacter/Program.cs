// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// A player's ragdoll falling onto an animated, idling enemy, measured offline with the library's real collider code
// (the enemy is a combat target collider candidate: per-bone kinematic capsules, or with exact character collision one
// kinematic mesh per skinned bone), real game skeletons and a synthesized idle.
//
//   dotnet run -c Release -- [--only <text>] [--motions <a,b>] [--load] [--seeds <n>] [--fps <n>] [--label <name>] [--out <dir>]
//                            [--sqpack <dir>] [--echo]
//
// --load applies the ragdoll's load correction (Ragdoll.GetCharacterLoadCorrection) to the enemy's pose every frame,
// as the host does; without it the enemy plays its animation untouched.
// --seeds n runs every drop n times, each a few centimetres aside and a few degrees turned (variant 0 is the nominal
// one): a ragdoll resting on a back is near the edge of slipping, and one drop decides little.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using AdvancedRagdoll;

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
string? only = null, outDir = null;
var sqpack = "C:/Program Files (x86)/SquareEnix/FINAL FANTASY XIV - A Realm Reborn/game/sqpack";
var fps = 60;
var echo = false;
var label0 = "run";
string? motionFilter = null;
var seeds = 1;
var set = "matrix";
for (var i = 0; i < args.Length; i++)
{
    switch (args[i])
    {
        case "--only": only = args[++i]; break;
        case "--out": outDir = args[++i]; break;
        case "--sqpack": sqpack = args[++i]; break;
        case "--fps": fps = int.Parse(args[++i]); break;
        case "--echo": echo = true; break;
        case "--load": Scenario.ApplyLoad = true; break;
        case "--label": label0 = args[++i]; break;
        case "--motions": motionFilter = args[++i]; break;
        case "--seeds": seeds = int.Parse(args[++i]); break;
        case "--lift": Scenario.Lift = Enum.Parse<LiftMode>(args[++i], true); break;
        case "--set": set = args[++i]; break;
        case "--early-walk": EnemyRig.WalkStartTime = 1.2f; break;
    }
}
GameFiles.Init(sqpack);
Console.WriteLine($"Vector<float>.Count={Vector<float>.Count}, runtime {Environment.Version}, {fps} fps, 10 s per run");

var enemies = new[]
{
    // Roegadyn male NPC (c0901 base skeleton; ~2 m tall at draw scale 1.15). In the game a geared humanoid is over the
    // exact-collision face budget (20000), so it gets capsules either way.
    new EnemyDef("roegadyn", "chara/human/c0901/skeleton/base/b0001/skl_c0901b0001.sklb", null, 1.15f,
        new[] { "j_sebo_c", "j_kubi" }, 0.10f, BreathRise: 0.006f, SpineDeg: 0.7f, ClavicleDeg: 1.5f, SwayAmp: 0.008f, SwayYawDeg: 1.0f),
    // m0041: pack wolf / snow wolf / wild jackal.
    new EnemyDef("wolf m0041", "chara/monster/m0041/skeleton/base/b0001/skl_m0041b0001.sklb",
        "chara/monster/m0041/obj/body/b0001/model/m0041b0001.mdl", 1f,
        new[] { "j_sebo_a", "j_sebo_b" }, 0.15f, BreathRise: 0.007f, SpineDeg: 1.0f, ClavicleDeg: 1.0f, SwayAmp: 0.006f, SwayYawDeg: 1.0f),
    // m0042: behemoth / king behemoth (back ~3.5 m).
    new EnemyDef("behemoth m0042", "chara/monster/m0042/skeleton/base/b0001/skl_m0042b0001.sklb",
        "chara/monster/m0042/obj/body/b0001/model/m0042b0001.mdl", 1f,
        new[] { "j_sebo_a", "j_sebo_b" }, 0.40f, BreathRise: 0.015f, SpineDeg: 0.6f, ClavicleDeg: 0.8f, SwayAmp: 0.012f, SwayYawDeg: 0.6f),
};

var runs = new List<(EnemyDef Def, bool Mesh, Placement Place, Motion Motion)>();
var liftTable = set != "matrix";
if (set == "walkover")
{
    // Walk-over: each enemy walks (facing its way, 1.4 m/s) across a ragdoll lying on the ground, across the torso and
    // across the legs (WalkZ, the label's last word).
    foreach (var def in enemies)
        foreach (var mesh in def.Mdl != null ? new[] { false, true } : new[] { false })
            foreach (var motion in new[] { Motion.WalkOver, Motion.WalkStop })
                runs.Add((def, mesh, Placement.OnGround, motion));
}
else if (set == "selflift")
{
    // Self-lift: the ragdoll falls onto or beside a standing, idling or stepping enemy; the root lift must stay 0.
    foreach (var def in enemies)
        foreach (var mesh in def.Mdl != null ? new[] { false, true } : new[] { false })
            foreach (var place in new[] { Placement.Draped, Placement.Settled, Placement.Lying, Placement.Beside })
                foreach (var motion in new[] { Motion.Still, Motion.Idle, Motion.IdleStep })
                    runs.Add((def, mesh, place, motion));
}
else
foreach (var def in enemies)
    foreach (var mesh in def.Mdl != null ? new[] { false, true } : new[] { false })
    {
        foreach (var place in new[] { Placement.Draped, Placement.Settled, Placement.Lying })
            foreach (var motion in new[] { Motion.Still, Motion.Idle, Motion.IdleTurn, Motion.IdleStep })
                runs.Add((def, mesh, place, motion));
        // Drag check: the enemy walks through a ragdoll lying on the ground.
        runs.Add((def, mesh, Placement.OnGround, Motion.Walk));
    }
// Control: the same drop with no enemy collider (the ragdoll falls past the roegadyn onto flat ground): the joint
// numbers of an ordinary landing, to read the others against.
runs.Add((enemies[0] with { Name = "ground (no enemy)" }, false, Placement.Draped, Motion.Still));

var csv = new StringBuilder();
csv.AppendLine(Metrics.CsvHeader);
Console.WriteLine();
Console.WriteLine(liftTable ? Metrics.LiftHeader : Metrics.TableHeader);
foreach (var run in runs)
foreach (var line in run.Motion is Motion.WalkOver or Motion.WalkStop ? new[] { 0f, Scenario.LegsZ } : new[] { 0f })
for (var variant = 0; variant < seeds; variant++)
{
    Scenario.WalkZ = line;
    var label = $"{run.Def.Name} {(run.Mesh ? "mesh" : "caps")} {run.Place}{(variant > 0 ? "#" + variant : "")} {run.Motion}{(run.Motion is Motion.WalkOver or Motion.WalkStop ? (line == 0f ? " torso" : " legs") : "")}";
    Scenario.Variant = variant;
    if (only != null && !label.Contains(only, StringComparison.OrdinalIgnoreCase)) continue;
    if (motionFilter != null && !motionFilter.Split(',').Contains(run.Motion.ToString())) continue;
    Metrics m;
    try { m = Scenario.Run(run.Def, run.Mesh, run.Place, run.Motion, fps, echo); }
    catch (Exception ex) { Console.WriteLine($"{label}: EXCEPTION {ex}"); continue; }
    Console.WriteLine(liftTable ? m.LiftRow(label) : m.TableRow(label));
    csv.AppendLine(m.CsvRow(Scenario.ApplyLoad ? "load" : "baseline", label));
}
if (outDir != null)
{
    Directory.CreateDirectory(outDir);
    var file = Path.Combine(outDir, $"{label0}-{fps}fps.csv");
    File.WriteAllText(file, csv.ToString());
    Console.WriteLine($"wrote {file}");
}
return 0;
