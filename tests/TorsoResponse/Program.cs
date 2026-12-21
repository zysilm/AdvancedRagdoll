using System;
using System.Numerics;
using AdvancedRagdoll;

static void Require(bool ok, string name)
{
    if (!ok) throw new Exception(name);
}

var up = Vector3.UnitY;
var front = Vector3.UnitZ;
foreach (var side in new[] { Vector3.UnitX, -Vector3.UnitX })
{
    Vector3 Target(Vector3 arm) => TorsoResponse.Girdle(arm, up, front, side);
    Require(Target(-up) == Vector3.Zero, "no target on hanging arm");
    Require(Vector3.Dot(Vector3.Cross(Target(up), side), up) > .2f, "elevation");
    Require(Vector3.Dot(Vector3.Cross(Target(front), side), front) > .1f, "protraction");
}
var turn = Quaternion.CreateFromAxisAngle(front, .7f);
Require(Vector3.Distance(front * .7f, TorsoResponse.RotationVector(-turn)) < 1e-5f, "sign");
foreach (var fps in new[] { 30, 60, 120, 240 })
foreach (var inverseMoment in new[] { .2f, 4f, 100f, 1000f })
{
    var dt = 1f / fps;
    var limit = TorsoResponse.Impulse(.5f, 200f, 45, 2, inverseMoment, dt);
    Require(limit > 0 && limit <= 2 * dt && limit * inverseMoment <= 40.01f * dt, "bounded impulse");
    Require(TorsoResponse.Impulse(.1f, -30, 45, 2, inverseMoment, dt) == 0, "return");
    Require(TorsoResponse.Impulse(0, 0, 45, 2, inverseMoment, dt) == 0, "rest");
}
Console.WriteLine("TorsoResponse passed");
