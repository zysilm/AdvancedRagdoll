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
    Vector3 Target(Vector3 arm) => ShoulderRhythm.Girdle(arm, up, front, side);
    Require(Target(-up) == Vector3.Zero, "no target on hanging arm");
    Require(Vector3.Dot(Vector3.Cross(Target(up), side), up) > .2f, "elevation");
    Require(Vector3.Dot(Vector3.Cross(Target(front), side), front) > .1f, "protraction");
}
Console.WriteLine("ShoulderRhythm passed");
