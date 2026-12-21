using System;
using System.Numerics;
using AdvancedRagdoll;

static void Require(bool ok, string name)
{
    if (!ok) throw new Exception(name);
}

var front = Vector3.UnitZ;
var turn = Quaternion.CreateFromAxisAngle(front, .7f);
Require(Vector3.Distance(front * .7f, PassiveResistance.RotationVector(-turn)) < 1e-5f, "sign");
foreach (var fps in new[] { 30, 60, 120, 240 })
foreach (var inverseMoment in new[] { .2f, 4f, 100f, 1000f })
{
    var dt = 1f / fps;
    var limit = PassiveResistance.Impulse(.5f, 200f, 45, 2, inverseMoment, dt);
    Require(limit > 0 && limit <= 2 * dt && limit * inverseMoment <= 40.01f * dt, "bounded impulse");
    Require(PassiveResistance.Impulse(.1f, -30, 45, 2, inverseMoment, dt) == 0, "return");
    Require(PassiveResistance.Impulse(0, 0, 45, 2, inverseMoment, dt) == 0, "rest");
}
Console.WriteLine("PassiveResistance passed");
