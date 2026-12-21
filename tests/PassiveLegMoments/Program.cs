using System;
using AdvancedRagdoll;

var straight = PassiveLegMoments.Evaluate(1.45f, 0);
var bent = PassiveLegMoments.Evaluate(1.45f, 1.2f);
var extended = PassiveLegMoments.Evaluate(-.25f, 2.2f);
if (straight.Hip >= 0 || straight.Knee <= 0 || bent != (0f, 0f) ||
    extended.Hip <= 0 || extended.Knee >= 0)
    throw new Exception("Stretched leg must unload when its adjacent joint flexes.");
for (var hip = -.6f; hip <= 2.3f; hip += .02f)
for (var knee = 0f; knee <= 2.6f; knee += .02f)
{
    var m = PassiveLegMoments.Evaluate(hip, knee);
    if (!(MathF.Abs(m.Hip) <= 10 && MathF.Abs(m.Knee) <= 7))
        throw new Exception("Unbounded passive moment.");
}
Console.WriteLine("Passive leg moments: coupling, signs, and bounds passed.");
