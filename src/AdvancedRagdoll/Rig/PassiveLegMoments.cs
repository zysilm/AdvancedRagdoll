// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
namespace AdvancedRagdoll;

// Simplified two-joint path lengths (radians), squared tension beyond slack.
// Coefficients are simulation tuning, not measured individual muscle properties.
internal static class PassiveLegMoments
{
    internal static (float Hip, float Knee) Evaluate(float hip, float knee)
    {
        var posterior = Math.Clamp(hip - .65f * knee - .85f, 0, .9f);
        var anterior = Math.Clamp(knee - .7f * hip - 1.65f, 0, .9f);
        var hamstrings = 12f * posterior * posterior;
        var rectus = 8f * anterior * anterior;
        return (.7f * rectus - hamstrings, .65f * hamstrings - rectus);
    }
}
