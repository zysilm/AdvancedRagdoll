// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

// Biomechanics: grabs. Grab.Drive asks once per substep for the share of all grips, then shapes each grip's servo
// with it before submitting the grip.
public unsafe partial class Ragdoll
{
    private sealed partial class Grab
    {
        private readonly record struct BioGripShare(float Peak, float Sum);

        // Each grip can lift the whole body on its own. Share the strongest grip's budget
        // proportionally while several grips are active, even after a live retune.
        private BioGripShare ShareBioGrips()
        {
            float peak = 0f, sum = 0f;
            if (ctx.Settings.Biomechanics && grabSlots.Count > 1)
            {
                foreach (var grip in grabSlots.Values)
                {
                    if (!grip.ServoActive) continue;
                    peak = MathF.Max(peak, grip.ServoSettings.MaximumForce);
                    sum += grip.ServoSettings.MaximumForce;
                }
            }
            return new(peak, sum);
        }

        private static void ShapeBioGrip(GrabSlot slot, BioGripShare share, ref ServoSettings servo,
            ref SpringSettings spring)
        {
            if (share.Sum > share.Peak)
            {
                servo.MaximumForce *= share.Peak / share.Sum;
                // Soft grips yield when animated targets are farther apart than the bones.
                if (!slot.IsRigid && spring.Frequency > 18f)
                    spring = new SpringSettings(18f, 1.4f);
            }
        }
    }
}
