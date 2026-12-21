# Biomechanics trial 0.1.0-bio.1

The local trial1 baseline is 79c41a3. Select Natural as a control and Biomechanics for the trial in CombatSimulator's Death guidance before each new fall. Existing selections are preserved.

## Code layout

Each subsystem has its own file and is reached only through the entry points listed at the top of `Ragdoll.Biomechanics.cs`: knee `Ragdoll.BioKnee.cs`, passive moments and limit recovery `Ragdoll.PassiveJoints.cs`, tone and falling `Ragdoll.FallResponse.cs`, trunk and head `Ragdoll.Torso.cs`, shoulder girdle and forearm `Ragdoll.Shoulder.cs`, contacts `Ragdoll.BioContacts.cs`, grabs `Ragdoll.BioGrab.cs`.

## Physical assumptions

- Entry pose limits recover toward anatomical limits after 80 ms over 800 ms. Shoulder elevation trims axial travel. See [pose-dependent limits](https://files.is.tue.mpg.de/black/papers/PosePriorCVPR2015ex.pdf).
- Hip and knee angles jointly determine passive leg moments. Bound angular velocity changes on light helpers and fade the bending axis near straight knees. See [Riener and Edrich](https://doi.org/10.1016/S0021-9290(99)00009-3).
- The clavicle approximates [shoulder girdle motion](https://pmc.ncbi.nlm.nih.gov/articles/PMC8111677/). The trunk and head use distributed restoring moments.
- A brief upright response shifts support and may brace with an arm. [Protective bracing](https://pubmed.ncbi.nlm.nih.gov/27592402/) presumes residual motor control. The response terminates under grab, immersion or low chest height. There is no stepping planner.
- Grips share a force budget. Body contacts stiffen with penetration and floor friction depends on slip. All coefficients are game approximations.

## Validation and decisions

Run dotnet run -c Release --project tests/PassiveLegMoments and repeat for tests/PassiveResistance and tests/ShoulderRhythm. In the plugin replay harness run both --what-if natural and --what-if biomechanics with --start-at 0 --render-scale --limb-series --seconds 6 and separate output folders. Repeat with --head-grips 2 to pull from 2 to 3 seconds.

Eight private recordings per mode completed. Summed time with a monitored bone reversing above 0.1 m/s fell from 0.884 to 0.700 s. Peak monitored speed decreased on all eight. The November 28 case went from 4.667 s in the first prototype to 0.100 s. One double-grip test peaked at 7.711 versus 10.043 m/s.

Single-grip stress on the same December 20 clip (--head-grips 1) increased peak speed from 6.741 to 8.463 m/s. Final-second peak fell from 0.200 to 0.088 m/s. Inspect the initial jerk as well as release.

Keep experimental. November 14 clip 015 ends with an arm elevated 173.5 degrees and the directional range heuristic flags it. Inspect visually since near vertical the horizontal projection is small. Both modes triggered existing accessory soft-tissue leash resets. Check falls on slopes, raised arms, multiple grips, release and settling in game before considering a stable version.
