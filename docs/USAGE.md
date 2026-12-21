# Using AdvancedRagdoll

The quick start is in the [README](../README.md#use). This page is the reference behind it.

## Conventions

- World **Y up**, metres, seconds, radians, `System.Numerics`.
- Poses are in **model space** (relative to the skeleton root); `RootTransform` maps model space to world space. A
  reference pose is parent-local. An engine with only local-space poses converts in its adapter
  (`ArraySkeleton.ToModelSpace` composes a local pose).
- The skeleton is read and written **in batches**: `Step` reads each skeleton part once
  (`ISkeletonPose.TryReadModelPose`), `WritePose` writes each part at most once, only the bones that changed.
- A character is an opaque `ActorId`; the library never interprets it.

## The skeleton profile

The constructor takes a `SkeletonProfile`. `SkeletonProfile.Auto()` generates a rig for any skeleton: a body for
every bone that owns a long enough segment, ball joints between them. A humanoid profile (bone names for the
landmarks, a bone table with shapes, masses and joint limits, ranges of motion, a mass budget) gives the hand-tuned
humanoid rig to every skeleton that has the profile's signature bones; others still get the generated rig.
Biomechanics acts only on the humanoid rig.

`SkeletonProfile.Auto()` names no bones, so it has no pelvis landmark: the triggers that watch the height of the
body's middle (`FallingFastest`, `Landed`) never see it. They then start physics when the death animation ends (if
`IRagdollActor.TryGetAnimationSample` reports one), and otherwise after the activation's `Delay` (at least one
second). Use `FixedDelay` or the animation triggers with `Auto()`.

## Settings

`RagdollHost.Settings` (an `IRagdollSettingsSource`) hands out two things:

- `RagdollSettings`, taken once per activation: `AnatomicalRangeOfMotion` (the profile's ranges of motion instead of
  the per-bone limits), `Biomechanics` (off by default; the README's clips call off and on Normal mode and Biomechanics
  mode; on, it also turns the anatomical ranges on), `KneeBuckle` (the knees give way when physics starts; needs a
  profile that names the legs), `ExactGround` (on by default: the `Primary` ragdoll lies on the triangles
  `IWorldQuery.TryCollectGroundTriangles` hands out).
- `RagdollLiveSettings`, read at the start of every step: `Water` (`Off`, `Water`, `DenseLiquid`) and `VerboseLog`.

Without a settings source, the defaults apply.

## Threading

- A `Ragdoll` is **not thread-safe**. `Activate`, `Step`, `WritePose`, `Deactivate` and `Dispose` must run on one
  thread, or the host must serialise them.
- The host callbacks (`ISkeletonPose`, `IWorldQuery`, `IRagdollActor`, `IRagdollSettingsSource`, `IRagdollLog`) are
  called on that thread, from inside those calls.
- Each ragdoll has its own BepuPhysics simulation, but ragdolls share some process-wide state (a random source and
  cost counters): drive all of them from the same thread.
