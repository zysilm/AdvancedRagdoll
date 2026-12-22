<p align="center"><img src="https://raw.githubusercontent.com/zysilm/AdvancedRagdoll/main/docs/images/logo.svg" width="128" alt="AdvancedRagdoll logo"></p>

# AdvancedRagdoll

[![NuGet](https://img.shields.io/nuget/vpre/AdvancedRagdoll?label=NuGet)](https://www.nuget.org/packages/AdvancedRagdoll)
[![NuGet downloads](https://img.shields.io/nuget/dt/AdvancedRagdoll?label=downloads)](https://www.nuget.org/packages/AdvancedRagdoll)
[![CI](https://github.com/zysilm/AdvancedRagdoll/actions/workflows/ci.yml/badge.svg)](https://github.com/zysilm/AdvancedRagdoll/actions/workflows/ci.yml)
[![License: MPL 2.0](https://img.shields.io/badge/license-MPL--2.0-blue)](https://github.com/zysilm/AdvancedRagdoll/blob/main/LICENSE)
[![.NET 8](https://img.shields.io/badge/.NET-8.0-512BD4)](https://dotnet.microsoft.com/download/dotnet/8.0)

Ragdoll physics for .NET games, built on [BepuPhysics 2](https://github.com/bepu/bepuphysics2).

- **Biomechanical body**: joints, tissue and muscle tone modelled on human anatomy
- **Grab, drag and hang** a body by any bone
- **Water**: buoyancy and floating
- **Exact ground**: lands on the game's own terrain
- **Seamless takeover** from the death animation, keeping its motion
- **Any skeleton**: a humanoid profile, or a rig generated automatically

<p align="center"><img src="https://raw.githubusercontent.com/zysilm/AdvancedRagdoll/main/docs/images/fall-standing.svg" width="720" alt="Two stick figures collapse from the same standing pose; left in Normal mode, right in Biomechanics mode, both this library"></p>

<sub>The same fall simulated twice from the same standing pose, both by this library: Normal mode (left) and Biomechanics mode (right).</sub>

<p align="center"><img src="https://raw.githubusercontent.com/zysilm/AdvancedRagdoll/main/docs/images/fall-kneeling.svg" width="720" alt="Two stick figures that knelt in their death animation fall forward; left in Normal mode, right in Biomechanics mode, both this library"></p>

<sub>A death animation that drops to the knees, then physics from the kneeling pose: Normal mode (left) and Biomechanics mode (right).</sub>

<p align="center"><img src="https://raw.githubusercontent.com/zysilm/AdvancedRagdoll/main/docs/images/hang-drop.svg" width="720" alt="Two stick figures hung by both wrists from the same points, then dropped; left in Normal mode, right in Biomechanics mode, both this library"></p>

<sub>The same body hung by both wrists from the same two points, then let go: Normal mode (left) and Biomechanics mode (right).</sub>

About the clips: [docs/HUMAN_MODEL.md](https://github.com/zysilm/AdvancedRagdoll/blob/main/docs/HUMAN_MODEL.md#about-the-clips).

## Install

```
dotnet add package AdvancedRagdoll
```

.NET 8 or later; depends on BepuPhysics 2.

## Use

A character and your ground, in about twenty lines:

```csharp
using System.Numerics;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.SkeletonProfiles;

// Once: the skeleton (bone names, parent indices, parent-local reference pose) and the ground.
var skeleton = new ArraySkeleton(boneNames, parentIndices, referencePose);
DelegateWorldQuery.RaycastFunc raycast = (Vector3 origin, Vector3 direction, float max, out RayHit hit) =>
{
    hit = default;
    return MyGame.Physics.Raycast(origin, direction, max, out hit.Point, out hit.Normal, out hit.Distance);
};
var world = new DelegateWorldQuery(raycast);
var ragdoll = new Ragdoll(new RagdollHost { Skeleton = skeleton, World = world, Actor = myActor }, SkeletonProfile.Auto());

// When the character dies.
ragdoll.Activate(new RagdollActivation(RagdollTriggerMode.FixedDelay, Delay: 0f));

// Every frame.
void Update(float dt)
{
    skeleton.SetRoot(character.Position, character.Rotation, Vector3.One);
    if (ragdoll.Phase == RagdollPhase.Waiting)
        skeleton.SetModelPose(character.AnimatedModelPose);   // before physics: the animation (its motion is carried over)
    ragdoll.Step(dt);
    if (ragdoll.WritePose())
        character.SetModelPose(skeleton.ModelPose);          // once physics runs: the simulated pose
}

// When the character comes back, or goes away.
ragdoll.Deactivate();
ragdoll.Dispose();
```

`tests/LibrarySample` runs this against a hand-made 22-bone humanoid on a flat plane.

### What a host implements

| Interface | What it gives the ragdoll |
| --- | --- |
| `ISkeletonPose` | bone names, parent indices and the reference pose; reads and writes the model-space pose in batches. `ArraySkeleton` is a ready-made one over arrays. |
| `IWorldQuery` | a ray against the static world; optionally the ground triangles in a box and the water surface. `DelegateWorldQuery` wraps delegates; `DelegateWorldQuery.FlatGround(y)` is a plane. |
| `IRagdollActor` | the character's `Id`, whether it still exists, its fidelity (`Primary` for the one the camera follows), its facing, the dominant animation, and three notifications. Stop the character's animation in `OnPhysicsStarted`, or it overwrites the pose the ragdoll writes; `OnDeactivated` hands the body back. |
| `IRagdollSettingsSource` (optional) | `RagdollSettings` once per activation and `RagdollLiveSettings` every step. `FixedRagdollSettings` holds fixed values. |
| `IRagdollLog` (optional) | log lines. |

### When physics takes over

`Activate` takes a start trigger and a delay. `FixedDelay` waits the delay; the other triggers watch the death
animation or the body and use the delay as their fallback.

```csharp
ragdoll.Activate(new RagdollActivation(RagdollTriggerMode.FixedDelay, Delay: 0.3f));       // 0.3 s after death
ragdoll.Activate(new RagdollActivation(RagdollTriggerMode.AnimationNinetyPercent, Delay: 2f)); // 90 % into the death animation
ragdoll.Activate(new RagdollActivation(RagdollTriggerMode.Landed, Delay: 2f));              // once the body has come down
```

The animation triggers need `IRagdollActor.TryGetAnimationSample`; `FallingFastest` and `Landed` need a profile that
names the pelvis (see [docs/USAGE.md](https://github.com/zysilm/AdvancedRagdoll/blob/main/docs/USAGE.md#the-skeleton-profile)).

### A humanoid profile

`SkeletonProfile.Auto()` fits any skeleton. For a humanoid, name the bone of each part and the library derives the
bodies, masses, joints and ranges of motion from the reference pose:

```csharp
HumanoidLimbs Side(string s) => new()
{
    Clavicle = "clavicle" + s, UpperArm = "upperarm" + s, Forearm = "lowerarm" + s, Hand = "hand" + s,
    Thigh = "thigh" + s, Shin = "calf" + s, Foot = "foot" + s, Toes = "ball" + s,
};
var bones = new HumanoidBones
{
    Pelvis = "pelvis", Spine = new[] { "spine_01", "spine_02", "spine_03" }, Neck = "neck_01", Head = "head",
    Left = Side("_l"), Right = Side("_r"),
};
var part = new SkeletonPart { BoneNames = boneNames, ParentIndices = parentIndices, ReferencePose = referencePose };
var result = HumanoidProfile.Create("hero", bones, part, new HumanoidOptions { TotalMass = 80f });
foreach (var issue in result.Errors.Concat(result.Warnings)) Console.WriteLine(issue);
var ragdoll = new Ragdoll(host, result.Profile ?? SkeletonProfile.Auto());
```

A skeleton that does not fit (a bone missing, left and right swapped, centimetres, Z up) gives errors and no profile.

### Biomechanics, exact ground and water

```csharp
var settings = new FixedRagdollSettings(
    new RagdollSettings { Biomechanics = true, ExactGround = true },
    new RagdollLiveSettings { Water = RagdollWaterMode.DenseLiquid });
var host = new RagdollHost { Skeleton = skeleton, World = world, Actor = myActor, Settings = settings };
var ragdoll = new Ragdoll(host, myHumanoidProfile);
```

- **Biomechanics** acts on the humanoid rig, so it needs a humanoid profile (above); it also turns on the
  anatomical ranges of motion.
- **Exact ground** (on by default) lays the `Primary` ragdoll on the world's own ground triangles, where the world
  hands them out:

  ```csharp
  var world = new DelegateWorldQuery(raycast,
      groundTriangles: (min, max, triangles, maxTriangles) => MyGame.Physics.CollectTriangles(min, max, triangles, maxTriangles));
  ```

- **Water** (on by default; `DenseLiquid` floats higher, `Off` ignores water) floats a body where the world reports
  a water surface:

  ```csharp
  var world = new DelegateWorldQuery(raycast,
      water: (Vector3 position, float above, float below, out float surfaceY) => MyGame.Water.TryGetSurface(position, out surfaceY));
  ```

### Grabs

Hold a body by a bone, or by a part of a humanoid, and move the grip every frame before `Step`:

```csharp
var status = ragdoll.Grab(HumanoidSegment.Hand, Side.Left, playerHand.Position, out var grip);   // GrabStatus.Ok: held

// Every frame, before ragdoll.Step(dt).
ragdoll.SetGripTarget(grip, playerHand.Position);

// Let go.
ragdoll.Release(grip);
```

A grab before physics runs returns `NotRunning`.

Conventions, the humanoid profile, grabs and threading: [docs/USAGE.md](https://github.com/zysilm/AdvancedRagdoll/blob/main/docs/USAGE.md).

## Documentation

[docs/USAGE.md](https://github.com/zysilm/AdvancedRagdoll/blob/main/docs/USAGE.md) (conventions, skeleton profile, humanoid profile, grabs, threading) ·
[docs/HUMAN_MODEL.md](https://github.com/zysilm/AdvancedRagdoll/blob/main/docs/HUMAN_MODEL.md) (the body model and its sources) ·
[docs/ARCHITECTURE.md](https://github.com/zysilm/AdvancedRagdoll/blob/main/docs/ARCHITECTURE.md) (how the library is put together)

## License

[Mozilla Public License 2.0](https://github.com/zysilm/AdvancedRagdoll/blob/main/LICENSE).
