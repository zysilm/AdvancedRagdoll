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
every bone that owns a long enough segment, ball joints between them. A humanoid profile, made by
`HumanoidProfile.Create` (below), gives the humanoid rig to every skeleton that has the profile's signature bones (the
pelvis, the lowest spine bone, the neck or head, the upper arms and the thighs); others still get the generated rig.
Biomechanics acts only on the humanoid rig.

`SkeletonProfile.Auto()` names no bones, so it has no pelvis landmark: the triggers that watch the height of the
body's middle (`FallingFastest`, `Landed`) never see it. They then start physics when the death animation ends (if
`IRagdollActor.TryGetAnimationSample` reports one), and otherwise after the activation's `Delay` (at least one
second). Use `FixedDelay` or the animation triggers with `Auto()`.

## The humanoid profile

`HumanoidProfile.Create(name, bones, skeleton, options)` names the bone of each part of the body and derives the rest
from the skeleton's reference pose: the bodies and their shapes, the masses, the joints, their frames and ranges of
motion.

```csharp
HumanoidLimbs Side(string s) => new()
{
    Clavicle = "clavicle" + s, UpperArm = "upperarm" + s, Forearm = "lowerarm" + s, Hand = "hand" + s,
    Thigh = "thigh" + s, Shin = "calf" + s, Foot = "foot" + s, Toes = "ball" + s,
    Fingers = new[] { "thumb_01" + s, "index_01" + s, "middle_01" + s, "ring_01" + s, "pinky_01" + s },
};
var bones = new HumanoidBones
{
    Pelvis = "pelvis",
    Spine = new[] { "spine_01", "spine_02", "spine_03" },
    Neck = "neck_01",
    Head = "head",
    Left = Side("_l"),
    Right = Side("_r"),
};
var part = new SkeletonPart { BoneNames = boneNames, ParentIndices = parentIndices, ReferencePose = referencePose };
var result = HumanoidProfile.Create("hero", bones, part);
if (!result.Succeeded)
    throw new InvalidOperationException(string.Join("\n", result.Errors));
var profile = result.Profile;
```

Side-first names work the same way: `Clavicle = "LeftShoulder"`, `UpperArm = "LeftArm"`, `Forearm = "LeftForeArm"`,
`Thigh = "LeftUpLeg"`, `Shin = "LeftLeg"`, `Foot = "LeftFoot"`, `Toes = "LeftToeBase"`.

**The parts.**

- `Pelvis`, `Head`, and `Spine` (from the pelvis up; the last bone is the chest, where the clavicles hang) are
  required; `Neck` is optional. One to three spine bones are simulated. With more, the lowest, the middle one and the
  last are, and the others move with their parents.
- Each side: `Clavicle`, `UpperArm`, `Forearm`, `Hand`, `Thigh`, `Shin` (knee to ankle) and `Foot` are required.
- `Toes` gives the foot its length and direction; it is no body of its own.
- `KneeSegment` is for a lower leg in two segments: the short bone between the thigh and `Shin`. Give it on both
  sides or on neither.
- `Fingers` lists the first bone of each finger, the same fingers in the same order on both sides. Each gets a small
  body. Without fingers, each hand is one body.
- Each bone must be below the bone of the part above it (the hand below the forearm), not necessarily its direct child.
  Bones between two parts (twist bones, helpers) move with the part above them.

**The reference pose.** The skeleton's reference pose is the one the profile is measured on:

- model space is Y up and in metres; the character faces `HumanoidOptions.Forward` (+Z by default), and its left
  is Cross(+Y, Forward);
- it is taken as the relaxed pose: the tissue of every joint starts to resist from the angle the reference pose has.
  A T-pose and an A-pose skeleton of the same body therefore have different shoulder slack.
- bone rotations may be anything: shapes and joint frames are measured on bone positions and carried by the bones'
  reference rotations.

**Options** (`HumanoidOptions`, every member has a default):

| Member | Default | What it sets |
| --- | --- | --- |
| `Forward` | +Z | the direction the character faces in model space; horizontal |
| `TotalMass` | 70 kg | the body's mass; the segments get their shares of it |
| `Ranges` | `HumanoidRanges.Default` | the ranges of motion of hip, knee, ankle, shoulder and elbow (`JointRange.Degrees(flexion, extension, abduction, adduction, axialMin, axialMax)`) |
| `Tuning` | empty | per `HumanoidSegment`: `MassFraction`, `Thickness` (an arm or leg segment's half thickness as a share of its length), `BoxHalfExtents` (hand, foot; a box for the knee segment) |

**Errors and warnings.** `Create` does not throw on bad input. The result carries the errors (and then no profile)
and the warnings. Each `ProfileIssue` has a `Code`, the `Bone` concerned and a `Message` that says what to change.

| Code | Kind | Meaning |
| --- | --- | --- |
| `MissingBone` | error | a part is not given, its bone is not in the skeleton, or a two-sided part is given on one side only |
| `BoneUsedTwice` | error | one bone is given for two parts |
| `NotBelowParentPart` | error | a bone is not below the bone of the part above it |
| `ZeroLengthSegment` | error | two consecutive parts are less than 5 mm apart in the reference pose |
| `NoReferencePose` | error | `SkeletonPart.ReferencePose` is missing or has a different length from the bones, or a bone's parent comes after it |
| `ModelSpaceNotYUp` | error | the head is not above the pelvis, or `Forward` is not horizontal: convert the pose to Y up in your `ISkeletonPose` |
| `LooksLikeCentimetres` | error | the body is more than 3 units from pelvis to head: scale the pose to metres in your `ISkeletonPose` |
| `LeftRightSwapped` | error | the left upper arm or thigh lies on the character's right: swap `Left` and `Right`, or check `Forward` |
| `FingerCountsDiffer` | error | the two hands list different numbers of fingers |
| `InvalidOption` | error | an option is not finite, not positive, or out of order |
| `ExtraSpineBonesCarried` | warning | more than three spine bones: the ones named move with their parents |
| `NoFingers` | warning | no fingers are given: each hand is one body |

## Grabs

A grab holds the body by a bone and pulls it towards a target that the host moves:

```csharp
// By bone name, or by a part of a humanoid profile.
var status = ragdoll.Grab("hand_l", target, out var grip);
var status2 = ragdoll.Grab(HumanoidSegment.Shin, Side.Right, target, out var ankleGrip,
    new GrabOptions { At = pointOnTheShin, MaxForce = 1500f });

// Every frame the hand moves, before Step.
ragdoll.SetGripTarget(grip, target);
ragdoll.Step(dt);

if (ragdoll.TryGetGrip(grip, out var info) && info.Straining) { /* the body is blocked or too heavy */ }

ragdoll.Release(grip);   // or ReleaseAll()
```

- **What is held.** A bone with a body of its own is held at its body's centre; a bone without one, through the
  nearest ancestor that has one, at the bone's place. `GrabOptions.At` holds a world point on the body instead (such as
  where a hand closes on its surface), fixed in that body's frame. A grab by part needs a humanoid profile; a rig
  generated by `Auto()` has no parts.
- **The target.** World space, metres. The body is caught where it lies and reeled to the target over at least
  0.18 s. Set the target every frame before `Step`. A grip pulls the body part with up to its force cap even into
  the ground; keep targets above the ground.
- **Tuning** (`GrabOptions`, changeable later with `SetGripTuning`): `MaxForce` in newtons (raised to at least 3.5
  times the body's weight), `MaxSpeed` in m/s (0.1 to 12), `Stiffness` in Hz (1 to 180); `Firm` (fixed for the grip's
  life) gives a stiffer, stronger servo.
- **Refusals.** `Grab` returns `NotRunning` before physics starts (the ragdoll inactive or still waiting for its
  trigger), `UnknownBone` for a bone nothing carries, `NoSuchPart` for a part the profile does not name (and for
  `HumanoidSegment.Finger`, which is several bones), `InvalidPoint` for a target or point that is not finite. The grip
  is then `RagdollGrip.None`.
- **What a grab takes over.** It ends the death guidance and the guided collapse, removes the standing support and
  the wrist constraints, and keeps every body awake until the last grip is released.
- **Under Biomechanics** all grips on a ragdoll share one force budget, as if one grabber held them all; targets are
  kept within what the chain of bones between two grips can reach; a grip that strains for a while slides along its
  bone (`GripInfo.Slid`); a released hand opens over 0.1 s. The model and its numbers:
  [HUMAN_MODEL.md, Grips](HUMAN_MODEL.md#grips).
- **Handles.** A grip stays valid until it is released. `Deactivate` and a new `Activate` drop every grip:
  `IsHeld` turns false, and `SetGripTarget`, `SetGripTuning` and `Release` do nothing for it. A ragdoll never gives a
  grip id out twice.
- **Threading.** As for `Step`: call the grab methods on the thread that steps the ragdoll.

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
