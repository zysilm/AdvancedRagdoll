# Mesh colliders (Exact character collision)

Another character's rendered surface as collision for a ragdoll: the model is cut along its skin weights into one
region per skeleton bone (`BodyMeshPartitioner`), frozen bone-local, and each region becomes a one-sided kinematic
triangle mesh (`MeshVolume/OutwardMesh.cs`) that its bone drives by velocity before every fixed step
(`CharacterColliders.SyncMeshPieces`). Only the local player's own ragdoll gets these pieces; the setting is
`RagdollNpcCollisionMode.Mesh`. A character driven by its own ragdoll is seen in the pose that ragdoll wrote
(`Hosting/RagdollPoseBoard.cs`). The design and the reasons are in the plugin's `docs/MESH_COLLIDERS.md`.

```
dotnet run -c Release            every scenario (exit code 0 = every check passed)
dotnet run -c Release -- <name>  one scenario
```

A rider (the contact golden test's humanoid, as the local player) on a synthetic mount made of closed boxes skinned to
its bones: a body whose back is at y 1.5 m, a neck rising 35 degrees forward, four legs. Thresholds, not a golden file:

| scenario | checks |
| --- | --- |
| seated-mesh | sitting astride (thighs starting a few centimetres into the sides): the pelvis stays on the back, no body thrown in the first second (< 2.5 m/s), no body centre goes more than 3 cm into the mount, the model is captured once |
| seated-capsules | control: with capsule pieces the same rider does not stay on the back (recorded, not required) |
| slump-onto-neck | upper body pitched 50 degrees forward: it ends lying over the neck, not on the ground, and stays (< 5 cm in the last 3 s) |
| mount-driven-by-ragdoll | the mount's pose comes from the pose board while its animation stands still: the neck drops, then the whole mount sinks 1 m at 2 m/s; the rider rides it down, nothing goes inside, nothing is thrown |
| forearm-starts-inside | a forearm and hand wholly inside the mount's body: not thrown out, the rider still sits |
| thin-plate-1.5m, thin-plate-2.5m | a single open sheet (zero thickness), a standing body dropped from 1.5 m / 2.5 m (about 5.4 / 7 m/s): no body ends below it, no body centre more than 10 cm through it on impact |
| thin-plate-back-face | the same sheet facing down: the body passes through (one-sided, recorded) |
| partition-and-pose | one piece per skinned bone, every rendered triangle in exactly one piece, every piece corner on the rendered surface |

"Inside" means a body centre more than 3 cm inside the mount's boxes: a body that starts a few centimetres into a
surface may keep that depth (the start-overlap allowance), and a surface moving 3 cm a frame is one frame ahead of what
rests on it.
