# Joint tension: does the joint motor hold a pose the way friction does?

The measurement behind the death guidance (`Ragdoll.PoseHold.cs`). It prints numbers; it is not a pass/fail test and
is not in the CI matrix. The numbers under "What it showed" are of the first prototype (tensions in units of the
limb's own gravity torque); the guidance now sizes the budget by the chain a joint carries, so section E prints
other values, and section F releases the joint the way a landing does (a recoil is a hit and fades the hold).

```
dotnet run -c Release             # everything
dotnet run -c Release -- micro    # one limb on a joint (Micro.cs)
dotnet run -c Release -- rig      # the synthetic humanoid with the tension profiles (Program.cs)
```

Every joint of the rig has one `AngularMotor` with target velocity 0, a torque budget (`MotorSettings.MaximumForce`)
and a softness. The budget is sized in units of the limb's own gravity torque (m g × the distance of its centre from
the joint): the rig is built with 0.35 (head and neck 0.9) and softness 0.01. "Tension" raises the budget; the question
is whether the joint then behaves like dry friction: it holds below the budget, yields above it, stays where it ends,
does not spring back and does not buzz.

## Micro.cs: one limb

A capsule on a ball joint to a fixed body, starting horizontal, in a bare BEPU simulation with the ragdoll's own
integrator callbacks (gravity 9.8, damping 0.97 a frame), fixed step 1/60 s and both solver settings (player 4
iterations × 16 substeps, light NPC 2 × 4).

- **A** held against gravity for 3 s at tension ×0.35, ×1, ×3, ×6 and softness 0.01, 0.001, 0.0001, 0.
- **B** pushed with 2.5 × its gravity torque for 0.3 s at tension ×3 (0.5 × over the budget), then let go: where it
  ends, how soon it stops, the resisting torque against the budget, whether it moves back.
- **C** a limb swinging at 6 rad/s under tension ×3: the speed step by step, against a constant deceleration by the
  whole budget.
- **D** the held limb left alone for 10 s (five limb sizes, tension up to ×20): kinetic energy, speed, energy rises.

## Program.cs: the synthetic humanoid

The 22-body humanoid and host of `tests/CollapseGolden` on flat ground, self-collision on, started lying on its side
with bent knees or kneeling on its heels, 12 s, with each tension profile and softness 0.01 and 0.

- **E** how far the joints turn from the pose physics started in (largest of the leg joints, mean of all), the pelvis
  height, when the rig sleeps, energy rises after 1 s, the largest angular speed of the light bodies (head, neck,
  hands, feet).
- **F** a joint released by a recoil comes back to its tension, not to the built motor (the budget read back from the
  solver); without a profile it comes back to the built motor; a grab clears every tension at once.

## What it showed (2026-11-22, .NET 10, Windows x64)

- With the built softness (0.01) the budget does not matter above ×1: ×1, ×3 and ×6 give the same motion to the last
  digit and the limb hangs after 2–3 s. The motor is a damper there, not friction; the budget is never reached.
- With softness 0 the motor is friction: ×3 and ×6 hold (0.4° sag for a thigh, 1.2° for a hand, no drift in 10 s), ×1
  holds with a 4–8° sag, ×0.35 falls. Softness 0.0001 still creeps (0.8°/s thigh, 2.3°/s hand), 0.001 sags 8–12°/s.
- Pushed over the budget it slides against the whole budget (resisting torque / budget 1.03–1.04), stops 1–2 steps
  after the push ends and stays there; it moves back 0.5° (thigh) to 2.3° (hand) once, then not at all.
- A swinging limb is slowed linearly (6 → 2.2 → 0 rad/s in 4 steps; constant deceleration predicts 2.5 → 0), not
  exponentially as with softness 0.01 (6 → 2.95 → 1.8 → 1.46 ...).
- No buzz on one limb up to ×20 (energy below 1e-16 J).
- On the humanoid, softness 0: "hold the pose" from side-lying keeps the legs within 14° for 2 s (Limp: 40°); with
  softness 0.01 the same profile is at 37° after 2 s.
