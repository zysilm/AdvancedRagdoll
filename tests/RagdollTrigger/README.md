# Ragdoll trigger checks

Plays synthetic deaths through the production `RagdollTrigger` at 30, 60 and 144 frames a second and
checks when each mode starts physics: the fixed delay, one frame before the death animation ends, at
90% of it, when the body falls fastest, once it has landed, and once it has stopped moving: on the
frame a body slowing down comes to rest, a tenth of a second into the stillness of a body that stops
at once, not in the stance it started from, not in a pause before the last 2.4 seconds of the collapse animation,
three tenths of a second into the stillness with no animation to time it by, and at the animation's
end if it never moves. Also: a collapse without a fall, the stance the character started from being near its
loop end, an animation cut short, nothing readable, the 30 second limit, and which bones the motion is
measured on.

```powershell
dotnet run --project tests/RagdollTrigger -c Release
```

Recorded samples can be replayed too: pass `.rgdrec` files, or folders of them, made in the game with any
start mode but the fixed delay (the recording then holds the trigger's inputs and the pose before
physics). A missing file is skipped; the recordings are not part of the repository.

```powershell
dotnet run --project tests/RagdollTrigger -c Release -- "$env:APPDATA\XIVLauncher\pluginConfigs\CombatSimulator\ragdoll-rec\<file>.rgdrec"
```

For each it prints, in frames of the collapse animation, when physics started in the game, when the old
rule (every bone, 0.06 m/s for 0.3 s by the wall clock) would have started it, the collapse's last large
motion, the frame the body's main bones come to rest, the slowest point of the collapse's slow phase, and
when the trigger starts it; and checks that the trigger starts after the last large motion (not in the
slow phase), within three animation frames of coming to rest, and no later than the old rule.
