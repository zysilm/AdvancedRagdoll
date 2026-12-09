using AdvancedRagdoll;

// Plays synthetic deaths through the production RagdollTrigger at several frame rates and checks
// when each mode starts physics.
//
// The death: the character is in a 3 s looping stance when it dies; 0.2 s later the death animation
// (2.5 s) has taken over; when that runs out a looping lying pose follows. The body's middle stays
// at 1 m for the first 0.6 s of the death animation, falls to 0.2 m by 1.3 s, and stays there. The
// body hardly moves in the stance, moves from the start of the death animation until 1.6 s into
// it, and then lies still; the lying pose that follows the animation moves again (it breathes).

var failures = 0;
void Check(bool condition, string what)
{
    if (condition) return;
    failures++;
    Console.WriteLine($"   FAIL: {what}");
}

const float Blend = 0.2f, DeathLength = 2.5f, FallStart = 0.6f, FallEnd = 1.3f, StillFrom = 1.6f;

// Height of the body's middle, `into` seconds into the death animation. `drop` 0 is a death that never falls.
float Height(float into, float drop)
{
    var t = Math.Clamp((into - FallStart) / (FallEnd - FallStart), 0f, 1f);
    return 1f - drop * (t * t * (3f - 2f * t));
}

// Seconds after death at which the trigger fires.
float Run(RagdollTriggerMode mode, float fps, float fixedDelay = 1f, float drop = 0.8f, float stanceAt = 2.1f,
    bool animationReadable = true, bool heightReadable = true, float cutShortAt = float.MaxValue,
    bool motionReadable = true, float pauseAt = float.MaxValue, float pauseFor = 0f, bool neverMoves = false,
    float easeFrom = float.MaxValue, float easeTop = 1f, float animationLength = DeathLength)
{
    var trigger = new RagdollTrigger(mode, fixedDelay);
    var dt = 1f / fps;
    for (var frame = 1; frame < 40 * fps; frame++)
    {
        var elapsed = frame * dt;
        var into = elapsed - Blend;
        RagdollAnimationSample? animation = null;
        if (animationReadable)
        {
            if (into < 0f) animation = new RagdollAnimationSample(1, (stanceAt + elapsed) % 3f, 3f);
            else if (into >= cutShortAt) animation = new RagdollAnimationSample(4, into - cutShortAt, 6f);
            else if (into < animationLength) animation = new RagdollAnimationSample(2, into, animationLength);
            else animation = new RagdollAnimationSample(3, (into - animationLength) % 2f, 2f);
        }
        float? height = heightReadable ? Height(MathF.Max(0f, into), drop) : null;
        // How fast the body moves within itself: the stance breathes, the collapse moves (but for a pause; slowing
        // down evenly to a stop from easeFrom, if given, from easeTop, held for the 0.3 s before), then lies still.
        // The trigger is given the distance moved.
        float? motion = null;
        if (motionReadable)
            motion = neverMoves ? 0.02f
                : into < 0f ? 0.02f
                : into >= pauseAt && into < pauseAt + pauseFor ? 0.01f
                : into < StillFrom ? (into < easeFrom - 0.3f ? 1f : into < easeFrom ? easeTop : easeTop * (StillFrom - into) / (StillFrom - easeFrom))
                : into < animationLength ? 0.005f
                : 0.1f;
        if (trigger.Update(dt, elapsed, animation, height, motion * dt))
            return elapsed;
    }
    return float.PositiveInfinity;
}

var deathEnds = Blend + DeathLength;
foreach (var fps in new[] { 30f, 60f, 144f })
{
    var frame = 1f / fps;
    Console.WriteLine($"{fps:F0} frames a second:");

    var fixedAt = Run(RagdollTriggerMode.FixedDelay, fps, fixedDelay: 1f);
    Check(fixedAt >= 1f - 1e-4f && fixedAt < 1f + frame + 1e-4f, $"fixed delay of 1 s fired at {fixedAt:F3}");
    Check(Run(RagdollTriggerMode.FixedDelay, fps, fixedDelay: 0f) <= frame + 1e-4f, "a delay of 0 must fire on the first frame");
    Check(MathF.Abs(Run(RagdollTriggerMode.FixedDelay, fps, fixedDelay: 30f) - 30f) < frame + 1e-3f, "a delay of 30 s must be honoured");

    var last = Run(RagdollTriggerMode.AnimationLastFrame, fps);
    Console.WriteLine($"   one frame before the end: {last:F3} s (animation ends at {deathEnds:F3})");
    Check(last < deathEnds, "fired after the animation had ended");
    Check(last >= deathEnds - (1f / 30f + 2f * frame) - 1e-4f, $"fired {deathEnds - last:F3} s before the end, more than a frame early");

    var ninety = Run(RagdollTriggerMode.AnimationNinetyPercent, fps);
    Console.WriteLine($"   at 90%: {ninety:F3} s (90% is at {Blend + 0.9f * DeathLength:F3})");
    Check(ninety >= Blend + 0.9f * DeathLength - 1e-4f && ninety < Blend + 0.9f * DeathLength + frame + 1e-4f, "did not fire at 90%");

    var falling = Run(RagdollTriggerMode.FallingFastest, fps);
    var fastestAt = Blend + (FallStart + FallEnd) * 0.5f;
    Console.WriteLine($"   falls fastest: {falling:F3} s (fall from {Blend + FallStart:F2} to {Blend + FallEnd:F2}, fastest at {fastestAt:F2})");
    Check(falling > Blend + FallStart && falling <= fastestAt + 0.1f, "did not fire while the body was speeding up");

    // A slow fall never reaches the fast-fall speed; it fires just past its fastest point.
    var slow = Run(RagdollTriggerMode.FallingFastest, fps, drop: 0.35f);
    Console.WriteLine($"   falls fastest, slow fall: {slow:F3} s");
    Check(slow > fastestAt - 0.05f && slow < Blend + FallEnd + 0.05f, "a slow fall did not fire just after its fastest point");

    var landed = Run(RagdollTriggerMode.Landed, fps);
    Console.WriteLine($"   landed: {landed:F3} s (down at {Blend + FallEnd:F2})");
    Check(landed >= Blend + FallEnd - 0.1f && landed < Blend + FallEnd + 0.35f, "did not fire shortly after landing");

    // Near the end of the collapse animation (its last 2.4 s), a body that stops at once: a tenth of a second into the stillness.
    var still = Run(RagdollTriggerMode.Still, fps);
    Console.WriteLine($"   stopped moving: {still:F3} s (still from {Blend + StillFrom:F2}, animation ends at {deathEnds:F2})");
    Check(still >= Blend + StillFrom + 0.1f - frame - 1e-4f && still < Blend + StillFrom + 0.1f + 2f * frame + 1e-4f, "a sudden stop did not fire a tenth of a second into the stillness");
    // A body that slows down to a stop (evenly, from 1 m/s over 0.6 s): before it stops, once it is out of its large
    // motion (under 0.3 m/s) with less than 2 cm left to go; at the latest when it is down to the still speed (0.03 m/s).
    var eased = Run(RagdollTriggerMode.Still, fps, easeFrom: 1f);
    var easeLength = StillFrom - 1f;
    var easedSlow = Blend + StillFrom - 0.3f * easeLength;
    var easedStill = Blend + StillFrom - 0.03f * easeLength;
    var speedThen = MathF.Max(0f, Blend + StillFrom - eased) / easeLength;
    var leftThen = speedThen * speedThen * easeLength / 2f;
    Console.WriteLine($"   slowing to a stop: {eased:F3} s (under 0.3 m/s from {easedSlow:F3}, stopped at {Blend + StillFrom:F2}; {leftThen * 1000:F1} mm left)");
    Check(eased > easedSlow && eased < easedStill + frame + 1e-4f && leftThen <= 0.02f, "a body slowing to a stop did not start as it came to rest");
    // Slowing down from a slow phase (never at the moving speed since the collapse's large motion): when it is down to the still speed.
    var slowEase = Run(RagdollTriggerMode.Still, fps, easeFrom: 1f, easeTop: 0.25f);
    Console.WriteLine($"   slowing to a stop from 0.25 m/s: {slowEase:F3} s (down to 0.03 m/s at {Blend + StillFrom - 0.03f / 0.25f * easeLength:F3})");
    Check(slowEase >= Blend + StillFrom - 0.12f * easeLength - 1e-4f && slowEase < Blend + StillFrom - 0.12f * easeLength + frame + 1e-4f, "a slow phase easing off started before it came down to the still speed");
    // The stance it died in hardly moves: that is not the death having come to rest.
    Check(still > Blend + 1f, "the stance was taken for the body at rest");
    // A pause before the last 2.4 s of the collapse animation, however long, is not its end (a 4 s collapse animation,
    // whose window opens as the body stops).
    var unpausedLong = Run(RagdollTriggerMode.Still, fps, animationLength: 4f);
    Check(MathF.Abs(unpausedLong - (Blend + StillFrom + 0.1f)) < 2f * frame + 1e-4f, $"a 4 s collapse started at {unpausedLong:F3}");
    foreach (var pauseFor in new[] { 0.2f, 0.6f })
    {
        var paused = Run(RagdollTriggerMode.Still, fps, pauseAt: 0.3f, pauseFor: pauseFor, animationLength: 4f);
        Check(MathF.Abs(paused - unpausedLong) < 2f * frame + 1e-4f, $"a pause of {pauseFor} s in the collapse moved the start to {paused:F3}");
    }
    // No collapse animation to time it by: three tenths of a second into the stillness.
    var untimed = Run(RagdollTriggerMode.Still, fps, animationReadable: false);
    Check(untimed >= Blend + StillFrom + 0.3f - frame - 1e-4f && untimed < Blend + StillFrom + 0.3f + 2f * frame + 1e-4f, $"without an animation: fired at {untimed:F3}");
    // A death that never moves the body: the animation running out ends the wait.
    var motionless = Run(RagdollTriggerMode.Still, fps, neverMoves: true);
    Check(motionless >= deathEnds - 1e-4f && motionless < deathEnds + 2f * frame + 1e-4f, $"a death without motion fired at {motionless:F3}, not when the animation ended");
    // Motion unreadable but the animation is: the animation's end starts it. Nothing readable: the clock.
    var blindStill = Run(RagdollTriggerMode.Still, fps, motionReadable: false);
    Check(blindStill >= deathEnds - 1e-4f && blindStill < deathEnds + 2f * frame + 1e-4f, $"motion unreadable: fired at {blindStill:F3}");
    Check(MathF.Abs(Run(RagdollTriggerMode.Still, fps, fixedDelay: 2f, animationReadable: false, motionReadable: false) - 2f) < frame + 1e-3f, "nothing readable: Still did not fall back on the delay");

    // A death that never falls (dying seated): the animation running out ends the wait.
    foreach (var mode in new[] { RagdollTriggerMode.FallingFastest, RagdollTriggerMode.Landed })
    {
        var seated = Run(mode, fps, drop: 0f);
        Check(seated >= deathEnds - 1e-4f && seated < deathEnds + 2f * frame + 1e-4f, $"{mode}: a death without a fall fired at {seated:F3}, not when the animation ended");
    }

    // The stance the character died in is one frame from the end of its loop: that is not the death ending.
    var nearLoopEnd = Run(RagdollTriggerMode.AnimationLastFrame, fps, stanceAt: 2.95f - frame);
    Check(nearLoopEnd > deathEnds - 0.2f, $"the stance's loop end was taken for the death's end ({nearLoopEnd:F3})");
    var nearLoopEndNinety = Run(RagdollTriggerMode.AnimationNinetyPercent, fps, stanceAt: 2.8f);
    Check(nearLoopEndNinety > 2f, $"the stance's loop was taken for the death at 90% ({nearLoopEndNinety:F3})");

    // The death animation is replaced half way: that is not its end, and the new one is followed instead.
    var cutShort = Run(RagdollTriggerMode.AnimationLastFrame, fps, cutShortAt: 1.2f);
    Check(cutShort > Blend + 1.2f + 5f, $"an animation cut short was taken to have ended ({cutShort:F3})");

    // Nothing readable: the clock decides, at the fixed delay but not before one second.
    Check(MathF.Abs(Run(RagdollTriggerMode.AnimationLastFrame, fps, fixedDelay: 3f, animationReadable: false) - 3f) < frame + 1e-3f, "unreadable animation: did not fall back on the delay");
    Check(MathF.Abs(Run(RagdollTriggerMode.Landed, fps, fixedDelay: 0f, animationReadable: false, heightReadable: false) - 1f) < frame + 1e-3f, "nothing readable: did not fall back after a second");
    // Height unreadable but the animation is: the animation's end still starts it.
    var blindFall = Run(RagdollTriggerMode.FallingFastest, fps, heightReadable: false);
    Check(blindFall >= deathEnds - 1e-4f && blindFall < deathEnds + 2f * frame + 1e-4f, $"height unreadable: fired at {blindFall:F3}");
}

// Whatever happens, physics has started 30 s after death.
foreach (var mode in Enum.GetValues<RagdollTriggerMode>())
{
    var trigger = new RagdollTrigger(mode, 99f);
    var at = float.PositiveInfinity;
    for (var frame = 1; frame < 4000 && float.IsInfinity(at); frame++)
        if (trigger.Update(1f / 60f, frame / 60f, new RagdollAnimationSample(9, 0.5f, 100f), 1f)) at = frame / 60f;
    Check(MathF.Abs(at - RagdollTrigger.MaximumWait) < 0.02f, $"{mode}: started at {at:F2} s, not at the 30 s limit");
}
Check(RagdollTrigger.Labels.Length == Enum.GetValues<RagdollTriggerMode>().Length, "one label per mode");
Check(RagdollTrigger.ClampMode(-4) == RagdollTriggerMode.FixedDelay && RagdollTrigger.ClampMode(99) == RagdollTriggerMode.Still, "mode clamp");
Check(!new RagdollTrigger(RagdollTriggerMode.FixedDelay, 1f).Automatic && new RagdollTrigger(RagdollTriggerMode.Landed, 1f).Automatic, "which modes are automatic");

// How far a body moves: the distance nine tenths of its main bones are under.
var moved = new float[100];
for (var i = 0; i < 100; i++) moved[i] = i < 8 ? 0.01f : 0f;     // eight bones
Check(RagdollTrigger.BodyMovement(moved) is { } settling && settling < 0.001f, "a few bones moving were taken for the body moving");
for (var i = 0; i < 100; i++) moved[i] = i < 20 ? 0.01f : 0f;    // a limb
Check(RagdollTrigger.BodyMovement(moved) is { } arm && arm > 0.009f, "a limb moving was not taken for the body moving");
Check(RagdollTrigger.BodyMovement(Span<float>.Empty) == null, "movement of nothing");

// The bones watched: those with a rigid body, less the loose ones; without a rig, every bone that is not loose.
{
    bool Loose(string n) => n.StartsWith("cloth_") || n.StartsWith("finger_") || n.StartsWith("hair_");
    var names = new[] { "pelvis", "spine", "cloth_a", "finger_a", "hair_a", "head", "twist_helper", null };
    var rigid = RagdollTrigger.MotionBones(names, new[] { "pelvis", "spine", "head", "cloth_a", "finger_a" }, Loose);
    Check(rigid.SequenceEqual(new[] { 0, 1, 5 }), $"rigid motion bones: {string.Join(",", rigid)}");
    var unrigged = RagdollTrigger.MotionBones(names, new[] { "tail" }, Loose);
    Check(unrigged.SequenceEqual(new[] { 0, 1, 5, 6 }), $"motion bones without a rig: {string.Join(",", unrigged)}");
    var bare = RagdollTrigger.MotionBones(new[] { "cloth_a", "hair_a" }, Array.Empty<string>(), Loose);
    Check(bare.SequenceEqual(new[] { 0, 1 }), "a skeleton of loose bones: all of them");
}

// Recorded samples, when given: replayed through the trigger (see RecordedSamples.cs).
var recordings = args.Where(a => !a.StartsWith('-')).ToArray();
if (recordings.Length > 0)
    failures += RecordedSamples.Run(recordings);
else
    Console.WriteLine("Recorded samples: none given (pass .rgdrec files or a folder of them), skipped.");

Console.WriteLine(failures == 0 ? "RagdollTrigger: all checks passed." : $"RagdollTrigger: {failures} check(s) FAILED.");
return failures;
