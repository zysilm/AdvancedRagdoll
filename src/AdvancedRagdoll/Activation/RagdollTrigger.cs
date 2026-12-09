// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;

namespace AdvancedRagdoll;

/// <summary>When, after death, ragdoll physics takes the body over from the death animation.</summary>
public enum RagdollTriggerMode
{
    /// <summary>A set number of seconds after death.</summary>
    FixedDelay,
    /// <summary>On the last frame of the death animation that can still be caught before it ends.</summary>
    AnimationLastFrame,
    /// <summary>When nine tenths of the death animation have played.</summary>
    AnimationNinetyPercent,
    /// <summary>While the body is falling: when its middle drops fast, or at the fastest point of a slow fall.</summary>
    FallingFastest,
    /// <summary>Once the body has come down and stopped falling.</summary>
    Landed,
    /// <summary>
    /// The frame the collapse animation stops moving the body: near the end of that animation, on the frame the
    /// main bones' last large motion has all but faded out (under 2 cm left to go), or at the latest when they come
    /// to a standstill (see <see cref="RagdollTrigger"/>).
    /// </summary>
    Still,
}

/// <summary>The animation that currently dominates a character's pose.</summary>
/// <param name="Id">Identifies the animation; changes when another one takes over.</param>
/// <param name="Time">Seconds played, within <paramref name="Duration"/>.</param>
internal readonly record struct RagdollAnimationSample(nint Id, float Time, float Duration);

/// <summary>
/// Decides the moment ragdoll physics starts. Fed once a frame with what the collapse animation is doing,
/// how high the body's middle is and how far its main bones moved; says when to start. Pure: no game access.
/// </summary>
internal sealed class RagdollTrigger
{
    public static readonly string[] Labels =
    {
        "After a fixed delay",
        "One frame before the death animation ends",
        "At 90% of the death animation",
        "When the body falls fastest",
        "When the body has landed",
        "When the body has stopped moving",
    };

    /// <summary>However the moment is chosen, physics starts by this many seconds after death.</summary>
    public const float MaximumWait = 30f;

    // The game's animations are authored at 30 frames a second.
    private const float AnimationFrame = 1f / 30f;
    // An animation is only timed if it was seen from near its start: the looping stance the
    // character was in when it died is still dominant for a moment, and where it happens to be in
    // its loop says nothing about the death.
    private const float SeenFromStartSeconds = 0.5f;
    private const float SeenFromStartShare = 0.25f;
    // Dropping this fast, the body is in free fall and physics should have it.
    private const float FastFall = 1.2f;           // m/s
    // A slower fall counts once it has at least this speed, and has peaked when it loses 30% of it.
    private const float SlowFall = 0.4f;           // m/s
    private const float PeakPassedShare = 0.7f;
    // Landed: the middle has come down by a quarter of its height and is hardly moving.
    private const float LandedDropShare = 0.25f;
    private const float RestingFall = 0.15f;       // m/s
    // Still. Speeds are those of the body's main bones (MotionBones, BodyMovement), per second of the
    // collapse animation's own clock, so a hitch in the frame rate does not read as a burst of speed.
    // The body has moved at least this fast since the collapse began (the stance it started from hardly moves, and is
    // not the collapse having played out).
    private const float MovingSpeed = 0.3f;        // m/s
    // At or under this the body has stopped. On the recorded samples the motion running down crosses
    // it the frame before the last visible movement (what is left creeps at 1-2 cm/s), while the
    // slowest phase seen in the middle of a collapse (a slow kneel) stays at 0.095 m/s and up.
    private const float StillSpeed = 0.03f;        // m/s
    // Inside the last seconds of a collapse animation followed from its start the moment is predicted:
    // physics takes over on the frame the last large motion has all but faded out (RestTravel), or at
    // the latest on the frame a motion that has been slowing down first comes down to the still speed,
    // so the pose never visibly freezes. Before that window only the animation ending starts it,
    // however slowly the collapse moves: a long slow slide is not its end. The recorded samples come out
    // of their last large motion 1.8 s before their animation ends; their slow phase ends 2.8 s
    // before it.
    private const float EndWindowSeconds = 2.4f;
    // Slowing down: the speed now is clearly under the speed this long ago, which is clearly under the
    // speed twice as long ago (three animation frames apart: single frames are noisy). The recorded
    // samples lose 40% a span as they come to rest.
    private const float FallingSpan = 0.1f;
    private const float FallingShare = 0.9f;
    // The end is predicted from how fast the motion fades out: slowing down by the same share every
    // span, a body at speed v, which was v0 a span before, still travels v * span / ln(v0 / v) before it stops. Physics takes over
    // once that is under this, and the body has come out of its large motion (under the moving speed):
    // the rest of the motion is the ragdoll's own settling, carried on from the animation's velocity.
    // Only a large motion fading out counts (moving speed or more two spans ago): a slow slide does not fade
    // away, and a slow phase easing off (the recorded kneel slows from 0.23 to 0.09 m/s, which predicts an
    // end too) never had a large motion to come out of. A motion that eases down slowly from the moving
    // speed is caught when it comes down to the still speed instead.
    private const float RestTravel = 0.02f;        // m
    // A body that stops without slowing down first, or is already still when the window opens:
    // still for this long (three animation frames).
    private const float ConfirmSeconds = 0.1f;
    // With no collapse animation followed from its start to time it by, the stillness must last this
    // long: longer than a pause in the middle of a collapse.
    private const float StillSeconds = 0.3f;
    // A step of the animation clock is believed only up to this; beyond it, or when the clock does
    // not run on (a loop, a seek, another animation, a clock stopped at the end), the frame's time is used.
    private const float MaxClockStep = 0.25f;
    // With nothing to read, wait this long before giving up on reading it.
    private const float UnreadableGrace = 1f;

    private readonly RagdollTriggerMode mode;
    private readonly float fixedDelay;

    private nint trackedAnimation;
    private float trackedTime, trackedDuration;
    private bool trackedFromStart, animationSeen;

    private bool heightSeen;
    private float startHeight, previousHeight, fallSpeed, fastestFall;
    private int restingFrames;

    private bool motionSeen, hasMoved;
    private float stillFor;
    private float motionClock, speed = float.PositiveInfinity;
    private float speedOneSpanAgo = float.NaN, speedTwoSpansAgo = float.NaN;
    private readonly Queue<(float Clock, float Speed)> recentSpeeds = new();

    public RagdollTrigger(RagdollTriggerMode mode, float fixedDelay)
    {
        this.mode = Enum.IsDefined(mode) ? mode : RagdollTriggerMode.FixedDelay;
        this.fixedDelay = Math.Clamp(fixedDelay, 0f, MaximumWait);
    }

    public static RagdollTriggerMode ClampMode(int mode)
        => (RagdollTriggerMode)Math.Clamp(mode, 0, Labels.Length - 1);

    /// <summary>True when the moment is found from the animation or the motion rather than from the clock.</summary>
    public bool Automatic => mode != RagdollTriggerMode.FixedDelay;

    /// <summary>Call once a frame until it returns true.</summary>
    /// <param name="elapsed">Seconds since death, including this frame.</param>
    /// <param name="animation">The dominant animation, or null when it cannot be read.</param>
    /// <param name="middleHeight">Height of the body's middle above its own ground, in metres, or null.</param>
    /// <param name="moved">How far the body moved within itself since the frame before, in metres
    /// (see <see cref="BodyMovement"/>), or null.</param>
    public bool Update(float dt, float elapsed, RagdollAnimationSample? animation, float? middleHeight, float? moved = null)
    {
        if (elapsed >= MaximumWait)
            return true;
        if (mode == RagdollTriggerMode.FixedDelay)
            return elapsed >= fixedDelay;

        var step = ClockStep(dt, animation);
        var animationEnded = TrackAnimation(animation);
        TrackHeight(dt, middleHeight);
        var cameToRest = TrackMotion(step, moved);

        switch (mode)
        {
            case RagdollTriggerMode.AnimationLastFrame:
                // The frame after this one would be too late if less than a frame of animation is left by then.
                if (trackedFromStart && trackedDuration - trackedTime <= AnimationFrame + MathF.Max(0f, dt))
                    return true;
                break;
            case RagdollTriggerMode.AnimationNinetyPercent:
                if (trackedFromStart && trackedTime >= 0.9f * trackedDuration)
                    return true;
                break;
            case RagdollTriggerMode.FallingFastest:
                if (heightSeen && (fallSpeed >= FastFall ||
                                   (fastestFall >= SlowFall && fallSpeed <= PeakPassedShare * fastestFall)))
                    return true;
                break;
            case RagdollTriggerMode.Landed:
                if (heightSeen && startHeight - previousHeight >= LandedDropShare * startHeight && restingFrames >= 2)
                    return true;
                break;
            case RagdollTriggerMode.Still:
                if (!hasMoved)
                    break;
                if (trackedFromStart)
                {
                    // Timed by the collapse animation: only near its end, and then at once.
                    if (trackedDuration - trackedTime <= EndWindowSeconds &&
                        ((SlowingDown && (cameToRest || EndInSight)) || stillFor >= ConfirmSeconds))
                        return true;
                }
                else if (stillFor >= StillSeconds)
                    return true;
                break;
        }

        // Whatever the mode waits for, the death animation running out ends the wait: a body that
        // dies sitting never falls, and an animation cut short never reaches its last frame.
        if (animationEnded)
            return true;

        // Nothing to go by at all: fall back on the clock.
        var blind = mode switch
        {
            RagdollTriggerMode.AnimationLastFrame or RagdollTriggerMode.AnimationNinetyPercent => !animationSeen,
            RagdollTriggerMode.Still => !motionSeen && !animationSeen,
            _ => !heightSeen && !animationSeen,
        };
        return blind && elapsed >= MathF.Max(fixedDelay, UnreadableGrace);
    }

    /// <summary>Follows the dominant animation; true when one that was followed from its start has run out.</summary>
    private bool TrackAnimation(RagdollAnimationSample? sample)
    {
        if (sample is not { } animation || !(animation.Duration > 0f) || !float.IsFinite(animation.Time))
            return false;
        animationSeen = true;

        var ended = false;
        if (animation.Id != trackedAnimation)
        {
            // Another animation took over. If the one before had all but played out, it has ended.
            ended = trackedFromStart && trackedTime >= 0.85f * trackedDuration;
            trackedAnimation = animation.Id;
            trackedFromStart = animation.Time <= MathF.Max(SeenFromStartSeconds, SeenFromStartShare * animation.Duration);
        }
        else if (animation.Time < trackedTime - AnimationFrame)
        {
            // It wrapped round: a loop, now seen from its start.
            ended = trackedFromStart;
            trackedFromStart = true;
        }
        trackedTime = animation.Time;
        trackedDuration = animation.Duration;
        return ended;
    }

    /// <summary>
    /// How far a body moved within itself, for <see cref="Update"/>: given how far each of its main
    /// bones (<see cref="MotionBones"/>) moved since the frame before, in its own space, the distance
    /// nine tenths of them are under. So the body counts as moving while a limb moves.
    /// </summary>
    /// <param name="moved">Metres each bone moved; reordered by the call.</param>
    public static float? BodyMovement(Span<float> moved)
    {
        if (moved.Length == 0) return null;
        moved.Sort();
        var distance = moved[Math.Min(moved.Length - 1, (int)(0.9f * moved.Length))];
        return float.IsFinite(distance) ? distance : null;
    }

    /// <summary>
    /// The bones whose motion is the body's, for <see cref="BodyMovement"/>: the skeleton's bones that
    /// carry a rigid body of the rig, less the loose ones (fingers and toes, hair, cloth, soft tissue,
    /// weapons: they keep settling, and the finger bones of one hand alone are more than a tenth of a
    /// skeleton). With fewer than three of those (a skeleton without a hand-made rig), every bone that
    /// is not loose; with fewer than three of those, every bone.
    /// </summary>
    /// <param name="names">The skeleton's bone names, by index (null where unreadable).</param>
    /// <param name="bodyBones">The names of the bones the rig builds a rigid body for.</param>
    /// <param name="loose">Whether a bone is loose.</param>
    public static int[] MotionBones(IReadOnlyList<string?> names, IEnumerable<string> bodyBones, Func<string, bool> loose)
    {
        var body = new HashSet<string>(bodyBones, StringComparer.Ordinal);
        var chosen = new List<int>();
        for (var i = 0; i < names.Count; i++)
            if (names[i] is { } name && body.Contains(name) && !loose(name))
                chosen.Add(i);
        if (chosen.Count < 3)
        {
            chosen.Clear();
            for (var i = 0; i < names.Count; i++)
                if (names[i] is { } name && !loose(name))
                    chosen.Add(i);
        }
        if (chosen.Count < 3)
        {
            chosen.Clear();
            for (var i = 0; i < names.Count; i++) chosen.Add(i);
        }
        return chosen.ToArray();
    }

    /// <summary>
    /// The time this frame's motion took: the step of the dominant animation's clock while the same
    /// animation runs on, the frame's own time otherwise. Read before <see cref="TrackAnimation"/>.
    /// </summary>
    private float ClockStep(float dt, RagdollAnimationSample? sample)
    {
        if (sample is { } animation && animationSeen && animation.Id == trackedAnimation && float.IsFinite(animation.Time))
        {
            var step = animation.Time - trackedTime;
            if (step > 1e-5f && step <= MaxClockStep)
                return step;
        }
        return MathF.Max(0f, dt);
    }

    /// <summary>Follows the body's speed; true on the frame it first comes down to the still speed.</summary>
    private bool TrackMotion(float step, float? moved)
    {
        if (moved is not { } distance || !float.IsFinite(distance) || step <= 1e-5f)
            return false;
        var now = distance / step;
        motionSeen = true;
        hasMoved |= now >= MovingSpeed;
        stillFor = now <= StillSpeed ? stillFor + step : 0f;
        var cameToRest = now <= StillSpeed && speed > StillSpeed;
        speed = now;

        // The speeds one and two falling spans ago, for SlowingDown.
        motionClock += step;
        recentSpeeds.Enqueue((motionClock, now));
        while (recentSpeeds.Count > 0 && recentSpeeds.Peek().Clock < motionClock - 2f * FallingSpan - MaxClockStep)
            recentSpeeds.Dequeue();
        speedOneSpanAgo = speedTwoSpansAgo = float.NaN;
        foreach (var (clock, past) in recentSpeeds)
        {
            if (clock <= motionClock - 2f * FallingSpan + 1e-4f) speedTwoSpansAgo = past;
            if (clock <= motionClock - FallingSpan + 1e-4f) speedOneSpanAgo = past;
        }
        return cameToRest;
    }

    /// <summary>The speed has been coming down: now clearly under what it was a falling span ago, and that clearly under two spans ago.</summary>
    private bool SlowingDown => speed < FallingShare * speedOneSpanAgo && speedOneSpanAgo < FallingShare * speedTwoSpansAgo;

    /// <summary>
    /// Just come out of a large motion (at the moving speed or more two falling spans ago, under it now), and fading
    /// away so fast that it has under <see cref="RestTravel"/> left to go. A slow phase that eases off never had the
    /// large motion to come out of.
    /// </summary>
    private bool EndInSight => speed < MovingSpeed && speedTwoSpansAgo >= MovingSpeed && PredictedTravel <= RestTravel;

    /// <summary>How far the body still travels if it keeps slowing down as it did over the last falling span.</summary>
    private float PredictedTravel => speed <= 0f ? 0f
        : speedOneSpanAgo > speed ? speed * FallingSpan / MathF.Log(speedOneSpanAgo / speed)
        : float.PositiveInfinity;

    private void TrackHeight(float dt, float? middleHeight)
    {
        if (middleHeight is not { } height || !float.IsFinite(height))
            return;
        if (!heightSeen)
        {
            heightSeen = true;
            startHeight = previousHeight = height;
            return;
        }
        if (dt <= 1e-5f)
            return;

        // Smoothed over a couple of frames: one frame's difference is mostly animation noise.
        var speed = (previousHeight - height) / dt;
        fallSpeed += (speed - fallSpeed) * 0.5f;
        fastestFall = MathF.Max(fastestFall, fallSpeed);
        restingFrames = MathF.Abs(fallSpeed) < RestingFall ? restingFrames + 1 : 0;
        previousHeight = height;
    }
}
