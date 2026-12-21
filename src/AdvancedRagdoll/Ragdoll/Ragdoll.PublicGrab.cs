// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Numerics;
using AdvancedRagdoll.SkeletonProfiles;

namespace AdvancedRagdoll;

/// <summary>A grip on one ragdoll, as an opaque handle. The default value is no grip. A grip stays valid until it is
/// released; a grip the ragdoll dropped by itself (deactivated, or activated again) reports that it is not held, and
/// its id is never given out again by that ragdoll.</summary>
/// <param name="Id">The grip's number on its ragdoll; 0 is no grip.</param>
public readonly record struct RagdollGrip(int Id)
{
    /// <summary>No grip.</summary>
    public static RagdollGrip None => default;
}

/// <summary>What became of a grab.</summary>
public enum GrabStatus
{
    /// <summary>The body is held.</summary>
    Ok,
    /// <summary>Physics is not running (the ragdoll is inactive, or still waiting for its start trigger).</summary>
    NotRunning,
    /// <summary>The bone is not on the skeleton, or nothing on the rig carries it.</summary>
    UnknownBone,
    /// <summary>The skeleton profile names no bone for this part (a rig generated from the skeleton has no parts, and
    /// <see cref="HumanoidSegment.Finger"/> is several bones).</summary>
    NoSuchPart,
    /// <summary>The target or the point to hold is not finite.</summary>
    InvalidPoint,
}

/// <summary>How a grab holds the body. Every member has a default.</summary>
public sealed record GrabOptions
{
    /// <summary>A world point (metres) on the body to hold, such as where a hand closes on its surface: the grip holds
    /// that point of the body that carries the bone, fixed in that body's frame. Null holds the bone itself: the centre
    /// of its body, or, for a bone without a body of its own, the bone's place on the body that carries it.</summary>
    public Vector3? At { get; init; }

    /// <summary>The largest force the grip pulls with, in newtons. Raised to at least 3.5 times the body's weight, so a
    /// grip can always lift the body.</summary>
    public float MaxForce { get; init; } = 1000f;

    /// <summary>The fastest the grip moves the held point, in metres per second; clamped to 0.1 to 12 (and to the
    /// rig's own speed limit).</summary>
    public float MaxSpeed { get; init; } = 12f;

    /// <summary>The spring frequency of the grip, in hertz, clamped to 1 to 180. Under Biomechanics the grip is never
    /// stiffer than this, and usually softer: its spring is sized on the share of the body it drives.</summary>
    public float Stiffness { get; init; } = 120f;

    /// <summary>A firmer servo: up to twice the force (at least 120 newtons per kilogram of the body, within that), a
    /// spring of at least 60 hertz and more damping. Fixed for the grip's life.</summary>
    public bool Firm { get; init; }
}

/// <summary>What a held grip does now. Reading it changes nothing.</summary>
/// <param name="HeldPoint">Where the held point of the body is now (world, metres).</param>
/// <param name="Target">The last target set (world, metres).</param>
/// <param name="Gap">The distance between the two, in metres: how far the body lags behind the hand. Large while the
/// grip still reels the body in from where it was caught.</param>
/// <param name="Straining">The grip pulled with at least 95 % of its force cap in the last physics step: the body is
/// blocked, or too heavy for the grip.</param>
/// <param name="Slid">How far the grip has slid along its bone since the grab, in metres. Under Biomechanics a grip that
/// strains for a while slides; otherwise 0.</param>
public readonly record struct GripInfo(Vector3 HeldPoint, Vector3 Target, float Gap, bool Straining, float Slid);

// Grabs on the public API: each method forwards to the recorded internal entry point (Ragdoll.Recording.cs:
// CreateGrabConstraint / CreateGrabConstraintAt, UpdateGrabTarget, SetGrabTuning, RemoveGrabConstraint) with no grabber
// (address 0), so a grab made here records and replays exactly as one made through the internal methods. The queries
// read the slot table and the simulation and record nothing.
public unsafe partial class Ragdoll
{
    /// <summary>
    /// Takes hold of <paramref name="bone"/> (a bone name of the skeleton; a bone without a body of its own is held
    /// through the nearest ancestor that has one, at the bone's place) and pulls it towards <paramref name="target"/>
    /// (world, metres). The bone is caught where it lies and reeled to the target over at least 0.18 s; set the target
    /// every frame with <see cref="SetGripTarget"/>.
    /// <para>A grab takes the body over: it ends the death guidance and the guided collapse, removes the standing
    /// support and the wrist constraints, and keeps every body awake until the last grip is released. Under
    /// Biomechanics all grips on a ragdoll share one force budget (that of the strongest grip), as if one grabber held
    /// them all; their targets are kept within what the chain of bones between them can reach; a grip that strains for
    /// a while slides along its bone; and a released hand opens over 0.1 s.</para>
    /// </summary>
    /// <returns><see cref="GrabStatus.Ok"/> and the grip in <paramref name="grip"/>; otherwise why not, and
    /// <see cref="RagdollGrip.None"/>.</returns>
    public GrabStatus Grab(string bone, Vector3 target, out RagdollGrip grip, GrabOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(bone);
        grip = default;
        options ??= DefaultGrabOptions;
        if (!IsFinite(target)) return GrabStatus.InvalidPoint;

        var firm = GrabRigid;
        GrabRigid = options.Firm;
        int? slot;
        try
        {
            slot = options.At is { } at
                ? CreateGrabConstraintAt(bone, at, target, 0, options.MaxForce, options.MaxSpeed, options.Stiffness)
                : CreateGrabConstraint(bone, target, 0, options.MaxForce, options.MaxSpeed, options.Stiffness);
        }
        finally
        {
            GrabRigid = firm;
        }

        if (slot is { } id)
        {
            grip = new RagdollGrip(id);
            return GrabStatus.Ok;
        }
        // The internal grab refuses in this order: not running, a grip point that is not finite, a bone nothing carries.
        if (simulation == null || !isActive) return GrabStatus.NotRunning;
        if (options.At is { } point && !IsFinite(point)) return GrabStatus.InvalidPoint;
        return GrabStatus.UnknownBone;
    }

    /// <summary>
    /// <see cref="Grab(string, Vector3, out RagdollGrip, GrabOptions?)"/> on the bone the skeleton profile names for a
    /// part of the body. <paramref name="side"/> is ignored for the pelvis, the spine, the neck and the head.
    /// </summary>
    /// <returns><see cref="GrabStatus.NoSuchPart"/> when the profile names no bone for the part (a rig generated from
    /// the skeleton, or <see cref="HumanoidSegment.Finger"/>); otherwise as the grab by bone name.</returns>
    public GrabStatus Grab(HumanoidSegment part, Side side, Vector3 target, out RagdollGrip grip, GrabOptions? options = null)
    {
        grip = default;
        if (simulation == null || !isActive) return GrabStatus.NotRunning;
        if (activeRagdollIsGeneric) return GrabStatus.NoSuchPart;
        var bone = SegmentBone(skeletonProfile.Landmarks, part, side == Side.Left);
        if (string.IsNullOrEmpty(bone)) return GrabStatus.NoSuchPart;
        return Grab(bone, target, out grip, options);
    }

    /// <summary>Sets where a grip pulls the held point to (world, metres). Call it every frame the hand moves, before
    /// <see cref="Step"/>. Nothing happens for a grip that is not held or a target that is not finite.</summary>
    public void SetGripTarget(RagdollGrip grip, Vector3 target)
    {
        if (!IsHeld(grip) || !IsFinite(target)) return;
        UpdateGrabTarget(grip.Id, target);
    }

    /// <summary>Changes a held grip's force cap (newtons), speed (metres per second) and spring frequency (hertz), with
    /// the clamps of <see cref="GrabOptions"/>. Whether the grip is firm stays as it was made.</summary>
    public void SetGripTuning(RagdollGrip grip, float maxForce, float maxSpeed, float stiffness)
    {
        if (!IsHeld(grip)) return;
        SetGrabTuning(grip.Id, maxForce, maxSpeed, stiffness);
    }

    /// <summary>True while the grip holds the body.</summary>
    public bool IsHeld(RagdollGrip grip) => grip.Id != 0 && isActive && grab.Holds(grip.Id);

    /// <summary>What a held grip does now (see <see cref="GripInfo"/>). False, and <paramref name="info"/> default, when
    /// the grip is not held.</summary>
    public bool TryGetGrip(RagdollGrip grip, out GripInfo info)
    {
        info = default;
        if (!IsHeld(grip) || !grab.TryGetInfo(grip.Id, out var held, out var target, out var straining, out var slid))
            return false;
        info = new GripInfo(held, target, Vector3.Distance(held, target), straining, slid);
        return true;
    }

    /// <summary>Lets go of a grip. Under Biomechanics the hand opens over 0.1 s; when the last grip goes, the bodies may
    /// sleep again. Nothing happens for a grip that is not held.</summary>
    public void Release(RagdollGrip grip)
    {
        if (!IsHeld(grip)) return;
        RemoveGrabConstraint(grip.Id);
    }

    /// <summary>Lets go of every grip, oldest first.</summary>
    public void ReleaseAll()
    {
        if (!isActive) return;
        foreach (var id in grab.HeldIds()) RemoveGrabConstraint(id);
    }

    private static readonly GrabOptions DefaultGrabOptions = new();

    /// <summary>The bone the landmarks name for a part; null for none.</summary>
    private static string? SegmentBone(SkeletonLandmarks landmarks, HumanoidSegment part, bool left) => part switch
    {
        HumanoidSegment.Pelvis => landmarks.Pelvis,
        HumanoidSegment.LowerSpine => landmarks.LowerSpine,
        HumanoidSegment.MidSpine => landmarks.MidSpine,
        HumanoidSegment.Chest => landmarks.Chest,
        HumanoidSegment.Neck => landmarks.Neck,
        HumanoidSegment.Head => landmarks.Head,
        HumanoidSegment.Clavicle => landmarks.Clavicle.For(left),
        HumanoidSegment.UpperArm => landmarks.UpperArm.For(left),
        HumanoidSegment.Forearm => landmarks.Forearm.For(left),
        HumanoidSegment.Hand => landmarks.Hand.For(left),
        HumanoidSegment.Thigh => landmarks.Thigh.For(left),
        // The profile's Shin is the short segment below the knee; its Calf the lower leg down to the ankle.
        HumanoidSegment.KneeSegment => landmarks.Shin.For(left),
        HumanoidSegment.Shin => landmarks.Calf.For(left),
        HumanoidSegment.Foot => landmarks.Foot.For(left),
        _ => null,
    };
}
