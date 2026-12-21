// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;

namespace AdvancedRagdoll;

// Biomechanics: the shoulder and the forearm (geometry and sources in Rig/ShoulderRhythm.cs).
//
//  - Reach: the upper arm's direction on the thorax (its elevation from the chest's down, in its plane of elevation)
//    has a reach envelope through the profile's clinical limits. Its passive tissue resists progressively towards the
//    envelope's edge and, past it, as a wall that goes on rising (the arm's gravity moment at the edge). A hand-off pose
//    outside the envelope opens it by as much, closing as a ratchet as the arm comes back. The library's directional
//    caps on the clavicle (half-space tilt limits, Ragdoll.Joints.cs) stay as the hard backstop.
//  - Axial rotation of the upper arm: the profile's range, narrowing as the arm nears the edge of its envelope (Wang et
//    al. 1998), held by the same kind of wall; the narrowing's pull on the arm's direction is applied too, so the pair
//    is the gradient of one potential.
//  - Girdle: the clavicle follows the arm with the scapulohumeral rhythm, as an elastic coupling between chest,
//    clavicle and upper arm whose moment is bounded by the arm's gravity moment: a pulled arm lifts the shoulder first
//    and then, at the clavicle's cone, drags the thorax; a load on the shoulder (lying on the side) beyond the arm's
//    weight folds it in.
//  - Forearm: pronation and supination about the forearm, measured from the reference pose, with the profile's axial
//    range of the elbow held by the same wall (the forearm and hand's gravity moment at the bound, lighter than the
//    shoulder's, so a held, twisted hand turns the forearm before the upper arm). The wrist has no axial freedom (its
//    swivel hinge, Ragdoll.RigBuild.cs).
//
// Everything is pairs (or, for the girdle, a triple) of angular impulses summing to zero, implicit in the stiffness
// (PassiveTissue.Impulse); each moment is a function of a coordinate's overstep alone, so it gives back what it took,
// and the tissue's viscosity (scaled from the leg's, Ragdoll.PassiveJoints.cs) only takes.
public unsafe partial class Ragdoll
{
    private sealed class ShoulderSide
    {
        public ModelLink Thorax;          // chest to upper arm (the reach and the girdle's arm)
        public ModelLink Glenohumeral;    // clavicle to upper arm (the axial rotation, as the profile measures it)
        public ModelLink Forearm;         // upper arm to forearm
        public BodyHandle Clavicle;
        public Vector3 ClavicleRest;      // the clavicle's reference direction in the chest's model space
        public Vector3 Outward;           // the side's outward direction in the chest's model space
        public ShoulderRhythm.Envelope Envelope = null!;
        public float ArmMoment, ForearmMoment, ReachSlack, Cone, GirdleStiffness, ArmViscosity, ForearmViscosity;
        public float AxialMin, AxialMax, ForearmMin, ForearmMax;
        public float ReachOpened = float.NaN, AxialOpenedMin = float.NaN, AxialOpenedMax = float.NaN;
        public float ForearmOpenedMin = float.NaN, ForearmOpenedMax = float.NaN;
        public bool HasForearm;
    }

    private readonly List<ShoulderSide> shoulderSides = new(2);
    private bool shoulderReady;

    // The margin a bound opened for the hand-off pose keeps beyond the joint (the limits' StartMargin, Ragdoll.Joints.cs).
    private const float ShoulderMargin = 0.05f;
    // Without the profile's ranges: AAOS normal values (Greene and Heckman 1994, from memory). Shoulder: flexion 180,
    // extension 60, abduction 180, adduction 40 (taken at the profile's 170 / 50 / 170 / 40 where it has them), axial
    // 90 each way. Forearm: pronation and supination 80 each.
    private const float DefaultShoulderFlexion = 170f, DefaultShoulderAbduction = 170f, DefaultShoulderAdduction = 40f;
    private const float DefaultShoulderAxial = 90f, DefaultForearmAxial = 80f;
    // The clavicle's cone without a recorded one (the plugin's bone definition, 0.35 rad), and the most the girdle's
    // coupling asks of it whatever its cone: the clavicle elevates about 30 degrees at most with the arm (Inman et al.
    // 1944, from memory; three-dimensional studies find less at the sternoclavicular joint).
    private const float DefaultClavicleCone = 0.35f;
    private const float GirdleRange = 30f * MathF.PI / 180f;

    private void ResetShoulder()
    {
        shoulderSides.Clear();
        shoulderReady = false;
    }

    private void BuildShoulder()
    {
        shoulderReady = true;
        var l = skeletonProfile.Landmarks;
        var chest = FindBodyHandle(l.Chest).HasValue ? l.Chest : l.MidSpine;
        const float deg = MathF.PI / 180f;
        foreach (var left in new[] { true, false })
        {
            if (!TryModelLink(chest, l.UpperArm.For(left), out var thorax) ||
                !TryModelLink(l.Clavicle.For(left), l.UpperArm.For(left), out var glenohumeral) ||
                !TryModelLink(chest, l.Clavicle.For(left), out var clavicleLink))
                continue;
            var lateral = Vector3.Normalize(Vector3.Cross(Vector3.UnitY, NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ)));
            // The side: where the upper arm points in the reference pose (out to the side in a T- or A-pose).
            var side = MathF.Sign(Vector3.Dot(thorax.Rest, lateral));
            if (side == 0) continue;

            float flexion = DefaultShoulderFlexion * deg, extension = DefaultShoulderExtension * deg,
                abduction = DefaultShoulderAbduction * deg, adduction = DefaultShoulderAdduction * deg;
            float axialMin = -DefaultShoulderAxial * deg, axialMax = DefaultShoulderAxial * deg;
            if (TryGetAnatomicalRom(skeletonProfile, l.UpperArm.For(left), out var rom))
            {
                (flexion, extension, abduction, adduction) = (rom.FlexionMax, rom.ExtensionMax, rom.AbductionMax, rom.AdductionMax);
                if (rom.AxialMax > rom.AxialMin) (axialMin, axialMax) = (rom.AxialMin, rom.AxialMax);
            }
            float forearmMin = -DefaultForearmAxial * deg, forearmMax = DefaultForearmAxial * deg;
            if (TryGetAnatomicalRom(skeletonProfile, l.Forearm.For(left), out var elbowRom) && elbowRom.AxialMax > elbowRom.AxialMin)
                (forearmMin, forearmMax) = (elbowRom.AxialMin, elbowRom.AxialMax);

            var s = new ShoulderSide
            {
                Thorax = thorax,
                Glenohumeral = glenohumeral,
                Clavicle = clavicleLink.Child,
                ClavicleRest = clavicleLink.Rest,
                Outward = lateral * side,
                Envelope = new ShoulderRhythm.Envelope(flexion, extension, abduction, adduction,
                    ShoulderRhythm.DefaultHorizontalAdduction, ShoulderRhythm.DefaultHorizontalAbduction),
                ArmMoment = ChainGravityMoment(l.UpperArm.For(left), l.Forearm.For(left), l.Hand.For(left)),
                ForearmMoment = ChainGravityMoment(l.Forearm.For(left), l.Hand.For(left)),
                Cone = MathF.Min(GirdleRange, joints.TryGetRecordedSwing(l.Clavicle.For(left), out var cone) ? cone : DefaultClavicleCone),
                AxialMin = axialMin, AxialMax = axialMax, ForearmMin = forearmMin, ForearmMax = forearmMax,
            };
            // The tissue around the shoulder is slack in the reference pose: its resistance starts where the arm is
            // nearer the envelope's edge than there (PassiveTissue.EndRange's slack).
            s.ReachSlack = MathF.Max(0.05f, -s.Envelope.SignedDistance(thorax.Rest, -Vector3.UnitY, Forward(), s.Outward, out _));
            // The girdle's coupling reaches the arm's gravity moment at a deviation of the clavicle's whole cone (a guess:
            // the budget is the brief's order, the arm's weight; the stiffness only says where it is reached).
            s.GirdleStiffness = s.Cone > 0 ? s.ArmMoment / s.Cone : 0;
            // The tissue's viscosity: the relaxed knee's from the pendulum test (Valle et al. 2006, as the leg's in
            // Ragdoll.PassiveJoints.cs; no value for the arm was at hand), scaled by the gravity moment of the limb below
            // the joint against the leg's (a guess of the order only).
            var leg = ChainGravityMoment(l.Thigh.For(left), l.Shin.For(left), l.Calf.For(left), l.Foot.For(left), l.Toes.For(left));
            if (leg > 0)
            {
                s.ArmViscosity = LegViscosity * s.ArmMoment / leg;
                s.ForearmViscosity = LegViscosity * s.ForearmMoment / leg;
            }
            if (TryModelLink(l.UpperArm.For(left), l.Forearm.For(left), out var forearm))
            {
                s.Forearm = forearm;
                s.HasForearm = true;
            }
            shoulderSides.Add(s);
        }
        ctx.Log.Info("Biomechanics shoulder: " + string.Join(", ", shoulderSides.ConvertAll(s =>
            $"arm {s.ArmMoment:F1} N m, forearm {s.ForearmMoment:F1} N m, slack {s.ReachSlack * 180 / MathF.PI:F0} deg, " +
            $"girdle range {s.Cone * 180 / MathF.PI:F0} deg, viscosity {s.ArmViscosity:F3}/{s.ForearmViscosity:F3} N m s")));

        Vector3 Forward() => NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ);
    }

    private void StepShoulder(float dt)
    {
        if (simulation == null || ctx.IsGeneric || !(dt > 0)) return;
        if (!shoulderReady) BuildShoulder();
        foreach (var s in shoulderSides)
        {
            var chest = simulation.Bodies.GetBodyReference(s.Thorax.Parent);
            var arm = simulation.Bodies.GetBodyReference(s.Thorax.Child);
            var clavicle = simulation.Bodies.GetBodyReference(s.Clavicle);
            if (!chest.Awake || !arm.Awake || !clavicle.Awake) continue;
            StepReach(s, chest, arm, clavicle, dt);
            if (s.HasForearm) StepForearm(s, dt);
        }
    }

    // The reach, the axial rotation and the girdle of one shoulder.
    private void StepReach(ShoulderSide s, BodyReference chest, BodyReference arm, BodyReference clavicle, float dt)
    {
        var frame = Quaternion.Normalize(chest.Pose.Orientation * s.Thorax.ParentToModel);
        var toModel = Quaternion.Conjugate(frame);
        var forward = NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ);
        var down = -Vector3.UnitY;
        var uWorld = Vector3.Transform(Vector3.UnitY, arm.Pose.Orientation);
        var u = Vector3.Normalize(Vector3.Transform(uWorld, toModel));
        var rate = PassiveTissue.EndRangeRate;

        // --- Reach envelope ---
        var distance = s.Envelope.SignedDistance(u, down, forward, s.Outward, out var nearest);
        if (float.IsNaN(s.ReachOpened)) s.ReachOpened = MathF.Max(0f, distance + ShoulderMargin);
        s.ReachOpened = ShoulderRhythm.Ratchet(s.ReachOpened, distance, ShoulderMargin);
        var reach = ShoulderRhythm.Resistance(distance - s.ReachOpened, s.ReachSlack, s.ArmMoment, rate);
        if (reach.Moment > 1e-3f * s.ArmMoment)
        {
            // Outside, towards the nearest boundary point; inside, away from it.
            var axis = distance > 0 ? Vector3.Cross(u, nearest) : Vector3.Cross(nearest, u);
            if (axis.LengthSquared() > 1e-10f)
                Apply(chest, arm, Vector3.Normalize(Vector3.Transform(axis, frame)), reach.Moment, reach.Stiffness, 0, 1, dt);
        }

        // --- Axial rotation (measured on the clavicle, as the profile's range is) ---
        var parentFrame = Quaternion.Normalize(clavicle.Pose.Orientation * s.Glenohumeral.ParentToModel);
        var childFrame = Quaternion.Normalize(arm.Pose.Orientation * s.Glenohumeral.ChildToModel);
        var twist = TwistAbout(Quaternion.Normalize(Quaternion.Conjugate(parentFrame) * childFrame), s.Glenohumeral.Rest);
        if (float.IsFinite(twist))
        {
            var progress = ShoulderRhythm.Progress(s.Envelope, u, down, forward, s.Outward);
            var scale = ShoulderRhythm.AxialScale(progress);
            float hi = s.AxialMax * scale, lo = s.AxialMin * scale;
            if (float.IsNaN(s.AxialOpenedMax))
            {
                s.AxialOpenedMax = MathF.Max(0f, twist - hi + ShoulderMargin);
                s.AxialOpenedMin = MathF.Max(0f, lo - twist + ShoulderMargin);
            }
            s.AxialOpenedMax = ShoulderRhythm.Ratchet(s.AxialOpenedMax, twist - hi, ShoulderMargin);
            s.AxialOpenedMin = ShoulderRhythm.Ratchet(s.AxialOpenedMin, lo - twist, ShoulderMargin);
            var upper = ShoulderRhythm.Resistance(twist - hi - s.AxialOpenedMax, s.AxialMax, s.ArmMoment, rate);
            var lower = ShoulderRhythm.Resistance(lo - twist - s.AxialOpenedMin, -s.AxialMin, s.ArmMoment, rate);
            var moment = lower.Moment - upper.Moment;
            var axis = Vector3.Normalize(Vector3.Transform(s.Glenohumeral.Rest, childFrame));
            Apply(chest, arm, axis, moment, upper.Stiffness + lower.Stiffness, s.ArmViscosity, 1, dt);
            if (moment != 0)
            {
                // The narrowing makes the bounds functions of the arm's direction: the potential's pull on that
                // direction, M_hi grad(hi) - M_lo grad(lo) (towards a wider range, i.e. lower).
                var gradient = Gradient(v => ShoulderRhythm.AxialScale(ShoulderRhythm.Progress(s.Envelope, v, down, forward, s.Outward)), u);
                var pull = (upper.Moment * s.AxialMax - lower.Moment * s.AxialMin) * gradient;
                var length = pull.Length();
                if (length > 1e-4f)
                    Apply(chest, arm, Vector3.Normalize(Vector3.Transform(pull, frame)), length, 0, 0, 1, dt);
            }
        }

        // --- Girdle ---
        StepGirdle(s, chest, arm, clavicle, frame, u, down, forward, dt);
    }

    // The clavicle's lift and protraction (how far its long axis has turned up and forward on the chest from the
    // reference pose: asin(s . up) and asin(s . forward) less their reference values) coupled to their rhythm targets:
    // two coordinates c = q - T(u), with one bounded elastic potential (moment k c up to the arm's gravity moment). Both
    // q and T are functions of the configuration with exact gradients (the arm's numerically), so the generalized force
    // acts on the clavicle, on the arm through dT/du and on the chest as the reaction, and gives back what it took.
    private void StepGirdle(ShoulderSide s, BodyReference chest, BodyReference arm, BodyReference clavicle, Quaternion frame,
        Vector3 u, Vector3 down, Vector3 forward, float dt)
    {
        if (!(s.GirdleStiffness > 0) || chest.Kinematic || arm.Kinematic || clavicle.Kinematic) return;
        var up = Vector3.Transform(Vector3.UnitY, frame);
        var forwardWorld = Vector3.Transform(forward, frame);
        var bone = Vector3.Transform(Vector3.UnitY, clavicle.Pose.Orientation);
        var rest = Vector3.Transform(s.ClavicleRest, frame);
        // q = asin(s . a) - asin(s0 . a); turning s by w changes s . a by w . (s x a).
        float Angle(Vector3 v, Vector3 a) => MathF.Asin(Math.Clamp(Vector3.Dot(v, a), -1f, 1f));
        Vector3 Row(Vector3 a)
        {
            var along = Vector3.Dot(bone, a);
            return Vector3.Cross(bone, a) / MathF.Sqrt(MathF.Max(1e-4f, 1 - along * along));
        }
        var room = MathF.Max(0f, s.Cone - ShoulderMargin);
        Vector2 Target(Vector3 v) => ShoulderRhythm.GirdleTarget(
            MathF.Acos(Math.Clamp(Vector3.Dot(v, down), -1f, 1f)), Vector3.Dot(v, forward), room);
        var target = Target(u);
        var liftGradient = Vector3.Transform(Gradient(v => Target(v).X, u), frame);
        var protractionGradient = Vector3.Transform(Gradient(v => Target(v).Y, u), frame);
        var c = new Vector2(Angle(bone, up) - Angle(rest, up) - target.X, Angle(bone, forwardWorld) - Angle(rest, forwardWorld) - target.Y);
        // The bounded potential: k c while |k c| is within the arm's gravity moment, that moment beyond (and no stiffness).
        var force = s.GirdleStiffness * c.Length();
        var saturated = force > s.ArmMoment;
        var factor = saturated ? s.ArmMoment / force : 1f;
        Couple(Row(up), liftGradient, c.X);
        Couple(Row(forwardWorld), protractionGradient, c.Y);

        void Couple(Vector3 axis, Vector3 gradient, float coordinate)
        {
            // Jacobian rows: clavicle +axis, arm -gradient, chest gradient - axis.
            var chestRow = gradient - axis;
            var inverse = InverseMoment(clavicle, axis) + InverseMoment(arm, gradient) + InverseMoment(chest, chestRow);
            var speed = Vector3.Dot(clavicle.Velocity.Angular, axis) - Vector3.Dot(arm.Velocity.Angular, gradient)
                        + Vector3.Dot(chest.Velocity.Angular, chestRow);
            var j = PassiveTissue.Impulse(-s.GirdleStiffness * coordinate * factor, saturated ? 0 : s.GirdleStiffness,
                s.ArmViscosity, speed, inverse, dt);
            if (j == 0) return;
            clavicle.ApplyAngularImpulse(axis * j);
            arm.ApplyAngularImpulse(-gradient * j);
            chest.ApplyAngularImpulse(chestRow * j);
        }
    }

    // Pronation and supination: the forearm's twist on the upper arm about its reference direction (swing-twist from the
    // reference pose; the elbow's flexion is a swing about an axis across it), held by the wall at the profile's range.
    private void StepForearm(ShoulderSide s, float dt)
    {
        var upper = simulation!.Bodies.GetBodyReference(s.Forearm.Parent);
        var forearm = simulation.Bodies.GetBodyReference(s.Forearm.Child);
        if (!upper.Awake || !forearm.Awake) return;
        var parentFrame = Quaternion.Normalize(upper.Pose.Orientation * s.Forearm.ParentToModel);
        var childFrame = Quaternion.Normalize(forearm.Pose.Orientation * s.Forearm.ChildToModel);
        var twist = TwistAbout(Quaternion.Normalize(Quaternion.Conjugate(parentFrame) * childFrame), s.Forearm.Rest);
        if (!float.IsFinite(twist)) return;
        if (float.IsNaN(s.ForearmOpenedMax))
        {
            s.ForearmOpenedMax = MathF.Max(0f, twist - s.ForearmMax + ShoulderMargin);
            s.ForearmOpenedMin = MathF.Max(0f, s.ForearmMin - twist + ShoulderMargin);
        }
        s.ForearmOpenedMax = ShoulderRhythm.Ratchet(s.ForearmOpenedMax, twist - s.ForearmMax, ShoulderMargin);
        s.ForearmOpenedMin = ShoulderRhythm.Ratchet(s.ForearmOpenedMin, s.ForearmMin - twist, ShoulderMargin);
        var rate = PassiveTissue.EndRangeRate;
        var a = ShoulderRhythm.Resistance(twist - s.ForearmMax - s.ForearmOpenedMax, s.ForearmMax, s.ForearmMoment, rate);
        var b = ShoulderRhythm.Resistance(s.ForearmMin - twist - s.ForearmOpenedMin, -s.ForearmMin, s.ForearmMoment, rate);
        var moment = b.Moment - a.Moment;
        var axis = Vector3.Normalize(Vector3.Transform(s.Forearm.Rest, childFrame));
        Apply(upper, forearm, axis, moment, a.Stiffness + b.Stiffness, s.ForearmViscosity, 1, dt);
    }

    // The twist of a relative rotation about an axis (swing-twist, the twist first), radians in (-pi, pi].
    private static float TwistAbout(Quaternion relative, Vector3 axis)
    {
        var along = relative.X * axis.X + relative.Y * axis.Y + relative.Z * axis.Z;
        var twist = 2 * MathF.Atan2(along, relative.W);
        if (twist > MathF.PI) twist -= 2 * MathF.PI;
        if (twist < -MathF.PI) twist += 2 * MathF.PI;
        return twist;
    }

    // The gradient of a function of a unit direction with respect to turning it (a vector across the direction: turning
    // u by a small angle e about an axis a changes f by e a . gradient), by central differences of 0.01 rad.
    private static Vector3 Gradient(Func<Vector3, float> f, Vector3 u)
    {
        var a = Vector3.Cross(u, MathF.Abs(u.X) < 0.9f ? Vector3.UnitX : Vector3.UnitY);
        a = Vector3.Normalize(a);
        var b = Vector3.Cross(u, a);
        const float e = 0.01f;
        float Along(Vector3 axis) =>
            (f(Vector3.Transform(u, Quaternion.CreateFromAxisAngle(axis, e))) -
             f(Vector3.Transform(u, Quaternion.CreateFromAxisAngle(axis, -e)))) / (2 * e);
        var g = a * Along(a) + b * Along(b);
        return float.IsFinite(g.X + g.Y + g.Z) ? g : Vector3.Zero;
    }

    private sealed partial class JointModel
    {
        /// <summary>A bone's swing cone as the rig recorded it (Ragdoll.Joints.cs, RecordSwingLimit).</summary>
        internal bool TryGetRecordedSwing(string bone, out float angle)
        {
            angle = 0;
            if (!swingLimitByBone.TryGetValue(bone, out var swing)) return false;
            angle = swing.Original.MaximumSwingAngle;
            return angle > 0;
        }
    }
}
