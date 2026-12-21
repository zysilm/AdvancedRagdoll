// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

// Biomechanics: the passive tissue of the limbs and the recovery of the limits opened for the hand-off pose.
//
//  - Legs: the hip, knee and ankle moments of Riener and Edrich (1999) (Rig/PassiveLegMoments.cs), between pelvis and
//    thigh, thigh and the long shin (the calf body; the short helper below the knee is left to the knee), and shin and
//    foot. Their two-joint terms are the hamstrings, rectus femoris and gastrocnemius. Each joint also has the
//    tissue's viscosity and a hysteresis band: the joint motor's dry friction is raised to hold an elastic moment up
//    to a fraction of the joint's largest one. The hip's axial rotation has end-range resistance of its own.
//  - Arms: the long head of the biceps as a tendon path over shoulder and elbow (Rig/PassiveTissue.cs).
//  - The hips' other directions: exponential resistance towards the end of the anatomical range, zero up to the angle
//    the reference pose has (the shoulders' reach, axial rotation and forearm: Ragdoll.Shoulder.cs).
//  - Limits opened to hold the hand-off pose close as a ratchet, only as far as the joint itself has come back.
//
// Every moment here acts in the solver, as constraint descriptions between the joint's two bodies: the leg curves and
// the hip's axial rotation as a TwistServo per coordinate, the biceps and the hips' end-range resistance as one-sided
// soft limits. Each step the curve is linearised where the joint is (PassiveTissue.Linearise): a spring with the
// curve's local stiffness whose zero lies where the linearised curve is zero, damped by the tissue's viscosity. So the
// moments share the solve with gravity, the contacts and the joints, a joint the ground holds carries a constant spring
// force and the body can come to rest and sleep. (As impulses before the solve the same moments put
// one to five radians per second on the light segments every step, which the constraints took out again, and the body
// never came to rest.) The hysteresis band is the joint motor's dry friction, rigid below its budget. Nothing assigns a
// pose and no time constant decides anything.
public unsafe partial class Ragdoll
{
    private void StepPassiveJoints(float dt)
    {
        joints.StepPassive(dt);
        StepPassiveTissue(dt);
    }

    private void ResetPassiveJoints()
    {
        joints.ResetPassive();
        legChains.Clear();
        bicepsPaths.Clear();
        passiveTissueReady = false;
    }

    // === Legs and arms ==============================================================================================

    // One joint of a chain: the two bodies, the rotations from each body to the model space of the reference pose, and
    // the child segment's reference direction in the parent's model space.
    private readonly record struct ModelLink(BodyHandle Parent, BodyHandle Child, Quaternion ParentToModel,
        Quaternion ChildToModel, Vector3 Rest);
    // The knee is the anatomical knee of Ragdoll.BioKnee.cs: its axis (in the thigh's reference model space) and the
    // thigh's reference direction off it, so theta is 0 straight and positive in flexion (Rig/BioKneeGeometry.cs).
    // The viscous coefficient (N*m*s/rad) and, per joint (hip, knee, ankle), the hysteresis band its joint motor was
    // given (N*m), both already scaled to the leg.
    private readonly record struct LegChain(ModelLink Hip, ModelLink Knee, ModelLink Ankle, Vector3 KneeAxis,
        Vector3 KneeStraight, float Scale, PassiveLegMoments.Range Range, float Damping, Vector3 Band, HipRotation Rotation,
        LegServos Servos);
    // The hip's axial rotation: its anatomical bounds (rad), the bounds opened for the hand-off pose (a ratchet, as the
    // limits'), and the leg's gravity moment, the resistance at a bound.
    private sealed class HipRotation
    {
        public float Min, Max, OpenedMin = float.NaN, OpenedMax = float.NaN, AtLimit;
    }
    // A leg's passive moments in the solver: one TwistServo per joint coordinate (the child is the constraint's body A),
    // about the joint's axis as the reference pose has it (hip, knee and ankle flexion; the hip's axial rotation about
    // the femur), its spring set every step from the curve where the joint is (PassiveTissue.Linearise).
    private sealed class LegServo
    {
        public ConstraintHandle Handle;
        public TwistServo Description;
        public bool Open = true;
    }
    private sealed class LegServos
    {
        public readonly LegServo Hip = new(), Knee = new(), Ankle = new(), Rotation = new();
    }
    // The biceps as two one-sided soft limits (each only pulls back, as a tendon does): the upper arm's tilt behind
    // the trunk (on the clavicle) and the elbow's straightening (on the upper arm).
    private sealed class BicepsStops
    {
        public ConstraintHandle Shoulder, Elbow;
        public SwingLimit ShoulderLimit, ElbowLimit;
        public bool ShoulderOpen = true, ElbowOpen = true;
    }
    private readonly record struct BicepsPath(ModelLink Shoulder, BodyHandle Forearm, PassiveTissue.Tendon Tendon, BicepsStops Stops,
        float Viscosity);
    private readonly List<LegChain> legChains = new(2);
    private readonly List<BicepsPath> bicepsPaths = new(2);
    private bool passiveTissueReady;
    // Tests of a constraint alone (tests/BioKnee) turn the leg and arm moments off; the limits' ratchet and end-range
    // resistance stay.
    internal bool PassiveTissueOff { get; set; }

    // The biceps' long head (moment arms from memory, to be checked against the source): about 2 cm at the elbow near
    // full extension, where the tendon is stretched (Murray, Delp and Buchanan 1995, J Biomech 28:513), and about 2 cm
    // for shoulder flexion (Ackland et al. 2008, J Anat 213:383). Only their ratio enters (the stiffness is fitted to
    // a moment below), so neither needs scaling with the arm.
    private const float BicepsShoulderArm = 0.02f;
    private const float BicepsElbowArm = 0.02f;

    // The knee's range for the curves without the profile's: the knee package's default, -5 to 145 degrees.
    private const float DefaultKneeHyperextension = 5f, DefaultKneeFlexion = 145f;
    // Without the profile's anatomical ranges: AAOS normal values (hip 120 flexion / 30 extension, ankle 20
    // dorsiflexion / 50 plantarflexion, shoulder 60 extension; Greene and Heckman 1994, from memory).
    private const float DefaultHipFlexion = 120f, DefaultHipExtension = 30f;
    private const float DefaultDorsiflexion = 20f, DefaultPlantarflexion = 50f, DefaultShoulderExtension = 60f;
    // Hip internal and external rotation without the profile's range: AAOS normal values, 45 each (Greene and Heckman
    // 1994, from memory).
    private const float DefaultHipRotation = 45f;
    // The margin a bound opened for the hand-off pose keeps beyond the joint (the limits' StartMargin, Ragdoll.Joints.cs).
    private const float HipRotationMargin = 0.05f;

    // Viscosity of a relaxed knee from the pendulum test: 0.014 N*s/(rad*m^4) normalised by height^5 (healthy
    // controls, first flexion; Valle et al. 2006, BMC Musculoskelet Disord 7:89), 0.23 N*m*s/rad at the curves' 1.75 m
    // reference. Taken for hip and ankle too (no value of theirs was at hand; a guess of the order only), scaled with
    // the curves.
    private const float LegViscosity = 0.014f * 1.75f * 1.75f * 1.75f * 1.75f * 1.75f;
    // The half-width of the passive moment's hysteresis band, as a fraction of the joint's largest passive moment in its
    // range (the curves at the range's ends, the other two joints straight). A GUESS: no measured value was at hand
    // (Esteki and Mansour 1996 report the dissipative part as velocity-dependent, for a finger joint); the moment the
    // tissue holds statically, which the joint's dry friction must at least be able to hold.
    private const float HysteresisFraction = 0.1f;

    private void BuildPassiveTissue()
    {
        passiveTissueReady = true;
        var l = skeletonProfile.Landmarks;
        foreach (var left in new[] { true, false })
        {
            if (joints.IsLegRegistered(l.Thigh.For(left)) &&
                TryModelLink(l.Pelvis, l.Thigh.For(left), out var hip) &&
                TryModelLink(l.Thigh.For(left), l.Calf.For(left), out var knee) &&
                TryModelLink(l.Calf.For(left), l.Foot.For(left), out var ankle))
            {
                var bones = new[] { l.Thigh.For(left), l.Shin.For(left), l.Calf.For(left), l.Foot.For(left), l.Toes.For(left) };
                float mass = 0, length = 0;
                foreach (var b in bones)
                {
                    var i = ragdollBones.FindIndex(x => x.Name == b);
                    if (i < 0) continue;
                    mass += ragdollBones[i].Mass;
                    if (b != l.Foot.For(left) && b != l.Toes.For(left)) length += 2 * ragdollBones[i].SegmentHalfLength;
                }
                var range = new PassiveLegMoments.Range(-DefaultHipExtension, DefaultHipFlexion, -DefaultKneeHyperextension, DefaultKneeFlexion,
                    -DefaultDorsiflexion, DefaultPlantarflexion);
                if (TryGetAnatomicalRom(skeletonProfile, l.Thigh.For(left), out var hipRom))
                    range = range with { HipMin = -Degrees(hipRom.ExtensionMax), HipMax = Degrees(hipRom.FlexionMax) };
                if (TryGetAnatomicalRom(skeletonProfile, l.Foot.For(left), out var footRom))
                    range = range with { AnkleMin = -Degrees(footRom.FlexionMax), AnkleMax = Degrees(footRom.ExtensionMax) };
                // The knee as Ragdoll.BioKnee.cs builds it: the range is the profile's two knee hinges' flexion caps added
                // up and the larger hyperextension.
                float kneeFlexion = 0, kneeHyperextension = 0;
                foreach (var b in new[] { l.Shin.For(left), l.Calf.For(left) })
                    if (FindBodyHandle(b) != null && TryGetAnatomicalRom(skeletonProfile, b, out var kneeRom))
                    {
                        kneeFlexion += kneeRom.FlexionMax;
                        kneeHyperextension = MathF.Max(kneeHyperextension, kneeRom.ExtensionMax);
                    }
                if (kneeFlexion > 0) range = range with { KneeMin = -Degrees(kneeHyperextension), KneeMax = Degrees(kneeFlexion) };
                var thighAxis = Vector3.Normalize(Vector3.Transform(Vector3.UnitY, Quaternion.Conjugate(knee.ParentToModel)));
                var kneeAxis = BioKneeGeometry.KneeAxis(thighAxis, NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ));
                var scale = PassiveLegMoments.Scale(mass, length);
                if (scale > 0 && kneeAxis != Vector3.Zero && BioKneeGeometry.Frame(kneeAxis, thighAxis, out var straight, out _))
                {
                    // The hysteresis band each joint holds statically: its joint motor (the joint's dry friction, in the
                    // solver with gravity and the contacts) gets at least that budget; the knee's two hinges both.
                    var band = PeakMoments(range) * scale * HysteresisFraction;
                    joints.RaiseMotorBudget(l.Thigh.For(left), band.X);
                    joints.RaiseMotorBudget(l.Shin.For(left), band.Y);
                    joints.RaiseMotorBudget(l.Calf.For(left), band.Y);
                    joints.RaiseMotorBudget(l.Foot.For(left), band.Z);
                    var rotation = new HipRotation
                    {
                        Min = -DefaultHipRotation * MathF.PI / 180f, Max = DefaultHipRotation * MathF.PI / 180f,
                        AtLimit = ChainGravityMoment(bones),
                    };
                    if (TryGetAnatomicalRom(skeletonProfile, l.Thigh.For(left), out var axialRom) && axialRom.AxialMax > axialRom.AxialMin)
                        (rotation.Min, rotation.Max) = (axialRom.AxialMin, axialRom.AxialMax);
                    // The servos: flexion about the lateral axis the parent carries (the knee about its own axis, zero along the
                    // thigh), the axial rotation about the femur, each zero in the reference pose.
                    var lateral = NormalizeOrFallback(Vector3.Cross(-Vector3.UnitY, NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ)), Vector3.UnitX);
                    var servos = new LegServos();
                    AddLegServo(servos.Hip, hip, lateral, hip.Rest);
                    AddLegServo(servos.Knee, knee, kneeAxis, straight);
                    AddLegServo(servos.Ankle, ankle, -lateral, ankle.Rest);
                    AddLegServo(servos.Rotation, hip, hip.Rest, NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ));
                    legChains.Add(new(hip, knee, ankle, kneeAxis, straight, scale, range, LegViscosity * scale, band, rotation, servos));
                }
            }

            // Biceps: stretched by shoulder extension with a straight elbow. Its stiffness: at the end of shoulder
            // extension with the elbow straight it holds the forearm and hand against their own weight (the scale the
            // leg curves have at their ends: a straight leg raised to its limit is held by about its own weight).
            if (TryModelLink(l.Clavicle.For(left), l.UpperArm.For(left), out var shoulder) &&
                FindBodyHandle(l.Forearm.For(left)) is { } forearm)
            {
                var extension = TryGetAnatomicalRom(skeletonProfile, l.UpperArm.For(left), out var armRom)
                    ? armRom.ExtensionMax : DefaultShoulderExtension * MathF.PI / 180f;
                var weight = ChainGravityMoment(l.Forearm.For(left), l.Hand.For(left));
                var tendon = PassiveTissue.Tendon.Through(BicepsShoulderArm, -BicepsElbowArm, extension, 0, weight);
                if (tendon.Stiffness > 0) {
                    // The arm's viscosity: the leg's, scaled by the forearm's gravity moment against the leg's (as the
                    // shoulder's, Ragdoll.Shoulder.cs; an extrapolation, no arm value was at hand).
                    var leg = ChainGravityMoment(l.Thigh.For(left), l.Shin.For(left), l.Calf.For(left), l.Foot.For(left), l.Toes.For(left));
                    bicepsPaths.Add(new(shoulder, forearm, tendon, AddBicepsStops(shoulder, forearm),
                        leg > 0 ? LegViscosity * weight / leg : 0));
                }
            }
        }

        var legText = string.Join(", ", legChains.ConvertAll(c =>
            $"scale {c.Scale:F2} knee {c.Range.KneeMin:F0}..{c.Range.KneeMax:F0} d {c.Damping:F3} band {c.Band.X:F2}/{c.Band.Y:F2}/{c.Band.Z:F2} N m"));
        var armText = string.Join(", ", bicepsPaths.ConvertAll(p => $"k {p.Tendon.Stiffness:F0} N/m2"));
        ctx.Log.Info($"Biomechanics passive tissue: legs [{legText}], biceps [{armText}]");

        static float Degrees(float radians) => radians * 180f / MathF.PI;
    }

    // The largest passive moment of each leg joint in its range (hip, knee, ankle; N*m before scaling): the curves at
    // the joint's two range ends with the other two joints straight.
    private static Vector3 PeakMoments(in PassiveLegMoments.Range r)
    {
        static float Peak(float a, float b) => MathF.Max(MathF.Abs(a), MathF.Abs(b));
        return new Vector3(
            Peak(PassiveLegMoments.Evaluate(r.HipMin, 0, 0, r).Hip, PassiveLegMoments.Evaluate(r.HipMax, 0, 0, r).Hip),
            Peak(PassiveLegMoments.Evaluate(0, r.KneeMin, 0, r).Knee, PassiveLegMoments.Evaluate(0, r.KneeMax, 0, r).Knee),
            Peak(PassiveLegMoments.Evaluate(0, 0, r.AnkleMin, r).Ankle, PassiveLegMoments.Evaluate(0, 0, r.AnkleMax, r).Ankle));
    }

    // The gravity moment of a straight distal chain (each body's mass at its segment's middle) about its first joint.
    private float ChainGravityMoment(params string[] chain)
    {
        float moment = 0, reach = 0;
        foreach (var bone in chain)
        {
            var i = ragdollBones.FindIndex(x => x.Name == bone);
            if (i < 0) continue;
            var half = ragdollBones[i].SegmentHalfLength;
            moment += ragdollBones[i].Mass * (reach + half);
            reach += 2 * half;
        }
        return moment * RagdollTuning.Gravity;
    }

    private bool TryModelLink(string parent, string child, out ModelLink link)
    {
        link = default;
        if (!TryReferenceLink(parent, child, out var p, out var c, out var parentToModel, out var childToModel)) return false;
        link = new(p, c, parentToModel, childToModel,
            Vector3.Normalize(Vector3.Transform(Vector3.UnitY, Quaternion.Conjugate(childToModel))));
        return true;
    }

    private void StepPassiveTissue(float dt)
    {
        if (simulation == null || ctx.IsGeneric || PassiveTissueOff || !(dt > 0)) return;
        if (!passiveTissueReady) BuildPassiveTissue();
        foreach (var leg in legChains) StepLeg(leg);
        foreach (var arm in bicepsPaths) StepBiceps(arm);
    }

    private void StepLeg(in LegChain leg)
    {
        var pelvis = simulation!.Bodies.GetBodyReference(leg.Hip.Parent);
        var thigh = simulation.Bodies.GetBodyReference(leg.Hip.Child);
        var shin = simulation.Bodies.GetBodyReference(leg.Knee.Child);
        var foot = simulation.Bodies.GetBodyReference(leg.Ankle.Child);
        // A sleeping body's constraints keep the springs they had; they are set again when it wakes.
        if (!pelvis.Awake || !thigh.Awake || !shin.Awake || !foot.Awake) return;

        // Hip flexion, knee flexion and plantarflexion: each about its parent's lateral axis, as the parent carries it
        // from the reference pose. The weight is how much of the segment lies in the plane the angle is measured in.
        var hip = SagittalAngle(pelvis, thigh, leg.Hip, 1, out _, out var hipWeight);
        var knee = KneeAngle(thigh, shin, leg, out _, out var kneeWeight);
        var ankle = SagittalAngle(shin, foot, leg.Ankle, -1, out _, out var ankleWeight);
        var m = PassiveLegMoments.Evaluate(hip, knee, ankle, leg.Range);
        // The moments, their stiffness and the viscosity act on the part of the segment in the angle's plane.
        Drive(leg.Servos.Hip, pelvis, thigh, leg.Scale * m.Hip, leg.Scale * m.HipStiffness, leg.Damping, hipWeight);
        Drive(leg.Servos.Knee, thigh, shin, leg.Scale * m.Knee, leg.Scale * m.KneeStiffness, leg.Damping, kneeWeight);
        Drive(leg.Servos.Ankle, shin, foot, leg.Scale * m.Ankle, leg.Scale * m.AnkleStiffness, leg.Damping, ankleWeight);
        StepHipRotation(pelvis, thigh, leg);
    }

    // The hip's axial rotation: the thigh's twist on the pelvis about the femur's reference direction (the swing-twist
    // split of the thigh's rotation from the reference pose, singular only at a swing of 180 degrees, which the hip
    // never reaches). Its bounds are held by end-range resistance that goes on rising past them (PassiveTissue.Wall),
    // the bounds opened for the hand-off pose closing as a ratchet. The hip has no twist limit under anatomical ranges:
    // its kneecap-facing caps bound the kneecap's sideways lean only, and a kneecap turned to face backwards passes
    // both. The resistance is the leg's rotation servo, with the leg's viscosity.
    private void StepHipRotation(BodyReference pelvis, BodyReference thigh, in LegChain leg)
    {
        var parentFrame = Quaternion.Normalize(pelvis.Pose.Orientation * leg.Hip.ParentToModel);
        var childFrame = Quaternion.Normalize(thigh.Pose.Orientation * leg.Hip.ChildToModel);
        var relative = Quaternion.Normalize(Quaternion.Conjugate(parentFrame) * childFrame);
        var femur = leg.Hip.Rest;
        var along = relative.X * femur.X + relative.Y * femur.Y + relative.Z * femur.Z;
        var twist = 2 * MathF.Atan2(along, relative.W);
        if (twist > MathF.PI) twist -= 2 * MathF.PI;
        if (twist < -MathF.PI) twist += 2 * MathF.PI;
        if (!float.IsFinite(twist)) return;

        var r = leg.Rotation;
        if (float.IsNaN(r.OpenedMax))
        {
            r.OpenedMax = MathF.Max(r.Max, twist + HipRotationMargin);
            r.OpenedMin = MathF.Min(r.Min, twist - HipRotationMargin);
        }
        r.OpenedMax = MathF.Max(r.Max, PassiveTissue.TightenUpper(r.OpenedMax, twist, HipRotationMargin));
        r.OpenedMin = MathF.Min(r.Min, PassiveTissue.TightenLower(r.OpenedMin, twist, HipRotationMargin));

        var upper = PassiveTissue.Wall(twist, r.OpenedMax, r.AtLimit, PassiveTissue.EndRangeRate);
        var lower = PassiveTissue.Wall(-twist, -r.OpenedMin, r.AtLimit, PassiveTissue.EndRangeRate);
        Drive(leg.Servos.Rotation, pelvis, thigh, lower.Moment - upper.Moment, upper.Stiffness + lower.Stiffness, leg.Damping, 1);
    }

    // Sets a leg servo's spring from the moment (positive turning the child about the servo's axis the way its angle
    // grows), its stiffness and the viscosity, times a factor; open without a moment and a stiffness. The servo measures
    // its twist the other way round (the child turned by +a about the axis reads -a), so the spring is linearised on the
    // negated twist.
    private void Drive(LegServo servo, BodyReference parent, BodyReference child, float moment, float stiffness,
        float damping, float factor)
    {
        if (!simulation!.Solver.ConstraintExists(servo.Handle)) return;
        var d = servo.Description;
        var parentBasis = parent.Pose.Orientation * d.LocalBasisB;
        var axis = Vector3.Transform(Vector3.UnitZ, parentBasis);
        var inverse = (parent.Kinematic ? 0 : InverseMoment(parent, axis)) + (child.Kinematic ? 0 : InverseMoment(child, axis));
        var spring = factor > 0
            ? PassiveTissue.Linearise(-JointModel.MeasureTwist(child.Pose.Orientation * d.LocalBasisA, parentBasis),
                moment * factor, stiffness * factor, damping * factor, inverse, PassiveTissue.MaxFrequency)
            : default;
        if (spring.Open)
        {
            if (servo.Open) return;
            d.ServoSettings = new ServoSettings(float.MaxValue, 0, 0);
            servo.Open = true;
        }
        else
        {
            d.TargetAngle = -spring.Target;
            d.SpringSettings = new SpringSettings(spring.Frequency, spring.DampingRatio);
            d.ServoSettings = new ServoSettings(float.MaxValue, 0, spring.MaximumForce);
            servo.Open = false;
        }
        servo.Description = d;
        simulation.Solver.ApplyDescription(servo.Handle, d);
    }

    // A servo about a joint axis given in the model space of the reference pose, with its zero (the basis's X) along a
    // reference direction: both bodies carry the same model-space basis, so the twist is 0 in the reference pose. Open
    // until the first step sets it.
    private void AddLegServo(LegServo servo, in ModelLink link, Vector3 axis, Vector3 reference)
    {
        var basis = CreateTwistBasis(axis, reference);
        servo.Description = new TwistServo
        {
            LocalBasisA = Quaternion.Normalize(link.ChildToModel * basis),
            LocalBasisB = Quaternion.Normalize(link.ParentToModel * basis),
            TargetAngle = 0,
            SpringSettings = new SpringSettings(1, 1),
            ServoSettings = new ServoSettings(float.MaxValue, 0, 0),
        };
        servo.Handle = simulation!.Solver.Add(link.Child, link.Parent, servo.Description);
        servo.Open = true;
    }

    // The signed angle, degrees, of the child segment from its reference direction about the parent's lateral axis
    // (sign +1: from down towards forward is positive, the hip's flexion; -1 the other way, the knee's flexion and the
    // ankle's plantarflexion).
    private float SagittalAngle(BodyReference parent, BodyReference child, in ModelLink link, float sign,
        out Vector3 axis, out float weight)
    {
        var frame = Quaternion.Normalize(parent.Pose.Orientation * link.ParentToModel);
        var up = Vector3.Transform(Vector3.UnitY, frame);
        var forward = Vector3.Transform(skeletonProfile.Forward, frame);
        axis = Vector3.Normalize(Vector3.Cross(-up, forward)) * sign;
        var rest = Vector3.Transform(link.Rest, frame);
        var segment = Vector3.Transform(Vector3.UnitY, child.Pose.Orientation);
        var r = rest - axis * Vector3.Dot(rest, axis);
        var d = segment - axis * Vector3.Dot(segment, axis);
        weight = d.LengthSquared();
        if (!(weight > 1e-6f) || !(r.LengthSquared() > 1e-6f)) { weight = 0; return 0; }
        return MathF.Atan2(Vector3.Dot(axis, Vector3.Cross(r, d)), Vector3.Dot(r, d)) * (180f / MathF.PI);
    }

    // The knee angle, degrees, of Ragdoll.BioKnee.cs: the long shin about the knee axis the thigh carries, 0 when it
    // lines up with the thigh, positive in flexion (BioKneeGeometry.Theta).
    private static float KneeAngle(BodyReference thigh, BodyReference shin, in LegChain leg, out Vector3 axis, out float weight)
    {
        var frame = Quaternion.Normalize(thigh.Pose.Orientation * leg.Knee.ParentToModel);
        axis = Vector3.Normalize(Vector3.Transform(leg.KneeAxis, frame));
        var t0 = Vector3.Transform(leg.KneeStraight, frame);
        var f0 = Vector3.Cross(axis, t0);
        var segment = Vector3.Transform(Vector3.UnitY, shin.Pose.Orientation);
        var d = segment - axis * Vector3.Dot(segment, axis);
        weight = d.LengthSquared();
        return BioKneeGeometry.Theta(segment, t0, f0) * (180f / MathF.PI);
    }

    // An elastic moment (positive about the axis, on the child) with its stiffness and a viscous coefficient, times a
    // factor, as one implicit pair of equal and opposite impulses (PassiveTissue.Impulse).
    private static void Apply(BodyReference parent, BodyReference child, Vector3 axis, float moment, float stiffness,
        float damping, float factor, float dt)
    {
        if (!(factor > 0)) return;
        var inverse = (parent.Kinematic ? 0 : InverseMoment(parent, axis)) + (child.Kinematic ? 0 : InverseMoment(child, axis));
        var speed = Vector3.Dot(child.Velocity.Angular - parent.Velocity.Angular, axis);
        var j = PassiveTissue.Impulse(moment * factor, stiffness * factor, damping * factor, speed, inverse, dt);
        if (j == 0) return;
        if (!parent.Kinematic) parent.ApplyAngularImpulse(-axis * j);
        if (!child.Kinematic) child.ApplyAngularImpulse(axis * j);
    }

    // The biceps' two soft limits, open until a step sets them: the upper arm (A) against the clavicle's forward
    // direction (B), whose angle is 90 degrees plus the shoulder's extension, and the forearm (A) against the upper
    // arm's downward direction reversed (B), whose angle is 180 degrees less the elbow's flexion.
    private BicepsStops AddBicepsStops(in ModelLink shoulder, BodyHandle forearm)
    {
        var stops = new BicepsStops();
        var forward = NormalizeOrFallback(skeletonProfile.Forward, Vector3.UnitZ);
        stops.ShoulderLimit = new SwingLimit
        {
            AxisLocalA = Vector3.UnitY,
            AxisLocalB = Vector3.Normalize(Vector3.Transform(forward, shoulder.ParentToModel)),
            MaximumSwingAngle = MathF.PI,
            SpringSettings = new SpringSettings(1, 1),
        };
        stops.ElbowLimit = new SwingLimit
        {
            AxisLocalA = Vector3.UnitY,
            AxisLocalB = -Vector3.UnitY,
            MaximumSwingAngle = MathF.PI,
            SpringSettings = new SpringSettings(1, 1),
        };
        stops.Shoulder = simulation!.Solver.Add(shoulder.Child, shoulder.Parent, stops.ShoulderLimit);
        stops.Elbow = simulation.Solver.Add(forearm, shoulder.Child, stops.ElbowLimit);
        return stops;
    }

    private void StepBiceps(in BicepsPath path)
    {
        var clavicle = simulation!.Bodies.GetBodyReference(path.Shoulder.Parent);
        var upper = simulation.Bodies.GetBodyReference(path.Shoulder.Child);
        var forearm = simulation.Bodies.GetBodyReference(path.Forearm);
        if (!clavicle.Awake || !upper.Awake || !forearm.Awake) return;

        var frame = Quaternion.Normalize(clavicle.Pose.Orientation * path.Shoulder.ParentToModel);
        var back = -Vector3.Transform(skeletonProfile.Forward, frame);
        var u = Vector3.Transform(Vector3.UnitY, upper.Pose.Orientation);
        var f = Vector3.Transform(Vector3.UnitY, forearm.Pose.Orientation);
        // Shoulder extension: how far the upper arm points behind the trunk (0 hanging, at the side or forward).
        var shoulder = MathF.Asin(Math.Clamp(Vector3.Dot(u, back), -1f, 1f));
        var elbow = MathF.Acos(Math.Clamp(Vector3.Dot(u, f), -1f, 1f));
        var t = path.Tendon.Evaluate(shoulder, elbow);
        var s = path.Stops;

        // Extension grows about u x back: the tendon's moment there (negative) brings the extension down to the
        // spring's zero; flexion of the elbow turns the forearm away from the upper arm, about u x f (straight: about
        // u x forward), where the moment (positive) brings the flexion up to it.
        var shoulderAxis = Vector3.Cross(u, back);
        var shoulderSpring = shoulderAxis.LengthSquared() > 1e-6f
            ? PassiveTissue.Linearise(shoulder, t.MomentA, t.StiffnessA, path.Viscosity,
                InverseMoment(clavicle, Vector3.Normalize(shoulderAxis)) + InverseMoment(upper, Vector3.Normalize(shoulderAxis)),
                PassiveTissue.MaxFrequency)
            : default;
        SetStop(s.Shoulder, ref s.ShoulderLimit, ref s.ShoulderOpen, shoulderSpring, t.MomentA < 0, MathF.PI / 2 + shoulderSpring.Target);
        var elbowAxis = Vector3.Cross(u, f);
        if (elbowAxis.LengthSquared() < 0.05f * 0.05f) elbowAxis = Vector3.Cross(u, -back);
        var elbowSpring = elbowAxis.LengthSquared() > 1e-6f
            ? PassiveTissue.Linearise(elbow, t.MomentB, t.StiffnessB, path.Viscosity,
                InverseMoment(upper, Vector3.Normalize(elbowAxis)) + InverseMoment(forearm, Vector3.Normalize(elbowAxis)),
                PassiveTissue.MaxFrequency)
            : default;
        SetStop(s.Elbow, ref s.ElbowLimit, ref s.ElbowOpen, elbowSpring, t.MomentB > 0, MathF.PI - elbowSpring.Target);
    }

    // A one-sided soft limit: closed at the spring's zero when the tissue pulls (and the spring is a linear one), open
    // otherwise.
    private void SetStop(ConstraintHandle handle, ref SwingLimit limit, ref bool open, in PassiveTissue.Spring spring,
        bool pulling, float swing)
    {
        if (!simulation!.Solver.ConstraintExists(handle)) return;
        if (!pulling || spring.Open || spring.MaximumForce != float.MaxValue || !float.IsFinite(swing))
        {
            if (open) return;
            limit.MaximumSwingAngle = MathF.PI;
            open = true;
        }
        else
        {
            limit.MaximumSwingAngle = Math.Clamp(swing, 0, MathF.PI);
            limit.SpringSettings = new SpringSettings(spring.Frequency, spring.DampingRatio);
            open = false;
        }
        simulation.Solver.ApplyDescription(handle, limit);
    }

    // === Limits: recovery and end-of-range resistance ================================================================

    private sealed partial class JointModel
    {
        // A swing limit of a ball joint under Biomechanics: the limit opened for the hand-off pose (Opened, recovering
        // to Neutral), and whether its end of range resists progressively (Resist, with the limb's gravity moment).
        private sealed class Cone
        {
            public string Bone = "";
            public ConstraintHandle Handle;
            public SwingLimit Limit;
            public float Neutral, Opened, AtLimit, Slack;
            public bool Primary, Resist, Sized;
            // The end-range resistance as a soft limit beside the hard one (same axes), set every step.
            public ConstraintHandle Soft;
            public SwingLimit SoftLimit;
            public bool HasSoft, SoftOpen = true;
            public BodyHandle Child, Parent;
        }
        private sealed class Twist
        {
            public ConstraintHandle Handle;
            public TwistLimit Limit;
            public float Min, Max, OpenedMin, OpenedMax;
            public BodyHandle Child, Parent;
        }
        private readonly List<Cone> cones = new();
        private readonly List<Twist> twists = new();
        // Thighs with a reference frame and anatomical ranges: the leg curves apply to them, and their sagittal caps
        // are the curves' (the forward axis, in the pelvis body's space, tells those caps apart).
        private readonly Dictionary<string, (BodyHandle Pelvis, Vector3 Forward)> legs = new(StringComparer.Ordinal);

        internal void ResetPassive()
        {
            cones.Clear();
            twists.Clear();
            legs.Clear();
        }

        internal bool IsLegRegistered(string thigh) => legs.ContainsKey(thigh);

        /// <summary>
        /// The tissue's hysteresis band as the joint's dry friction: the bone's joint motor (a velocity motor with target 0
        /// and a torque budget, JointFrictionFraction) is given at least <paramref name="budget"/>, and that becomes the
        /// motor as built, so a release (RelaxJoint) and a joint tension come back to it. The motor acts in the solver,
        /// with gravity and the contacts, on all three axes of the joint. It is made rigid (softness 0): dry friction holds
        /// below its budget without creeping. A soft motor (the rig's softness, 0.01) yields at a rate proportional to the
        /// moment it holds, so an elastic moment inside the band kept the joint creeping instead of at rest (measured on a
        /// crouched start: at rest after 6.45 s with the soft motor, after 4.28 s with the rigid one).
        /// </summary>
        internal void RaiseMotorBudget(string bone, float budget)
        {
            if (!(budget > 0) || !angularMotorByBone.TryGetValue(bone, out var motor) ||
                !(budget > motor.Original.Settings.MaximumForce)) return;
            var raised = motor.Original;
            raised.Settings = new MotorSettings(budget, 0);
            angularMotorByBone[bone] = (motor.Handle, raised);
            if (simulation == null || IsRelaxed(bone)) return;
            try { simulation.Solver.ApplyDescription(motor.Handle, TensionedMotor(bone, raised)); }
            catch { }
        }

        internal ConstraintHandle AddRecoverableSwing(string bone, BodyHandle child, BodyHandle parent,
            float neutral, SwingLimit limit, bool primary = false)
        {
            var handle = simulation!.Solver.Add(child, parent, limit);
            if (!settings.Biomechanics) return handle;
            var resist = ResistsAtEnd(bone, parent, limit, primary);
            if (limit.MaximumSwingAngle > neutral || resist)
                cones.Add(new Cone
                {
                    Bone = bone, Handle = handle, Limit = limit, Neutral = neutral, Opened = limit.MaximumSwingAngle,
                    Primary = primary, Resist = resist, Child = child, Parent = parent,
                });
            return handle;
        }

        // The hips have progressive resistance at the end of their range (the shoulders' is their reach envelope,
        // Ragdoll.Shoulder.cs), except where the leg curves own the hip: its sagittal range (its bounding cone and its
        // flexion and extension caps) and its axial rotation (the kneecap-facing caps, whose child axis is the kneecap,
        // across the femur; StepHipRotation).
        private bool ResistsAtEnd(string bone, BodyHandle parent, in SwingLimit limit, bool primary)
        {
            var l = skeletonProfile.Landmarks;
            if (bone != l.Thigh.Left && bone != l.Thigh.Right) return false;
            if (!legs.TryGetValue(bone, out var leg) || leg.Pelvis.Value != parent.Value) return true;
            if (primary || MathF.Abs(Vector3.Dot(Vector3.Normalize(limit.AxisLocalA), Vector3.UnitY)) < 0.5f) return false;
            return MathF.Abs(Vector3.Dot(Vector3.Normalize(limit.AxisLocalB), leg.Forward)) < 0.9f;
        }

        internal void AddRecoverableTwist(string bone, BodyHandle child, BodyHandle parent,
            float min, float max, TwistLimit limit)
        {
            var handle = simulation!.Solver.Add(child, parent, limit);
            if (settings.Biomechanics && (min != limit.MinimumAngle || max != limit.MaximumAngle))
                twists.Add(new Twist
                {
                    Handle = handle, Limit = limit, Min = min, Max = max, OpenedMin = limit.MinimumAngle,
                    OpenedMax = limit.MaximumAngle, Child = child, Parent = parent,
                });
        }

        internal void RegisterHip(string bone, BodyHandle child, BodyHandle parent, JointFrame frame)
        {
            if (!settings.Biomechanics || !frame.FromReferencePose) return;
            var l = skeletonProfile.Landmarks;
            if (bone != l.Thigh.Left && bone != l.Thigh.Right) return;
            var inv = Quaternion.Inverse(simulation!.Bodies.GetBodyReference(parent).Pose.Orientation);
            legs[bone] = (parent, Vector3.Normalize(Vector3.Transform(frame.Forward, inv)));
        }

        internal void StepPassive(float dt)
        {
            if (simulation == null || !settings.Biomechanics || !(dt > 0)) return;
            var solver = simulation.Solver;
            for (int i = cones.Count - 1; i >= 0; --i)
            {
                var c = cones[i];
                if (!solver.ConstraintExists(c.Handle)) { cones.RemoveAt(i); continue; }
                var child = simulation.Bodies.GetBodyReference(c.Child);
                var parent = simulation.Bodies.GetBodyReference(c.Parent);
                if (!child.Awake || !parent.Awake) continue;
                var a = Vector3.Transform(c.Limit.AxisLocalA, child.Pose.Orientation);
                var b = Vector3.Transform(c.Limit.AxisLocalB, parent.Pose.Orientation);
                var angle = MathF.Acos(Math.Clamp(Vector3.Dot(a, b), -1f, 1f));
                if (c.Opened > c.Neutral)
                {
                    c.Opened = PassiveTissue.TightenUpper(c.Opened, angle, StartMargin);
                    var limit = MathF.Max(c.Neutral, c.Opened);
                    // A recoil holds the primary cone open (RelaxJoint); it is put back to the recorded limit.
                    if (limit != c.Limit.MaximumSwingAngle && !(c.Primary && IsRelaxed(c.Bone)))
                    {
                        c.Limit.MaximumSwingAngle = limit;
                        solver.ApplyDescription(c.Handle, c.Limit);
                        if (c.Primary) RecordSwingLimit(c.Bone, c.Handle, c.Limit);
                    }
                }
                if (c.Resist) ResistEnd(c, child, parent, a, b, angle);
                else if (c.Opened <= c.Neutral) cones.RemoveAt(i);
            }
            for (int i = twists.Count - 1; i >= 0; --i)
            {
                var c = twists[i];
                if (!solver.ConstraintExists(c.Handle)) { twists.RemoveAt(i); continue; }
                var child = simulation.Bodies.GetBodyReference(c.Child);
                var parent = simulation.Bodies.GetBodyReference(c.Parent);
                if (!child.Awake || !parent.Awake) continue;
                var twist = MeasureTwist(child.Pose.Orientation * c.Limit.LocalBasisA, parent.Pose.Orientation * c.Limit.LocalBasisB);
                c.OpenedMin = PassiveTissue.TightenLower(c.OpenedMin, twist, StartMargin);
                c.OpenedMax = PassiveTissue.TightenUpper(c.OpenedMax, twist, StartMargin);
                var min = MathF.Min(c.Min, c.OpenedMin);
                var max = MathF.Max(c.Max, c.OpenedMax);
                if (min != c.Limit.MinimumAngle || max != c.Limit.MaximumAngle)
                {
                    c.Limit.MinimumAngle = min;
                    c.Limit.MaximumAngle = max;
                    solver.ApplyDescription(c.Handle, c.Limit);
                }
                if (c.OpenedMin >= c.Min && c.OpenedMax <= c.Max) twists.RemoveAt(i);
            }
        }

        // M = W (e(angle) - e(slack)) / (1 - e(slack)), e(x) = exp(rate (x - limit)), back towards the range: W the
        // gravity moment of the limb below the joint, slack the angle the reference pose has (PassiveTissue.EndRange).
        private void ResistEnd(Cone c, BodyReference child, BodyReference parent, Vector3 a, Vector3 b, float angle)
        {
            if (!c.Sized)
            {
                c.AtLimit = LimbGravityMoment(c.Child);
                // Without a reference pose the tissue is taken as slack up to the middle of the range.
                c.Slack = ReferenceAngle(c, out var slack) ? slack : c.Neutral / 2;
                c.Sized = true;
            }
            var (moment, stiffness) = PassiveTissue.EndRange(angle, c.Neutral, c.Slack, c.AtLimit, PassiveTissue.EndRangeRate);
            // Past the limit the moment stays at AtLimit with the hard limit behind it; the soft limit keeps the slope it
            // has at the limit, so it is the same spring as just inside.
            if (moment > 0 && !(stiffness > 0) && angle >= c.Neutral)
                stiffness = PassiveTissue.EndRange(c.Neutral - 1e-4f, c.Neutral, c.Slack, c.AtLimit, PassiveTissue.EndRangeRate).Stiffness;
            var spring = default(PassiveTissue.Spring);
            var axis = Vector3.Cross(a, b);
            if (moment > 1e-3f * c.AtLimit && axis.LengthSquared() > 1e-8f)
            {
                axis = Vector3.Normalize(axis);
                var inverse = (parent.Kinematic ? 0 : InverseMoment(parent, axis)) + (child.Kinematic ? 0 : InverseMoment(child, axis));
                // The moment pushes the angle down: the soft limit closes at the spring's zero, angle - M / K.
                spring = PassiveTissue.Linearise(angle, -moment, stiffness, 0, inverse, PassiveTissue.MaxFrequency);
            }
            var soft = spring.Open || spring.MaximumForce != float.MaxValue ? MathF.PI : Math.Clamp(spring.Target, 0, MathF.PI);
            if (soft == MathF.PI && c.SoftOpen) return;
            if (!c.HasSoft)
            {
                c.SoftLimit = c.Limit;
                c.SoftLimit.MaximumSwingAngle = MathF.PI;
                c.Soft = simulation!.Solver.Add(c.Child, c.Parent, c.SoftLimit);
                c.HasSoft = true;
            }
            if (!simulation!.Solver.ConstraintExists(c.Soft)) return;
            c.SoftLimit.MaximumSwingAngle = soft;
            if (soft < MathF.PI) c.SoftLimit.SpringSettings = new SpringSettings(spring.Frequency, spring.DampingRatio);
            c.SoftOpen = soft == MathF.PI;
            simulation.Solver.ApplyDescription(c.Soft, c.SoftLimit);
        }

        // The cone's angle in the reference pose: its two axes carried to the model space of the reference pose, where
        // each body's frame is its rotation times CapsuleToBoneOffset * Inverse(reference rotation).
        private bool ReferenceAngle(Cone c, out float angle)
        {
            angle = 0;
            var bodies = ctx.Bodies;
            int ci = -1, pi = -1;
            for (var i = 0; i < bodies.Count; i++)
            {
                if (bodies[i].BodyHandle.Value == c.Child.Value) ci = i;
                else if (bodies[i].BodyHandle.Value == c.Parent.Value) pi = i;
            }
            if (ci < 0 || pi < 0) return false;
            var child = bodies[ci];
            var parent = bodies[pi];
            if (!TryGetReferenceRotation(child.Name, out var childReference) ||
                !TryGetReferenceRotation(parent.Name, out var parentReference)) return false;
            var childToModel = child.CapsuleToBoneOffset * Quaternion.Inverse(childReference);
            var parentToModel = parent.CapsuleToBoneOffset * Quaternion.Inverse(parentReference);
            var a = Vector3.Transform(c.Limit.AxisLocalA, Quaternion.Conjugate(childToModel));
            var b = Vector3.Transform(c.Limit.AxisLocalB, Quaternion.Conjugate(parentToModel));
            if (!(a.LengthSquared() > 1e-8f) || !(b.LengthSquared() > 1e-8f)) return false;
            angle = MathF.Acos(Math.Clamp(Vector3.Dot(Vector3.Normalize(a), Vector3.Normalize(b)), -1f, 1f));
            return float.IsFinite(angle);
        }

        // The gravity moment of everything hanging below a body's joint, laid out straight: each body's mass at its
        // segment's middle, the segments end to end along the chain.
        private float LimbGravityMoment(BodyHandle top)
        {
            var bodies = ctx.Bodies;
            var byBone = new Dictionary<int, int>();
            for (var i = 0; i < bodies.Count; i++) byBone[bodies[i].BoneIndex] = i;
            float moment = 0;
            for (var i = 0; i < bodies.Count; i++)
            {
                // Climb from the body to the top one; the reach is every segment passed on the way.
                float reach = bodies[i].SegmentHalfLength;
                var j = i;
                var found = false;
                for (var guard = 0; guard < 64; guard++)
                {
                    if (bodies[j].BodyHandle.Value == top.Value) { found = true; break; }
                    if (!byBone.TryGetValue(bodies[j].ParentBoneIndex, out var p)) break;
                    j = p;
                    reach += 2 * bodies[j].SegmentHalfLength;
                }
                if (!found) continue;
                moment += bodies[i].Mass * reach;
            }
            return moment * RagdollTuning.Gravity;
        }
    }
}
