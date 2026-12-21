// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

public unsafe partial class Ragdoll
{
    private void StepPassiveJoints(float dt) => joints.StepPassive(dt);
    private void ResetPassiveJoints() => joints.ResetPassive();

    private sealed partial class JointModel
    {
        private readonly record struct Cone(string Bone, ConstraintHandle Handle, SwingLimit Initial, float Neutral, bool Primary);
        private readonly record struct Twist(ConstraintHandle Handle, TwistLimit Initial, float Min, float Max,
            BodyHandle Child, BodyHandle Parent, bool Shoulder);
        private readonly record struct Leg(BodyHandle Thigh, BodyHandle Pelvis, string Shin, Vector3 Forward, Vector3 Up);
        private readonly List<Cone> cones = new();
        private readonly List<Twist> twists = new();
        private readonly List<Leg> legs = new();
        private float recoveryTime;

        internal void ResetPassive()
        {
            recoveryTime = 0;
            cones.Clear();
            twists.Clear();
            legs.Clear();
        }

        internal ConstraintHandle AddRecoverableSwing(string bone, BodyHandle child, BodyHandle parent,
            float neutral, SwingLimit limit, bool primary = false)
        {
            var handle = simulation!.Solver.Add(child, parent, limit);
            if (settings.Biomechanics && limit.MaximumSwingAngle > neutral)
                cones.Add(new(bone, handle, limit, neutral, primary));
            return handle;
        }

        internal void AddRecoverableTwist(string bone, BodyHandle child, BodyHandle parent,
            float min, float max, TwistLimit limit)
        {
            var handle = simulation!.Solver.Add(child, parent, limit);
            var upper = skeletonProfile.Landmarks.UpperArm;
            var shoulder = bone == upper.Left || bone == upper.Right;
            if (settings.Biomechanics && (shoulder || min != limit.MinimumAngle || max != limit.MaximumAngle))
                twists.Add(new(handle, limit, min, max, child, parent, shoulder));
        }

        internal void RegisterHip(string bone, BodyHandle child, BodyHandle parent, JointFrame frame)
        {
            if (!settings.Biomechanics || !frame.FromReferencePose) return;
            var l = skeletonProfile.Landmarks;
            if (bone != l.Thigh.Left && bone != l.Thigh.Right) return;
            var inv = Quaternion.Inverse(simulation!.Bodies.GetBodyReference(parent).Pose.Orientation);
            legs.Add(new(child, parent, bone == l.Thigh.Left ? l.Shin.Left : l.Shin.Right,
                Vector3.Transform(frame.Forward, inv), Vector3.Transform(frame.Up, inv)));
        }

        internal void StepPassive(float dt)
        {
            if (simulation == null || !settings.Biomechanics || dt <= 0) return;
            var solver = simulation.Solver;
            recoveryTime += dt;
            // Blend out the initial margin over 0.8 seconds. Keep recoil overrides in charge.
            var t = Math.Clamp((recoveryTime - .08f) / .8f, 0f, 1f);
            var blend = t * t * (3 - 2 * t);
            for (int i = cones.Count - 1; i >= 0; --i)
            {
                var c = cones[i];
                if (!solver.ConstraintExists(c.Handle) || IsRelaxed(c.Bone)) continue;
                var limit = c.Initial;
                limit.MaximumSwingAngle += (c.Neutral - limit.MaximumSwingAngle) * blend;
                solver.ApplyDescription(c.Handle, limit);
                if (c.Primary) RecordSwingLimit(c.Bone, c.Handle, limit);
                if (t >= 1) cones.RemoveAt(i);
            }
            for (int i = twists.Count - 1; i >= 0; --i)
            {
                var c = twists[i];
                if (!solver.ConstraintExists(c.Handle)) continue;
                var limit = c.Initial;
                float trim = 0;
                if (c.Shoulder)
                {
                    var arm = simulation.Bodies.GetBodyReference(c.Child);
                    var parent = simulation.Bodies.GetBodyReference(c.Parent);
                    if (!arm.Awake || !parent.Awake) continue;
                    // Trim axial travel progressively when the arm swings far from rest.
                    var a = Vector3.Transform(Vector3.UnitZ, arm.Pose.Orientation * limit.LocalBasisA);
                    var b = Vector3.Transform(Vector3.UnitZ, parent.Pose.Orientation * limit.LocalBasisB);
                    trim = MathF.Min(.18f, .15f * (c.Max - c.Min)) * Math.Clamp(.5f - Vector3.Dot(a, b), 0, 1);
                }
                limit.MinimumAngle += (c.Min + trim - limit.MinimumAngle) * blend;
                limit.MaximumAngle += (c.Max - trim - limit.MaximumAngle) * blend;
                solver.ApplyDescription(c.Handle, limit);
                if (!c.Shoulder && t >= 1) twists.RemoveAt(i);
            }
            foreach (var leg in legs) ApplyLegTension(leg, dt * blend);
        }

        private void ApplyLegTension(Leg leg, float dt)
        {
            var shin = ctx.FindBodyHandle(leg.Shin);
            if (!shin.HasValue || simulation == null) return;
            var pelvis = simulation.Bodies.GetBodyReference(leg.Pelvis);
            var thigh = simulation.Bodies.GetBodyReference(leg.Thigh);
            var lower = simulation.Bodies.GetBodyReference(shin.Value);
            if (!pelvis.Awake || !thigh.Awake || !lower.Awake) return;
            var up = Vector3.Transform(leg.Up, pelvis.Pose.Orientation);
            var forward = Vector3.Transform(leg.Forward, pelvis.Pose.Orientation);
            var femur = Vector3.Transform(Vector3.UnitY, thigh.Pose.Orientation);
            var tibia = Vector3.Transform(Vector3.UnitY, lower.Pose.Orientation);
            var sagittal = Vector3.Cross(-up, forward);
            var projection = Vector3.Dot(femur, forward);
            var vertical = -Vector3.Dot(femur, up);
            if (vertical < -.5f || projection * projection + vertical * vertical < .15f) return;
            var hip = MathF.Atan2(projection, vertical);
            var knee = MathF.Acos(Math.Clamp(Vector3.Dot(femur, tibia), -1f, 1f));
            var (h, k) = PassiveLegMoments.Evaluate(hip, knee);
            var axis = Vector3.Cross(femur, tibia);
            // Fade through collinearity instead of flipping the torque axis.
            axis /= MathF.Max(.12f, axis.Length());
            // The upper knee can be a short helper with tiny inertia. Bound the
            // relative speed change at each joint and give both ends the same impulse.
            static float Bounded(BodyReference a, BodyReference b, Vector3 dir, float impulse)
            {
                var mobility = InverseMoment(a, dir) + InverseMoment(b, dir);
                var inertia = 1f / MathF.Max(.001f, mobility);
                var relative = Vector3.Dot(b.Velocity.Angular - a.Velocity.Angular, dir);
                var cap = .12f * inertia;
                return Math.Clamp(impulse - .08f * relative * inertia, -cap, cap);
            }
            var hipImpulse = sagittal * Bounded(pelvis, thigh, sagittal, h * dt);
            var kneeImpulse = axis * Bounded(thigh, lower, axis, k * dt);
            pelvis.ApplyAngularImpulse(-hipImpulse);
            thigh.ApplyAngularImpulse(hipImpulse - kneeImpulse);
            lower.ApplyAngularImpulse(kneeImpulse);
        }
    }
}
