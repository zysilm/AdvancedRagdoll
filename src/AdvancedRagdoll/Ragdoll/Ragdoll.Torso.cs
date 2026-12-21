// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System;
using System.Collections.Generic;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Constraints;

namespace AdvancedRagdoll;

// Biomechanics: passive resistance of the spine, the neck and the head (Rig/SpinalResistance.cs has the model, its
// numbers and their sources).
//
// Every spinal joint from the pelvis to the head resists bending forward, backward, to either side and twisting either
// way, each with its own curve: its share of its region's range, a neutral zone, then a moment rising steeply towards
// and past the end of the range. Two cumulative end stops act on whole regions (pelvis to chest, chest to head).
// Directions are the parent body's own axes as it carries the model's (+X left, +Y up, +Z forward) from the reference
// pose, so they mean the same standing, lying or held. Each angle is the tilt of one of the child's model axes towards
// one of the parent's: flexion = the child's up towards the parent's forward (asin of their dot product), lateral bend
// = its up towards the parent's side, axial twist = its forward towards the parent's side. A pure bend does not move
// the twist measure and a pure twist not the bend measures.
//
// Each direction is a one-sided soft limit in the solver (a SwingLimit between those two axes: constraint descriptions
// only, equal and opposite on the joint's two bodies, nothing against the world, no pose assigned). Every step the
// curve is linearised where the joint is: a spring of the curve's local stiffness k whose zero lies at angle - M / k,
// so it pushes with the curve's moment M now and with the curve's slope as the joint moves on; it never pulls, and in
// the neutral zone it is open. In the solver the moment reaches every body of the chain within the step, as gravity
// does (an impulse before the step, split between two light bodies, carried only a fraction of the moment against a
// whole upper body's weight: measured, the trunk then folded to its walls). BEPU's spring is relative to the
// constraint's effective mass, so the frequency is set from k and that mass: the stiffness is the curve's at any step
// length. A joint the hand-off pose put past its neutral zone starts without resistance there and gains it back only
// as it comes back (a ratchet): the start pose is never pushed on.
public unsafe partial class Ragdoll
{
    private sealed class TorsoLink
    {
        public BodyHandle Parent, Child;
        public Quaternion ParentToModel, ChildToModel;
        // Directions: flexion, extension, lateral to the right, to the left, axial to the left, to the right.
        public readonly PassiveCurve[] Curves = new PassiveCurve[TorsoDirections];
        public readonly float[] Allowance = new float[TorsoDirections];
        public readonly ConstraintHandle[] Limits = new ConstraintHandle[TorsoDirections];
        public readonly bool[] Open = new bool[TorsoDirections];
        // Viscous damping of the joint's tissue over its whole range (N m s/rad); 0 for none.
        public float Viscosity;
        public bool Started;
    }

    private const int TorsoDirections = 6;
    // Per direction: the child's model axis that tilts, the parent's model axis it tilts towards (the limit keeps it
    // within 90 degrees + the limit angle of the opposite one), and the axis of the rotation (for the effective mass).
    private static readonly Vector3[] TorsoTilting = { Vector3.UnitY, Vector3.UnitY, Vector3.UnitY, Vector3.UnitY, Vector3.UnitZ, Vector3.UnitZ };
    private static readonly Vector3[] TorsoTowards = { Vector3.UnitZ, -Vector3.UnitZ, -Vector3.UnitX, Vector3.UnitX, Vector3.UnitX, -Vector3.UnitX };
    private static readonly Vector3[] TorsoAbout = { Vector3.UnitX, Vector3.UnitX, Vector3.UnitZ, Vector3.UnitZ, Vector3.UnitY, Vector3.UnitY };
    // An open limit: never reached.
    private const float TorsoOpen = MathF.PI;
    // The highest spring frequency a limit gets (Hz): well inside what 16 substeps at 60 frames a second hold.
    private const float TorsoMaxFrequency = 120f;

    private readonly List<TorsoLink> torsoLinks = new(7);
    private bool torsoReady;

    private void ResetTorso()
    {
        torsoLinks.Clear();
        torsoReady = false;
    }

    private void BuildTorsoLinks()
    {
        torsoReady = true;
        var l = skeletonProfile.Landmarks;
        string[] chain = { l.Pelvis, l.LowerSpine, l.MidSpine, l.Chest, l.Neck, l.Head };
        if (simulation == null || !ctx.FindBodyHandle(l.Pelvis).HasValue) return;
        var trunkG = RegionGravityMoment(chain, 1);
        var neckG = RegionGravityMoment(chain, 4);
        // One link per joint between bodies; a joint whose bone has no body passes its range on to the next one.
        var parent = l.Pelvis;
        var pending = default(SpinalRange);
        string? chest = null;
        for (var i = 1; i < chain.Length; i++)
        {
            var joint = (SpinalResistance.Joint)(i - 1);
            pending += SpinalResistance.Range(joint);
            if (!ctx.FindBodyHandle(chain[i]).HasValue) continue;
            var neck = SpinalResistance.IsNeck(joint);
            AddLink(parent, chain[i], pending, neck ? SpinalResistance.NeckEndMoment : SpinalResistance.TrunkEndMoment,
                neck ? SpinalResistance.NeckGrowth : SpinalResistance.TrunkGrowth, neck ? neckG : trunkG, false, neck);
            if (!neck) chest = chain[i];
            parent = chain[i];
            pending = default;
        }
        // The cumulative end stops of the two regions.
        if (chest != null)
        {
            AddLink(l.Pelvis, chest, SpinalResistance.TrunkRange, SpinalResistance.TrunkEndMoment,
                SpinalResistance.TrunkGrowth, trunkG, true);
            if (ctx.FindBodyHandle(l.Head).HasValue)
                AddLink(chest, l.Head, SpinalResistance.NeckRange, SpinalResistance.NeckEndMoment,
                    SpinalResistance.NeckGrowth, neckG, true);
        }
        log.Info($"Biomechanics torso: actor=0x{targetCharacterAddress:X} links={torsoLinks.Count} " +
            $"G trunk={trunkG:F1} neck={neckG:F2} N m");

        void AddLink(string p, string c, SpinalRange range, SpinalRange endMoment, SpinalRange growth, float g, bool stop,
            bool viscous = false)
        {
            if (!(g > 0) || !float.IsFinite(g)) return;
            if (!TryReferenceLink(p, c, out var a, out var b, out var parentToModel, out var childToModel)) return;
            var link = new TorsoLink { Parent = a, Child = b, ParentToModel = parentToModel, ChildToModel = childToModel,
                Viscosity = viscous ? SpinalResistance.NeckViscosityPerG * g : 0f };
            PassiveCurve Curve(float r, float m, float k) =>
                stop ? SpinalResistance.StopCurve(r, m, k, g) : SpinalResistance.JointCurve(r, m, k, g);
            link.Curves[0] = Curve(range.Flexion, endMoment.Flexion, growth.Flexion);
            link.Curves[1] = Curve(range.Extension, endMoment.Extension, growth.Extension);
            link.Curves[2] = link.Curves[3] = Curve(range.Lateral, endMoment.Lateral, growth.Lateral);
            link.Curves[4] = link.Curves[5] = Curve(range.Axial, endMoment.Axial, growth.Axial);
            // The limits, open; the child is the constraint's body A.
            for (var d = 0; d < TorsoDirections; d++)
            {
                link.Limits[d] = simulation.Solver.Add(b, a, new SwingLimit
                {
                    AxisLocalA = Vector3.Transform(TorsoTilting[d], childToModel),
                    AxisLocalB = Vector3.Transform(-TorsoTowards[d], parentToModel),
                    MaximumSwingAngle = TorsoOpen,
                    SpringSettings = new SpringSettings(1, 1),
                });
                link.Open[d] = true;
            }
            torsoLinks.Add(link);
        }
    }

    // Viscous tissue damping on a joint's relative turn: an equal and opposite impulse, implicit (backward Euler on the
    // two bodies), so it only takes relative motion away, never reverses it, at any step length.
    private static void Damp(BodyReference a, BodyReference b, float viscosity, float dt)
    {
        var relative = b.Velocity.Angular - a.Velocity.Angular;
        var speed = relative.Length();
        if (!(speed > 1e-6f)) return;
        var axis = relative / speed;
        var inverse = InverseMoment(a, axis) + InverseMoment(b, axis);
        if (!(inverse > 0)) return;
        var impulse = dt * viscosity * speed / (1 + dt * viscosity * inverse);
        if (!float.IsFinite(impulse)) return;
        a.ApplyAngularImpulse(axis * impulse);
        b.ApplyAngularImpulse(-axis * impulse);
    }

    // The gravity moment a region carries: of the first bone of the region that has a body, on the one before it.
    private float RegionGravityMoment(string[] chain, int from)
    {
        for (var i = from; i < chain.Length; i++)
        {
            if (!ctx.FindBodyHandle(chain[i]).HasValue) continue;
            for (var p = i - 1; p >= 0; p--)
                if (ctx.FindBodyHandle(chain[p]).HasValue) return GravityMoment(chain[i], chain[p]);
            return 0f;
        }
        return 0f;
    }

    // Before every step: each limit set from where its joint is now.
    private void StepTorso(float dt)
    {
        if (simulation == null || ctx.IsGeneric || !(dt > 0)) return;
        if (!torsoReady) BuildTorsoLinks();
        foreach (var link in torsoLinks)
        {
            var a = simulation.Bodies.GetBodyReference(link.Parent);
            var b = simulation.Bodies.GetBodyReference(link.Child);
            if (!a.Awake || !b.Awake || a.Kinematic || b.Kinematic) continue;
            var frame = Quaternion.Normalize(a.Pose.Orientation * link.ParentToModel);
            var child = Quaternion.Normalize(b.Pose.Orientation * link.ChildToModel);
            if (link.Viscosity > 0) Damp(a, b, link.Viscosity, dt);
            for (var d = 0; d < TorsoDirections; d++)
            {
                var tilt = Vector3.Dot(Vector3.Transform(TorsoTilting[d], child), Vector3.Transform(TorsoTowards[d], frame));
                var angle = MathF.Asin(Math.Clamp(tilt, -1f, 1f));
                var curve = link.Curves[d];
                // The ratchet: the least excess past the neutral zone so far.
                var excess = MathF.Max(0f, angle - curve.Start);
                link.Allowance[d] = link.Started ? MathF.Min(link.Allowance[d], excess) : excess;
                var (limit, stiffness) = SpinalResistance.Linearise(curve, angle, link.Allowance[d]);
                var axis = Vector3.Transform(TorsoAbout[d], frame);
                var inverse = InverseMoment(a, axis) + InverseMoment(b, axis);
                var handle = link.Limits[d];
                if (!simulation.Solver.ConstraintExists(handle)) continue;
                if (!(stiffness > 0) || !(inverse > 0))
                {
                    if (link.Open[d]) continue;
                    simulation.Solver.GetDescription(handle, out SwingLimit open);
                    open.MaximumSwingAngle = TorsoOpen;
                    simulation.Solver.ApplyDescription(handle, open);
                    link.Open[d] = true;
                    continue;
                }
                simulation.Solver.GetDescription(handle, out SwingLimit swing);
                swing.MaximumSwingAngle = MathF.PI / 2 + limit;
                swing.SpringSettings = new SpringSettings(
                    MathF.Min(TorsoMaxFrequency, MathF.Sqrt(stiffness * inverse) / (2 * MathF.PI)), SpinalResistance.DampingRatio);
                simulation.Solver.ApplyDescription(handle, swing);
                link.Open[d] = false;
            }
            link.Started = true;
        }
    }
}

public unsafe partial class Ragdoll
{
    private sealed partial class JointModel
    {
        /// <summary>The hard walls of a spinal joint lie where its passive curves have long turned steep: this share of
        /// the joint's largest range (a guess: passive ranges exceed the active clinical ones by some 10-20 %, from memory).</summary>
        private const float SpinalWallFactor = 1.2f;

        /// <summary>
        /// Biomechanics: the swing cone and the twist half-range (radians) of the hard limits of a spinal joint (the
        /// bone's joint to its parent: lower spine, mid spine, chest, neck, head), so that the passive curves
        /// (Ragdoll.Torso.cs) shape its range and the walls only catch what they cannot hold; false otherwise. The rig
        /// build widens the bone's own limits to these, never narrows them.
        /// </summary>
        internal bool TrySpinalWalls(string bone, out float cone, out float twist)
        {
            cone = twist = 0f;
            if (!settings.Biomechanics) return false;
            var l = skeletonProfile.Landmarks;
            SpinalResistance.Joint joint;
            if (bone == l.LowerSpine) joint = SpinalResistance.Joint.LowerLumbar;
            else if (bone == l.MidSpine) joint = SpinalResistance.Joint.Thoracolumbar;
            else if (bone == l.Chest) joint = SpinalResistance.Joint.MidThoracic;
            else if (bone == l.Neck) joint = SpinalResistance.Joint.LowerNeck;
            else if (bone == l.Head) joint = SpinalResistance.Joint.UpperNeck;
            else return false;
            var r = SpinalResistance.Range(joint);
            cone = SpinalWallFactor * MathF.Max(MathF.Max(r.Flexion, r.Extension), r.Lateral);
            twist = SpinalWallFactor * r.Axial;
            return true;
        }
    }
}
