// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System.Numerics;
using BepuPhysics;

namespace AdvancedRagdoll;

// Biomechanics (HostSettings.Biomechanics, humanoid rigs only). Each subsystem lives in its own file; the stepping,
// the rig build and the joint code reach it only through these entry points, so they do not change with it:
//
//   knee                          Ragdoll.BioKnee.cs        JointModel.TryBioKneeAxis / AddBioKneeBounds (rig build, knee hinges); ResetKnee, StepKnee
//   elbow, forearm and hip stops  Ragdoll.Joints.cs         JointModel.AddBioElbow / TryAddForearmTwist / AddHipRotationStop (rig build);
//     from the reference pose                               the elbow's bounds ratchet with the knee's (StepKnee); JointModel.StepReferenceTwists
//   passive moments, limit        Ragdoll.PassiveJoints.cs  JointModel.AddRecoverableSwing / AddRecoverableTwist /
//     recovery                                              RegisterHip (rig build, joints); ResetPassiveJoints, StepPassiveJoints
//   tone and falling              Ragdoll.FallResponse.cs   ResetFallResponse, BeginFallResponse, StepFallResponse
//   trunk, neck and head          Ragdoll.Torso.cs          ResetTorso, StepTorso
//   shoulder girdle and forearm   Ragdoll.Shoulder.cs       ResetShoulder, StepShoulder
//   contacts and friction         Ragdoll.BioContacts.cs    RagdollNarrowPhaseCallbacks.BioMeshPieceContact,
//                                                           BioSelfContact, BioGroundContact
//   grabs                         Ragdoll.BioGrab.cs        Grab.ShareBioGrips, ShapeBioGrip, ReleaseBioGrip, StepBioReleases, ForgetBioGrips
//
// Everything here is velocity impulses, constraint descriptions or contact materials; nothing assigns a pose.
public unsafe partial class Ragdoll
{
    // Set when physics starts on a humanoid rig with the setting on; the subsystems step only then.
    private bool biomechanicsActive;

    // Before the rig is built: forget the previous activation.
    private void ResetBiomechanics()
    {
        biomechanicsActive = false;
        ResetKnee();
        ResetPassiveJoints();
        ResetTorso();
        ResetShoulder();
        ResetFallResponse();
        ResetContacts();
    }

    // The rig is built and physics starts.
    private void BeginBiomechanics()
    {
        biomechanicsActive = true;
        BeginFallResponse();
        BeginContacts();
    }

    // Every substep, before the solver.
    private void StepBiomechanics(float dt)
    {
        StepPassiveJoints(dt);
        StepKnee(dt);
        joints.StepReferenceTwists();
        StepTorso(dt);
        StepShoulder(dt);
        StepFallResponse(dt);
        StepContacts(dt);
    }

    // === Shared by the subsystems ===================================================================================

    // The two bodies of a joint and the rotations from each body to the model space of the reference pose.
    private bool TryReferenceLink(string parent, string child, out BodyHandle parentBody, out BodyHandle childBody,
        out Quaternion parentToModel, out Quaternion childToModel)
    {
        parentBody = childBody = default;
        parentToModel = childToModel = Quaternion.Identity;
        if (!joints.TryGetReferenceRotation(parent, out var a) ||
            !joints.TryGetReferenceRotation(child, out var b)) return false;
        var pa = ragdollBones.FindIndex(x => x.Name == parent);
        var pb = ragdollBones.FindIndex(x => x.Name == child);
        if (pa < 0 || pb < 0 || pa == pb) return false;
        var p = ragdollBones[pa];
        var c = ragdollBones[pb];
        parentBody = p.BodyHandle;
        childBody = c.BodyHandle;
        parentToModel = p.CapsuleToBoneOffset * Quaternion.Inverse(a);
        childToModel = c.CapsuleToBoneOffset * Quaternion.Inverse(b);
        return true;
    }

    // Resist a joint's rotation error beyond its slack with an equal and opposite angular impulse on its two bodies.
    private static void Resist(BodyReference a, BodyReference b, Vector3 error, Vector3 relative,
        float slack, float stiffness, float torqueLimit, float dt)
    {
        var angle = error.Length();
        if (!(angle > slack)) return;
        var axis = error / angle;
        var inverse = InverseMoment(a, axis) + InverseMoment(b, axis);
        if (!(inverse > 0)) return;
        var impulse = PassiveResistance.Impulse(angle - slack, Vector3.Dot(relative, axis),
            stiffness, torqueLimit, inverse, dt);
        if (!float.IsFinite(impulse) || impulse <= 0) return;
        a.ApplyAngularImpulse(axis * impulse);
        b.ApplyAngularImpulse(-axis * impulse);
    }

    // A body's inverse moment of inertia about a world axis.
    private static float InverseMoment(BodyReference body, Vector3 axis)
    {
        var v = Vector3.Transform(axis, Quaternion.Conjugate(body.Pose.Orientation));
        var m = body.LocalInertia.InverseInertiaTensor;
        return m.XX * v.X * v.X + m.YY * v.Y * v.Y + m.ZZ * v.Z * v.Z
            + 2 * (m.YX * v.X * v.Y + m.ZX * v.X * v.Z + m.ZY * v.Y * v.Z);
    }
}
