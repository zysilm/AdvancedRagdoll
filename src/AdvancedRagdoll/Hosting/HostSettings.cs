// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

using System.Collections.Generic;

namespace AdvancedRagdoll.Hosting;

/// <summary>
/// The settings the ragdoll reads (docs/ARCHITECTURE.md §4), one copy per controller,
/// refreshed once at the start of every render frame from <see cref="IHostSettingsSource"/>. Everything
/// in the frame, the physics worker threads included, reads this copy; a setting changed in the middle of
/// a frame takes effect at the next one. Never saved: the user's configuration stays with the host (the
/// plugin's Configuration, whose saved types do not change assembly; the two types below are this library's
/// copies of two of them).
///
/// The property names are those of the plugin's Configuration on purpose: the recorder writes
/// them by name (format version 2 files name the same 34 properties). Internal since stage A7: the public API's
/// activation snapshot and live switches (§6) are <see cref="RagdollSettings"/> and <see cref="RagdollLiveSettings"/>,
/// which the public facade copies into this.
/// </summary>
internal sealed class HostSettings
{
    public List<string> DismemberPocBones { get; set; } = new();
    public bool EnableCombatCompanions { get; set; }
    public bool EnableNpcDeathRagdoll { get; set; }
    public bool ExtendTerrainDetection { get; set; }
    public GuidedCollapseOptions GuidedCollapse { get; set; } = new();
    public bool KoStripPhysicsDropClothing { get; set; }
    public bool NpcCollisionActive { get; set; }
    public bool NpcRagdollFineDetail { get; set; }
    public bool PartyCompanionDeathRagdoll { get; set; }
    public float RagdollActivationDelay { get; set; }
    public bool RagdollAnatomicalRom { get; set; }
    /// <summary>Not in the recording's snapshot when off, so a recording made before it existed holds the same.</summary>
    public bool Biomechanics { get; set; }
    public bool RagdollExactGroundCollision { get; set; }
    public bool RagdollHairBodyMesh { get; set; }
    public bool RagdollHairPhysics { get; set; }
    public int RagdollMeshCacheRevision { get; set; }
    public bool RagdollMeshCollisionLod { get; set; }
    public int RagdollMeshContactQuality { get; set; }
    public float RagdollMeshLodToleranceMm { get; set; }
    public bool RagdollMeshVolumes { get; set; }
    public bool RagdollNpcCollisionAutoSize { get; set; }
    public RagdollNpcCollisionMode RagdollNpcCollisionMode { get; set; }
    public float RagdollNpcCollisionScale { get; set; }
    public string RagdollSoftTissueBonePrefixes { get; set; } = string.Empty;
    public bool RagdollSoftTissueCollision { get; set; }
    public bool RagdollSoftTissueModBones { get; set; }
    public int RagdollSoftTissueScope { get; set; }
    public float RagdollSquashIntensity { get; set; }
    public bool RagdollSquashStretch { get; set; }
    public int RagdollTriggerMode { get; set; }
    /// <summary>A <see cref="AdvancedRagdoll.GroundContactMode"/>. Not in the recording's snapshot when it is the default
    /// (Standard), so a recording made before it existed holds the same and reads as Standard.</summary>
    public int GroundContactMode { get; set; }
    public bool RagdollVerboseLog { get; set; }
    public bool RagdollWaterBuoyancy { get; set; }
    public int RagdollWaterLiquid { get; set; }
    public bool WeaponBodyMeshContacts { get; set; }
    public bool WeaponDropMeshCollision { get; set; }
}


/// <summary>The guided collapse switch (the host's saved settings type stays with the host; the recorder writes this
/// one as JSON, which is the same text for the same value).</summary>
internal sealed class GuidedCollapseOptions
{
    /// <summary>Knee buckle on death (the knee power-loss pattern, fixed at <see cref="GuidedCollapseKneePowerLossSettings"/>'s defaults).</summary>
    public bool Enabled { get; set; }

    /// <summary>The death guidance profile begun when physics starts
    /// (Ragdoll.PoseHold.cs). Not written when it is the default, so a recording made without it holds the same text
    /// as before, and a recording without it reads as the default: the ragdoll as it was.</summary>
    [System.Text.Json.Serialization.JsonIgnore(Condition = System.Text.Json.Serialization.JsonIgnoreCondition.WhenWritingDefault)]
    public RagdollTensionProfile TensionProfile { get; set; }
}

/// <summary>Death guidance: what the body does when physics takes it over (Ragdoll.PoseHold.cs). Read once, when
/// physics starts.</summary>
internal enum RagdollTensionProfile
{
    /// <summary>Nothing is held: the ragdoll as it was.</summary>
    None = 0,
    /// <summary>"Hold the legs": hip, knee and ankle joints keep their angles; lower legs and feet that rest on the
    /// ground at hand-off are held in place.</summary>
    HoldLegs = 1,
    /// <summary>"Hold the pose": every joint but head and neck.</summary>
    HoldPose = 2,
    /// <summary>"Slow slump": the whole body, let go in order (arms and head, torso, legs).</summary>
    SlowSlump = 3,
    /// <summary>"Knee buckle": the entry conditioning and the knee power loss, when the body stands at physics start;
    /// nothing otherwise.</summary>
    KneeBuckle = 4,
    /// <summary>Chosen from the start state: standing still = knee buckle, falling = slow slump, upright with low
    /// hips or lying = hold the legs; a generated (non-humanoid) rig = hold the pose.</summary>
    Auto = 5,
}

/// <summary>How other characters' colliders are built (the same names and values as the plugin's saved setting).</summary>
internal enum RagdollNpcCollisionMode
{
    BoneCapsule = 0,
    Mesh = 2,
}
