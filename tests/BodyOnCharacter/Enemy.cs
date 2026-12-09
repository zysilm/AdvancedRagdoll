// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The enemies (real skeletons, synthesized idle) and the ragdoll's starting pose.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using AdvancedRagdoll;
using CombatSimulator.Animation;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.Hosting;

internal enum Motion { Still, Idle, IdleTurn, IdleStep, Walk, WalkOver, WalkStop }
internal enum Placement { Draped, Settled, Lying, OnGround, Beside }

/// <summary>One enemy: where its skeleton and model are, its draw scale, the bones its back/shoulders are found
/// between, and how strongly it breathes.</summary>
internal sealed record EnemyDef(
    string Name, string Sklb, string? Mdl, float Scale, string[] SupportBones,
    float TopRadius,          // the surface above the support bones when there is no model to measure it on
    float BreathRise,         // n_hara vertical rise (m, amplitude)
    float SpineDeg,           // each spine bone's pitch (degrees, amplitude)
    float ClavicleDeg,        // shoulder shrug (degrees, amplitude)
    float SwayAmp,            // n_hara lateral sway (m, amplitude)
    float SwayYawDeg,         // n_hara yaw sway (degrees, amplitude)
    float BreathHz = 0.3f, float SwayHz = 0.11f);

/// <summary>An enemy's skeleton animated by a synthesized idle (no .pap decoding offline): breathing on n_hara (rise) and
/// the j_sebo_* spine (pitch) and the clavicles (shrug), a slow lateral and yaw sway of n_hara, and optionally a turn
/// or a step of the root starting at 5 s.</summary>
internal sealed class EnemyRig
{
    public readonly EnemyDef Def;
    public readonly RealSkeleton Skel;
    public readonly ModelGeometryData? Model3D;
    public readonly Matrix4x4[] RefModel;
    public readonly Matrix4x4[] RefLocal;
    public readonly int[] Parents;
    public readonly Matrix4x4[] Model;
    public Motion Motion;
    public Vector3 RootPosition;
    // Walk-over: the root lift the host applies this frame (m), the crossing line (z, m) and the walk speed (m/s, +X).
    public float Lift;
    public float WalkZ;
    public const float WalkSpeed = 1.4f;
    // When the walk starts (s; --early-walk: 1.2, the ragdoll still settling) and, for WalkStop, where it pauses (root x, m)
    // and for how long (s): its feet at the edge of, or on, the ragdoll.
    public static float WalkStartTime = 2.5f;
    public const float StopX = -0.3f, StopSeconds = 1.5f;
    public Vector3 Velocity;
    // Horizontal extent of the reference skeleton (m, drawn size): half its length (model Z) and half its width (model X).
    public float HalfLength, HalfWidth;
    public Quaternion RootRotation = Quaternion.Identity;
    // The host's side of the load reaction: the offsets the ragdoll returned last frame, applied to the drawn pose (not to
    // Model, the animation, which the measurements read).
    public readonly List<CharacterBoneOffset> LoadOffsets = new();
    // The largest bone displacement the applied offsets made this frame (model space, m).
    public float LoadDisplacement;

    private readonly int hara;
    private readonly int[] spine;
    private readonly int clavicleL, clavicleR;

    public EnemyRig(EnemyDef def, nint actor, Motion motion)
    {
        Def = def;
        Motion = motion;
        var sk = GameFiles.ReadSkeleton(def.Sklb);
        Skel = new RealSkeleton(actor, sk.Names, sk.Parents);
        Parents = sk.Parents;
        RefModel = sk.Model;
        RefLocal = new Matrix4x4[sk.Model.Length];
        for (var i = 0; i < RefLocal.Length; i++)
        {
            if (Parents[i] < 0) { RefLocal[i] = RefModel[i]; continue; }
            Matrix4x4.Invert(RefModel[Parents[i]], out var inv);
            RefLocal[i] = RefModel[i] * inv;
        }
        Model = new Matrix4x4[RefModel.Length];
        hara = Skel.Index("n_hara");
        spine = new[] { "j_sebo_a", "j_sebo_b", "j_sebo_c" }.Select(Skel.Index).Where(i => i >= 0).ToArray();
        clavicleL = Skel.Index("j_sako_l");
        clavicleR = Skel.Index("j_sako_r");
        if (clavicleL < 0) { clavicleL = Skel.Index("j_kata_l"); clavicleR = Skel.Index("j_kata_r"); }
        foreach (var mm in RefModel) { HalfLength = MathF.Max(HalfLength, MathF.Abs(mm.Translation.Z) * def.Scale); HalfWidth = MathF.Max(HalfWidth, MathF.Abs(mm.Translation.X) * def.Scale); }
        if (def.Mdl != null) Model3D = GameFiles.ReadModel(def.Mdl);
        Update(0f);
    }

    private static float Smooth(float x) { x = Math.Clamp(x, 0f, 1f); return x * x * (3f - 2f * x); }

    private static Matrix4x4 About(Matrix4x4 m, Vector3 axis, float radians)
    {
        var p = m.Translation;
        return m * Matrix4x4.CreateTranslation(-p) * Matrix4x4.CreateFromAxisAngle(axis, radians) * Matrix4x4.CreateTranslation(p);
    }

    public void Update(float t)
    {
        var on = Motion == Motion.Still ? 0f : 1f;
        var breath = on * MathF.Sin(2f * MathF.PI * Def.BreathHz * t);
        var sway = on * MathF.Sin(2f * MathF.PI * Def.SwayHz * t);
        var swayYaw = on * MathF.Sin(2f * MathF.PI * Def.SwayHz * t + 1.3f);
        const float D = MathF.PI / 180f;
        // Offsets as the plugin applies them: a listed bone takes its own, any other its nearest listed ancestor's.
        var listed = new CharacterBoneOffset?[Model.Length];
        foreach (var o in LoadOffsets) if (o.Bone >= 0 && o.Bone < listed.Length) listed[o.Bone] = o;
        var carried = new CharacterBoneOffset?[Model.Length];
        for (var i = 0; i < carried.Length; i++)
            carried[i] = listed[i] ?? (Parents[i] >= 0 ? carried[Parents[i]] : null);
        LoadDisplacement = 0f;
        for (var i = 0; i < Model.Length; i++)
        {
            var m = Parents[i] >= 0 ? RefLocal[i] * Model[Parents[i]] : RefLocal[i];
            if (i == hara)
            {
                m = About(m, Vector3.UnitY, Def.SwayYawDeg * D * swayYaw);
                m *= Matrix4x4.CreateTranslation(Def.SwayAmp * sway, Def.BreathRise * breath, 0f);
            }
            if (Array.IndexOf(spine, i) >= 0) m = About(m, Vector3.UnitX, Def.SpineDeg * D * breath);
            if (i == clavicleL) m = About(m, Vector3.UnitZ, Def.ClavicleDeg * D * breath);
            if (i == clavicleR) m = About(m, Vector3.UnitZ, -Def.ClavicleDeg * D * breath);
            Model[i] = m;
            if (carried[i] is { } c)
            {
                // Rigid: position Rotate(p) + offset, rotation R * r.
                Skel.SetModel(i, m * Matrix4x4.CreateFromQuaternion(c.ModelRotation) * Matrix4x4.CreateTranslation(c.ModelOffset));
                LoadDisplacement = MathF.Max(LoadDisplacement, Vector3.Distance(c.Apply(m.Translation), m.Translation));
            }
            else Skel.SetModel(i, m);
        }
        var yaw = Motion == Motion.IdleTurn ? 60f * D * Smooth((t - 5f) / 1.5f) : 0f;
        RootRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, yaw);
        var step = Motion == Motion.IdleStep ? 0.45f * Smooth((t - 5f) / 0.7f) : 0f;
        // A step lifts the hips a little mid-stride.
        var lift = Motion == Motion.IdleStep && t > 5f && t < 5.7f ? 0.025f * MathF.Sin(MathF.PI * (t - 5f) / 0.7f) : 0f;
        // Walk: the enemy crosses the origin along +X at 1.4 m/s from 2 s (a ragdoll lies there on the ground).
        var walkX = Motion == Motion.Walk ? -2.5f + Math.Clamp(1.4f * (t - 2f), 0f, 5f) : 0f;
        RootPosition = new Vector3(walkX, lift, step);
        Velocity = Vector3.Zero;
        if (Motion is Motion.WalkOver or Motion.WalkStop)
        {
            // Walk-over: facing +X, crossing x = 0 on the line z = WalkZ at WalkSpeed from WalkStartTime, from far enough
            // that its front starts 1.5 m short of the ragdoll, as far past.
            var start = -(HalfLength + 1.5f);
            var travel = WalkSpeed * (t - WalkStartTime);
            var walking = travel > 0f && travel < -2f * start;
            if (Motion == Motion.WalkStop)
            {
                // Walks up to StopX, stands there StopSeconds (idling), then walks on.
                var reach = StopX - start;
                if (travel > reach) { var paused = travel < reach + WalkSpeed * StopSeconds; travel = paused ? reach : travel - WalkSpeed * StopSeconds; walking = !paused && travel < -2f * start; }
            }
            RootRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 2f);
            RootPosition = new Vector3(start + Math.Clamp(travel, 0f, -2f * start), 0f, WalkZ);
            if (walking) Velocity = new Vector3(WalkSpeed, 0f, 0f);
        }
        if (Motion == Motion.IdleStep && t > 5f && t < 5.7f)
        {
            var x = (t - 5f) / 0.7f;
            Velocity = new Vector3(0f, 0f, 0.45f * 6f * x * (1f - x) / 0.7f);
        }
        RootPosition.Y += Lift;
        Skel.RootTransform = new RootTransform(RootPosition, RootRotation, new Vector3(Def.Scale));
    }

    public Matrix4x4 RootMatrix =>
        Matrix4x4.CreateScale(Def.Scale) * Matrix4x4.CreateFromQuaternion(RootRotation) * Matrix4x4.CreateTranslation(RootPosition);

    public Matrix4x4 BoneWorld(int i) => Model[i] * RootMatrix;

    /// <summary>The model as drawn now (LOD 0, every attribute, no shape keys), skinned with the plugin's capture decoder.</summary>
    public RenderedGeometrySnapshot Render()
    {
        var snapshot = new RenderedGeometrySnapshot();
        var data = Model3D;
        if (data == null) return snapshot;
        var skin = new Matrix4x4[Model.Length];
        for (var i = 0; i < skin.Length; i++)
        {
            Matrix4x4.Invert(RefModel[i], out var inv);
            skin[i] = inv * Model[i];
        }
        var vertices = new List<RenderedGeometryVertex>();
        var triangles = new List<int>();
        var lod = data.Lods[0];
        for (var mi = lod.MeshIndex; mi < lod.MeshIndex + lod.MeshCount; mi++)
        {
            var mesh = data.Meshes[mi];
            if (mesh.BoneTableIndex >= data.BoneTables.Length) continue;
            var table = data.BoneTables[mesh.BoneTableIndex];
            var map = new int[table.BoneCount];
            for (var b = 0; b < map.Length; b++)
            {
                var nameIndex = table.BoneIndex[b];
                var name = nameIndex < data.BoneNameOffsets.Length
                    ? RenderedGeometryDecoder.StringAt(data.Strings, data.BoneNameOffsets[nameIndex]) : "";
                map[b] = Skel.Index(name);
            }
            RenderedGeometryDecoder.Append(data, 0, mi, 0, uint.MaxValue, new bool[data.Shapes.Length], map, skin, null,
                RootMatrix, vertices, triangles);
        }
        snapshot.Vertices = vertices.ToArray();
        snapshot.TriangleIndices = triangles.ToArray();
        return snapshot;
    }

    /// <summary>The support point (between the support bones) and the top of the enemy's surface above it: the highest
    /// model vertex within 25 cm horizontally, or without a model the highest bone there plus the def's radius.</summary>
    public (Vector3 Point, float Top) Support()
    {
        var idx = Def.SupportBones.Select(Skel.Index).Where(i => i >= 0).ToArray();
        var point = idx.Aggregate(Vector3.Zero, (a, i) => a + BoneWorld(i).Translation) / idx.Length;
        var top = float.MinValue;
        if (Model3D != null)
        {
            foreach (var v in Render().Vertices)
            {
                var d = new Vector2(v.WorldPosition.X - point.X, v.WorldPosition.Z - point.Z);
                if (d.Length() < 0.25f) top = MathF.Max(top, v.WorldPosition.Y);
            }
        }
        if (top == float.MinValue)
        {
            for (var i = 0; i < Model.Length; i++)
            {
                var p = BoneWorld(i).Translation;
                if (new Vector2(p.X - point.X, p.Z - point.Z).Length() < 0.3f) top = MathF.Max(top, p.Y);
            }
            top += Def.TopRadius;
        }
        return (point, top);
    }
}

internal static class DroppedBody
{
    public const string Sklb = "chara/human/c0101/skeleton/base/b0001/skl_c0101b0001.sklb";

    /// <summary>The player's skeleton (Hyur Midlander male, reference pose) laid out over the support point: Draped =
    /// prone, its head-to-feet axis across the enemy (its waist over the support point, so it folds over); Lying = on its
    /// back along the enemy's forward axis (mid-back over the support point). Its lowest bone is
    /// <paramref name="clearance"/> + 13 cm (about the torso's half thickness) above the enemy's top.</summary>
    public static RealSkeleton Build(nint actor, Placement placement, Vector3 support, float top, float clearance, int variant = 0)
    {
        var sk = GameFiles.ReadSkeleton(Sklb);
        var s = new RealSkeleton(actor, sk.Names, sk.Parents);
        var lie = placement is Placement.Draped or Placement.Settled
            ? Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 2f) * Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI / 2f)
            : Quaternion.CreateFromAxisAngle(Vector3.UnitX, -MathF.PI / 2f);
        // A variant (--seeds) drops the same ragdoll a few centimetres aside and a few degrees turned.
        if (variant > 0) lie = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 5f * MathF.PI / 180f * MathF.Sin(variant * 1.7f)) * lie;
        if (variant > 0) support += new Vector3(0.05f * MathF.Cos(variant * 2.4f), 0f, 0.05f * MathF.Sin(variant * 2.4f));
        var pos = new Vector3[sk.Names.Length];
        var rot = new Quaternion[sk.Names.Length];
        for (var i = 0; i < pos.Length; i++)
        {
            Matrix4x4.Decompose(sk.Model[i], out _, out var r, out var p);
            pos[i] = Vector3.Transform(p, lie);
            rot[i] = Quaternion.Normalize(lie * r);
        }
        Vector3 P(string n) => pos[s.Index(n)];
        var anchor = placement is Placement.Draped or Placement.Settled ? (P("j_kosi") + P("j_sebo_b")) * 0.5f : P("j_sebo_b");
        var minY = pos.Where((_, i) => sk.Names[i].StartsWith("j_", StringComparison.Ordinal)).Min(p => p.Y);
        var offset = new Vector3(support.X - anchor.X, top + clearance + 0.13f - minY, support.Z - anchor.Z);
        for (var i = 0; i < pos.Length; i++) s.SetModel(i, pos[i] + offset, rot[i]);
        s.RootTransform = new RootTransform(Vector3.Zero, Quaternion.Identity, Vector3.One);
        return s;
    }
}
