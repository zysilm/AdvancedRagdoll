// This Source Code Form is subject to the terms of the Mozilla Public License, v. 2.0.
// The stage of the body handoff test: characters animated by made-up poses on a flat floor, some with a ragdoll, all
// on one pose board, stepped the way the game does it (the animation first, then every ragdoll in its turn).
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Reflection;
using AdvancedRagdoll;
using AdvancedRagdoll.Hosting;
using AdvancedRagdoll.Recording;
using AdvancedRagdoll.Tests;
using BepuPhysics;

namespace AdvancedRagdoll.Tests
{
    internal sealed class Output
    {
        public readonly List<string> Lines = new();
        public void Line(string line) => Lines.Add(line);
    }
}

/// <summary>Joint angles (degrees, forward bends positive, about the character's left-right axis) and the lean of the hips.</summary>
internal struct Posture
{
    public float Lean, Hip, Knee, Spine, Shoulder, Elbow, Roll;
    public static Posture Lerp(in Posture a, in Posture b, float t) => new()
    {
        Lean = a.Lean + (b.Lean - a.Lean) * t, Hip = a.Hip + (b.Hip - a.Hip) * t, Knee = a.Knee + (b.Knee - a.Knee) * t,
        Spine = a.Spine + (b.Spine - a.Spine) * t, Shoulder = a.Shoulder + (b.Shoulder - a.Shoulder) * t,
        Elbow = a.Elbow + (b.Elbow - a.Elbow) * t, Roll = a.Roll + (b.Roll - a.Roll) * t,
    };
}

/// <summary>What a character does: its posture at a time, whether it kneels on one spot (the knees stay where they came
/// down) and how it moves over the floor.</summary>
internal sealed class Act
{
    public Func<float, Posture> Posture = _ => default;
    public float KneelsFrom = float.PositiveInfinity;
    public Func<float, Vector3> Travel = _ => Vector3.Zero;
    public float Duration = 5.3f;
    /// <summary>How deep the animation carries the body into the floor.</summary>
    public Func<float, float> Sink = _ => 0f;

    private static float Smooth(float t) { t = Math.Clamp(t, 0f, 1f); return t * t * (3f - 2f * t); }
    private static float Part(float t, float from, float to) => Math.Clamp((t - from) / (to - from), 0f, 1f);

    /// <summary>
    /// The collapse of the game's recordings: the stance sways for 1.15 s, the body drops to its knees in 0.4 s, stays there
    /// and topples forward from 2.3 s; it lies at 3.3 s and the animation ends at 5.3 s.
    /// </summary>
    public static Act Death(float depth = 1f, bool topple = true) => new()
    {
        KneelsFrom = 1.55f,
        Posture = t =>
        {
            var sway = new Posture { Knee = 4f + 3f * MathF.Sin(t * 5f), Spine = 3f * MathF.Sin(t * 4f) };
            var kneel = new Posture { Knee = 90f, Spine = 8f, Elbow = 10f };
            var pose = global::Posture.Lerp(sway, kneel, Smooth(Part(t, 1.15f, 1.55f)) * depth);
            if (!topple) return pose;
            var u = Part(t, 2.3f, 3.3f);
            // Speeds up like a fall, then comes to rest on the floor.
            return global::Posture.Lerp(pose, new Posture { Lean = 87f, Knee = 8f, Spine = 0f, Elbow = 5f }, u * u * u * (4f - 3f * u));
        },
    };

    public static Act Standing() => new() { Posture = t => new Posture { Knee = 5f, Spine = 2f * MathF.Sin(t * 2f), Elbow = 25f } };
    public static Act OnItsBack() => new() { Posture = _ => new Posture { Lean = -90f, Knee = 5f, Elbow = 10f } };
    public static Act Walking(Vector3 from, Vector3 velocity) => new()
    {
        Posture = t => new Posture { Knee = 15f + 12f * MathF.Sin(t * 9f), Hip = 12f * MathF.Cos(t * 9f), Elbow = 20f },
        Travel = t => from + velocity * t,
    };
}

/// <summary>A character: a humanoid posed by joint angles and set on the floor, or one short segment (a small creature).</summary>
internal sealed class Body : IHostSkeleton
{
    private static readonly SyntheticSkeleton Reference = GoldenHumanoid.Skeleton(0, Stance.NarrowStraight);
    private static readonly (string Name, float Radius)[] Floor =
    {
        ("head", .105f), ("spine_c", .12f), ("pelvis", .105f), ("leg_b_l", .06f), ("leg_b_r", .06f), ("leg_d_l", .04f), ("leg_d_r", .04f),
        ("leg_e_l", .02f), ("leg_e_r", .02f), ("arm_b_l", .05f), ("arm_b_r", .05f), ("hand_l", .035f), ("hand_r", .035f),
    };

    public readonly string[] Names;
    public readonly short[] Parents;
    public readonly BoneQs[] Pose;
    private readonly BoneQs[] bind;
    private readonly bool creature;
    public Act Act;
    public Vector3 Position;
    public float Yaw;
    public float Time;
    public float Speed = 1f;
    public bool Alive = true;
    private Vector3 kneesAt;
    private bool kneeling;

    public Body(nint actor, Act act, Vector3 position, float yawDegrees, int extraBones = 0)
    {
        Actor = actor;
        Act = act;
        Position = position;
        Yaw = yawDegrees;
        var n = Reference.BoneCount;
        Names = Reference.Names.Concat(Enumerable.Range(0, extraBones).Select(i => $"extra_{i}")).ToArray();
        // The extra bones stand for the fingers and the face of a real skeleton: tiny, no collision of their own.
        Parents = Reference.Parents.Concat(Enumerable.Repeat((short)6, extraBones)).ToArray();
        bind = new BoneQs[n + extraBones];
        for (var i = 0; i < n; i++)
            bind[i] = Local(Reference.Parents[i] < 0 ? Vector3.Zero : At(Reference.Pose[i]) - At(Reference.Pose[Reference.Parents[i]]));
        for (var i = 0; i < extraBones; i++) bind[n + i] = Local(new Vector3(0.0003f * i, 0.01f, 0.02f));
        Pose = new BoneQs[bind.Length];
        Animate(0f);
    }

    /// <summary>What hangs on a dressed character: bones in chains from a body bone, each `step` from the one before.</summary>
    public static readonly Dictionary<string, (string Parent, Vector3 Step, int Bones)[]> Things = new()
    {
        ["skirt"] = new[]
        {
            ("spine_a", new Vector3(-.12f, -.10f, .16f), 3), ("spine_a", new Vector3(.12f, -.10f, .16f), 3), ("spine_a", new Vector3(0, -.10f, .16f), 3),
            ("spine_a", new Vector3(-.12f, -.14f, -.08f), 3), ("spine_a", new Vector3(.12f, -.14f, -.08f), 3), ("spine_a", new Vector3(0, -.14f, -.10f), 3),
        },
        ["weapon_hip"] = new[] { ("pelvis", new Vector3(.05f, -.05f, .55f), 1), ("pelvis", new Vector3(-.05f, -.05f, .55f), 1) },
        ["tail"] = new[] { ("pelvis", new Vector3(0, -.05f, -.18f), 4) },
        ["grip"] = new[] { ("hand_l", new Vector3(0, -.1f, .55f), 1), ("hand_r", new Vector3(0, -.1f, .55f), 1) },
        ["wrist_helper"] = new[] { ("arm_b_l", new Vector3(0, -.24f, 0), 1), ("arm_b_r", new Vector3(0, -.24f, 0), 1) },
    };

    /// <summary>The character with <see cref="Things"/> on it; their segments are longer than the spine's, as on the
    /// game's skeletons.</summary>
    public Body Wearing(params string[] things)
    {
        var dressed = new List<(string Name, short Parent, Vector3 Offset)>();
        foreach (var thing in things)
        {
            var number = 0;
            foreach (var (parent, step, bones) in Things[thing])
            {
                var on = (short)Index(parent);
                for (var i = 0; i < bones; i++)
                {
                    dressed.Add(($"{thing}_{number++}", on, step));
                    on = (short)(Names.Length + dressed.Count - 1);
                }
            }
        }
        return new Body(this, dressed);
    }

    private Body(Body plain, List<(string Name, short Parent, Vector3 Offset)> things)
    {
        Actor = plain.Actor;
        Act = plain.Act;
        Position = plain.Position;
        Yaw = plain.Yaw;
        Names = plain.Names.Concat(things.Select(t => t.Name)).ToArray();
        Parents = plain.Parents.Concat(things.Select(t => t.Parent)).ToArray();
        bind = plain.bind.Concat(things.Select(t => Local(t.Offset))).ToArray();
        Pose = new BoneQs[bind.Length];
        Animate(0f);
    }

    /// <summary>The character with the profile's belly helper between root and hips, which a ragdoll leaves in the air.</summary>
    public Body WithBelly()
    {
        var body = new Body(this, new List<(string, short, Vector3)>());
        var names = body.Names.ToList();
        names.Insert(1, GoldenHumanoid.Profile.Landmarks.BellyFollow);
        var parents = body.Parents.Select(p => (short)(p > 0 ? p + 1 : p)).ToList();
        parents.Insert(1, 0);
        parents[2] = 1;
        var rest = body.bind.ToList();
        rest.Insert(2, Local(Vector3.Zero));
        return new Body(body, names.ToArray(), parents.ToArray(), rest.ToArray());
    }

    private Body(Body like, string[] names, short[] parents, BoneQs[] rest)
    {
        Actor = like.Actor;
        Act = like.Act;
        Position = like.Position;
        Yaw = like.Yaw;
        Names = names;
        Parents = parents;
        bind = rest;
        Pose = new BoneQs[rest.Length];
        Animate(0f);
    }

    /// <summary>A small creature lying on the floor: one segment.</summary>
    public Body(nint actor, Vector3 position, float length)
    {
        Actor = actor;
        Act = new Act();
        Position = position;
        creature = true;
        Names = new[] { "root", "tail", "nose" };
        Parents = new short[] { -1, 0, 1 };
        Pose = new[] { Local(Vector3.Zero), Local(new Vector3(-length / 2, 0, 0)), Local(new Vector3(length / 2, 0, 0)) };
        bind = Pose;
    }

    private static BoneQs Local(Vector3 p) => new() { Translation = new Vector4(p, 0), Rotation = Quaternion.Identity, Scale = new Vector4(1, 1, 1, 0) };
    private static Vector3 At(in BoneQs q) => new(q.Translation.X, q.Translation.Y, q.Translation.Z);
    private static Quaternion Pitch(float degrees) => Quaternion.CreateFromAxisAngle(Vector3.UnitX, degrees * MathF.PI / 180f);

    public int Index(string name) => Array.IndexOf(Names, name);
    public Vector3 World(string name) => World(Index(name));
    public Vector3 World(int bone) => Root.Position + Vector3.Transform(At(Pose[bone]), Root.Rotation);

    /// <summary>The animation's pose, dt later (a stopped animation writes its last frame again, as the game does).</summary>
    public void Animate(float dt)
    {
        Time += dt * Speed;
        if (creature) return;
        var p = Act.Posture(Time);
        for (var i = 0; i < Pose.Length; i++)
        {
            var turn = Names[i] switch
            {
                "pelvis" => Quaternion.CreateFromAxisAngle(Vector3.UnitZ, p.Roll * MathF.PI / 180f) * Pitch(p.Lean),
                "spine_b" or "spine_c" => Pitch(p.Spine * 0.5f),
                "leg_a_l" or "leg_a_r" => Pitch(-p.Hip),
                "leg_b_l" or "leg_b_r" => Pitch(p.Knee),
                "arm_a_l" or "arm_a_r" => Pitch(-p.Shoulder),
                "arm_b_l" or "arm_b_r" => Pitch(-p.Elbow),
                _ => Quaternion.Identity,
            };
            var parent = Parents[i];
            var at = At(bind[i]);
            if (parent >= 0)
            {
                turn = Quaternion.Normalize(Pose[parent].Rotation * turn);
                at = At(Pose[parent]) + Vector3.Transform(at, Pose[parent].Rotation);
            }
            Pose[i] = Local(at);
            Pose[i].Rotation = turn;
        }
        var lowest = Floor.Min(f => Pose[Index(f.Name)].Translation.Y - f.Radius);
        var knees = (At(Pose[Index("leg_b_l")]) + At(Pose[Index("leg_b_r")])) * 0.5f;
        if (!kneeling && Time >= Act.KneelsFrom) { kneeling = true; kneesAt = knees; }
        var shift = new Vector3(0, -lowest - Act.Sink(Time), kneeling ? kneesAt.Z - knees.Z : 0f);
        for (var i = 1; i < Pose.Length; i++) Pose[i].Translation += new Vector4(shift, 0f);
        var belly = Index(GoldenHumanoid.Profile.Landmarks.BellyFollow);
        if (belly > 0) Pose[belly].Translation.Y = 0.8f;
    }

    public nint Actor { get; }
    public nint DrawIdentity => Actor + 1;
    public int BoneCount => Pose.Length;
    public int ParentCount => Parents.Length;
    public Span<BoneQs> ModelPose => Pose;
    public short Parent(int bone) => Parents[bone];
    public int BoneNameCount => Names.Length;
    public string? BoneName(int bone) => Names[bone];
    public ReadOnlySpan<BoneQs> ReferencePose => ReadOnlySpan<BoneQs>.Empty;
    public bool HasRoot => true;
    public RootTransform Root => new(Position + Act.Travel(Time), Quaternion.CreateFromAxisAngle(Vector3.UnitY, Yaw * MathF.PI / 180f), Vector3.One);
    public bool TryGetDominantAnimation(out RagdollAnimationSample sample)
    {
        sample = new RagdollAnimationSample(7, MathF.Min(Time, Act.Duration), Act.Duration);
        return true;
    }
    public int PartCount => 1;
    public bool PartAvailable(int part) => part == 0;
    public bool PartHasPose(int part) => part == 0;
    public bool PartInSync(int part) => true;
    public nint PartIdentity(int part) => part == 0 ? Actor + 2 : 0;
    public nint PartPoseIdentity(int part) => part == 0 ? Actor + 3 : 0;
    public Span<BoneQs> PartModelPose(int part) => part == 0 ? Pose : Span<BoneQs>.Empty;
    public int PartModelPoseLength(int part) => part == 0 ? Pose.Length : 0;
    public int PartBoneNameCount(int part) => part == 0 ? Names.Length : 0;
    public string? PartBoneName(int part, int bone) => part == 0 ? Names[bone] : null;
    public int PartParentCount(int part) => part == 0 ? Parents.Length : 0;
    public short PartParent(int part, int bone) => part == 0 ? Parents[bone] : (short)-1;
    public ReadOnlySpan<BoneQs> PartReferencePose(int part) => ReadOnlySpan<BoneQs>.Empty;
    public int PartReferenceCount(int part) => 0;
    public int PartConnectedBone(int part) => -1;
    public int PartConnectedParentBone(int part) => -1;
    public void ResyncPartModelPose(int part) { }
}

/// <summary>Everybody on the stage. Reading a character that is gone throws: the library must never do it.</summary>
internal sealed class Stage : IHostSkeletonSource, IHostActors
{
    public readonly Dictionary<nint, Body> Bodies = new();
    public readonly List<Ragdoll> Ragdolls = new();
    public readonly ManualClock Clock = new();
    public readonly Output Output = new();
    public readonly RagdollPoseBoard Board;
    public nint Local;
    /// <summary>The NPCs a ragdoll made with collision targets is given.</summary>
    public readonly List<nint> Targets = new();

    /// <param name="handoff">False: the library without the body handoff (the board does not list its ragdolls).</param>
    public Stage(bool handoff) => Board = new RagdollPoseBoard { ListsActors = handoff };

    private Body Get(nint actor)
    {
        if (!Bodies.TryGetValue(actor, out var body)) throw new InvalidOperationException($"unknown character 0x{actor:X}");
        return body.Alive ? body : throw new InvalidOperationException($"read the despawned character 0x{actor:X}");
    }

    public IHostSkeleton? TryGetSkeleton(nint actor, PosePurpose site = PosePurpose.Other) => Get(actor);
    public Vector3? GetBoneWorldPosition(nint actor, string boneName) => null;
    public bool GameRunning => true;
    public nint LocalPlayer => Local;
    public bool IsAlive(nint actor, uint entityId) => Bodies.TryGetValue(actor, out var b) && b.Alive;
    public Vector3 GetPosition(nint actor, ActorSite site) => Get(actor).Root.Position;
    public float GetFacing(nint actor, ActorSite site) => Get(actor).Yaw * MathF.PI / 180f;
    public uint GetEntityId(nint actor) => (uint)actor;
    public ulong GetGameObjectId(nint actor) => (ulong)actor;
    public int GetObjectIndex(nint actor) => actor == Local ? 0 : 1;
    public bool TryGetDrawScale(nint actor, out Vector3 scale) { scale = Vector3.One; return true; }
    public void ReadAppearance(nint actor, Span<byte> customize, out int modelCharaId) { customize.Clear(); modelCharaId = 0; }
    public void ReadModelType(nint actor, IHostSkeleton? skeleton, out int modelType, out int raceSexId) { modelType = -1; raceSexId = -1; }
    public float GetAnimationSpeed(nint actor) => Get(actor).Speed;
    public void SetAnimationSpeed(nint actor, float speed) => Get(actor).Speed = speed;
    public void SetDrawPosition(nint actor, Vector3 position) { }
    public bool SetApproachPosition(nint actor, Vector3 position) => false;

    public Body Add(Body body)
    {
        Bodies[body.Actor] = body;
        return body;
    }

    private sealed class Colliders(Stage stage, bool selector) : IHostColliders
    {
        public bool HasSelector => selector;
        public bool HasExtraColliders => selector;
        public bool HasMovementBlock => false;
        public void GetSelectedNpcs(List<ColliderCandidate> destination)
        {
            foreach (var actor in stage.Targets)
                if (stage.IsAlive(actor, 0)) destination.Add(new ColliderCandidate(actor, true, "npc"));
        }
        public IReadOnlyList<nint> GetExtraColliders() => Array.Empty<nint>();
        public bool TryGetWeaponTransform(nint actor, out Vector3 position, out Quaternion rotation)
        {
            position = default;
            rotation = Quaternion.Identity;
            return false;
        }
    }

    /// <summary>The GroundContactMode setting of the ragdolls made from now on.</summary>
    public int GroundContact;
    /// <summary>The floor rises this much per metre forward.</summary>
    public float Slope;

    private sealed class Settings(bool collision, int groundContact) : IHostSettingsSource
    {
        public bool Refresh(HostSettings settings)
        {
            settings.NpcCollisionActive = collision;
            settings.GroundContactMode = groundContact;
            settings.RagdollNpcCollisionAutoSize = true;
            settings.RagdollNpcCollisionScale = 1f;
            return false;
        }
    }

    /// <param name="targets">Made with collision targets (a ragdoll of a fight with allies); false: without.</param>
    public Ragdoll MakeRagdoll(bool targets = true, bool collision = true, IHostNearBodies? near = null)
    {
        var ragdoll = new Ragdoll(new RagdollHostServices
        {
            Skeletons = this,
            World = new SyntheticWorld((_, z) => MathF.Max(0f, Slope * z)),
            Actors = this,
            Colliders = new Colliders(this, targets),
            Settings = new Settings(collision, GroundContact),
            Log = new OutputLog(Output),
            Clock = Clock,
            Random = new SeededRandom(Output, 7),
            Scheduler = new InlineScheduler(),
            PoseBoard = Board,
            NearBodies = near,
            Build = new RagdollBuildInfo(false, true, "body-handoff"),
        }, new ProfileBook(), GoldenHumanoid.Profile);
        Ragdolls.Add(ragdoll);
        return ragdoll;
    }

    public void Frame(float dt)
    {
        foreach (var body in Bodies.Values) body.Animate(dt);
        Clock.Now += (long)MathF.Round(dt * Clock.Frequency);
        foreach (var ragdoll in Ragdolls) ragdoll.OnRenderFrame();
    }
}
