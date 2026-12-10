#include "common.h"
#include "Ped.h"
#include "Vehicle.h"
#include "PlayerPed.h"
#include "World.h"
#include "Timer.h"
#include "RagdollPhysics.h"
#include "RagdollSkeletonBridge.h"
#include "RagdollJointFrames.h"
#include "RagdollImpact.h"
#include "RagdollBody.h"
#include "RwHelper.h"
#include "RpAnimBlend.h"
#include "AnimBlendAssociation.h"
#include "RagdollRuntime.h"
#include <math.h>

namespace {
    typedef CPedRagdollPhysics::Vec3 V3;

    enum {
        MAX_RAGDOLL_PEDS = 32,      // corpses stay ragdolls; the oldest far one is recycled when full
        PARTS = CPedRagdollSkeletonBridge::PART_COUNT,
        GROUND_SAMPLES_PER_FRAME = 4,
        FOLLOW_INTERVAL_FRAMES = 4
    };
    const float kPendingMaxAgeFrames = 2.0f;
    const float kParticleRadius = 0.12f;   // rest height of a limb above floor
    const float kFollowDistance = 1.5f;    // entity is moved after this drift
    const float kMaxInheritedSpeed = 30.0f;

    // ---- knock-down ragdoll (a living ped hit by a car / weapon / blast) ----
    const bool  kKnockdownEnabled = true;
    const uint32 kKnockMinMs = 1200;    // stay down at least this long
    const uint32 kKnockMaxMs = 3500;    // and get up after this long at the latest
    const uint32 kKnockCooldownNpcMs = 1500;     // no re-knock right after getting up
    const uint32 kKnockCooldownPlayerMs = 2500;  // (so gunfire cannot stun-lock Tommy)

    enum { MAX_HIER_NODES = 48 };
    // Per driven part: original segment direction + the bone's original matrix index.
    struct PartBase {
        V3 dir0;        // unit vector segA->segB at death
        V3 pos0;        // bone world position at death
        int matrixIndex;
        bool valid;
        PartBase() : matrixIndex(-1), valid(false) {}
    };
    // Per hierarchy node (driven or not): original world matrix + which
    // driven part it rides on. Undriven bones (pelvis, shoulders, forearms,
    // root...) follow their nearest driven bone so the skin does not tear.
    struct NodeBase {
        V3 right, up, at, pos;
        int8_t driver;  // index into parts
        bool driven;    // true: this node IS parts[driver]'s bone
        int8_t group;   // 0: follows its driver part, 1: chest frame, 2: pelvis frame, 3: neck / head (chest frame + head correction)
        float w;        // groups 1/2: 0 = moves with the pelvis ... 1 = moves with the chest (smooth waist)
    };

    struct RuntimeSlot {
        CPed *ped;
        CPedRagdollPhysics physics;
        PartBase parts[PARTS];
        NodeBase nodes[MAX_HIER_NODES];
        int nodeCount;
        float ground[PARTS];
        float fallbackGround;
        float followOffsetX, followOffsetY;
        uint8_t groundCursor;
        bool used;
        // body frames (0 chest, 1 pelvis) at the moment the ragdoll started
        CPedRagdollJointFrames::Basis frameBase[2];
        V3 anchorBase[2];
        bool frameOk[2];
        // knock-down (the ped is still alive)
        bool knock;
        uint32 startMs, calmSinceMs;
        int fallAnim;
        RuntimeSlot() : ped(nil), nodeCount(0), fallbackGround(0.0f), followOffsetX(0.0f),
                        followOffsetY(0.0f), groundCursor(0), used(false), knock(false),
                        startMs(0), calmSinceMs(0), fallAnim(0)
        { frameOk[0] = frameOk[1] = false; }
    };
    static RuntimeSlot slots[MAX_RAGDOLL_PEDS];

    // A hit that arrives (via InflictDamage) just before SetDie -> Start.
    struct PendingHit {
        CPed *ped;
        uint32 frame;
        V3 dirAway;          // unit vector, horizontal for bullets, 3D for blasts
        CPedRagdollImpact::HitClass cls;
        float scale;
        int particle;
        float speedOverride; // >0: use this horizontal speed (vehicles)
        PendingHit() : ped(nil), frame(0), cls(CPedRagdollImpact::HIT_NONE),
                       scale(1.0f), particle(0), speedOverride(0.0f) {}
    };
    // One entry per recently hit ped (a shotgun blast or an explosion hits several
    // peds in one frame).
    enum { PENDING_SLOTS = 8 };
    static PendingHit pendingTable[PENDING_SLOTS];
    static int pendingCursor;
    static PendingHit *FindPending(CPed *ped)
    {
        for (int i = 0; i < PENDING_SLOTS; ++i)
            if (pendingTable[i].ped == ped)
                return &pendingTable[i];
        return nil;
    }
    static PendingHit *NewPending(CPed *ped)
    {
        PendingHit *p = FindPending(ped);
        if (p == nil) {
            p = &pendingTable[pendingCursor];
            pendingCursor = (pendingCursor + 1) % PENDING_SLOTS;
        }
        p->ped = ped;
        return p;
    }
    static CPedRagdollRuntime::Stats stats;
    static bool PendingFresh(const PendingHit *p)
    {
        return p != nil && p->ped != nil &&
               (float)(CTimer::GetFrameCounter() - p->frame) <= kPendingMaxAgeFrames;
    }

    // Body layout (edges / segments) lives in RagdollBody.h.
    static const int8_t renderNode[PARTS] = {
        PED_MID, PED_HEAD, PED_UPPERARML, PED_UPPERARMR, PED_HANDL, PED_HANDR,
        PED_UPPERLEGL, PED_UPPERLEGR, PED_FOOTL, PED_FOOTR,
        PED_LOWERLEGR, PED_LOWERLEGL, PED_NECK, PED_FOREARML, PED_FOREARMR
    };
    static const uint8_t *const renderSegA = kRagdollSegA;
    static const uint8_t *const renderSegB = kRagdollSegB;

    static V3 MakeV3(float x, float y, float z)
    {
        V3 v = { x, y, z };
        return v;
    }
    static V3 ToVec3(const RwV3d &v)
    {
        return MakeV3(v.x, v.y, v.z);
    }
    static void ToRwV3d(RwV3d *out, const V3 &v)
    {
        out->x = v.x; out->y = v.y; out->z = v.z;
    }
    static float Dot3(const V3 &a, const V3 &b)
    {
        return a.x*b.x + a.y*b.y + a.z*b.z;
    }
    static V3 AddScaled(const V3 &a, const V3 &b, float scale)
    {
        return MakeV3(a.x + b.x*scale, a.y + b.y*scale, a.z + b.z*scale);
    }
    static bool Normalise(V3 *v)
    {
        float l = sqrtf(v->x*v->x + v->y*v->y + v->z*v->z);
        if (l < 0.0001f)
            return false;
        v->x /= l; v->y /= l; v->z /= l;
        return true;
    }
    // lerp two direction vectors (a at w=0, b at w=1) and keep the original's length
    static V3 BlendKeepLength(const V3 &a, const V3 &b, float w, const V3 &original)
    {
        V3 m = MakeV3(a.x + (b.x - a.x) * w, a.y + (b.y - a.y) * w, a.z + (b.z - a.z) * w);
        float len0 = sqrtf(original.x*original.x + original.y*original.y + original.z*original.z);
        float l = sqrtf(m.x*m.x + m.y*m.y + m.z*m.z);
        if (l < 0.0001f)
            return a;
        return MakeV3(m.x / l * len0, m.y / l * len0, m.z / l * len0);
    }
    // chest-frame transfer followed by the extra neck->head rotation E
    static V3 HeadXf(const float E[9], const V3 &v, const CPedRagdollJointFrames::Basis &from,
                     const CPedRagdollJointFrames::Basis &to)
    {
        return CPedRagdollJointFrames::Rotate(E, CPedRagdollJointFrames::TransferByBasis(v, from, to));
    }

    static RuntimeSlot *FindSlot(CPed *ped)
    {
        for (int i = 0; i < MAX_RAGDOLL_PEDS; ++i)
            if (slots[i].used && slots[i].ped == ped)
                return &slots[i];
        return nil;
    }

    static void ReleaseSlot(RuntimeSlot *slot)
    {
        slot->physics.Reset();
        slot->ped = nil;
        slot->used = false;
        slot->knock = false;
    }

    static bool CaptureBaseBonePose(CPed *ped, RuntimeSlot *slot, const V3 *pose)
    {
        RpHAnimHierarchy *hier;
        RwMatrix *matrices;
        if (ped == nil || slot == nil || pose == nil || ped->GetClump() == nil)
            return false;
        hier = GetAnimHierarchyFromSkinClump(ped->GetClump());
        if (hier == nil)
            return false;
        // World-space matrices only; local-space hierarchies are skipped
        // (the ped keeps its normal death animation).
        if (hier->flags & rpHANIMHIERARCHYLOCALSPACEMATRICES)
            return false;
        matrices = RpHAnimHierarchyGetMatrixArray(hier);
        if (matrices == nil || hier->numNodes <= 0 || hier->numNodes > MAX_HIER_NODES)
            return false;

        slot->nodeCount = hier->numNodes;
        for (int n = 0; n < slot->nodeCount; ++n) {
            slot->nodes[n].right = ToVec3(matrices[n].right);
            slot->nodes[n].up = ToVec3(matrices[n].up);
            slot->nodes[n].at = ToVec3(matrices[n].at);
            slot->nodes[n].pos = ToVec3(matrices[n].pos);
            slot->nodes[n].driver = -1;
            slot->nodes[n].driven = false;
            slot->nodes[n].group = 0;
            slot->nodes[n].w = 0.0f;
        }

        for (int i = 0; i < PARTS; ++i) {
            int node = renderNode[i];
            int matrixIndex;
            V3 d;
            if (ped->m_pFrames[node] == nil)
                return false;
            matrixIndex = RpHAnimIDGetIndex(hier, ped->m_pFrames[node]->nodeID);
            if (matrixIndex < 0 || matrixIndex >= hier->numNodes)
                return false;
            d = MakeV3(pose[renderSegB[i]].x - pose[renderSegA[i]].x,
                       pose[renderSegB[i]].y - pose[renderSegA[i]].y,
                       pose[renderSegB[i]].z - pose[renderSegA[i]].z);
            if (!Normalise(&d))
                return false;
            slot->parts[i].dir0 = d;
            slot->parts[i].pos0 = slot->nodes[matrixIndex].pos;
            slot->parts[i].matrixIndex = matrixIndex;
            slot->parts[i].valid = true;
            slot->nodes[matrixIndex].driver = (int8_t)i;
            slot->nodes[matrixIndex].driven = true;
        }

        // The spine bone (part 0) is moved with the chest frame (twist included);
        // neck (12) and head (1) follow the chest frame too, plus the neck->head tilt.
        slot->nodes[slot->parts[0].matrixIndex].group = 1;
        slot->nodes[slot->parts[12].matrixIndex].group = 3;
        slot->nodes[slot->parts[1].matrixIndex].group = 3;

        // Parent of every node from the hierarchy's push / pop flags (the same
        // walk the skinning code does).
        int parent[MAX_HIER_NODES];
        {
            int stack[64], sp = 0, par = -1;
            stack[sp++] = -1;
            for (int n = 0; n < slot->nodeCount; ++n) {
                parent[n] = par;
                if (HIERNODEINFO(hier)[n].flags & rpHANIMPUSHPARENTMATRIX) {
                    if (sp < 64) stack[sp++] = par;
                }
                par = n;
                if (HIERNODEINFO(hier)[n].flags & rpHANIMPOPPARENTMATRIX) {
                    if (sp > 0) par = stack[--sp];
                }
            }
        }

        // Every other bone follows its nearest DRIVEN ANCESTOR (clavicles ride the
        // chest, fingers the hand, toes the foot). A bone with no driven ancestor
        // (root, pelvis, lower spine) rides the pelvis frame. Following the nearest
        // limb by distance instead made the waist twist and pinch.
        for (int n = 0; n < slot->nodeCount; ++n) {
            int a;
            if (slot->nodes[n].driven)
                continue;
            a = parent[n];
            while (a >= 0 && !slot->nodes[a].driven)
                a = parent[a];
            if (a >= 0) {
                slot->nodes[n].driver = slot->nodes[a].driver;
                slot->nodes[n].group = (slot->nodes[n].driver == 0) ? 1 :
                                       ((slot->nodes[n].driver == 12 || slot->nodes[n].driver == 1) ? 3 : 0);
            } else {
                float best = 1.0e30f;
                slot->nodes[n].group = 2;
                for (int i = 0; i < PARTS; ++i) {
                    float dx = slot->nodes[n].pos.x - slot->parts[i].pos0.x;
                    float dy = slot->nodes[n].pos.y - slot->parts[i].pos0.y;
                    float dz = slot->nodes[n].pos.z - slot->parts[i].pos0.z;
                    float d2 = dx*dx + dy*dy + dz*dz;
                    if (d2 < best) { best = d2; slot->nodes[n].driver = (int8_t)i; }
                }
            }
        }
        return true;
    }

    // Floor height under one particle. Searches downward from just above the
    // particle so a roof or bridge above the body is not mistaken for floor.
    static float SampleGround(const V3 &p, float fallback)
    {
        bool found = false;
        float z = CWorld::FindGroundZFor3DCoord(p.x, p.y, p.z + 1.0f, &found);
        if (!found || z > p.z + 1.5f || z < p.z - 30.0f)
            return fallback;
        return z + kParticleRadius;
    }

    static void RefreshGround(RuntimeSlot *slot, bool all)
    {
        int count = all ? PARTS : GROUND_SAMPLES_PER_FRAME;
        for (int n = 0; n < count; ++n) {
            uint8_t i = all ? (uint8_t)n : slot->groundCursor;
            const V3 *p = slot->physics.GetPosition(i);
            if (p != nil)
                slot->ground[i] = SampleGround(*p, slot->ground[i]);
            if (!all)
                slot->groundCursor = (uint8_t)((slot->groundCursor + 1) % PARTS);
        }
    }

    static CPedRagdollImpact::HitClass ClassifyWeapon(eWeaponType method)
    {
        typedef CPedRagdollImpact I;
        switch (method) {
        case WEAPONTYPE_COLT45:
        case WEAPONTYPE_PYTHON:
            return I::HIT_PISTOL;
        case WEAPONTYPE_TEC9:
        case WEAPONTYPE_UZI:
        case WEAPONTYPE_SILENCED_INGRAM:
        case WEAPONTYPE_MP5:
        case WEAPONTYPE_UZI_DRIVEBY:
            return I::HIT_SMG;
        case WEAPONTYPE_SHOTGUN:
        case WEAPONTYPE_SPAS12_SHOTGUN:
        case WEAPONTYPE_STUBBY_SHOTGUN:
            return I::HIT_SHOTGUN;
        case WEAPONTYPE_M4:
        case WEAPONTYPE_RUGER:
            return I::HIT_RIFLE;
        case WEAPONTYPE_SNIPERRIFLE:
        case WEAPONTYPE_LASERSCOPE:
            return I::HIT_SNIPER;
        case WEAPONTYPE_M60:
        case WEAPONTYPE_MINIGUN:
        case WEAPONTYPE_HELICANNON:
            return I::HIT_HEAVY;
        case WEAPONTYPE_UNARMED:
        case WEAPONTYPE_BRASSKNUCKLE:
        case WEAPONTYPE_SCREWDRIVER:
        case WEAPONTYPE_KNIFE:
        case WEAPONTYPE_HAMMER:
        case WEAPONTYPE_CLEAVER:
        case WEAPONTYPE_NIGHTSTICK:
            return I::HIT_MELEE_LIGHT;
        case WEAPONTYPE_GOLFCLUB:
        case WEAPONTYPE_BASEBALLBAT:
        case WEAPONTYPE_MACHETE:
        case WEAPONTYPE_KATANA:
        case WEAPONTYPE_CHAINSAW:
            return I::HIT_MELEE_HEAVY;
        case WEAPONTYPE_GRENADE:
        case WEAPONTYPE_DETONATOR_GRENADE:
        case WEAPONTYPE_ROCKET:
        case WEAPONTYPE_ROCKETLAUNCHER:
        case WEAPONTYPE_EXPLOSION:
            return I::HIT_EXPLOSION;
        case WEAPONTYPE_RAMMEDBYCAR:
        case WEAPONTYPE_RUNOVERBYCAR:
            return I::HIT_VEHICLE;
        default:
            // fall, drowning, fire, molotov, teargas, ...: no extra shove.
            return I::HIT_NONE;
        }
    }

    // Applies the impulse to a live simulation.
    static void ApplyHitToSlot(RuntimeSlot *slot, const V3 &dirAway,
        CPedRagdollImpact::HitClass cls, float scale, int particle,
        float speedOverride)
    {
        const CPedRagdollImpact::Profile &p = CPedRagdollImpact::GetProfile(cls);
        V3 perp, body, boost;
        float horizontal = speedOverride > 0.0f ? speedOverride : p.horizontal * scale;
        float vertical = p.vertical * scale;
        if (cls == CPedRagdollImpact::HIT_NONE)
            return;

        // Blasts push along the full 3D direction; everything else along the
        // ground plane plus the profile's own upward component.
        body = MakeV3(dirAway.x * horizontal, dirAway.y * horizontal,
                      (cls == CPedRagdollImpact::HIT_EXPLOSION ? dirAway.z * horizontal * 0.5f : 0.0f) + vertical);
        slot->physics.AddImpulseAll(body);

        boost = MakeV3(dirAway.x * p.hitBoost * scale, dirAway.y * p.hitBoost * scale,
                       dirAway.z * p.hitBoost * scale);
        slot->physics.AddImpulse((uint8_t)particle, boost);

        if (p.tumble > 0.0f) {
            // Sideways kick on opposite hands/feet so the body spins.
            perp = MakeV3(-dirAway.y, dirAway.x, 0.0f);
            const uint8_t limbs[4] = { 4, 5, 8, 9 };
            for (int i = 0; i < 4; ++i) {
                float sign = (i & 1) ? -1.0f : 1.0f;
                V3 kick = MakeV3(perp.x * p.tumble * scale * sign,
                                 perp.y * p.tumble * scale * sign, 0.0f);
                slot->physics.AddImpulse(limbs[i], kick);
            }
        }
        ++stats.hitsApplied;
    }

    // ---- slot allocation: corpses stay ragdolls, so the pool is large; when it
    // is full the settled corpse farthest from the player is recycled.
    static RuntimeSlot *AllocSlot(void)
    {
        for (int i = 0; i < MAX_RAGDOLL_PEDS; ++i)
            if (!slots[i].used)
                return &slots[i];
        CPlayerPed *pl = FindPlayerPed();
        int best = -1;
        float bestD = -1.0f;
        for (int i = 0; i < MAX_RAGDOLL_PEDS; ++i) {
            float d = 0.0f;
            if (slots[i].knock || slots[i].ped == nil || !slots[i].physics.IsAsleep())
                continue;
            if (pl) {
                CVector dv = slots[i].ped->GetPosition() - pl->GetPosition();
                d = dv.MagnitudeSqr();
            }
            if (d > bestD) { bestD = d; best = i; }
        }
        if (best < 0)
            return nil;
        ReleaseSlot(&slots[best]);
        ++stats.fellBack;
        return &slots[best];
    }

    // Builds a simulation from the ped's current pose. knock = the ped is alive.
    static RuntimeSlot *StartSlot(CPed *ped, bool knock)
    {
        RuntimeSlot *slot = AllocSlot();
        if (slot == nil) {
            ++stats.refused;
            return nil; // all slots busy with active bodies: keep the game's behaviour
        }

    V3 pose[PARTS];
    float inverseMass[PARTS];
    CPedRagdollPhysics::Constraint constraints[RAGDOLL_EDGE_COUNT];
    if (!CPedRagdollSkeletonBridge::CapturePose(ped, pose, PARTS)) {
        ++stats.refused; return nil;
    }
    if (!CaptureBaseBonePose(ped, slot, pose)) {
        ++stats.refused; return nil;
    }

    // Heavier torso, lighter limbs: limbs trail the body instead of
    // dragging it (inverse mass: small = heavy).
    for (int i = 0; i < PARTS; ++i)
        inverseMass[i] = 1.0f;
    inverseMass[0] = 0.4f;   // torso
    inverseMass[12] = 0.6f;  // neck

    for (int i = 0; i < (int)RAGDOLL_EDGE_COUNT; ++i) {
        const V3 &a = pose[kRagdollEdgeA[i]];
        const V3 &b = pose[kRagdollEdgeB[i]];
        float x = b.x - a.x, y = b.y - a.y, z = b.z - a.z;
        constraints[i].a = kRagdollEdgeA[i];
        constraints[i].b = kRagdollEdgeB[i];
        constraints[i].restLength = sqrtf(x*x + y*y + z*z);
        constraints[i].stiffness = 0.85f;
    }

    if (!slot->physics.Initialise(pose, inverseMass, PARTS, constraints,
            RAGDOLL_EDGE_COUNT)) {
        ++stats.refused; return nil;
    }

    // Joint limits + limb collision. Body size scales the collision radii.
    {
        float height = pose[1].z - (pose[8].z < pose[9].z ? pose[8].z : pose[9].z);
        float scale = height / 1.7f;
        if (scale < 0.8f) scale = 0.8f;
        if (scale > 1.25f) scale = 1.25f;
        const CVector &fwd = ped->GetForward();
        V3 facing = MakeV3(fwd.x, fwd.y, 0.0f);
        slot->physics.SetupBody(kRagdollHinges, RAGDOLL_HINGE_COUNT,
                                kRagdollBalls, RAGDOLL_BALL_COUNT,
                                kRagdollCapsules, RAGDOLL_CAPSULE_COUNT,
                                kRagdollPairs, RAGDOLL_PAIR_COUNT, facing, scale);
    }

    // Body frames at the start pose: the torso and pelvis bones follow these.
    for (int f = 0; f < 2; ++f) {
        V3 r, u, fw;
        slot->frameOk[f] = slot->physics.GetFrame((uint8_t)f, &r, &u, &fw);
        if (slot->frameOk[f]) {
            slot->frameBase[f].right = r;
            slot->frameBase[f].up = u;
            slot->frameBase[f].at = fw;
        }
    }
    slot->anchorBase[0] = pose[0];
    slot->anchorBase[1] = MakeV3((pose[6].x + pose[7].x) * 0.5f, (pose[6].y + pose[7].y) * 0.5f,
                                 (pose[6].z + pose[7].z) * 0.5f);
    // Waist blend: a bone's height along the spine decides how much it follows the
    // chest instead of the pelvis, so the skin twists smoothly through the waist
    // instead of switching frames at one bone.
    {
        V3 axis = MakeV3(pose[12].x - slot->anchorBase[1].x, pose[12].y - slot->anchorBase[1].y,
                         pose[12].z - slot->anchorBase[1].z);
        float len = sqrtf(axis.x*axis.x + axis.y*axis.y + axis.z*axis.z);
        if (len > 0.05f) {
            axis.x /= len; axis.y /= len; axis.z /= len;
            for (int n = 0; n < slot->nodeCount; ++n) {
                float t;
                if (slot->nodes[n].group != 1 && slot->nodes[n].group != 2)
                    continue;
                t = ((slot->nodes[n].pos.x - slot->anchorBase[1].x) * axis.x +
                     (slot->nodes[n].pos.y - slot->anchorBase[1].y) * axis.y +
                     (slot->nodes[n].pos.z - slot->anchorBase[1].z) * axis.z) / len;
                t = (t - 0.12f) / 0.5f;
                slot->nodes[n].w = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
            }
        }
    }

    // Ground: lowest foot as the fallback, then real collision samples.
    {
        float lowest = pose[8].z < pose[9].z ? pose[8].z : pose[9].z;
        slot->fallbackGround = lowest;
        for (int i = 0; i < PARTS; ++i)
            slot->ground[i] = lowest;
        slot->groundCursor = 0;
        RefreshGround(slot, true);
    }

    // Follow offset: where the ped entity sits relative to the torso.
    slot->followOffsetX = ped->GetPosition().x - pose[0].x;
    slot->followOffsetY = ped->GetPosition().y - pose[0].y;

    // Inherit the ped's own motion (running, falling, thrown by a blast).
    {
        V3 v = MakeV3(ped->m_vecMoveSpeed.x * 50.0f, ped->m_vecMoveSpeed.y * 50.0f,
                      ped->m_vecMoveSpeed.z * 50.0f);
        float l = sqrtf(v.x*v.x + v.y*v.y + v.z*v.z);
        if (l > kMaxInheritedSpeed) {
            float k = kMaxInheritedSpeed / l;
            v.x *= k; v.y *= k; v.z *= k;
        }
        slot->physics.SetVelocity(v);
    }

    slot->ped = ped;
        slot->used = true;
        slot->knock = knock;
        slot->startMs = CTimer::GetTimeInMilliseconds();
        slot->calmSinceMs = 0;
        slot->fallAnim = 0;
        ++stats.started;
        return slot;
    }

    // ---- knock-down: a living ped hit by a vehicle / weapon / blast ----
    struct Cooldown { CPed *ped; uint32 readyMs; };
    static Cooldown cooldowns[16];
    static int cooldownCursor;

    static bool KnockReady(CPed *ped, uint32 now)
    {
        for (int i = 0; i < 16; ++i)
            if (cooldowns[i].ped == ped && now < cooldowns[i].readyMs)
                return false;
        return true;
    }
    static void SetCooldown(CPed *ped, uint32 readyMs)
    {
        for (int i = 0; i < 16; ++i)
            if (cooldowns[i].ped == ped) { cooldowns[i].readyMs = readyMs; return; }
        cooldowns[cooldownCursor].ped = ped;
        cooldowns[cooldownCursor].readyMs = readyMs;
        cooldownCursor = (cooldownCursor + 1) % 16;
    }

    static bool KnockAllowedFor(CPedRagdollImpact::HitClass c)
    {
        // vehicles, blasts and every gun; heavy melee. Not fire, not fists / knives
        // (those keep the game's normal fight reactions).
        return c != CPedRagdollImpact::HIT_NONE && c != CPedRagdollImpact::HIT_FLAME &&
               c != CPedRagdollImpact::HIT_MELEE_LIGHT;
    }

    static void TryKnockdown(CPed *ped)
    {
        uint32 now = CTimer::GetTimeInMilliseconds();
        RuntimeSlot *slot;
        PendingHit *pd = FindPending(ped);
        if (!kKnockdownEnabled || !PendingFresh(pd))
            return;
        if (!KnockAllowedFor(pd->cls))
            return;
        if (ped->DyingOrDead() || ped->bInVehicle || ped->bIsInWater || ped->bIsDrowning || ped->m_attachedTo)
            return;
        switch (ped->m_nPedState) {
        case PED_DRIVING: case PED_ENTER_CAR: case PED_CARJACK: case PED_EXIT_CAR:
        case PED_ARRESTED: case PED_DIE: case PED_DEAD:
            return;
        default:
            break;
        }
        if (!KnockReady(ped, now))
            return;
        if (ped->m_nPedState != PED_FALL) {
            ped->SetFall(1500, ANIM_STD_HIGHIMPACT_BACK, true);
            if (ped->m_nPedState != PED_FALL)
                return;     // the game refused the fall (busy, attached...)
        }
        slot = StartSlot(ped, true);
        if (slot == nil)
            return;
        slot->fallAnim = ANIM_STD_HIGHIMPACT_BACK;
        ++stats.knocked;
        ApplyHitToSlot(slot, pd->dirAway, pd->cls, pd->scale,
                       pd->particle, pd->speedOverride);
        pd->ped = nil;
    }

    // The body has settled: put the ped back under the game's control. The game
    // plays its get-up animation from the lying pose, so the ped is turned to
    // match how the body lies and the front / back get-up is picked accordingly.
    static void RecoverKnock(CPed *ped, RuntimeSlot *slot, uint32 now)
    {
        const V3 *head = slot->physics.GetPosition(1);
        const V3 *footL = slot->physics.GetPosition(8);
        const V3 *footR = slot->physics.GetPosition(9);
        const V3 *torso = slot->physics.GetPosition(0);
        V3 r, u, f;
        bool faceDown = false;
        if (slot->physics.GetFrame(0, &r, &u, &f))
            faceDown = f.z < 0.0f;     // chest frame forward = the front of the body
        if (head && footL && footR && torso) {
            // lying on the back: feet point the way the ped faces; on the front: the head does
            float hx = (footL->x + footR->x) * 0.5f - head->x;
            float hy = (footL->y + footR->y) * 0.5f - head->y;
            float fx = faceDown ? -hx : hx, fy = faceDown ? -hy : hy;
            if (fx*fx + fy*fy > 0.01f) {
                float h = atan2f(-fx, fy);
                ped->m_fRotationCur = h;
                ped->m_fRotationDest = h;
                ped->SetHeading(h);
            }
            float dx = torso->x - ped->GetPosition().x, dy = torso->y - ped->GetPosition().y;
            if (dx*dx + dy*dy > 0.16f)
                ped->Teleport(CVector(torso->x, torso->y, ped->GetPosition().z));
        }
        CAnimBlendAssociation *assoc = RpAnimBlendClumpGetAssociation(ped->GetClump(), (AnimationId)slot->fallAnim);
        if (assoc) {
            if (faceDown) assoc->flags |= ASSOC_FRONTAL;
            else          assoc->flags &= ~ASSOC_FRONTAL;
        }
        ped->m_vecMoveSpeed = CVector(0.0f, 0.0f, 0.0f);
        ped->m_getUpTimer = now;        // the game's Fall() now starts its get-up
        SetCooldown(ped, now + (ped->IsPlayer() ? kKnockCooldownPlayerMs : kKnockCooldownNpcMs));
        ReleaseSlot(slot);
    }
}

void
CPedRagdollRuntime::Start(CPed *ped, int dieAnim)
{
    RuntimeSlot *slot;
    if (ped == nil)
        return;

    // A knocked-down ped that dies keeps the same ragdoll and becomes a corpse.
    slot = FindSlot(ped);
    if (slot != nil) {
        slot->knock = false;
        PendingHit *pd = FindPending(ped);
        if (PendingFresh(pd)) {
            slot->physics.Wake();
            ApplyHitToSlot(slot, pd->dirAway, pd->cls, pd->scale,
                           pd->particle, pd->speedOverride);
        }
        if (pd) pd->ped = nil;
        return;
    }

    // --- Milestone 9 safety rules: keep the original death behaviour. ---
    // In a vehicle / entering one: the seated pose is not a standing ragdoll.
    if (ped->bInVehicle || ped->m_nPedState == PED_DRIVING ||
        ped->m_nPedState == PED_ENTER_CAR || ped->m_nPedState == PED_CARJACK ||
        ped->m_nPedState == PED_EXIT_CAR) {
        ++stats.refused; return;
    }
    // Drowning / in water: the game plays a dedicated drown animation.
    if (dieAnim == ANIM_STD_DROWN || ped->bIsInWater || ped->bIsDrowning) {
        ++stats.refused; return;
    }
    // ANIM_STD_NUM is the game's "no animation" death used in vehicles.
    if (dieAnim == ANIM_STD_NUM && ped->m_nPedState != PED_FALL) {
        ++stats.refused; return;
    }

    slot = StartSlot(ped, false);
    if (slot == nil)
        return;

    // Consume the hit that killed this ped (if it arrived this/last frame).
    {
        PendingHit *pd = FindPending(ped);
        if (PendingFresh(pd))
            ApplyHitToSlot(slot, pd->dirAway, pd->cls, pd->scale,
                           pd->particle, pd->speedOverride);
        if (pd) pd->ped = nil;
    }
}

void
CPedRagdollRuntime::Update(CPed *ped, float dt)
{
    RuntimeSlot *slot = FindSlot(ped);
    uint32 now;
    bool dead;
    if (slot == nil) {
        // a living ped that was just hit by a car / weapon / blast: knock it down
        if (FindPending(ped))
            TryKnockdown(ped);
        slot = FindSlot(ped);
        if (slot == nil)
            return;
    }
    if (dt <= 0.0f)
        return;

    now = CTimer::GetTimeInMilliseconds();
    dead = ped->DyingOrDead();

    if (slot->knock) {
        if (dead) {
            slot->knock = false;            // died while down: the body stays a ragdoll
        } else if (ped->bIsInWater || ped->bInVehicle || ped->m_nPedState != PED_FALL ||
                   !slot->physics.IsHealthy()) {
            ReleaseSlot(slot);              // the game took over (arrested, water, ...)
            return;
        } else {
            // hold the game's fall state while the body is simulated
            ped->m_getUpTimer = UINT32_MAX;
            ped->bFallenDown = true;
        }
    }
    if (!slot->knock && (!dead || !slot->physics.IsHealthy())) {
        // Tommy resurrected / ped state reset by a script, or bad numbers:
        // hand control back. (Corpses stay ragdolls, also in water.)
        if (dead)
            ++stats.fellBack;
        ReleaseSlot(slot);
        return;
    }

    if (!slot->physics.IsAsleep()) {
        CPedRagdollPhysics::StepParams params;
        int awake = 0;
        for (int i = 0; i < MAX_RAGDOLL_PEDS; ++i)
            if (slots[i].used && !slots[i].physics.IsAsleep())
                ++awake;

        RefreshGround(slot, false);
        params.gravityZ = -9.81f;
        params.groundFriction = 0.82f;
        params.airDamping = 0.995f;
        params.maxSpeed = 45.0f;
        // PSP CPU budget: fewer constraint passes when many bodies are awake.
        params.iterations = awake > 6 ? 2 : (awake > 3 ? 3 : 4);
        slot->physics.Step(dt, slot->ground, params);
    }

    // Keep the ped entity near its body so culling, the camera (Tommy),
    // targeting and pickups do not stay behind where the ped died.
    if (!slot->physics.IsAsleep() ||
        ((CTimer::GetFrameCounter() + (uint32)(uintptr_t)ped) % 32) == 0) {
        if ((CTimer::GetFrameCounter() % FOLLOW_INTERVAL_FRAMES) == 0) {
            const V3 *torso = slot->physics.GetPosition(0);
            if (torso != nil) {
                float wantX = torso->x + slot->followOffsetX;
                float wantY = torso->y + slot->followOffsetY;
                float dx = wantX - ped->GetPosition().x;
                float dy = wantY - ped->GetPosition().y;
                if (dx*dx + dy*dy > kFollowDistance * kFollowDistance)
                    ped->Teleport(CVector(wantX, wantY, ped->GetPosition().z));
            }
        }
    }

    if (slot->knock) {
        if (slot->physics.IsAsleep()) {
            if (slot->calmSinceMs == 0)
                slot->calmSinceMs = now;
        } else
            slot->calmSinceMs = 0;
        if ((now - slot->startMs >= kKnockMinMs && slot->calmSinceMs != 0) ||
            now - slot->startMs >= kKnockMaxMs)
            RecoverKnock(ped, slot, now);
    }
}

void
CPedRagdollRuntime::ApplyPose(CPed *ped)
{
    RuntimeSlot *slot = FindSlot(ped);
    RpHAnimHierarchy *hier;
    RwMatrix *matrices;
    float rot[PARTS][9];
    V3 newPos[PARTS];
    V3 curDir[PARTS];
    bool ok[PARTS];
    CPedRagdollJointFrames::Basis curFrame[2];
    V3 anchorCur[2];
    bool curOk[2];
    if (slot == nil || ped == nil || ped->GetClump() == nil)
        return;
    hier = GetAnimHierarchyFromSkinClump(ped->GetClump());
    if (hier == nil ||
        (hier->flags & rpHANIMHIERARCHYLOCALSPACEMATRICES) ||
        hier->numNodes != slot->nodeCount)
        return;
    matrices = RpHAnimHierarchyGetMatrixArray(hier);
    if (matrices == nil)
        return;

    // One twist-free rotation per driven part: original segment direction ->
    // simulated segment direction.
    for (int i = 0; i < PARTS; ++i) {
        const V3 *joint = slot->physics.GetPosition((uint8_t)i);
        const V3 *segA = slot->physics.GetPosition(renderSegA[i]);
        const V3 *segB = slot->physics.GetPosition(renderSegB[i]);
        V3 d;
        ok[i] = false;
        if (joint == nil || segA == nil || segB == nil || !slot->parts[i].valid)
            continue;
        d = MakeV3(segB->x - segA->x, segB->y - segA->y, segB->z - segA->z);
        if (!Normalise(&d))
            continue;
        CPedRagdollJointFrames::ShortestArc(slot->parts[i].dir0, d, rot[i]);
        curDir[i] = d;
        newPos[i] = *joint;
        ok[i] = true;
    }

    // Chest (0) and pelvis (1): full 3-axis frames, so the waist keeps its twist.
    {
        const V3 *p0 = slot->physics.GetPosition(0);
        const V3 *p6 = slot->physics.GetPosition(6);
        const V3 *p7 = slot->physics.GetPosition(7);
        for (int g = 0; g < 2; ++g) {
            V3 r, u, f;
            curOk[g] = slot->frameOk[g] && slot->physics.GetFrame((uint8_t)g, &r, &u, &f);
            if (curOk[g]) {
                curFrame[g].right = r;
                curFrame[g].up = u;
                curFrame[g].at = f;
            }
        }
        if (p0 == nil || p6 == nil || p7 == nil) {
            curOk[0] = curOk[1] = false;
        } else {
            anchorCur[0] = *p0;
            anchorCur[1] = MakeV3((p6->x + p7->x) * 0.5f, (p6->y + p7->y) * 0.5f, (p6->z + p7->z) * 0.5f);
        }
    }

    for (int n = 0; n < slot->nodeCount; ++n) {
        const NodeBase &nb = slot->nodes[n];
        int d = nb.driver;
        V3 right, up, at, pos;
        bool done = false;
        if ((nb.group == 1 || nb.group == 2) && (curOk[0] || curOk[1])) {
            // waist / spine / clavicles: blend the pelvis frame and the chest frame
            V3 R[2], U[2], A[2], P[2];
            for (int k = 0; k < 2; ++k) {
                if (!curOk[k]) continue;
                R[k] = CPedRagdollJointFrames::TransferByBasis(nb.right, slot->frameBase[k], curFrame[k]);
                U[k] = CPedRagdollJointFrames::TransferByBasis(nb.up, slot->frameBase[k], curFrame[k]);
                A[k] = CPedRagdollJointFrames::TransferByBasis(nb.at, slot->frameBase[k], curFrame[k]);
                V3 off = MakeV3(nb.pos.x - slot->anchorBase[k].x, nb.pos.y - slot->anchorBase[k].y,
                                nb.pos.z - slot->anchorBase[k].z);
                off = CPedRagdollJointFrames::TransferByBasis(off, slot->frameBase[k], curFrame[k]);
                P[k] = MakeV3(anchorCur[k].x + off.x, anchorCur[k].y + off.y, anchorCur[k].z + off.z);
            }
            if (curOk[0] && curOk[1]) {
                float w = nb.w, v = 1.0f - w;
                right = BlendKeepLength(R[1], R[0], w, nb.right);
                up = BlendKeepLength(U[1], U[0], w, nb.up);
                at = BlendKeepLength(A[1], A[0], w, nb.at);
                pos = MakeV3(P[1].x * v + P[0].x * w, P[1].y * v + P[0].y * w, P[1].z * v + P[0].z * w);
            } else {
                int k = curOk[0] ? 0 : 1;
                right = R[k]; up = U[k]; at = A[k]; pos = P[k];
            }
            done = true;
        } else if (nb.group == 3 && curOk[0] && d >= 0 && ok[d]) {
            // neck and head: the chest frame carries the twist, then the neck->head
            // tilt of the simulation is added on top
            float E[9];
            V3 tdir = CPedRagdollJointFrames::TransferByBasis(slot->parts[d].dir0, slot->frameBase[0], curFrame[0]);
            CPedRagdollJointFrames::ShortestArc(tdir, curDir[d], E);
            right = HeadXf(E, nb.right, slot->frameBase[0], curFrame[0]);
            up = HeadXf(E, nb.up, slot->frameBase[0], curFrame[0]);
            at = HeadXf(E, nb.at, slot->frameBase[0], curFrame[0]);
            if (nb.driven) {
                pos = newPos[d];
            } else {
                V3 off = MakeV3(nb.pos.x - slot->parts[d].pos0.x, nb.pos.y - slot->parts[d].pos0.y,
                                nb.pos.z - slot->parts[d].pos0.z);
                off = HeadXf(E, off, slot->frameBase[0], curFrame[0]);
                pos = MakeV3(newPos[d].x + off.x, newPos[d].y + off.y, newPos[d].z + off.z);
            }
            done = true;
        }
        if (!done) {
            if (d < 0 || !ok[d])
                continue;
            right = CPedRagdollJointFrames::Rotate(rot[d], nb.right);
            up = CPedRagdollJointFrames::Rotate(rot[d], nb.up);
            at = CPedRagdollJointFrames::Rotate(rot[d], nb.at);
            if (nb.driven) {
                pos = newPos[d];
            } else {
                // Rigidly carry the bone with its driver.
                V3 off = MakeV3(nb.pos.x - slot->parts[d].pos0.x,
                                nb.pos.y - slot->parts[d].pos0.y,
                                nb.pos.z - slot->parts[d].pos0.z);
                off = CPedRagdollJointFrames::Rotate(rot[d], off);
                pos = MakeV3(newPos[d].x + off.x, newPos[d].y + off.y, newPos[d].z + off.z);
            }
        }
        ToRwV3d(&matrices[n].right, right);
        ToRwV3d(&matrices[n].up, up);
        ToRwV3d(&matrices[n].at, at);
        ToRwV3d(&matrices[n].pos, pos);
    }
}

void
CPedRagdollRuntime::Stop(CPed *ped)
{
    RuntimeSlot *slot = FindSlot(ped);
    {
        PendingHit *pd = FindPending(ped);
        if (pd) pd->ped = nil;
    }
    if (slot == nil)
        return;
    ReleaseSlot(slot);
}

bool
CPedRagdollRuntime::IsActive(CPed *ped)
{
    return FindSlot(ped) != nil;
}

void
CPedRagdollRuntime::OnDamage(CPed *victim, CEntity *source, eWeaponType method,
                             float damage, int pedPiece, unsigned char localDir)
{
    typedef CPedRagdollImpact I;
    I::HitClass cls = ClassifyWeapon(method);
    RuntimeSlot *slot;
    V3 dir = { 0.0f, 0.0f, 0.0f };
    float speedOverride = 0.0f;
    bool haveDir = false;

    if (victim == nil || cls == I::HIT_NONE)
        return;

    // The explosion hook in World.cpp already stored better data (blast
    // origin). Do not overwrite it with the generic InflictDamage call.
    if (cls == I::HIT_EXPLOSION && PendingFresh(FindPending(victim)) &&
        FindPending(victim)->cls == I::HIT_EXPLOSION)
        return;

    if (source != nil && source != (CEntity*)victim) {
        if (source->IsVehicle() && cls == I::HIT_VEHICLE) {
            CVehicle *veh = (CVehicle*)source;
            float sx = veh->m_vecMoveSpeed.x, sy = veh->m_vecMoveSpeed.y;
            float sp = sqrtf(sx*sx + sy*sy);
            if (sp > 0.001f) {
                dir = MakeV3(sx / sp, sy / sp, 0.0f);
                haveDir = true;
                // original car-speed transfer (0.9 x speed, 2.5..25 m/s), then scaled
                // once by the vehicle impact factor (RagdollImpact.h, 0.5 = half)
                speedOverride = sp * 50.0f * 0.9f;
                if (speedOverride < 2.5f) speedOverride = 2.5f;
                if (speedOverride > 25.0f) speedOverride = 25.0f;
                speedOverride *= I::VehicleImpactScale();
            }
        }
        if (!haveDir) {
            dir = MakeV3(victim->GetPosition().x - source->GetPosition().x,
                         victim->GetPosition().y - source->GetPosition().y, 0.0f);
            haveDir = Normalise(&dir);
        }
    }
    if (!haveDir) {
        // No attacker: use the game's local direction. It is the direction the
        // blow travelled relative to the ped's facing: 0 forward, 1 left,
        // 2 backward, 3 right.
        const CVector &f = victim->GetForward();
        const CVector &r = victim->GetRight();
        switch (localDir & 3) {
        case 0: dir = MakeV3(f.x, f.y, 0.0f); break;
        case 1: dir = MakeV3(-r.x, -r.y, 0.0f); break;
        case 2: dir = MakeV3(-f.x, -f.y, 0.0f); break;
        default: dir = MakeV3(r.x, r.y, 0.0f); break;
        }
        if (!Normalise(&dir))
            return;
    }

    slot = FindSlot(victim);
    if (slot != nil) {
        // Corpse already simulating: shoot / kick it around (reduced).
        slot->physics.Wake();
        ApplyHitToSlot(slot, dir, cls, I::Scale(cls, damage, 1.0f) * 0.7f,
                       I::ParticleForPiece(pedPiece), speedOverride);
        return;
    }

    {
        PendingHit *pd = NewPending(victim);
        pd->frame = CTimer::GetFrameCounter();
        pd->dirAway = dir;
        pd->cls = cls;
        pd->scale = I::Scale(cls, damage, 1.0f);
        pd->particle = I::ParticleForPiece(pedPiece);
        pd->speedOverride = speedOverride;
    }
}

void
CPedRagdollRuntime::OnExplosion(CPed *victim, const CVector &origin, float strength01)
{
    typedef CPedRagdollImpact I;
    V3 dir;
    RuntimeSlot *slot;
    if (victim == nil)
        return;
    dir = MakeV3(victim->GetPosition().x - origin.x,
                 victim->GetPosition().y - origin.y,
                 victim->GetPosition().z - origin.z);
    if (!Normalise(&dir))
        dir = MakeV3(0.0f, 0.0f, 1.0f);
    // A body next to the blast should leave the ground, not be pushed into it.
    if (dir.z < 0.35f) {
        dir.z = 0.35f;
        Normalise(&dir);
    }

    slot = FindSlot(victim);
    if (slot != nil) {
        slot->physics.Wake();
        ApplyHitToSlot(slot, dir, I::HIT_EXPLOSION,
                       I::Scale(I::HIT_EXPLOSION, 0.0f, strength01), 0, 0.0f);
        return;
    }
    {
        PendingHit *pd = NewPending(victim);
        pd->frame = CTimer::GetFrameCounter();
        pd->dirAway = dir;
        pd->cls = I::HIT_EXPLOSION;
        pd->scale = I::Scale(I::HIT_EXPLOSION, 0.0f, strength01);
        pd->particle = 0;
        pd->speedOverride = 0.0f;
    }
}

void
CPedRagdollRuntime::GetStats(Stats *out)
{
    if (out == nil)
        return;
    *out = stats;
    out->active = 0;
    out->asleep = 0;
    for (int i = 0; i < MAX_RAGDOLL_PEDS; ++i) {
        if (slots[i].used) {
            ++out->active;
            if (slots[i].physics.IsAsleep())
                ++out->asleep;
        }
    }
}
