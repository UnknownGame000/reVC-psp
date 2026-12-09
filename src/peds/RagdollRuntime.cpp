#include "common.h"
#include "Ped.h"
#include "Vehicle.h"
#include "World.h"
#include "Timer.h"
#include "RagdollPhysics.h"
#include "RagdollSkeletonBridge.h"
#include "RagdollJointFrames.h"
#include "RagdollImpact.h"
#include "RagdollBody.h"
#include "RwHelper.h"
#include "RagdollRuntime.h"
#include <math.h>

namespace {
    typedef CPedRagdollPhysics::Vec3 V3;

    enum {
        MAX_RAGDOLL_PEDS = 12,
        PARTS = CPedRagdollSkeletonBridge::PART_COUNT,
        GROUND_SAMPLES_PER_FRAME = 4,
        FOLLOW_INTERVAL_FRAMES = 4
    };
    const float kPendingMaxAgeFrames = 2.0f;
    const float kParticleRadius = 0.12f;   // rest height of a limb above floor
    const float kFollowDistance = 1.5f;    // entity is moved after this drift
    const float kMaxInheritedSpeed = 30.0f;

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
        RuntimeSlot() : ped(nil), nodeCount(0), fallbackGround(0.0f), followOffsetX(0.0f),
                        followOffsetY(0.0f), groundCursor(0), used(false) {}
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
    static PendingHit pending;
    static CPedRagdollRuntime::Stats stats;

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

        // Every other bone rides on the nearest driven bone (by position).
        for (int n = 0; n < slot->nodeCount; ++n) {
            float best = 1.0e30f;
            if (slot->nodes[n].driven)
                continue;
            for (int i = 0; i < PARTS; ++i) {
                float dx = slot->nodes[n].pos.x - slot->parts[i].pos0.x;
                float dy = slot->nodes[n].pos.y - slot->parts[i].pos0.y;
                float dz = slot->nodes[n].pos.z - slot->parts[i].pos0.z;
                float d2 = dx*dx + dy*dy + dz*dz;
                if (d2 < best) { best = d2; slot->nodes[n].driver = (int8_t)i; }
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
}

void
CPedRagdollRuntime::Start(CPed *ped, int dieAnim)
{
    if (ped == nil || FindSlot(ped) != nil)
        return;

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
    // ANIM_STD_NUM is also used as a neutral capture request for a live-hit
    // ragdoll. The caller has already excluded vehicle/water cases above.

    RuntimeSlot *slot = nil;
    for (int i = 0; i < MAX_RAGDOLL_PEDS; ++i) {
        if (!slots[i].used) { slot = &slots[i]; break; }
    }
    if (slot == nil) {
        ++stats.refused;
        return; // Bounded pool: leave the original game death behaviour intact.
    }

    V3 pose[PARTS];
    float inverseMass[PARTS];
    CPedRagdollPhysics::Constraint constraints[RAGDOLL_EDGE_COUNT];
    if (!CPedRagdollSkeletonBridge::CapturePose(ped, pose, PARTS)) {
        ++stats.refused; return;
    }
    if (!CaptureBaseBonePose(ped, slot, pose)) {
        ++stats.refused; return;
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
        ++stats.refused; return;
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
    ++stats.started;

    // Consume the hit that killed this ped (if it arrived this/last frame).
    if (pending.ped == ped &&
        (float)(CTimer::GetFrameCounter() - pending.frame) <= kPendingMaxAgeFrames) {
        ApplyHitToSlot(slot, pending.dirAway, pending.cls, pending.scale,
                       pending.particle, pending.speedOverride);
    }
    pending.ped = nil;
}

void
CPedRagdollRuntime::Update(CPed *ped, float dt)
{
    RuntimeSlot *slot = FindSlot(ped);
    if (slot == nil || dt <= 0.0f)
        return;

    // Fatal peds stay in ragdoll. A living ped keeps simulating until the
    // body settles, then the physics slot is released and the game's own
    // get-up state machine takes over. PED_DIE is the decisive fatal marker:
    // InflictDamage can start the ragdoll before it subtracts health.
    if (ped->bIsInWater || !slot->physics.IsHealthy()) {
        ++stats.fellBack;
        ReleaseSlot(slot);
        return;
    }
    if (ped->m_nPedState != PED_DIE && slot->physics.IsAsleep()) {
        ReleaseSlot(slot);
        if (ped->m_fHealth > 0.0f && !ped->bIsInWater)
            ped->SetGetUp();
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
}

void
CPedRagdollRuntime::ApplyPose(CPed *ped)
{
    RuntimeSlot *slot = FindSlot(ped);
    RpHAnimHierarchy *hier;
    RwMatrix *matrices;
    float rot[PARTS][9];
    V3 newPos[PARTS];
    bool ok[PARTS];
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
        newPos[i] = *joint;
        ok[i] = true;
    }

    for (int n = 0; n < slot->nodeCount; ++n) {
        const NodeBase &nb = slot->nodes[n];
        int d = nb.driver;
        V3 right, up, at, pos;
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
    if (pending.ped == ped)
        pending.ped = nil;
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
    if (cls == I::HIT_EXPLOSION && pending.ped == victim &&
        (float)(CTimer::GetFrameCounter() - pending.frame) <= kPendingMaxAgeFrames &&
        pending.cls == I::HIT_EXPLOSION)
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

    pending.ped = victim;
    pending.frame = CTimer::GetFrameCounter();
    pending.dirAway = dir;
    pending.cls = cls;
    pending.scale = I::Scale(cls, damage, 1.0f);
    pending.particle = I::ParticleForPiece(pedPiece);
    pending.speedOverride = speedOverride;

    // Start before InflictDamage subtracts health. If this hit is fatal,
    // SetDie changes the state to PED_DIE later in the same call and Update
    // will keep the corpse ragdolled. Otherwise the body can recover.
    Start(victim, ANIM_STD_NUM);
    slot = FindSlot(victim);
    if (slot != nil && pending.ped == victim) {
        ApplyHitToSlot(slot, pending.dirAway, pending.cls, pending.scale,
                       pending.particle, pending.speedOverride);
        pending.ped = nil;
        if (victim->m_fHealth > 0.0f && victim->m_nPedState != PED_DIE)
            victim->SetPedState(PED_FALL);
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
    pending.ped = victim;
    pending.frame = CTimer::GetFrameCounter();
    pending.dirAway = dir;
    pending.cls = I::HIT_EXPLOSION;
    pending.scale = I::Scale(I::HIT_EXPLOSION, 0.0f, strength01);
    pending.particle = 0;
    pending.speedOverride = 0.0f;
    Start(victim, ANIM_STD_NUM);
    slot = FindSlot(victim);
    if (slot != nil && pending.ped == victim) {
        ApplyHitToSlot(slot, pending.dirAway, pending.cls, pending.scale,
                       pending.particle, pending.speedOverride);
        pending.ped = nil;
        if (victim->m_fHealth > 0.0f && victim->m_nPedState != PED_DIE)
            victim->SetPedState(PED_FALL);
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
