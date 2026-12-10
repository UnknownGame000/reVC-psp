#ifndef REVC_RAGDOLL_RUNTIME_H
#define REVC_RAGDOLL_RUNTIME_H

#include "WeaponType.h"

class CPed;
class CEntity;
class CVector;

// Owns a bounded pool of ragdoll simulations (Tommy and NPCs use the same
// path). Milestone 8 adds bullet / melee / explosion / vehicle impulses;
// milestone 9 adds the gameplay safety rules (vehicles, water, respawn,
// ground sampling, entity follow, sleep, automatic fallback).
// v5: a LIVING ped hit by a vehicle, a gun or a blast is knocked down into a
// ragdoll (PED_FALL is held), then the game's own get-up takes over. Dead peds
// stay ragdolls; the pool holds 32 bodies and recycles the farthest settled one.
class CPedRagdollRuntime
{
public:
    // dieAnim is the AnimationId passed to CPed::SetDie (as int so this
    // header needs no animation headers). Water/vehicle deaths are skipped.
    static void Start(CPed *ped, int dieAnim);
    static void Update(CPed *ped, float dt);
    // Overlay the simulated world-space pose after UpdateRpHAnim() in PreRender.
    static void ApplyPose(CPed *ped);
    static void Stop(CPed *ped);
    static bool IsActive(CPed *ped);

    // Milestone 8 hooks.
    // Called at the top of CPed::InflictDamage (bullets, melee, car hits...).
    static void OnDamage(CPed *victim, CEntity *source, eWeaponType method,
                         float damage, int pedPiece, unsigned char localDir);
    // Called from CWorld::TriggerExplosion right before the ped is damaged.
    // strength01 is the game's own distance falloff (0..1).
    static void OnExplosion(CPed *victim, const CVector &origin, float strength01);

    // Milestone 9 diagnostics (cheap; for an on-screen debug line if wanted).
    struct Stats {
        int active;        // slots in use
        int asleep;        // settled bodies
        int started;       // total ragdolls started this session
        int refused;       // deaths that kept the normal animation
        int fellBack;      // ragdolls aborted (bad data / water / respawn)
        int hitsApplied;   // impulses applied
        int knocked;       // living peds knocked down into a ragdoll (and later got up)
    };
    static void GetStats(Stats *out);
};

#endif
