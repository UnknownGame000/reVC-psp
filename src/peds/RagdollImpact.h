#ifndef REVC_RAGDOLL_IMPACT_H
#define REVC_RAGDOLL_IMPACT_H

// Milestone 8: pure-math hit tuning. No game headers, so it can be unit
// tested on a PC. The runtime maps eWeaponType -> HitClass and a ped piece
// -> physics particle, then asks this module how hard to push.
class CPedRagdollImpact
{
public:
    enum HitClass {
        HIT_NONE = 0,
        HIT_PISTOL,
        HIT_SMG,
        HIT_SHOTGUN,
        HIT_RIFLE,
        HIT_SNIPER,
        HIT_HEAVY,       // M60 / minigun
        HIT_MELEE_LIGHT, // fists, knife, screwdriver, hammer ...
        HIT_MELEE_HEAVY, // bat, golf club, machete, katana, chainsaw
        HIT_EXPLOSION,   // grenade, rocket, explosion
        HIT_VEHICLE,     // rammed / run over
        HIT_FLAME,       // burning: no shove
        HIT_CLASS_COUNT
    };

    struct Profile {
        float horizontal; // m/s along the "away from source" direction
        float vertical;   // m/s upward
        float hitBoost;   // extra m/s on the struck body part only
        float tumble;     // m/s sideways on hands/feet (spin)
    };

    // Vehicle hits = ORIGINAL strength x this factor (0.5 = half). Change here to tune.
    static float VehicleImpactScale(void) { return 0.5f; }

    static const Profile &GetProfile(HitClass cls);

    // damage is only used to scale gunfire a little (clamped); explosion
    // strength01 is the game's own 0..1 distance falloff.
    static float Scale(HitClass cls, float damage, float strength01);

    // ePedPieceTypes (TORSO,MID,LEFTARM,RIGHTARM,LEFTLEG,RIGHTLEG,HEAD) ->
    // CPedRagdollSkeletonBridge part index. Unknown -> torso (0).
    static int ParticleForPiece(int pedPiece);
};

#endif
