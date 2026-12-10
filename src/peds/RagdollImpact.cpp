#include "RagdollImpact.h"

namespace {
    // horizontal, vertical, hitBoost, tumble  (all m/s of velocity change)
    const CPedRagdollImpact::Profile kProfiles[CPedRagdollImpact::HIT_CLASS_COUNT] = {
        {  0.0f, 0.0f, 0.0f, 0.0f }, // HIT_NONE
        {  3.2f, 0.8f, 2.4f, 0.0f }, // HIT_PISTOL   (bullets: 2x the first tuning)
        {  2.6f, 0.6f, 2.0f, 0.0f }, // HIT_SMG
        { 16.0f, 3.4f, 5.5f, 1.8f }, // HIT_SHOTGUN (retuned for the stiffer limited body)
        {  6.4f, 1.6f, 4.0f, 0.8f }, // HIT_RIFLE
        { 19.0f, 3.8f, 7.5f, 1.8f }, // HIT_SNIPER
        {  4.4f, 1.0f, 2.8f, 0.4f }, // HIT_HEAVY
        {  1.4f, 0.3f, 1.5f, 0.0f }, // HIT_MELEE_LIGHT
        {  2.8f, 0.6f, 2.5f, 0.4f }, // HIT_MELEE_HEAVY
        { 16.0f, 9.0f, 4.5f, 3.5f }, // HIT_EXPLOSION (retuned: limits absorb energy)
        {  0.0f, 1.5f, 3.0f, 1.5f }, // HIT_VEHICLE original values (horizontal comes from car speed); scaled by VehicleImpactScale()
        {  0.0f, 0.0f, 0.0f, 0.0f }  // HIT_FLAME
    };
}

const CPedRagdollImpact::Profile &
CPedRagdollImpact::GetProfile(HitClass cls)
{
    if (cls < 0 || cls >= HIT_CLASS_COUNT)
        return kProfiles[HIT_NONE];
    return kProfiles[cls];
}

float
CPedRagdollImpact::Scale(HitClass cls, float damage, float strength01)
{
    float s = 1.0f;
    if (cls == HIT_VEHICLE) {
        s = VehicleImpactScale();
    } else if (cls == HIT_EXPLOSION) {
        s = strength01;
        if (s < 0.25f) s = 0.25f; // even the edge of a blast should move a body
        if (s > 1.0f) s = 1.0f;
    } else if (cls != HIT_NONE) {
        // Gunfire/melee: 0.8x..1.3x depending on the game's damage number.
        s = 0.8f + damage * 0.01f;
        if (s > 1.3f) s = 1.3f;
        if (s < 0.8f) s = 0.8f;
    }
    return s;
}

int
CPedRagdollImpact::ParticleForPiece(int pedPiece)
{
    switch (pedPiece) {
    case 2: return 2;  // PEDPIECE_LEFTARM  -> left upper arm
    case 3: return 3;  // PEDPIECE_RIGHTARM -> right upper arm
    case 4: return 6;  // PEDPIECE_LEFTLEG  -> left thigh
    case 5: return 7;  // PEDPIECE_RIGHTLEG -> right thigh
    case 6: return 1;  // PEDPIECE_HEAD     -> head
    default: return 0; // TORSO / MID / unknown -> torso
    }
}
