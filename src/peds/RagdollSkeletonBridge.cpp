#include "common.h"
#include "Ped.h"
#include "PedModelInfo.h"
#include "RagdollSkeletonBridge.h"

// PedNode is the index used by CPed::m_pFrames and GetNodePosition().
// Keep this table in the same order as BodyPart above.
static const int8 kRagdollPedNodes[CPedRagdollSkeletonBridge::PART_COUNT] = {
    PED_MID,
    PED_HEAD,
    PED_UPPERARML,
    PED_UPPERARMR,
    PED_HANDL,
    PED_HANDR,
    PED_UPPERLEGL,
    PED_UPPERLEGR,
    PED_FOOTL,
    PED_FOOTR,
    PED_LOWERLEGR,
    PED_LOWERLEGL,
    PED_NECK,
    PED_FOREARML,
    PED_FOREARMR
};

static const char *kRagdollPartNames[CPedRagdollSkeletonBridge::PART_COUNT] = {
    "torso", "head", "left upper arm", "right upper arm",
    "left hand", "right hand", "left thigh", "right thigh",
    "left foot", "right foot", "right calf", "left calf", "neck",
    "left forearm", "right forearm"
};

bool
CPedRagdollSkeletonBridge::CapturePose(CPed *ped,
                                       CPedRagdollPhysics::Vec3 *outPositions,
                                       uint8_t capacity)
{
    uint8_t i;
    if (ped == nil || outPositions == nil || capacity < PART_COUNT ||
        ped->GetClump() == nil)
        return false;

    // GetNodePosition reads the current skinned hierarchy matrix array.
    // The returned coordinate space is preserved as-is for inspection.
    for (i = 0; i < PART_COUNT; ++i) {
        CVector p = ped->GetNodePosition(kRagdollPedNodes[i]);
        outPositions[i].x = p.x;
        outPositions[i].y = p.y;
        outPositions[i].z = p.z;
    }
    return true;
}

const char *
CPedRagdollSkeletonBridge::GetPartName(uint8_t part)
{
    return part < PART_COUNT ? kRagdollPartNames[part] : "unknown";
}
