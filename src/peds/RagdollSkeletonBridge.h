#ifndef REVC_RAGDOLL_SKELETON_BRIDGE_H
#define REVC_RAGDOLL_SKELETON_BRIDGE_H

#include <stdint.h>
#include "RagdollPhysics.h"

class CPed;

// Pose samples are copied from the game's current skinned hierarchy.
// They are deliberately NOT fed into the physics solver yet: the PSP
// RenderWare hierarchy's matrix space must be confirmed before simulation.
class CPedRagdollSkeletonBridge
{
public:
    enum BodyPart {
        PART_TORSO = 0,
        PART_HEAD,
        PART_LEFT_UPPER_ARM,
        PART_RIGHT_UPPER_ARM,
        PART_LEFT_HAND,
        PART_RIGHT_HAND,
        PART_LEFT_THIGH,
        PART_RIGHT_THIGH,
        PART_LEFT_FOOT,
        PART_RIGHT_FOOT,
        PART_RIGHT_CALF,
        PART_LEFT_CALF,
        PART_NECK,
        PART_COUNT
    };

    static bool CapturePose(CPed *ped,
                            CPedRagdollPhysics::Vec3 *outPositions,
                            uint8_t capacity);
    static const char *GetPartName(uint8_t part);
};

#endif
