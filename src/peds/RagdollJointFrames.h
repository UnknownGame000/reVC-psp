#ifndef REVC_RAGDOLL_JOINT_FRAMES_H
#define REVC_RAGDOLL_JOINT_FRAMES_H

#include "RagdollPhysics.h"

// Rotation reconstruction helper. It creates an orthonormal local frame whose
// forward axis follows a simulated bone segment. This is deliberately kept
// separate from RpHAnim matrix write-back until the PSP RenderWare skinning
// matrix convention is verified on-device.
class CPedRagdollJointFrames
{
public:
    struct Basis {
        CPedRagdollPhysics::Vec3 right;
        CPedRagdollPhysics::Vec3 up;
        CPedRagdollPhysics::Vec3 at;
    };

    // Returns false for a zero-length segment or invalid output pointer.
    // preferredUp is normally world-up (0,0,1), but may be changed to reduce
    // twisting for a particular limb.
    // Twist-free rotation taking unit direction `from` to unit direction `to`
    // (shortest arc). Output is a row-major 3x3 matrix: out[0..2] is the
    // image of X etc. such that Rotate(out, v) = R * v. Unlike
    // BuildFromSegment it has no flip when a limb points straight up/down.
    static void ShortestArc(const CPedRagdollPhysics::Vec3 &from,
                            const CPedRagdollPhysics::Vec3 &to, float out[9]);
    static CPedRagdollPhysics::Vec3 Rotate(const float m[9],
                            const CPedRagdollPhysics::Vec3 &v);
    // Carry a vector from one orthonormal frame to another: express v in `from`
    // and rebuild it in `to` (used to move torso / pelvis bones with their
    // body frames, twist included).
    static CPedRagdollPhysics::Vec3 TransferByBasis(const CPedRagdollPhysics::Vec3 &v,
                            const Basis &from, const Basis &to);

    static bool BuildFromSegment(const CPedRagdollPhysics::Vec3 &start,
                                 const CPedRagdollPhysics::Vec3 &end,
                                 const CPedRagdollPhysics::Vec3 &preferredUp,
                                 Basis *outBasis);
};

#endif
