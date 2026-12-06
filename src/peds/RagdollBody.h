#ifndef REVC_RAGDOLL_BODY_H
#define REVC_RAGDOLL_BODY_H

#include <stdint.h>

// Single source of truth for the ragdoll body layout (used by the game
// runtime AND the PC test, so they cannot drift apart).
//
// Particle indices (same as CPedRagdollSkeletonBridge::BodyPart):
//  0 torso(mid)  1 head   2 L upper arm  3 R upper arm  4 L hand  5 R hand
//  6 L thigh     7 R thigh  8 L foot     9 R foot      10 R calf  11 L calf
// 12 neck  13 L forearm (elbow)  14 R forearm (elbow)
//
// Distance constraints. Every limb chain is connected back to the torso:
// the legs hang from the hips (0-6, 0-7, 6-7); left stays with left and
// right with right (6-11-8 and 7-10-9).
static const uint8_t kRagdollEdgeA[] = { 0, 12, 0, 0, 12, 12, 2, 2, 13, 3, 14, 0, 0, 6, 6, 7, 11, 10 };
static const uint8_t kRagdollEdgeB[] = {12,  1, 2, 3,  2,  3, 3, 13, 4, 14,  5, 6, 7, 7, 11, 10, 8,  9 };
enum { RAGDOLL_EDGE_COUNT = sizeof(kRagdollEdgeA) / sizeof(kRagdollEdgeA[0]) };

// Each bone is oriented along the segment from its own joint to its child
// joint (hip->knee for a thigh, knee->ankle for a calf, ...).
static const uint8_t kRagdollSegA[15] = { 0, 12,  2,  3, 13, 14, 6, 7, 11, 10, 10, 11, 12, 13, 14 };
static const uint8_t kRagdollSegB[15] = {12,  1, 13, 14,  4,  5, 11, 10, 8,  9,  9,  8,  1,  4,  5 };

#endif
