#ifndef REVC_RAGDOLL_BODY_H
#define REVC_RAGDOLL_BODY_H

#include <stdint.h>
#include "RagdollPhysics.h"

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


// ------------------------------------------------------------------------
// Joint limits (radians).  Elbows / knees are hinges that bend one way only;
// shoulders, hips, neck and spine are cones around the body's down / up axis.
//   frame 0 = chest frame, 1 = pelvis frame
static const CPedRagdollPhysics::HingeLimit kRagdollHinges[] = {
    // parent joint child sign maxFlex
    {  2, 13,  4, +1, 2.50f },   // left elbow  (forearm swings to the front)
    {  3, 14,  5, +1, 2.50f },   // right elbow
    {  6, 11,  8, -1, 2.40f },   // left knee   (calf swings to the back)
    {  7, 10,  9, -1, 2.40f },   // right knee
};
enum { RAGDOLL_HINGE_COUNT = sizeof(kRagdollHinges) / sizeof(kRagdollHinges[0]) };

static const CPedRagdollPhysics::BallLimit kRagdollBalls[] = {
    // joint child frame axis side   out    in    fwd   back
    {  2, 13, 0, -1, -1, 2.60f, 0.70f, 2.90f, 1.05f },  // left shoulder
    {  3, 14, 0, -1, +1, 2.60f, 0.70f, 2.90f, 1.05f },  // right shoulder
    {  6, 11, 1, -1, -1, 0.95f, 0.50f, 2.00f, 0.55f },  // left hip
    {  7, 10, 1, -1, +1, 0.95f, 0.50f, 2.00f, 0.55f },  // right hip
    { 12,  1, 0, +1, +1, 1.00f, 1.00f, 1.00f, 1.00f },  // neck -> head
    {  0, 12, 1, +1, +1, 0.90f, 0.90f, 1.40f, 0.80f },  // spine (pelvis -> neck)
};
enum { RAGDOLL_BALL_COUNT = sizeof(kRagdollBalls) / sizeof(kRagdollBalls[0]) };

// Collision capsules (design radius in metres for a 1.7 m ped).
static const CPedRagdollPhysics::Capsule kRagdollCapsules[] = {
    {  0, 12, 0.130f },  //  0 spine
    { 12,  1, 0.100f },  //  1 neck/head
    {  0,  6, 0.090f },  //  2 left pelvis
    {  0,  7, 0.090f },  //  3 right pelvis
    {  6, 11, 0.090f },  //  4 left thigh
    {  7, 10, 0.090f },  //  5 right thigh
    { 11,  8, 0.065f },  //  6 left calf
    { 10,  9, 0.065f },  //  7 right calf
    {  2, 13, 0.055f },  //  8 left upper arm
    {  3, 14, 0.055f },  //  9 right upper arm
    { 13,  4, 0.050f },  // 10 left forearm
    { 14,  5, 0.050f },  // 11 right forearm
};
enum { RAGDOLL_CAPSULE_COUNT = sizeof(kRagdollCapsules) / sizeof(kRagdollCapsules[0]) };

// Which capsules may not pass through each other (segments sharing a particle are skipped).
static const CPedRagdollPhysics::CapsulePair kRagdollPairs[] = {
    // left arm vs body
    {8,0},{8,1},{8,2},{8,3},{8,4},{8,5},{8,6},{8,7},
    {10,0},{10,1},{10,2},{10,3},{10,4},{10,5},{10,6},{10,7},
    // right arm vs body
    {9,0},{9,1},{9,2},{9,3},{9,4},{9,5},{9,6},{9,7},
    {11,0},{11,1},{11,2},{11,3},{11,4},{11,5},{11,6},{11,7},
    // arm vs arm
    {8,9},{8,11},{10,9},{10,11},
    // legs vs legs
    {4,5},{4,7},{5,6},{6,7},{4,3},{5,2},
};
enum { RAGDOLL_PAIR_COUNT = sizeof(kRagdollPairs) / sizeof(kRagdollPairs[0]) };

#endif
