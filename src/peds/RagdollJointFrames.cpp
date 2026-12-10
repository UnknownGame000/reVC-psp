#include "RagdollJointFrames.h"
#include <math.h>

namespace {
typedef CPedRagdollPhysics::Vec3 V3;

static V3 Sub(const V3 &a, const V3 &b)
{
    V3 r = { a.x-b.x, a.y-b.y, a.z-b.z }; return r;
}
static V3 Scale(const V3 &a, float s)
{
    V3 r = { a.x*s, a.y*s, a.z*s }; return r;
}
static float Dot(const V3 &a, const V3 &b)
{
    return a.x*b.x + a.y*b.y + a.z*b.z;
}
static V3 Cross(const V3 &a, const V3 &b)
{
    V3 r = { a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x }; return r;
}
static float Length(const V3 &a)
{
    return sqrtf(Dot(a, a));
}
static bool Normalize(V3 *v)
{
    float len;
    if (v == 0) return false;
    len = Length(*v);
    if (len < 0.00001f) return false;
    *v = Scale(*v, 1.0f/len);
    return true;
}
}

bool
CPedRagdollJointFrames::BuildFromSegment(const V3 &start, const V3 &end,
                                         const V3 &preferredUp, Basis *outBasis)
{
    V3 at, upHint, right, up;
    if (outBasis == 0)
        return false;

    at = Sub(end, start);
    if (!Normalize(&at))
        return false;

    // Remove the component of the up hint parallel to the segment.
    upHint = Sub(preferredUp, Scale(at, Dot(preferredUp, at)));
    if (!Normalize(&upHint)) {
        // Segment is nearly parallel to preferredUp. Pick the least-aligned
        // cardinal axis to avoid an unstable cross product.
        V3 fallback;
        if (fabsf(at.x) <= fabsf(at.y) && fabsf(at.x) <= fabsf(at.z)) {
            fallback.x = 1.0f; fallback.y = 0.0f; fallback.z = 0.0f;
        } else if (fabsf(at.y) <= fabsf(at.z)) {
            fallback.x = 0.0f; fallback.y = 1.0f; fallback.z = 0.0f;
        } else {
            fallback.x = 0.0f; fallback.y = 0.0f; fallback.z = 1.0f;
        }
        upHint = Sub(fallback, Scale(at, Dot(fallback, at)));
        if (!Normalize(&upHint))
            return false;
    }

    right = Cross(upHint, at);
    if (!Normalize(&right))
        return false;
    up = Cross(at, right);
    if (!Normalize(&up))
        return false;

    outBasis->right = right;
    outBasis->up = up;
    outBasis->at = at;
    return true;
}

void
CPedRagdollJointFrames::ShortestArc(const V3 &from, const V3 &to, float m[9])
{
    V3 v = Cross(from, to);
    float c = Dot(from, to);
    // identity
    m[0]=1;m[1]=0;m[2]=0; m[3]=0;m[4]=1;m[5]=0; m[6]=0;m[7]=0;m[8]=1;
    if (c < -0.9999f) {
        // 180 degrees: rotate about any axis perpendicular to `from`.
        V3 axis;
        if (fabsf(from.x) < 0.9f) { axis.x=1; axis.y=0; axis.z=0; }
        else                      { axis.x=0; axis.y=1; axis.z=0; }
        axis = Cross(from, axis);
        if (!Normalize(&axis)) return;
        m[0]=2*axis.x*axis.x-1; m[1]=2*axis.x*axis.y;   m[2]=2*axis.x*axis.z;
        m[3]=2*axis.y*axis.x;   m[4]=2*axis.y*axis.y-1; m[5]=2*axis.y*axis.z;
        m[6]=2*axis.z*axis.x;   m[7]=2*axis.z*axis.y;   m[8]=2*axis.z*axis.z-1;
        return;
    }
    {
        float k = 1.0f / (1.0f + c);
        // Rodrigues: R = I + [v]x + [v]x^2 * 1/(1+c)
        m[0] = 1.0f + k*(-v.z*v.z - v.y*v.y);
        m[1] = -v.z + k*(v.x*v.y);
        m[2] =  v.y + k*(v.x*v.z);
        m[3] =  v.z + k*(v.x*v.y);
        m[4] = 1.0f + k*(-v.z*v.z - v.x*v.x);
        m[5] = -v.x + k*(v.y*v.z);
        m[6] = -v.y + k*(v.x*v.z);
        m[7] =  v.x + k*(v.y*v.z);
        m[8] = 1.0f + k*(-v.y*v.y - v.x*v.x);
    }
}

CPedRagdollPhysics::Vec3
CPedRagdollJointFrames::Rotate(const float m[9], const V3 &v)
{
    V3 r = { m[0]*v.x + m[1]*v.y + m[2]*v.z,
             m[3]*v.x + m[4]*v.y + m[5]*v.z,
             m[6]*v.x + m[7]*v.y + m[8]*v.z };
    return r;
}

CPedRagdollPhysics::Vec3
CPedRagdollJointFrames::TransferByBasis(const V3 &v, const Basis &from, const Basis &to)
{
    float a = Dot(from.right, v), b = Dot(from.up, v), c = Dot(from.at, v);
    V3 r = { to.right.x*a + to.up.x*b + to.at.x*c,
             to.right.y*a + to.up.y*b + to.at.y*c,
             to.right.z*a + to.up.z*b + to.at.z*c };
    return r;
}
