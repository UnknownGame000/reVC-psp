#include "common.h"
#include "RagdollPhysics.h"
#include <math.h>

namespace {
    const float kDefaultDt = 1.0f / 30.0f;
    const float kSleepSpeed = 0.15f;      // m/s: below this a particle is "still"
    const uint16_t kSleepFramesNeeded = 40;
}

CPedRagdollPhysics::CPedRagdollPhysics()
: m_hingeCount(0), m_ballCount(0), m_capCount(0), m_pairCount(0), m_facingFlip(1.0f),
  m_particleCount(0), m_constraintCount(0), m_lastDt(kDefaultDt),
  m_sleepFrames(0), m_asleep(false), m_healthy(true), m_active(false)
{
}

CPedRagdollPhysics::Vec3
CPedRagdollPhysics::Add(const Vec3 &a, const Vec3 &b)
{
    Vec3 r = { a.x + b.x, a.y + b.y, a.z + b.z };
    return r;
}

CPedRagdollPhysics::Vec3
CPedRagdollPhysics::Subtract(const Vec3 &a, const Vec3 &b)
{
    Vec3 r = { a.x - b.x, a.y - b.y, a.z - b.z };
    return r;
}

CPedRagdollPhysics::Vec3
CPedRagdollPhysics::Multiply(const Vec3 &a, float scale)
{
    Vec3 r = { a.x * scale, a.y * scale, a.z * scale };
    return r;
}

float
CPedRagdollPhysics::Length(const Vec3 &v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

bool
CPedRagdollPhysics::Finite(const Vec3 &v)
{
    // NaN fails every comparison; the range test also rejects +/-inf.
    return v.x > -1.0e6f && v.x < 1.0e6f &&
           v.y > -1.0e6f && v.y < 1.0e6f &&
           v.z > -1.0e6f && v.z < 1.0e6f;
}

bool
CPedRagdollPhysics::Initialise(const Vec3 *positions, const float *inverseMasses,
                               uint8_t particleCount, const Constraint *constraints,
                               uint8_t constraintCount)
{
    uint8_t i;
    if (positions == 0 || inverseMasses == 0 || particleCount == 0 ||
        particleCount > MAX_PARTICLES || constraintCount > MAX_CONSTRAINTS ||
        (constraintCount != 0 && constraints == 0))
        return false;

    for (i = 0; i < particleCount; ++i) {
        if (!Finite(positions[i]))
            return false;
        m_particles[i].position = positions[i];
        m_particles[i].previous = positions[i];
        m_particles[i].inverseMass = inverseMasses[i] < 0.0f ? 0.0f : inverseMasses[i];
        m_particles[i].onGround = false;
    }

    for (i = 0; i < constraintCount; ++i) {
        if (constraints[i].a >= particleCount || constraints[i].b >= particleCount ||
            constraints[i].a == constraints[i].b)
            return false;
        m_constraints[i] = constraints[i];
        if (m_constraints[i].stiffness < 0.0f) m_constraints[i].stiffness = 0.0f;
        if (m_constraints[i].stiffness > 1.0f) m_constraints[i].stiffness = 1.0f;
    }

    m_particleCount = particleCount;
    m_constraintCount = constraintCount;
    m_hingeCount = m_ballCount = m_capCount = m_pairCount = 0;
    m_facingFlip = 1.0f;
    m_frames[0].ok = m_frames[1].ok = false;
    m_lastDt = kDefaultDt;
    m_sleepFrames = 0;
    m_asleep = false;
    m_healthy = true;
    m_active = true;
    return true;
}

void
CPedRagdollPhysics::Reset(void)
{
    uint8_t i;
    for (i = 0; i < m_particleCount; ++i)
        m_particles[i].previous = m_particles[i].position;
    m_active = false;
}

void
CPedRagdollPhysics::SetVelocity(const Vec3 &velocity)
{
    uint8_t i;
    Vec3 step = Multiply(velocity, m_lastDt);
    for (i = 0; i < m_particleCount; ++i)
        m_particles[i].previous = Subtract(m_particles[i].position, step);
}

void
CPedRagdollPhysics::AddImpulse(uint8_t particle, const Vec3 &deltaVelocity)
{
    Particle *p;
    if (!m_active || particle >= m_particleCount)
        return;
    p = &m_particles[particle];
    if (p->inverseMass <= 0.0f)
        return;
    // Verlet velocity is (position - previous) / lastDt.
    p->previous = Subtract(p->previous,
                           Multiply(deltaVelocity, p->inverseMass * m_lastDt));
    Wake();
}

void
CPedRagdollPhysics::AddImpulseAll(const Vec3 &deltaVelocity)
{
    uint8_t i;
    for (i = 0; i < m_particleCount; ++i)
        AddImpulse(i, deltaVelocity);
}


// ---------------------------------------------------------------- vectors
namespace {
    typedef CPedRagdollPhysics::Vec3 V;
    inline V Mk(float x, float y, float z) { V v = { x, y, z }; return v; }
    inline float Dot3(const V &a, const V &b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
    inline V Cross3(const V &a, const V &b) {
        return Mk(a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x);
    }
    inline V Sub3(const V &a, const V &b) { return Mk(a.x-b.x, a.y-b.y, a.z-b.z); }
    inline V Add3(const V &a, const V &b) { return Mk(a.x+b.x, a.y+b.y, a.z+b.z); }
    inline V Mul3(const V &a, float s) { return Mk(a.x*s, a.y*s, a.z*s); }
    inline float Len3(const V &a) { return sqrtf(Dot3(a, a)); }
    inline bool Norm3(V *v) {
        float l = Len3(*v);
        if (l < 1.0e-5f) return false;
        v->x /= l; v->y /= l; v->z /= l;
        return true;
    }
    inline float Clamp1(float x) { return x < -1.0f ? -1.0f : (x > 1.0f ? 1.0f : x); }
    // Limit / collision corrections must hold a limb in place without adding
    // speed (a position change would otherwise become correction/dt of velocity,
    // which made bodies bounce harder at higher frame rates). Move the previous
    // position by the same amount so the Verlet velocity is unchanged.
    // Largest correction a limit may apply in one call: 22 % of the bone length
    // (about 13 degrees). Gradual steering keeps a tumbling body from being
    // snapped through huge angles, which fed energy back through the bone
    // length constraints.
    inline V Limited(const V &delta, float boneLength) {
        float l = Len3(delta), cap = boneLength * 0.22f;
        return (l > cap && l > 1.0e-6f) ? Mul3(delta, cap / l) : delta;
    }
    // A limb that is being held by a limit loses part of its speed, so a body
    // resting against its limits comes to rest instead of jittering forever.
    template <class P>
    inline void Bleed(P &p, float keep) {
        V v = Sub3(p.position, p.previous);
        p.previous = Sub3(p.position, Mul3(v, keep));
    }
    template <class P>
    inline void Nudge(P &p, const V &delta) {
        p.position = Add3(p.position, delta);
        p.previous = Add3(p.previous, delta);
    }

    // Closest points between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection).
    float ClosestSegSeg(const V &p1, const V &q1, const V &p2, const V &q2, float *sOut, float *tOut)
    {
        V d1 = Sub3(q1, p1), d2 = Sub3(q2, p2), r = Sub3(p1, p2);
        float a = Dot3(d1, d1), e = Dot3(d2, d2), f = Dot3(d2, r);
        float s, t;
        if (a <= 1.0e-8f && e <= 1.0e-8f) { s = t = 0.0f; }
        else if (a <= 1.0e-8f) { s = 0.0f; t = Clamp1(f / e); if (t < 0.0f) t = 0.0f; }
        else {
            float c = Dot3(d1, r);
            if (e <= 1.0e-8f) { t = 0.0f; s = -c / a; s = s < 0.0f ? 0.0f : (s > 1.0f ? 1.0f : s); }
            else {
                float b = Dot3(d1, d2), denom = a*e - b*b;
                s = denom > 1.0e-8f ? (b*f - c*e) / denom : 0.0f;
                s = s < 0.0f ? 0.0f : (s > 1.0f ? 1.0f : s);
                t = (b*s + f) / e;
                if (t < 0.0f) { t = 0.0f; s = -c / a; s = s < 0.0f ? 0.0f : (s > 1.0f ? 1.0f : s); }
                else if (t > 1.0f) { t = 1.0f; s = (b - c) / a; s = s < 0.0f ? 0.0f : (s > 1.0f ? 1.0f : s); }
            }
        }
        *sOut = s; *tOut = t;
        V c1 = Add3(p1, Mul3(d1, s)), c2 = Add3(p2, Mul3(d2, t));
        return Len3(Sub3(c1, c2));
    }
}

bool
CPedRagdollPhysics::SetupBody(const HingeLimit *hinges, uint8_t hingeCount,
                              const BallLimit *balls, uint8_t ballCount,
                              const Capsule *caps, uint8_t capCount,
                              const CapsulePair *pairs, uint8_t pairCount,
                              const Vec3 &facing, float radiusScale)
{
    uint8_t i;
    if (!m_active || hingeCount > MAX_HINGES || ballCount > MAX_BALLS ||
        capCount > MAX_CAPSULES || pairCount > MAX_PAIRS)
        return false;
    for (i = 0; i < hingeCount; ++i) {
        if (hinges[i].parent >= m_particleCount || hinges[i].joint >= m_particleCount ||
            hinges[i].child >= m_particleCount) return false;
        m_hinges[i] = hinges[i];
    }
    for (i = 0; i < ballCount; ++i) {
        if (balls[i].joint >= m_particleCount || balls[i].child >= m_particleCount) return false;
        m_balls[i] = balls[i];
    }
    for (i = 0; i < capCount; ++i) {
        if (caps[i].a >= m_particleCount || caps[i].b >= m_particleCount) return false;
        m_caps[i] = caps[i];
        m_caps[i].radius *= radiusScale;
    }
    for (i = 0; i < pairCount; ++i) {
        if (pairs[i].s0 >= capCount || pairs[i].s1 >= capCount) return false;
        m_pairs[i] = pairs[i];
    }
    m_hingeCount = hingeCount; m_ballCount = ballCount;
    m_capCount = capCount; m_pairCount = pairCount;

    // Detect swapped left/right naming: compare the chest frame's forward with
    // the ped's real facing direction.
    m_facingFlip = 1.0f;
    BuildFrames();
    if (m_frames[0].ok) {
        V f = facing;
        // only flip when clearly mirrored (a ped already falling over at death has a
        // chest frame that is not horizontal, so a weak dot product proves nothing)
        if (Norm3(&f) && Dot3(f, m_frames[0].forward) < -0.35f) {
            m_facingFlip = -1.0f;
            BuildFrames();
        }
    }

    // Minimum distances: the design value, but never more than 92 % of what the
    // pose already has, so nothing pops apart at the moment of death.
    for (i = 0; i < pairCount; ++i) {
        const Capsule &A = m_caps[m_pairs[i].s0], &B = m_caps[m_pairs[i].s1];
        float s, t;
        float d = ClosestSegSeg(m_particles[A.a].position, m_particles[A.b].position,
                                m_particles[B.a].position, m_particles[B.b].position, &s, &t);
        float design = A.radius + B.radius;
        m_pairMin[i] = design < d * 0.92f ? design : d * 0.92f;
    }
    return true;
}

void
CPedRagdollPhysics::ComputeFrame(uint8_t k, Frame *out) const
{
    // chest: right = R shoulder - L shoulder (3 - 2), up = neck - torso (12 - 0)
    // pelvis: right = R hip - L hip (7 - 6), up = torso - hip middle
    V r, u;
    out->ok = false;
    if (k == 0) {
        r = Sub3(m_particles[3].position, m_particles[2].position);
        u = Sub3(m_particles[12].position, m_particles[0].position);
    } else {
        V mid = Mul3(Add3(m_particles[6].position, m_particles[7].position), 0.5f);
        r = Sub3(m_particles[7].position, m_particles[6].position);
        u = Sub3(m_particles[0].position, mid);
    }
    if (!Norm3(&r) || !Norm3(&u)) return;
    V f = Cross3(u, r);
    if (!Norm3(&f)) return;
    r = Cross3(f, u);
    if (m_facingFlip < 0.0f) { r = Mul3(r, -1.0f); f = Mul3(f, -1.0f); }
    out->right = r; out->up = u; out->forward = f;
    out->ok = true;
}

void
CPedRagdollPhysics::BuildFrames(void)
{
    ComputeFrame(0, &m_frames[0]);
    ComputeFrame(1, &m_frames[1]);
}

bool
CPedRagdollPhysics::GetFrame(uint8_t frame, Vec3 *right, Vec3 *up, Vec3 *forward) const
{
    // always from the CURRENT particle positions (the cached frames lag by a pass)
    Frame fr;
    if (frame > 1) return false;
    ComputeFrame(frame, &fr);
    if (!fr.ok) return false;
    *right = fr.right; *up = fr.up; *forward = fr.forward;
    return true;
}

// The pelvis may twist against the chest by at most ~46 degrees. Without this
// the hips could spin freely around the spine, and the waist mesh (skin is
// weighted between the pelvis and chest bones) twisted into a knot.
void
CPedRagdollPhysics::ApplySpineTwist(void)
{
    const float kMaxTwist = 0.8f;      // radians
    const float kMaxStep = 0.15f;      // radians corrected per call
    if (!m_frames[0].ok || !m_frames[1].ok) return;
    V axis = Add3(m_frames[0].up, m_frames[1].up);
    if (!Norm3(&axis)) return;
    V rc = Sub3(m_frames[0].right, Mul3(axis, Dot3(m_frames[0].right, axis)));
    V rp = Sub3(m_frames[1].right, Mul3(axis, Dot3(m_frames[1].right, axis)));
    if (!Norm3(&rc) || !Norm3(&rp)) return;
    float angle = atan2f(Dot3(Cross3(rp, rc), axis), Dot3(rp, rc));   // pelvis -> chest
    float excess = angle > kMaxTwist ? angle - kMaxTwist : (angle < -kMaxTwist ? angle + kMaxTwist : 0.0f);
    if (excess == 0.0f) return;
    float step = excess * 0.8f;
    if (step > kMaxStep) step = kMaxStep;
    if (step < -kMaxStep) step = -kMaxStep;
    // turn the hips about the spine axis through the torso particle
    {
        float c = cosf(step), sn = sinf(step);
        V pivot = m_particles[0].position;
        for (int k = 6; k <= 7; ++k) {
            Particle &p = m_particles[k];
            V v = Sub3(p.position, pivot);
            V rot = Add3(Add3(Mul3(v, c), Mul3(Cross3(axis, v), sn)),
                         Mul3(axis, Dot3(axis, v) * (1.0f - c)));
            Nudge(p, Sub3(Add3(pivot, rot), p.position));
            Bleed(p, 0.93f);
        }
    }
}

float
CPedRagdollPhysics::GetPairMinDistance(uint8_t pair) const
{
    return pair < m_pairCount ? m_pairMin[pair] : 0.0f;
}

float
CPedRagdollPhysics::GetCapsuleDistance(uint8_t pair) const
{
    float s, t;
    if (pair >= m_pairCount) return 0.0f;
    const Capsule &A = m_caps[m_pairs[pair].s0], &B = m_caps[m_pairs[pair].s1];
    return ClosestSegSeg(m_particles[A.a].position, m_particles[A.b].position,
                         m_particles[B.a].position, m_particles[B.b].position, &s, &t);
}

void
CPedRagdollPhysics::ApplyHinge(const HingeLimit &h)
{
    Particle &P = m_particles[h.parent], &J = m_particles[h.joint], &C = m_particles[h.child];
    V vp = Sub3(J.position, P.position), vc = Sub3(C.position, J.position);
    float lc = Len3(vc), c, ang, pl, targetAng, sideDot;
    V dp = vp, dc = vc, perp, newDir, target, delta;
    if (!m_frames[0].ok || !Norm3(&dp) || !Norm3(&dc) || C.inverseMass <= 0.0f)
        return;
    c = Clamp1(Dot3(dp, dc));
    ang = acosf(c);
    if (ang < 0.12f)                     // nearly straight: nothing to decide
        return;
    perp = Sub3(dc, Mul3(dp, c));
    pl = Len3(perp);
    if (pl < 1.0e-5f) return;
    perp = Mul3(perp, 1.0f / pl);
    // Which way does the child swing? Allowed side is front (+) or back (-).
    sideDot = Dot3(perp, m_frames[0].forward) * (float)h.sign;
    if (sideDot < -0.15f)
        targetAng = 0.0f;                // bending the wrong way: snap straight
    else if (ang > h.maxFlex)
        targetAng = h.maxFlex;           // folded too far
    else
        return;
    newDir = Add3(Mul3(dp, cosf(targetAng)), Mul3(perp, sinf(targetAng)));
    target = Add3(J.position, Mul3(newDir, lc));
    delta = Sub3(target, C.position);
    // Momentum-conserving: the joint and the child share the correction in
    // proportion to their inverse masses (no net push on the whole body).
    // Only the child limb moves. Moving the parent too made a limb that the
    // floor was holding push the whole body along the ground ("creeping").
    Nudge(C, Mul3(Limited(delta, lc), 0.8f));
    Bleed(C, 0.93f);
}

void
CPedRagdollPhysics::ApplyBall(const BallLimit &b)
{
    Particle &J = m_particles[b.joint], &C = m_particles[b.child];
    const Frame &F = m_frames[b.frame > 1 ? 1 : b.frame];
    V d = Sub3(C.position, J.position), ref, o, newD, target, delta;
    float l = Len3(d), z, theta, a, fw, pl, cphi, sphi, ax, ay, m, inv;
    if (!F.ok || !Norm3(&d) || C.inverseMass <= 0.0f)
        return;
    ref = Mul3(F.up, (float)b.axis);
    o = Mul3(F.right, (float)b.side);
    z = Clamp1(Dot3(d, ref));
    theta = acosf(z);
    a = Dot3(d, o);
    fw = Dot3(d, F.forward);
    pl = sqrtf(a*a + fw*fw);
    if (pl < 1.0e-5f) return;
    cphi = a / pl; sphi = fw / pl;
    ax = a >= 0.0f ? b.out : b.in;
    ay = fw >= 0.0f ? b.fwd : b.back;
    inv = (cphi*cphi) / (ax*ax) + (sphi*sphi) / (ay*ay);
    m = 1.0f / sqrtf(inv);
    if (theta <= m) return;
    newD = Add3(Mul3(ref, cosf(m)),
                Mul3(Add3(Mul3(o, cphi), Mul3(F.forward, sphi)), sinf(m)));
    target = Add3(J.position, Mul3(newD, l));
    delta = Sub3(target, C.position);
    Nudge(C, Mul3(Limited(delta, l), 0.7f));
    Bleed(C, 0.93f);
}

void
CPedRagdollPhysics::ApplyLimits(void)
{
    uint8_t i;
    if (m_hingeCount == 0 && m_ballCount == 0) return;
    BuildFrames();
    ApplySpineTwist();
    for (i = 0; i < m_ballCount; ++i) ApplyBall(m_balls[i]);
    for (i = 0; i < m_hingeCount; ++i) ApplyHinge(m_hinges[i]);
}

void
CPedRagdollPhysics::SolveCollisions(void)
{
    uint8_t i;
    for (i = 0; i < m_pairCount; ++i) {
        const Capsule &A = m_caps[m_pairs[i].s0], &B = m_caps[m_pairs[i].s1];
        Particle &a0 = m_particles[A.a], &a1 = m_particles[A.b];
        Particle &b0 = m_particles[B.a], &b1 = m_particles[B.b];
        float s, t, d, pen, iA, iB, tot, corr;
        V ca, cb, n;
        d = ClosestSegSeg(a0.position, a1.position, b0.position, b1.position, &s, &t);
        if (d >= m_pairMin[i]) continue;
        ca = Add3(a0.position, Mul3(Sub3(a1.position, a0.position), s));
        cb = Add3(b0.position, Mul3(Sub3(b1.position, b0.position), t));
        n = Sub3(cb, ca);
        if (!Norm3(&n)) {
            // segments cross exactly: push along any axis perpendicular to A
            V ad = Sub3(a1.position, a0.position);
            n = Cross3(ad, Mk(0.0f, 0.0f, 1.0f));
            if (!Norm3(&n)) n = Mk(1.0f, 0.0f, 0.0f);
        }
        pen = m_pairMin[i] - d;
        iA = (1.0f-s)*(1.0f-s)*a0.inverseMass + s*s*a1.inverseMass;
        iB = (1.0f-t)*(1.0f-t)*b0.inverseMass + t*t*b1.inverseMass;
        tot = iA + iB;
        if (tot <= 0.0f) continue;
        corr = pen / tot;
        Nudge(a0, Mul3(n, -corr * (1.0f-s) * a0.inverseMass));
        Nudge(a1, Mul3(n, -corr * s * a1.inverseMass));
        Nudge(b0, Mul3(n, corr * (1.0f-t) * b0.inverseMass));
        Nudge(b1, Mul3(n, corr * t * b1.inverseMass));
    }
}

void
CPedRagdollPhysics::SolveConstraints(void)
{
    uint8_t i;
    for (i = 0; i < m_constraintCount; ++i) {
        Constraint *c = &m_constraints[i];
        Particle *a = &m_particles[c->a];
        Particle *b = &m_particles[c->b];
        Vec3 delta = Subtract(b->position, a->position);
        float length = Length(delta);
        float totalInverseMass = a->inverseMass + b->inverseMass;
        float error, correction;
        if (length < 0.0001f || totalInverseMass <= 0.0f)
            continue;
        error = (length - c->restLength) / length;
        correction = c->stiffness * error;
        a->position = Add(a->position, Multiply(delta, correction * a->inverseMass / totalInverseMass));
        b->position = Subtract(b->position, Multiply(delta, correction * b->inverseMass / totalInverseMass));
    }
}

void
CPedRagdollPhysics::Step(float dt, const float *groundZ, const StepParams &params)
{
    uint8_t i, pass, iterations;
    float dtSquared, ratio, maxStep, maxSpeedSeen, groundKeep, airKeep;
    if (!m_active || !m_healthy || dt <= 0.0f || groundZ == 0)
        return;
    // Clamp large frame gaps to avoid explosive integration after pauses.
    if (dt > 0.05f) dt = 0.05f;
    if (dt < 0.001f) dt = 0.001f;
    if (m_asleep)
        return;

    dtSquared = dt * dt;
    ratio = dt / m_lastDt;       // keeps velocity correct when dt changes
    maxStep = params.maxSpeed * dt;
    maxSpeedSeen = 0.0f;
    // Friction/damping values are per 1/30 s; convert once per step so the
    // result does not depend on the frame rate.
    groundKeep = powf(params.groundFriction, dt * 30.0f);
    airKeep = powf(params.airDamping, dt * 30.0f);

    for (i = 0; i < m_particleCount; ++i) {
        Particle *p = &m_particles[i];
        Vec3 velocityStep, next;
        float damp, stepLength;
        if (p->inverseMass <= 0.0f)
            continue;
        velocityStep = Multiply(Subtract(p->position, p->previous), ratio);
        damp = p->onGround ? groundKeep : airKeep;
        velocityStep.x *= damp;
        velocityStep.y *= damp;
        if (!p->onGround)
            velocityStep.z *= airKeep;

        stepLength = Length(velocityStep);
        if (stepLength > maxStep && stepLength > 0.0f)
            velocityStep = Multiply(velocityStep, maxStep / stepLength);

        next = Add(p->position, velocityStep);
        next.z += params.gravityZ * dtSquared;
        p->previous = p->position;
        p->position = next;

        p->onGround = false;
        if (p->position.z < groundZ[i]) {
            p->position.z = groundZ[i];
            // Kill downward velocity, keep a little restitution-free slide.
            if (p->previous.z < groundZ[i])
                p->previous.z = groundZ[i];
            p->onGround = true;
        }
    }

    iterations = params.iterations;
    if (iterations < 1) iterations = 1;
    if (iterations > 8) iterations = 8;
    for (pass = 0; pass < iterations; ++pass) {
        ApplyLimits();
        SolveConstraints();
        SolveCollisions();
        // Constraints can push a resting limb through the floor; project it
        // back every pass or the body jitters and never settles.
        for (i = 0; i < m_particleCount; ++i) {
            if (m_particles[i].position.z < groundZ[i]) {
                m_particles[i].position.z = groundZ[i];
                m_particles[i].onGround = true;
            }
        }
    }

    // Health check + sleep detection.
    for (i = 0; i < m_particleCount; ++i) {
        float speed;
        if (!Finite(m_particles[i].position)) {
            m_healthy = false;
            return;
        }
        speed = Length(Subtract(m_particles[i].position, m_particles[i].previous)) / dt;
        if (speed > maxSpeedSeen) maxSpeedSeen = speed;
    }
    m_lastDt = dt;
    if (maxSpeedSeen < kSleepSpeed) {
        if (++m_sleepFrames >= kSleepFramesNeeded)
            m_asleep = true;
    } else {
        m_sleepFrames = 0;
    }
}

const CPedRagdollPhysics::Vec3 *
CPedRagdollPhysics::GetPosition(uint8_t particle) const
{
    if (particle >= m_particleCount)
        return 0;
    return &m_particles[particle].position;
}

bool
CPedRagdollPhysics::IsOnGround(uint8_t particle) const
{
    return particle < m_particleCount && m_particles[particle].onGround;
}
