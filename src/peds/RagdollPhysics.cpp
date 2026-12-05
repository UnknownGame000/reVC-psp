#include "common.h"
#include "RagdollPhysics.h"
#include <math.h>

namespace {
    const float kDefaultDt = 1.0f / 30.0f;
    const float kSleepSpeed = 0.15f;      // m/s: below this a particle is "still"
    const uint16_t kSleepFramesNeeded = 40;
}

CPedRagdollPhysics::CPedRagdollPhysics()
: m_particleCount(0), m_constraintCount(0), m_lastDt(kDefaultDt),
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
        SolveConstraints();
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
