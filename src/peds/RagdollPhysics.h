#ifndef REVC_RAGDOLL_PHYSICS_H
#define REVC_RAGDOLL_PHYSICS_H

#include <stdint.h>

// Lightweight particle-and-distance-constraint solver for the PSP port.
// Milestone 8/9 changes: time-corrected Verlet (stable at 30 and 60 fps),
// per-particle ground heights, ground friction, air damping, speed clamp,
// sleep detection and a non-finite-value check so the runtime can fall back
// to the normal death animation instead of showing a broken body.
class CPedRagdollPhysics
{
public:
    enum { MAX_PARTICLES = 18, MAX_CONSTRAINTS = 32 };

    struct Vec3 {
        float x, y, z;
    };

    struct Particle {
        Vec3 position;
        Vec3 previous;
        float inverseMass;
        bool onGround;
    };

    struct Constraint {
        uint8_t a, b;
        float restLength;
        float stiffness;
    };

    struct StepParams {
        float gravityZ;        // m/s^2, negative is down
        float groundFriction;  // 0..1 horizontal velocity kept per step on ground
        float airDamping;      // 0..1 velocity kept per step in the air
        float maxSpeed;        // m/s, per-particle clamp
        uint8_t iterations;    // constraint passes, 1..8
    };

    // ---- joint limits and limb collision (v4) ----
    enum { MAX_HINGES = 4, MAX_BALLS = 8, MAX_CAPSULES = 16, MAX_PAIRS = 64 };

    // Elbow / knee: bends one way only, up to maxFlex radians.
    // parent -> joint -> child are three particles (shoulder, elbow, hand).
    // sign +1: child swings toward the body's front (elbow), -1: toward the back (knee).
    struct HingeLimit {
        uint8_t parent, joint, child;
        int8_t sign;
        float maxFlex;
    };
    // Shoulder / hip / neck / spine: the child bone may only point inside an
    // elliptical cone around the body's down (axis -1) or up (axis +1) direction.
    // frame 0 = chest frame, 1 = pelvis frame. side -1 left, +1 right (decides
    // which way "out" points). Angles in radians.
    struct BallLimit {
        uint8_t joint, child;
        uint8_t frame;
        int8_t axis, side;
        float out, in, fwd, back;
    };
    // Collision capsule between two particles. Capsule pairs never overlap.
    struct Capsule { uint8_t a, b; float radius; };
    struct CapsulePair { uint8_t s0, s1; };

    // Call after Initialise(). facing: the ped's real forward direction (used
    // to detect swapped left/right naming). radiusScale scales body size.
    bool SetupBody(const HingeLimit *hinges, uint8_t hingeCount,
                   const BallLimit *balls, uint8_t ballCount,
                   const Capsule *caps, uint8_t capCount,
                   const CapsulePair *pairs, uint8_t pairCount,
                   const Vec3 &facing, float radiusScale);

    // test helpers
    bool GetFrame(uint8_t frame, Vec3 *right, Vec3 *up, Vec3 *forward) const;
    float GetPairMinDistance(uint8_t pair) const;
    float GetCapsuleDistance(uint8_t pair) const;

    CPedRagdollPhysics();

    bool Initialise(const Vec3 *positions, const float *inverseMasses,
                    uint8_t particleCount, const Constraint *constraints,
                    uint8_t constraintCount);
    void Reset(void);

    // Set every particle's velocity in m/s (used to inherit the ped's motion).
    void SetVelocity(const Vec3 &velocity);
    // Velocity change in m/s on one particle (scaled by its inverse mass).
    void AddImpulse(uint8_t particle, const Vec3 &deltaVelocity);
    // Same change on every particle (whole-body shove).
    void AddImpulseAll(const Vec3 &deltaVelocity);

    // groundZ has particleCount entries (the floor height under each particle).
    void Step(float dt, const float *groundZ, const StepParams &params);

    void Wake(void) { m_sleepFrames = 0; m_asleep = false; }
    bool IsAsleep(void) const { return m_asleep; }
    bool IsHealthy(void) const { return m_healthy; }
    bool IsActive(void) const { return m_active; }
    uint8_t GetParticleCount(void) const { return m_particleCount; }
    const Vec3 *GetPosition(uint8_t particle) const;
    bool IsOnGround(uint8_t particle) const;

private:
    static Vec3 Add(const Vec3 &a, const Vec3 &b);
    static Vec3 Subtract(const Vec3 &a, const Vec3 &b);
    static Vec3 Multiply(const Vec3 &a, float scale);
    static float Length(const Vec3 &v);
    static bool Finite(const Vec3 &v);
    void SolveConstraints(void);

    struct Frame { Vec3 right, up, forward; bool ok; };
    void ComputeFrame(uint8_t k, Frame *out) const;
    void BuildFrames(void);
    void ApplySpineTwist(void);
    void ApplyHinge(const HingeLimit &h);
    void ApplyBall(const BallLimit &b);
    void ApplyLimits(void);
    void SolveCollisions(void);

    HingeLimit m_hinges[MAX_HINGES];
    BallLimit m_balls[MAX_BALLS];
    Capsule m_caps[MAX_CAPSULES];
    CapsulePair m_pairs[MAX_PAIRS];
    float m_pairMin[MAX_PAIRS];
    uint8_t m_hingeCount, m_ballCount, m_capCount, m_pairCount;
    float m_facingFlip;
    Frame m_frames[2];

    Particle m_particles[MAX_PARTICLES];
    Constraint m_constraints[MAX_CONSTRAINTS];
    uint8_t m_particleCount;
    uint8_t m_constraintCount;
    float m_lastDt;
    uint16_t m_sleepFrames;
    bool m_asleep;
    bool m_healthy;
    bool m_active;
};

#endif
