// FIXED VERSION (replaces the drop-in RagdollRuntime.cpp; same header, same hooks).
//
// What was wrong before: leg constraints were crossed, there were no elbow
// points, bone turns used the wrong segments, and bone positions came straight
// from the physics points, so the skin could stretch.
//
// Now the physics only decides how each bone TURNS. Positions are rebuilt from
// the model's own skeleton, so a bone can never be pulled away from its parent.
#include "common.h"
#include "Ped.h"
#include "Vehicle.h"
#include "World.h"
#include "Timer.h"
#include "General.h"
#include "RwHelper.h"
#include "Bones.h"
#include "RagdollImpact.h"
#include "RagdollRuntime.h"

namespace {

// ------------------------------------------------------------------ physics
// distances in metres, time in game steps (1/50 s)

enum {
	RD_PELVIS, RD_CHEST, RD_NECK, RD_HEAD,
	RD_LSHOULDER, RD_LELBOW, RD_LHAND,
	RD_RSHOULDER, RD_RELBOW, RD_RHAND,
	RD_LHIP, RD_LKNEE, RD_LFOOT,
	RD_RHIP, RD_RKNEE, RD_RFOOT,
	RD_NUM_POINTS
};

enum { RD_MAX_STICKS = 48, RD_MAX_NODES = 48, RD_FOLLOW_PARENT = 0xFF };

enum { RD_EXACT, RD_AT_LEAST, RD_AT_MOST };

struct RdStick { uint8 a, b, kind; float len; };

struct RdBody
{
	CVector start[RD_NUM_POINTS];	// pose when the ragdoll began
	CVector pos[RD_NUM_POINTS];
	CVector prev[RD_NUM_POINTS];
	RdStick sticks[RD_MAX_STICKS];
	int numSticks;
};

struct RdSkeleton
{
	int numNodes;
	int8 parent[RD_MAX_NODES];	// -1 for the first bone
	uint8 point[RD_MAX_NODES];	// ragdoll point that turns the bone
};

// rotation, stored as the images of the three axes
struct RdRot
{
	CVector x, y, z;
	CVector Apply(const CVector &v) const { return x*v.x + y*v.y + z*v.z; }
};

static CVector
RdUnit(const CVector &v)
{
	float l = v.Magnitude();
	if(l < 0.0001f) return CVector(0.0f, 0.0f, 1.0f);
	return v*(1.0f/l);
}

static RdRot
RdMul(const RdRot &a, const RdRot &b)
{
	RdRot r = { a.Apply(b.x), a.Apply(b.y), a.Apply(b.z) };
	return r;
}

// shortest rotation that turns direction "from" into direction "to"
static RdRot
RdArc(const CVector &from, const CVector &to)
{
	CVector a = RdUnit(from), b = RdUnit(to);
	CVector v = CrossProduct(a, b);
	float c = DotProduct(a, b);
	CVector axis[3] = { CVector(1.0f, 0.0f, 0.0f), CVector(0.0f, 1.0f, 0.0f), CVector(0.0f, 0.0f, 1.0f) };
	CVector out[3];
	if(c < -0.999f){
		CVector n = RdUnit(CrossProduct(a, a.x*a.x < 0.8f ? axis[0] : axis[1]));
		for(int i = 0; i < 3; i++)
			out[i] = n*(2.0f*DotProduct(n, axis[i])) - axis[i];
	}else{
		for(int i = 0; i < 3; i++)
			out[i] = axis[i]*c + CrossProduct(v, axis[i]) + v*(DotProduct(v, axis[i])/(1.0f + c));
	}
	RdRot r = { out[0], out[1], out[2] };
	return r;
}

// rotation of the hips or chest, from its "up" and "side" before and after
static RdRot
RdFrame(const CVector &up0, const CVector &side0, const CVector &up1, const CVector &side1)
{
	CVector z0 = RdUnit(up0), z1 = RdUnit(up1);
	CVector x0 = RdUnit(side0 - z0*DotProduct(side0, z0));
	CVector x1 = RdUnit(side1 - z1*DotProduct(side1, z1));
	CVector y0 = CrossProduct(z0, x0), y1 = CrossProduct(z1, x1);
	CVector axis[3] = { CVector(1.0f, 0.0f, 0.0f), CVector(0.0f, 1.0f, 0.0f), CVector(0.0f, 0.0f, 1.0f) };
	CVector out[3];
	for(int i = 0; i < 3; i++)
		out[i] = x1*DotProduct(x0, axis[i]) + y1*DotProduct(y0, axis[i]) + z1*DotProduct(z0, axis[i]);
	RdRot r = { out[0], out[1], out[2] };
	return r;
}

static void
RdAddStick(RdBody &body, int a, int b, float scale, int kind)
{
	RdStick &s = body.sticks[body.numSticks++];
	s.a = a;
	s.b = b;
	s.kind = kind;
	s.len = (body.pos[a] - body.pos[b]).Magnitude()*scale;
}

static void
RdAddMin(RdBody &body, int a, int b, float len)
{
	RdAddStick(body, a, b, 1.0f, RD_AT_LEAST);
	RdStick &s = body.sticks[body.numSticks-1];
	if(len < s.len) s.len = len;
}

static void
RdAddMax(RdBody &body, int a, int b, float len)
{
	RdAddStick(body, a, b, 1.0f, RD_AT_MOST);
	RdStick &s = body.sticks[body.numSticks-1];
	if(len > s.len) s.len = len;
}

static void
RdInit(RdBody &body, const CVector *points, const CVector &velocity)
{
	for(int i = 0; i < RD_NUM_POINTS; i++){
		body.start[i] = body.pos[i] = points[i];
		body.prev[i] = points[i] - velocity;
	}
	body.numSticks = 0;

	static const uint8 rigid[][2] = {
		// torso
		{RD_PELVIS, RD_CHEST}, {RD_CHEST, RD_NECK}, {RD_PELVIS, RD_NECK},
		{RD_CHEST, RD_LSHOULDER}, {RD_CHEST, RD_RSHOULDER},
		{RD_NECK, RD_LSHOULDER}, {RD_NECK, RD_RSHOULDER}, {RD_LSHOULDER, RD_RSHOULDER},
		{RD_PELVIS, RD_LHIP}, {RD_PELVIS, RD_RHIP}, {RD_LHIP, RD_RHIP},
		{RD_CHEST, RD_LHIP}, {RD_CHEST, RD_RHIP},
		{RD_PELVIS, RD_LSHOULDER}, {RD_PELVIS, RD_RSHOULDER},
		// stop the waist twisting round
		{RD_LSHOULDER, RD_LHIP}, {RD_RSHOULDER, RD_RHIP},
		{RD_LSHOULDER, RD_RHIP}, {RD_RSHOULDER, RD_LHIP},
		// head and limbs, each joined to its own side
		{RD_NECK, RD_HEAD},
		{RD_LSHOULDER, RD_LELBOW}, {RD_LELBOW, RD_LHAND},
		{RD_RSHOULDER, RD_RELBOW}, {RD_RELBOW, RD_RHAND},
		{RD_LHIP, RD_LKNEE}, {RD_LKNEE, RD_LFOOT},
		{RD_RHIP, RD_RKNEE}, {RD_RKNEE, RD_RFOOT},
	};
	for(int i = 0; i < (int)(sizeof(rigid)/sizeof(rigid[0])); i++)
		RdAddStick(body, rigid[i][0], rigid[i][1], 1.0f, RD_EXACT);

	// joint limits: stop things folding through each other
	RdAddStick(body, RD_CHEST, RD_HEAD, 0.9f, RD_AT_LEAST);
	float arm = (points[RD_LSHOULDER] - points[RD_LELBOW]).Magnitude() + (points[RD_LELBOW] - points[RD_LHAND]).Magnitude();
	float leg = (points[RD_LHIP] - points[RD_LKNEE]).Magnitude() + (points[RD_LKNEE] - points[RD_LFOOT]).Magnitude();
	RdAddMin(body, RD_LSHOULDER, RD_LHAND, arm*0.45f);
	RdAddMin(body, RD_RSHOULDER, RD_RHAND, arm*0.45f);
	RdAddMin(body, RD_LHIP, RD_LFOOT, leg*0.55f);
	RdAddMin(body, RD_RHIP, RD_RFOOT, leg*0.55f);
	RdAddMin(body, RD_LKNEE, RD_RKNEE, 0.16f);
	RdAddMin(body, RD_LFOOT, RD_RFOOT, 0.16f);
	RdAddMin(body, RD_CHEST, RD_LHAND, 0.2f);
	RdAddMin(body, RD_CHEST, RD_RHAND, 0.2f);
	RdAddMin(body, RD_CHEST, RD_LKNEE, 0.4f);
	RdAddMin(body, RD_CHEST, RD_RKNEE, 0.4f);
	// legs must not open into the splits
	float hips = (points[RD_LHIP] - points[RD_RHIP]).Magnitude();
	float thigh = (points[RD_LHIP] - points[RD_LKNEE]).Magnitude();
	RdAddMax(body, RD_LKNEE, RD_RKNEE, hips + thigh*1.2f);
	RdAddMax(body, RD_LFOOT, RD_RFOOT, hips + leg);
}

static void
RdGround(RdBody &body, float groundZ)
{
	for(int i = 0; i < RD_NUM_POINTS; i++){
		float radius = i <= RD_NECK || i == RD_LHIP || i == RD_RHIP ? 0.13f : 0.07f;
		if(body.pos[i].z < groundZ + radius){
			body.pos[i].z = groundZ + radius;
			body.prev[i].x += (body.pos[i].x - body.prev[i].x)*0.4f;
			body.prev[i].y += (body.pos[i].y - body.prev[i].y)*0.4f;
			body.prev[i].z = body.pos[i].z;
		}
	}
}

// one time step; the hips are held near the ped (anchor)
static void
RdStep(RdBody &body, float damping, float groundZ, float anchorX, float anchorY)
{
	for(int i = 0; i < RD_NUM_POINTS; i++){
		CVector v = (body.pos[i] - body.prev[i])*damping;
		float speed = v.Magnitude();
		if(speed > 0.35f) v = v*(0.35f/speed);
		body.prev[i] = body.pos[i];
		body.pos[i] = body.pos[i] + v;
		body.pos[i].z -= 0.008f;	// gravity
	}
	float dx = (anchorX - body.pos[RD_PELVIS].x)*0.3f;
	float dy = (anchorY - body.pos[RD_PELVIS].y)*0.3f;
	body.pos[RD_PELVIS].x += dx;
	body.prev[RD_PELVIS].x += dx;
	body.pos[RD_PELVIS].y += dy;
	body.prev[RD_PELVIS].y += dy;

	for(int it = 0; it < 6; it++){
		for(int i = 0; i < body.numSticks; i++){
			const RdStick &s = body.sticks[i];
			CVector d = body.pos[s.b] - body.pos[s.a];
			float l = d.Magnitude();
			if(l < 0.0001f || (s.kind == RD_AT_LEAST && l >= s.len) || (s.kind == RD_AT_MOST && l <= s.len))
				continue;
			// the leg spread limit is gentle, a hard one never settles
			CVector fix = d*((s.kind == RD_AT_MOST ? 0.03f : 0.5f)*(l - s.len)/l);
			body.pos[s.a] = body.pos[s.a] + fix;
			body.pos[s.b] = body.pos[s.b] - fix;
		}
		RdGround(body, groundZ);
	}
}

// how each body part has turned since the start
static void
RdRotations(const RdBody &body, RdRot *rot)
{
	const CVector *a = body.start, *b = body.pos;
	RdRot pelvis = RdFrame(a[RD_CHEST] - a[RD_PELVIS], a[RD_RHIP] - a[RD_LHIP],
	                       b[RD_CHEST] - b[RD_PELVIS], b[RD_RHIP] - b[RD_LHIP]);
	RdRot chest = RdFrame(a[RD_NECK] - a[RD_CHEST], a[RD_RSHOULDER] - a[RD_LSHOULDER],
	                      b[RD_NECK] - b[RD_CHEST], b[RD_RSHOULDER] - b[RD_LSHOULDER]);
	rot[RD_PELVIS] = pelvis;
	rot[RD_CHEST] = chest;

	// the bone from point p to point c turns onto its new direction
#define RD_BONE(p, c, parent) \
	rot[p] = RdMul(RdArc((parent).Apply(a[c] - a[p]), b[c] - b[p]), (parent))
	RD_BONE(RD_NECK, RD_HEAD, chest);
	rot[RD_HEAD] = rot[RD_NECK];
	RD_BONE(RD_LSHOULDER, RD_LELBOW, chest);
	RD_BONE(RD_LELBOW, RD_LHAND, rot[RD_LSHOULDER]);
	rot[RD_LHAND] = rot[RD_LELBOW];
	RD_BONE(RD_RSHOULDER, RD_RELBOW, chest);
	RD_BONE(RD_RELBOW, RD_RHAND, rot[RD_RSHOULDER]);
	rot[RD_RHAND] = rot[RD_RELBOW];
	RD_BONE(RD_LHIP, RD_LKNEE, pelvis);
	RD_BONE(RD_LKNEE, RD_LFOOT, rot[RD_LHIP]);
	rot[RD_LFOOT] = rot[RD_LKNEE];
	RD_BONE(RD_RHIP, RD_RKNEE, pelvis);
	RD_BONE(RD_RKNEE, RD_RFOOT, rot[RD_RHIP]);
	rot[RD_RFOOT] = rot[RD_RKNEE];
#undef RD_BONE
}

static CVector Vec(const RwV3d &v) { return CVector(v.x, v.y, v.z); }
static void SetVec(RwV3d &v, const CVector &c) { v.x = c.x; v.y = c.y; v.z = c.z; }

static void
RdPose(const RdBody &body, const RdSkeleton &skel, const RwMatrix *start, RwMatrix *out)
{
	RdRot rot[RD_NUM_POINTS];
	RdRot nodeRot[RD_MAX_NODES];
	CVector nodePos[RD_MAX_NODES];
	RdRotations(body, rot);

	for(int i = 0; i < skel.numNodes; i++){
		int p = skel.point[i];
		int up = skel.parent[i];
		CVector old = Vec(start[i].pos);
		if(up < 0){
			nodeRot[i] = rot[RD_PELVIS];
			nodePos[i] = body.pos[RD_PELVIS] + rot[RD_PELVIS].Apply(old - body.start[RD_PELVIS]);
		}else{
			nodeRot[i] = p == RD_FOLLOW_PARENT ? nodeRot[up] : rot[p];
			// always the same place on its parent: no stretching
			nodePos[i] = nodePos[up] + nodeRot[up].Apply(old - Vec(start[up].pos));
		}
		SetVec(out[i].right, nodeRot[i].Apply(Vec(start[i].right)));
		SetVec(out[i].up, nodeRot[i].Apply(Vec(start[i].up)));
		SetVec(out[i].at, nodeRot[i].Apply(Vec(start[i].at)));
		SetVec(out[i].pos, nodePos[i]);
	}
}

// ------------------------------------------------------------------ game side

static const int32 aPointBone[RD_NUM_POINTS] = {
	BONE_pelvis, BONE_spine1, BONE_neck, BONE_head,
	BONE_l_upperarm, BONE_l_forearm, BONE_l_hand,
	BONE_r_upperarm, BONE_r_forearm, BONE_r_hand,
	BONE_l_thigh, BONE_l_calf, BONE_l_foot,
	BONE_r_thigh, BONE_r_calf, BONE_r_foot,
};

enum { RD_SLOTS = 12 };

struct Hit
{
	CPed *ped;
	uint32 frame;
	CVector dir;			// away from the attacker
	CPedRagdollImpact::HitClass cls;
	float scale;
	float speedOverride;		// m/s, for cars
	int point;
};

struct Slot
{
	CPed *ped;
	bool captured;
	bool asleep;
	uint32 startFrame, lastFrame, lastPush;
	float timeLeft;
	float groundZ;
	float anchorOffX, anchorOffY, restX, restY, restZ;
	int stepsTaken, stillSteps;
	Hit hit;			// the blow that killed him
	RdBody body;
	RdSkeleton skel;
	RwMatrix start[RD_MAX_NODES];
};

static Slot slots[RD_SLOTS];
static Hit pending;
static CPed *blastPed;		// who OnExplosion handled last, and when
static uint32 blastFrame;
static CPedRagdollRuntime::Stats stats;

static Slot*
FindSlot(CPed *ped)
{
	for(int i = 0; i < RD_SLOTS; i++)
		if(slots[i].ped == ped)
			return &slots[i];
	return nil;
}

static bool
IsRecent(const Hit &hit, CPed *ped)
{
	return hit.ped == ped && CTimer::GetFrameCounter() - hit.frame <= 2;
}

static void
Push(RdBody &body, int point, const CVector &velocity)
{
	body.prev[point] = body.prev[point] - velocity;
}

static void
ApplyHit(RdBody &body, const Hit &hit, float strength)
{
	if(hit.cls == CPedRagdollImpact::HIT_NONE)
		return;
	const CPedRagdollImpact::Profile &p = CPedRagdollImpact::GetProfile(hit.cls);
	// tables are in m/s, one game step is 1/50 s
	float scale = hit.scale*strength/50.0f;
	float along = hit.speedOverride > 0.0f ? hit.speedOverride*strength/50.0f : p.horizontal*scale;

	CVector all(hit.dir.x*along, hit.dir.y*along, p.vertical*scale);
	if(hit.cls == CPedRagdollImpact::HIT_EXPLOSION)
		all.z += hit.dir.z*along*0.5f;
	for(int i = 0; i < RD_NUM_POINTS; i++)
		Push(body, i, all);
	Push(body, hit.point, hit.dir*(p.hitBoost*scale));

	CVector side(-hit.dir.y*p.tumble*scale, hit.dir.x*p.tumble*scale, 0.0f);
	Push(body, RD_LHAND, side);
	Push(body, RD_RHAND, side*-1.0f);
	Push(body, RD_LFOOT, side);
	Push(body, RD_RFOOT, side*-1.0f);
	stats.hitsApplied++;
}

static void
FindGround(Slot &slot)
{
	const CVector &hips = slot.body.pos[RD_PELVIS];
	CVector from(hips.x, hips.y, hips.z + 0.3f);
	CColPoint point;
	CEntity *entity;
	float feet = slot.ped->GetPosition().z - 1.04f;	// where the game says he rests
	slot.groundZ = feet;
	// standing, but the floor found is far below: he is on a boat, roof or object
	if(CWorld::ProcessVerticalLine(from, from.z - 20.0f, point, entity, true, false, false, false, false, false, nil) &&
	   (point.point.z > feet - 0.7f || !slot.ped->bIsStanding))
		slot.groundZ = point.point.z;
}

// read the animated skeleton (must be called right after it was updated)
static bool
Capture(Slot &slot, RpHAnimHierarchy *hier)
{
	CPed *ped = slot.ped;
	int numNodes = hier->numNodes;
	if(numNodes <= 0 || numNodes > RD_MAX_NODES)
		return false;
	RwMatrix *matrices = RpHAnimHierarchyGetMatrixArray(hier);

	CVector points[RD_NUM_POINTS];
	int index[RD_NUM_POINTS];
	for(int i = 0; i < RD_NUM_POINTS; i++){
		index[i] = RpHAnimIDGetIndex(hier, aPointBone[i]);
		if(index[i] < 0 || index[i] >= numNodes)
			return false;
		points[i] = Vec(matrices[index[i]].pos);
	}

	// parent of every bone, in the same order librw builds the matrices
	int stack[RD_MAX_NODES+1];
	int sp = 0, parent = -1;
	stack[sp++] = -1;
	for(int i = 0; i < numNodes; i++){
		slot.skel.parent[i] = parent;
		slot.skel.point[i] = RD_FOLLOW_PARENT;
		slot.start[i] = matrices[i];
		int flags = hier->nodeInfo[i].flags;
		if((flags & rpHANIMPUSHPARENTMATRIX) && sp <= RD_MAX_NODES)
			stack[sp++] = parent;
		parent = i;
		if((flags & rpHANIMPOPPARENTMATRIX) && sp > 0)
			parent = stack[--sp];
	}
	slot.skel.numNodes = numNodes;
	for(int i = 0; i < RD_NUM_POINTS; i++)
		slot.skel.point[index[i]] = i;
	int spine = RpHAnimIDGetIndex(hier, BONE_spine);
	if(spine >= 0 && spine < numNodes)
		slot.skel.point[spine] = RD_PELVIS;
	// collar bones turn with the chest, even when they hang from the neck
	int collarL = RpHAnimIDGetIndex(hier, BONE_l_clavicle);
	int collarR = RpHAnimIDGetIndex(hier, BONE_r_clavicle);
	if(collarL >= 0 && collarL < numNodes)
		slot.skel.point[collarL] = RD_CHEST;
	if(collarR >= 0 && collarR < numNodes)
		slot.skel.point[collarR] = RD_CHEST;

	RdInit(slot.body, points, ped->m_vecMoveSpeed);

	// a small push so he does not just fold straight down
	CVector push = ped->GetForward() * -0.035f;
	push.x += CGeneral::GetRandomNumberInRange(-0.02f, 0.02f);
	push.y += CGeneral::GetRandomNumberInRange(-0.02f, 0.02f);
	Push(slot.body, RD_CHEST, push*0.7f);
	Push(slot.body, RD_NECK, push);
	Push(slot.body, RD_HEAD, push);
	if(slot.hit.ped == ped)
		ApplyHit(slot.body, slot.hit, 1.0f);

	slot.anchorOffX = points[RD_PELVIS].x - ped->GetPosition().x;
	slot.anchorOffY = points[RD_PELVIS].y - ped->GetPosition().y;
	slot.timeLeft = 0.0f;
	slot.stepsTaken = 0;
	slot.stillSteps = 0;
	slot.asleep = false;
	slot.captured = true;
	FindGround(slot);
	return true;
}

static void
Simulate(Slot &slot)
{
	float x = slot.ped->GetPosition().x;
	float y = slot.ped->GetPosition().y;
	float z = slot.ped->GetPosition().z;
	if(slot.asleep){
		if(Abs(x - slot.restX) < 0.2f && Abs(y - slot.restY) < 0.2f && Abs(z - slot.restZ) < 0.3f)
			return;
		slot.asleep = false;	// something moved him
		slot.stepsTaken = 0;
		slot.stillSteps = 0;
	}

	slot.timeLeft += CTimer::GetTimeStep();
	if(slot.timeLeft > 3.0f)
		slot.timeLeft = 3.0f;
	while(slot.timeLeft >= 1.0f){
		slot.timeLeft -= 1.0f;
		if(slot.stepsTaken % 5 == 4)
			FindGround(slot);
		// after two seconds calm him down so he does not jitter
		float damping = slot.stepsTaken < 100 ? 0.98f : 0.85f;
		RdStep(slot.body, damping, slot.groundZ, x + slot.anchorOffX, y + slot.anchorOffY);
		slot.stepsTaken++;

		float fastest = 0.0f;
		for(int i = 0; i < RD_NUM_POINTS; i++)
			fastest = Max(fastest, (slot.body.pos[i] - slot.body.prev[i]).MagnitudeSqr());
		slot.stillSteps = fastest < 0.004f*0.004f ? slot.stillSteps + 1 : 0;
		if(slot.stillSteps > 25 || slot.stepsTaken > 400){
			slot.asleep = true;
			slot.restX = x;
			slot.restY = y;
			slot.restZ = z;
			slot.timeLeft = 0.0f;
			break;
		}
	}
}

static CPedRagdollImpact::HitClass
ClassifyWeapon(eWeaponType method)
{
	typedef CPedRagdollImpact I;
	switch(method){
	case WEAPONTYPE_COLT45: case WEAPONTYPE_PYTHON:
		return I::HIT_PISTOL;
	case WEAPONTYPE_TEC9: case WEAPONTYPE_UZI: case WEAPONTYPE_SILENCED_INGRAM:
	case WEAPONTYPE_MP5: case WEAPONTYPE_UZI_DRIVEBY:
		return I::HIT_SMG;
	case WEAPONTYPE_SHOTGUN: case WEAPONTYPE_SPAS12_SHOTGUN: case WEAPONTYPE_STUBBY_SHOTGUN:
		return I::HIT_SHOTGUN;
	case WEAPONTYPE_M4: case WEAPONTYPE_RUGER:
		return I::HIT_RIFLE;
	case WEAPONTYPE_SNIPERRIFLE: case WEAPONTYPE_LASERSCOPE:
		return I::HIT_SNIPER;
	case WEAPONTYPE_M60: case WEAPONTYPE_MINIGUN: case WEAPONTYPE_HELICANNON:
		return I::HIT_HEAVY;
	case WEAPONTYPE_UNARMED: case WEAPONTYPE_BRASSKNUCKLE: case WEAPONTYPE_SCREWDRIVER:
	case WEAPONTYPE_KNIFE: case WEAPONTYPE_HAMMER: case WEAPONTYPE_CLEAVER:
	case WEAPONTYPE_NIGHTSTICK:
		return I::HIT_MELEE_LIGHT;
	case WEAPONTYPE_GOLFCLUB: case WEAPONTYPE_BASEBALLBAT: case WEAPONTYPE_MACHETE:
	case WEAPONTYPE_KATANA: case WEAPONTYPE_CHAINSAW:
		return I::HIT_MELEE_HEAVY;
	case WEAPONTYPE_GRENADE: case WEAPONTYPE_DETONATOR_GRENADE: case WEAPONTYPE_ROCKET:
	case WEAPONTYPE_ROCKETLAUNCHER: case WEAPONTYPE_EXPLOSION:
		return I::HIT_EXPLOSION;
	case WEAPONTYPE_RAMMEDBYCAR: case WEAPONTYPE_RUNOVERBYCAR:
		return I::HIT_VEHICLE;
	default:
		return I::HIT_NONE;
	}
}

// a blow on a body already in ragdoll moves it now; otherwise remember it
static void
RecordHit(const Hit &hit)
{
	Slot *slot = FindSlot(hit.ped);
	if(slot == nil){
		pending = hit;
		return;
	}
	if(!slot->captured){
		slot->hit = hit;
		return;
	}
	// rapid fire must not drag the body around: one push per short while
	if(hit.cls != CPedRagdollImpact::HIT_EXPLOSION && hit.frame - slot->lastPush < 12)
		return;
	slot->lastPush = hit.frame;
	slot->asleep = false;
	slot->stepsTaken = 0;
	slot->stillSteps = 0;
	ApplyHit(slot->body, hit, 0.5f);
}

}	// namespace

void
CPedRagdollRuntime::Start(CPed *ped, int dieAnim)
{
	if(ped == nil || FindSlot(ped) != nil)
		return;

	// keep the normal death in cars and water
	if(ped->bInVehicle || ped->m_attachedTo || ped->m_nPedState == PED_DRIVING || ped->m_nPedState == PED_ENTER_CAR ||
	   ped->m_nPedState == PED_CARJACK || ped->m_nPedState == PED_EXIT_CAR ||
	   dieAnim == ANIM_STD_DROWN || ped->bIsInWater || ped->bIsDrowning ||
	   (dieAnim == ANIM_STD_NUM && ped->m_nPedState != PED_FALL)){
		stats.refused++;
		return;
	}

	// a free slot, or one whose body has been off screen for a while
	uint32 frame = CTimer::GetFrameCounter();
	Slot *slot = FindSlot(nil);
	if(slot == nil){
		for(int i = 0; i < RD_SLOTS; i++)
			if(frame - slots[i].lastFrame > 100 && (slot == nil || slots[i].lastFrame < slot->lastFrame))
				slot = &slots[i];
		if(slot == nil){
			stats.refused++;
			return;
		}
	}

	// the skeleton is read later, in ApplyPose, when it is up to date
	slot->ped = ped;
	slot->captured = false;
	slot->startFrame = frame;
	slot->lastFrame = frame;
	slot->lastPush = 0;
	slot->hit.ped = nil;
	if(IsRecent(pending, ped))
		slot->hit = pending;
	pending.ped = nil;
	stats.started++;
}

void
CPedRagdollRuntime::Update(CPed *ped, float dt)
{
	Slot *slot = FindSlot(ped);
	if(slot && (!ped->DyingOrDead() || ped->bIsInWater))
		slot->ped = nil;	// revived, or fell in water
}

void
CPedRagdollRuntime::ApplyPose(CPed *ped)
{
	Slot *slot = FindSlot(ped);
	if(slot == nil)
		return;
	if(!ped->DyingOrDead() || ped->bIsInWater || ped->bInVehicle || ped->m_attachedTo ||
	   !IsClumpSkinned(ped->GetClump())){
		slot->ped = nil;
		return;
	}
	RpHAnimHierarchy *hier = GetAnimHierarchyFromSkinClump(ped->GetClump());
	if(hier == nil || (hier->flags & rpHANIMHIERARCHYLOCALSPACEMATRICES))
		return;

	uint32 frame = CTimer::GetFrameCounter();
	if(!slot->captured){
		// died out of sight: leave him lying as the animation left him
		if(frame - slot->startFrame > 10 || !Capture(*slot, hier)){
			slot->ped = nil;
			stats.fellBack++;
			return;
		}
		slot->lastFrame = frame;
	}else{
		if(hier->numNodes != slot->skel.numNodes)
			return;
		// teleported (hospital, script): drop the ragdoll
		CVector apart = ped->GetPosition() - slot->body.pos[RD_PELVIS];
		if(Abs(apart.x) > 5.0f || Abs(apart.y) > 5.0f || Abs(apart.z) > 5.0f){
			slot->ped = nil;
			return;
		}
		if(slot->lastFrame != frame){
			slot->lastFrame = frame;
			Simulate(*slot);
		}
	}

	RwMatrix *matrices = RpHAnimHierarchyGetMatrixArray(hier);
	RdPose(slot->body, slot->skel, slot->start, matrices);

	// keep a shot-off head hidden
	if(ped->bBodyPartJustCameOff && ped->m_bodyPartBleeding == PED_HEAD){
		int head = RpHAnimIDGetIndex(hier, BONE_head);
		if(head >= 0){
			CVector zero(0.0f, 0.0f, 0.0f);
			SetVec(matrices[head].right, zero);
			SetVec(matrices[head].up, zero);
			SetVec(matrices[head].at, zero);
		}
	}
}

void
CPedRagdollRuntime::Stop(CPed *ped)
{
	if(ped == nil)
		return;
	if(pending.ped == ped)
		pending.ped = nil;
	Slot *slot = FindSlot(ped);
	if(slot)
		slot->ped = nil;
}

bool
CPedRagdollRuntime::IsActive(CPed *ped)
{
	return ped != nil && FindSlot(ped) != nil;
}

void
CPedRagdollRuntime::OnDamage(CPed *victim, CEntity *source, eWeaponType method,
                             float damage, int pedPiece, unsigned char localDir)
{
	typedef CPedRagdollImpact I;
	I::HitClass cls = ClassifyWeapon(method);
	if(victim == nil || cls == I::HIT_NONE)
		return;
	// OnExplosion has already handled this blast
	if(cls == I::HIT_EXPLOSION && blastPed == victim && blastFrame == CTimer::GetFrameCounter())
		return;

	Hit hit;
	hit.ped = victim;
	hit.frame = CTimer::GetFrameCounter();
	hit.cls = cls;
	hit.scale = I::Scale(cls, damage, 1.0f);
	hit.speedOverride = 0.0f;
	hit.dir = CVector(0.0f, 0.0f, 0.0f);

	if(source != nil && source != (CEntity*)victim){
		if(source->IsVehicle() && cls == I::HIT_VEHICLE){
			CVector v = ((CVehicle*)source)->m_vecMoveSpeed;
			v.z = 0.0f;
			float speed = v.Magnitude();
			if(speed > 0.001f){
				hit.dir = v*(1.0f/speed);
				hit.speedOverride = Min(Max(speed*45.0f, 2.5f), 25.0f);
			}
		}
		if(hit.dir.MagnitudeSqr() < 0.5f){
			hit.dir = victim->GetPosition() - source->GetPosition();
			hit.dir.z = 0.0f;
		}
	}
	if(hit.dir.MagnitudeSqr() < 0.0001f)
		hit.dir = victim->GetForward() * -1.0f;
	hit.dir = RdUnit(hit.dir);

	switch(pedPiece){
	case 2: hit.point = RD_LELBOW; break;
	case 3: hit.point = RD_RELBOW; break;
	case 4: hit.point = RD_LKNEE; break;
	case 5: hit.point = RD_RKNEE; break;
	case 6: hit.point = RD_HEAD; break;
	default: hit.point = RD_CHEST; break;
	}
	RecordHit(hit);
}

void
CPedRagdollRuntime::OnExplosion(CPed *victim, const CVector &origin, float strength01)
{
	typedef CPedRagdollImpact I;
	if(victim == nil)
		return;
	Hit hit;
	hit.ped = victim;
	hit.frame = CTimer::GetFrameCounter();
	hit.cls = I::HIT_EXPLOSION;
	hit.scale = I::Scale(I::HIT_EXPLOSION, 0.0f, strength01);
	hit.speedOverride = 0.0f;
	hit.point = RD_CHEST;
	hit.dir = RdUnit(victim->GetPosition() - origin);
	if(hit.dir.z < 0.35f){
		hit.dir.z = 0.35f;
		hit.dir = RdUnit(hit.dir);
	}
	blastPed = victim;
	blastFrame = hit.frame;
	RecordHit(hit);
}

void
CPedRagdollRuntime::GetStats(Stats *out)
{
	if(out == nil)
		return;
	*out = stats;
	out->active = 0;
	out->asleep = 0;
	for(int i = 0; i < RD_SLOTS; i++)
		if(slots[i].ped){
			out->active++;
			if(slots[i].asleep)
				out->asleep++;
		}
}
