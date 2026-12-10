#include "common.h"

#ifdef PSP

#include "main.h"
#include "Timer.h"
#include "Camera.h"
#include "Timecycle.h"
#include "CutsceneMgr.h"
#include "World.h"
#include "Entity.h"
#include "Ped.h"
#include "PlayerPed.h"
#include "PlayerInfo.h"
#include "RwHelper.h"
#include "ColPoint.h"
#include "../skel/psp/psptune.h"
#include "PlanarShadows.h"

namespace rw { namespace psp { void setStrictDepth(int32 on); extern int32 decalDepthBias; } }

// Day: the sun must be above SUN_MIN_Z (sine of its angle over the horizon);
// the shadow is at full strength from SUN_FULL_Z.
// Night: the same direction turned around is used as a "moon", at half strength.
#define SUN_MIN_Z 0.05f
#define SUN_FULL_Z 0.35f
#define MOON_STRENGTH 0.5f
// below this the shadow is the old blob (the moments sun and moon swap)
#define MIN_STRENGTH 0.15f
// lights lower than this count as this high (keeps shadows from getting too long)
#define MIN_ELEV 0.5f
// longest shadow = this many times the height
#define MAX_SKEW 1.2f
// how dark the copy is, compared with the shadow strength of the time of day
#define SHADOW_ALPHA_SCALE 0.55f
// how far away a wall can be and still get the shadow (metres)
#define WALL_RANGE 5.0f
// how many people can get a shadow on a wall (the checks cost time)
#define MAX_WALL_CASTERS 3
// extra depth bias (towards the camera) while the copies are drawn, max 15 in total
#define SHADOW_EXTRA_BIAS 6
#define MAX_NODES 64
#define MAX_MATS 16

int32 CPlanarShadows::ms_num;
uint32 CPlanarShadows::ms_frame;
CEntity *CPlanarShadows::ms_ped[CPlanarShadows::MAXCASTERS];
int32 CPlanarShadows::ms_strength[CPlanarShadows::MAXCASTERS];

// The squash: a point at height h over the ground plane moves by
// (a*h, b*h) sideways and ends up on the plane.
static float
Ramp(float x)
{
	return x < 0.0f ? 0.0f : x > 1.0f ? 1.0f : x;
}

static bool
SunSkew(float *a, float *b, float *fade)
{
	CVector sun = CTimeCycle::GetSunDirection();
	float lx = sun.x, ly = sun.y, lz = sun.z;
	float f;
	if(lz >= SUN_MIN_Z){
		f = Ramp((lz - SUN_MIN_Z) / (SUN_FULL_Z - SUN_MIN_Z));
	}else if(lz <= -SUN_MIN_Z){
		// night: the moon is on the other side of the sky
		lx = -lx; ly = -ly; lz = -lz;
		f = MOON_STRENGTH * Ramp((lz - SUN_MIN_Z) / (SUN_FULL_Z - SUN_MIN_Z));
	}else
		return false;
	if(f < MIN_STRENGTH)
		return false;
	if(lz < MIN_ELEV)
		lz = MIN_ELEV;
	float x = -lx / lz;
	float y = -ly / lz;
	float len = Sqrt(x*x + y*y);
	if(len > MAX_SKEW){
		x *= MAX_SKEW / len;
		y *= MAX_SKEW / len;
	}
	*a = x;
	*b = y;
	*fade = f;
	return true;
}

void
CPlanarShadows::Reset(void)
{
	ms_num = 0;
	ms_frame = 0;
}

bool
CPlanarShadows::AddPed(CEntity *ped, int32 strength)
{
	if(pspTune.realShadows < 1 || ped == nil)
		return false;
	if(pspTune.realShadows < 2 && ped != (CEntity*)FindPlayerPed())
		return false;
	if(CCutsceneMgr::IsRunning())
		return false;
	if(ped->m_rwObject == nil || RwObjectGetType(ped->m_rwObject) != rpCLUMP)
		return false;
	float a, b, fade;
	if(!SunSkew(&a, &b, &fade))
		return false;

	// the list belongs to one frame (it is thrown away if nothing drew it)
	if(ms_frame != CTimer::GetFrameCounter() || ms_num < 0 || ms_num > MAXCASTERS){
		ms_frame = CTimer::GetFrameCounter();
		ms_num = 0;
	}
	for(int32 i = 0; i < ms_num; i++)
		if(ms_ped[i] == ped)
			return true;
	int32 slot;
	if(ms_num < MAXCASTERS)
		slot = ms_num++;
	else if(ped == (CEntity*)FindPlayerPed())
		slot = MAXCASTERS-1;	// the player always gets one
	else
		return false;
	ms_ped[slot] = ped;
	ms_strength[slot] = strength;
	return true;
}

void
CPlanarShadows::OffsetForSun(CVector &pos, float height)
{
	if(pspTune.realShadows < 1 || CCutsceneMgr::IsRunning())
		return;
	float a, b, fade;
	if(!SunSkew(&a, &b, &fade))
		return;
	pos.x += a * height;
	pos.y += b * height;
}

struct PlanarCtx
{
	uint8 alpha;
};

// Draws one atomic of the person in plain dark colour: every material gets
// black with the shadow alpha, the normal render callback does the rest, and
// the materials are put back (the models are shared by everybody).
static RpAtomic*
PlanarAtomicCB(RpAtomic *atomic, void *data)
{
	PlanarCtx *ctx = (PlanarCtx*)data;
	if(!(RpAtomicGetFlags(atomic) & rpATOMICRENDER))
		return atomic;
	RpGeometry *geo = RpAtomicGetGeometry(atomic);
	if(geo == nil)
		return atomic;
	int32 num = geo->matList.numMaterials;
	if(num <= 0 || num > MAX_MATS)
		return atomic;

	RpMaterial *mat[MAX_MATS];
	RwRGBA saved[MAX_MATS];
	RwRGBA dark;
	dark.red = dark.green = dark.blue = 0;
	dark.alpha = ctx->alpha;
	for(int32 i = 0; i < num; i++){
		mat[i] = RpGeometryGetMaterial(geo, i);
		if(mat[i] == nil){
			// can't be changed safely, put back what was changed so far
			for(int32 j = i-1; j >= 0; j--)
				RpMaterialSetColor(mat[j], &saved[j]);
			return atomic;
		}
		saved[i] = *RpMaterialGetColor(mat[i]);
		RpMaterialSetColor(mat[i], &dark);
	}
	// without this flag the material colour would be ignored
	RwUInt32 flags = RpGeometryGetFlags(geo);
	RpGeometrySetFlags(geo, flags | rpGEOMETRYMODULATEMATERIALCOLOR);

	AtomicDefaultRenderCallBack(atomic);

	RpGeometrySetFlags(geo, flags);
	// backwards: a material that is in the list twice ends up as it was
	for(int32 i = num-1; i >= 0; i--)
		RpMaterialSetColor(mat[i], &saved[i]);
	return atomic;
}

// Squash a matrix onto the plane n.x = d along the direction D:
// a point p goes to p + D*t with t = (d - n.p)/(n.D); directions lose their part along n.
static void
SquashMatrix(RwMatrix *m, const CVector &n, float d, const CVector &D)
{
	float nD = n.x*D.x + n.y*D.y + n.z*D.z;
	if(nD > -0.05f && nD < 0.05f)
		return;
	float inv = 1.0f / nD;
	RwV3d *dirs[3] = { &m->right, &m->up, &m->at };
	for(int32 i = 0; i < 3; i++){
		float t = -(n.x*dirs[i]->x + n.y*dirs[i]->y + n.z*dirs[i]->z) * inv;
		dirs[i]->x += D.x * t;
		dirs[i]->y += D.y * t;
		dirs[i]->z += D.z * t;
	}
	float t = (d - (n.x*m->pos.x + n.y*m->pos.y + n.z*m->pos.z)) * inv;
	m->pos.x += D.x * t;
	m->pos.y += D.y * t;
	m->pos.z += D.z * t;
}

// Two passes: first only the depth (the nearest bit of the flat copy at every pixel),
// then the colour, which only passes where it is that nearest bit. Where arms, gun and
// body overlap, the ground is darkened once and not twice.
static void
DrawPasses(RpClump *clump, RpAtomic *wep, RwFrame *frame, const RwMatrix *flat, PlanarCtx *ctx)
{
	for(int32 pass = 0; pass < 2; pass++){
		rw::psp::setStrictDepth(pass == 0 ? 2 : 0);
		RwRenderStateSet(rwRENDERSTATEZWRITEENABLE, (void *)(pass == 0 ? TRUE : FALSE));
		RpClumpForAllAtomics(clump, PlanarAtomicCB, ctx);
		if(flat){
			RwMatrix back = *RwFrameGetMatrix(frame);
			*RwFrameGetMatrix(frame) = *flat;
			RwFrameUpdateObjects(frame);
			PlanarAtomicCB(wep, ctx);
			*RwFrameGetMatrix(frame) = back;
			RwFrameUpdateObjects(frame);
		}
	}
	rw::psp::setStrictDepth(0);
	RwRenderStateSet(rwRENDERSTATEZWRITEENABLE, (void *)FALSE);
}

// Draws the person (and the gun in the hand) squashed onto one plane.
static void
DrawOnPlane(CPed *ped, RpClump *clump, RpHAnimHierarchy *hier, const CVector &n, float d, const CVector &D, uint8 alpha)
{
	int32 num = hier->numNodes;
	RwMatrix *mats = RpHAnimHierarchyGetMatrixArray(hier);

	static RwMatrix saved[MAX_NODES];
	memcpy(saved, mats, num * sizeof(RwMatrix));

	// the gun's own matrix is the right hand's (like CPed::Render does it)
	RwMatrix hand;
	bool weapon = false;
	RpAtomic *wep = ped->m_pWeaponModel;
	if(wep && ped->m_pFrames[PED_HANDR]){
		int32 idx = RpHAnimIDGetIndex(hier, ped->m_pFrames[PED_HANDR]->nodeID);
		if(idx >= 0 && idx < num && RpAtomicGetFrame(wep)){
			hand = saved[idx];
			weapon = true;
		}
	}

	for(int32 i = 0; i < num; i++)
		SquashMatrix(&mats[i], n, d, D);

	PlanarCtx ctx;
	ctx.alpha = alpha;

	if(weapon){
		RwFrame *frame = RpAtomicGetFrame(wep);
		RwMatrix oldm = *RwFrameGetMatrix(frame);
		RwMatrix flat = hand;
		SquashMatrix(&flat, n, d, D);
		DrawPasses(clump, wep, frame, &flat, &ctx);
		// back to where the game put it
		*RwFrameGetMatrix(frame) = oldm;
		RwFrameUpdateObjects(frame);
	}else
		DrawPasses(clump, nil, nil, nil, &ctx);

	memcpy(mats, saved, num * sizeof(RwMatrix));
}

// Is there wall surface at Q (a point on the plane)? Short rays straight at the plane.
static bool
WallAt(const CVector &Q, const CVector &N)
{
	CColPoint c;
	CEntity *h = nil;
	if(!CWorld::ProcessLineOfSight(Q + N * 0.4f, Q - N * 0.5f, c, h, true, false, false, false, false, true))
		return false;
	return c.normal.x*N.x + c.normal.y*N.y + c.normal.z*N.z > 0.9f;
}

// Looks for a wall where the shadow falls. A wall is looked for sideways at chest height
// (the sun's rays come down, so the shadow only reaches a wall that is near).
// The shadow of the head and of both shoulders must land on that wall, and above the
// ground, or it would hang in the air at the edge of the wall.
static bool
FindWall(const CVector &pos, const CVector &Dn, float gz, CVector *wallN, float *wallD)
{
	float hl = Sqrt(Dn.x*Dn.x + Dn.y*Dn.y);
	if(hl < 0.2f)	// sun nearly overhead: short shadow
		return false;
	CVector hdir(Dn.x/hl, Dn.y/hl, 0.0f);

	CColPoint cp;
	CEntity *hit = nil;
	CVector chest = pos + CVector(0.0f, 0.0f, 0.4f);
	if(!CWorld::ProcessLineOfSight(chest, chest + hdir * WALL_RANGE, cp, hit, true, false, false, false, false, true))
		return false;
	CVector N = cp.normal;
	if(N.z > 0.5f || N.z < -0.5f)	// ground or ceiling, not a wall
		return false;
	if(N.x*hdir.x + N.y*hdir.y > -0.3f)	// the wall must face the person
		return false;
	float d = N.x*cp.point.x + N.y*cp.point.y + N.z*cp.point.z + 0.03f;

	float nD = N.x*Dn.x + N.y*Dn.y + N.z*Dn.z;
	if(nD > -0.2f)	// the light runs along the wall
		return false;

	CVector side(-N.y, N.x, 0.0f);
	float sl = Sqrt(side.x*side.x + side.y*side.y);
	if(sl < 0.01f)
		return false;
	side.x /= sl; side.y /= sl;

	// where the head's shadow lands on the plane
	CVector head = pos + CVector(0.0f, 0.0f, 0.8f);
	float t = (d - (N.x*head.x + N.y*head.y + N.z*head.z)) / nD;
	if(t < 0.0f)
		return false;
	CVector Q = head + Dn * t;
	if(Q.z < gz + 0.2f)	// lands on the ground instead
		return false;
	if(!WallAt(Q, N) || !WallAt(Q + side * 0.5f, N) || !WallAt(Q - side * 0.5f, N))
		return false;
	*wallN = N;
	*wallD = d;
	return true;
}

static void
RenderPedCopy(CEntity *e, float a, float b, uint8 alpha, bool tryWall)
{
	RpClump *clump = (RpClump*)e->m_rwObject;
	if(clump == nil || RwObjectGetType(e->m_rwObject) != rpCLUMP || !e->IsPed())
		return;
	RpHAnimHierarchy *hier = GetAnimHierarchyFromSkinClump(clump);
	if(hier == nil)
		return;
	// the bone matrices have to be in world space
	if(hier->flags & rpHANIMHIERARCHYLOCALSPACEMATRICES)
		return;
	int32 num = hier->numNodes;
	RwMatrix *mats = RpHAnimHierarchyGetMatrixArray(hier);
	if(mats == nil || num <= 0 || num > MAX_NODES)
		return;
	CPed *ped = (CPed*)e;

	// ground height under the feet
	CVector pos = e->GetPosition();
	float gz = pos.z + e->GetColModel()->boundingBox.min.z;
	CColPoint colpoint;
	CEntity *hit = nil;
	if(CWorld::ProcessVerticalLine(pos, pos.z - 3.0f, colpoint, hit, true, true, false, true, false, false, nil))
		gz = colpoint.point.z;
	gz += 0.05f;

	// the rays of the sun go this way
	CVector D(a, b, -1.0f);

	DrawOnPlane(ped, clump, hier, CVector(0.0f, 0.0f, 1.0f), gz, D, alpha);

	if(tryWall){
		float len = Sqrt(D.x*D.x + D.y*D.y + D.z*D.z);
		CVector Dn(D.x/len, D.y/len, D.z/len);
		CVector wn;
		float wd;
		if(FindWall(pos, Dn, gz, &wn, &wd))
			DrawOnPlane(ped, clump, hier, wn, wd, D, alpha);
	}
}

void
CPlanarShadows::Render(void)
{
	int32 n = ms_num;
	ms_num = 0;
	if(n <= 0 || n > MAXCASTERS || ms_frame != CTimer::GetFrameCounter())
		return;
	float a, b, fade;
	if(!SunSkew(&a, &b, &fade))
		return;

	RwRenderStateSet(rwRENDERSTATESRCBLEND,          (void *)rwBLENDSRCALPHA);
	RwRenderStateSet(rwRENDERSTATEDESTBLEND,         (void *)rwBLENDINVSRCALPHA);
	RwRenderStateSet(rwRENDERSTATEVERTEXALPHAENABLE, (void *)TRUE);
	// (depth is written by the first pass of each copy, see DrawPasses)
	RwRenderStateSet(rwRENDERSTATEZTESTENABLE,       (void *)TRUE);
	RwRenderStateSet(rwRENDERSTATETEXTUREADDRESS,    (void *)rwTEXTUREADDRESSWRAP);
	// room between the copy and the ground: pull the copy towards the camera
	int32 oldBias = rw::psp::decalDepthBias;
	rw::psp::decalDepthBias = oldBias + SHADOW_EXTRA_BIAS > 15 ? 15 : oldBias + SHADOW_EXTRA_BIAS;
	// the copy is seen from above: back faces of the squashed model are
	// the ones turned away, so every spot of ground is darkened once
	RwRenderStateSet(rwRENDERSTATECULLMODE,          (void *)rwCULLMODECULLBACK);

	int32 walls = 0;
	for(int32 i = 0; i < n; i++){
		CEntity *e = ms_ped[i];
		if(e == nil || e->m_rwObject == nil)
			continue;
		float alpha = (float)ms_strength[i] * SHADOW_ALPHA_SCALE * fade;
		if(alpha < 4.0f)
			continue;
		if(alpha > 200.0f)
			alpha = 200.0f;
		RenderPedCopy(e, a, b, (uint8)alpha, walls++ < MAX_WALL_CASTERS);
	}

	rw::psp::setStrictDepth(0);
	rw::psp::decalDepthBias = oldBias;
	RwRenderStateSet(rwRENDERSTATEZWRITEENABLE,      (void *)FALSE);
	// (the game's default)
	RwRenderStateSet(rwRENDERSTATECULLMODE,          (void *)rwCULLMODECULLNONE);
}

#endif
