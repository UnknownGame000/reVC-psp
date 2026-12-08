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
#define MAX_SKEW 1.8f
// how dark the copy is, compared with the shadow strength of the time of day
#define SHADOW_ALPHA_SCALE 0.55f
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
	int32 num = RpGeometryGetNumMaterials(geo);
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

static void
RenderPedCopy(CEntity *e, float a, float b, uint8 alpha)
{
	RpClump *clump = (RpClump*)e->m_rwObject;
	if(clump == nil || RwObjectGetType(e->m_rwObject) != rpCLUMP)
		return;
	RpHAnimHierarchy *hier = GetAnimHierarchyFromSkinClump(clump);
	if(hier == nil)
		return;
	// the bone matrices have to be in world space
	if(RpHAnimHierarchyGetFlags(hier) & rpHANIMHIERARCHYLOCALSPACEMATRICES)
		return;
	int32 num = hier->numNodes;
	RwMatrix *mats = RpHAnimHierarchyGetMatrixArray(hier);
	if(mats == nil || num <= 0 || num > MAX_NODES)
		return;

	// ground height under the feet
	CVector pos = e->GetPosition();
	float gz = pos.z + e->GetColModel()->boundingBox.min.z;
	CColPoint colpoint;
	CEntity *hit = nil;
	if(CWorld::ProcessVerticalLine(pos, pos.z - 3.0f, colpoint, hit, true, true, false, true, false, false, nil))
		gz = colpoint.point.z;
	gz += 0.02f;

	// squash every bone matrix onto the ground plane along the sun's rays
	static RwMatrix saved[MAX_NODES];
	memcpy(saved, mats, num * sizeof(RwMatrix));
	for(int32 i = 0; i < num; i++){
		RwMatrix *m = &mats[i];
		m->right.x += a * m->right.z;	m->right.y += b * m->right.z;	m->right.z = 0.0f;
		m->up.x    += a * m->up.z;	m->up.y    += b * m->up.z;	m->up.z    = 0.0f;
		m->at.x    += a * m->at.z;	m->at.y    += b * m->at.z;	m->at.z    = 0.0f;
		float h = m->pos.z - gz;
		m->pos.x += a * h;
		m->pos.y += b * h;
		m->pos.z = gz;
	}

	PlanarCtx ctx;
	ctx.alpha = alpha;
	RpClumpForAllAtomics(clump, PlanarAtomicCB, &ctx);

	memcpy(mats, saved, num * sizeof(RwMatrix));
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
	RwRenderStateSet(rwRENDERSTATEZWRITEENABLE,      (void *)FALSE);
	RwRenderStateSet(rwRENDERSTATEZTESTENABLE,       (void *)TRUE);
	RwRenderStateSet(rwRENDERSTATETEXTUREADDRESS,    (void *)rwTEXTUREADDRESSWRAP);
	// the copy is seen from above: back faces of the squashed model are
	// the ones turned away, so every spot of ground is darkened once
	RwRenderStateSet(rwRENDERSTATECULLMODE,          (void *)rwCULLMODECULLBACK);

	for(int32 i = 0; i < n; i++){
		CEntity *e = ms_ped[i];
		if(e == nil || e->m_rwObject == nil)
			continue;
		float alpha = (float)ms_strength[i] * SHADOW_ALPHA_SCALE * fade;
		if(alpha < 4.0f)
			continue;
		if(alpha > 200.0f)
			alpha = 200.0f;
		RenderPedCopy(e, a, b, (uint8)alpha);
	}

	// (the game's default)
	RwRenderStateSet(rwRENDERSTATECULLMODE,          (void *)rwCULLMODECULLNONE);
}

#endif
