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

// The sun has to be at least this high (sine of the angle over the horizon)
// for a shadow, and is at full strength from FULL_SUN_Z.
#define MIN_SUN_Z 0.18f
#define FULL_SUN_Z 0.45f
// longest shadow = this many times the height (about 22 degrees of sun)
#define MAX_SKEW 2.5f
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
static bool
SunSkew(float *a, float *b, float *fade)
{
	CVector sun = CTimeCycle::GetSunDirection();
	if(sun.z < MIN_SUN_Z)
		return false;
	float x = -sun.x / sun.z;
	float y = -sun.y / sun.z;
	float len = Sqrt(x*x + y*y);
	if(len > MAX_SKEW){
		x *= MAX_SKEW / len;
		y *= MAX_SKEW / len;
	}
	*a = x;
	*b = y;
	float f = (sun.z - MIN_SUN_Z) / (FULL_SUN_Z - MIN_SUN_Z);
	*fade = f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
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
