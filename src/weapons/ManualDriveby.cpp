#include "common.h"
#include "ManualDriveby.h"
#include "Vehicle.h"
#include "PlayerPed.h"
#include "World.h"
#include "Sprite.h"
#include "Sprite2d.h"
#include "Camera.h"
#include "WeaponType.h"
#include <math.h>

namespace {
	bool aimHeld;
	const float kForwardZone = 0.52f;	// ~30 degrees: counts as "forward" for bikes
	const float kPi = 3.14159265f;

	struct Delay { int type; int ms; };
	// the mod's [FIREDELAY] defaults
	const Delay delays[] = {
		{ WEAPONTYPE_COLT45, 200 }, { WEAPONTYPE_PYTHON, 600 },
		{ WEAPONTYPE_SHOTGUN, 250 }, { WEAPONTYPE_STUBBY_SHOTGUN, 250 }, { WEAPONTYPE_SPAS12_SHOTGUN, 250 },
		{ WEAPONTYPE_TEC9, 80 }, { WEAPONTYPE_UZI, 40 }, { WEAPONTYPE_SILENCED_INGRAM, 25 }, { WEAPONTYPE_MP5, 65 },
		{ WEAPONTYPE_RUGER, 80 }, { WEAPONTYPE_M4, 55 },
		{ WEAPONTYPE_M60, 80 }, { WEAPONTYPE_MINIGUN, 0 }
	};
	const int numDelays = sizeof(delays) / sizeof(delays[0]);
}

bool
CManualDriveby::IsWeaponAllowed(int weaponType)
{
	for(int i = 0; i < numDelays; i++)
		if(delays[i].type == weaponType)
			return true;
	return false;
}

int
CManualDriveby::FireDelay(int weaponType)
{
	for(int i = 0; i < numDelays; i++)
		if(delays[i].type == weaponType)
			return delays[i].ms;
	return 70;	// the game's original value
}

void
CManualDriveby::SetInput(bool held)
{
	aimHeld = held;
}

bool
CManualDriveby::IsAiming(void)
{
	CPlayerPed *p = FindPlayerPed();
	// manual aim needs the SA style camera (the stick orbits it)
	return aimHeld && CCamera::UseSAVehicleCam() && p && p->InVehicle() && p->m_pMyVehicle &&
		p->m_pMyVehicle->pDriver == p && IsWeaponAllowed(p->GetWeapon()->m_eWeaponType);
}

namespace {
	// the crosshair ray: from the camera, straight along where it looks
	bool CameraRay(CVector *origin, CVector *dir)
	{
		CCam &cam = TheCamera.Cams[TheCamera.ActiveCam];
		CVector d = cam.Front;
		if(d.MagnitudeSqr() < 0.0001f)
			return false;
		d.Normalise();
		*origin = cam.Source;
		*dir = d;
		return true;
	}
	const float kAimDistance = 40.0f;	// metres: where the shot converges on the crosshair
}

float
CManualDriveby::GetYaw(void)
{
	CVehicle *veh = FindPlayerVehicle();
	CVector o, d;
	if(veh == nil || !CameraRay(&o, &d))
		return 1.5707963f;
	return atan2f(DotProduct(d, veh->GetRight()), DotProduct(d, veh->GetForward()));
}

void
CManualDriveby::GetSides(bool *left, bool *right)
{
	// a car driver can only lean out of a side window: forward counts as right
	// (bikes see both false = their forward animation)
	float yaw = GetYaw();
	CPlayerPed *p = FindPlayerPed();
	bool bike = p && p->m_pMyVehicle && p->m_pMyVehicle->IsBike();
	if(bike){
		*left = yaw < -kForwardZone && yaw > -kPi + kForwardZone;
		*right = yaw > kForwardZone && yaw < kPi - kForwardZone;
		if(!*left && !*right && fabsf(yaw) > kPi * 0.5f)
			*right = yaw > 0.0f, *left = yaw <= 0.0f;	// behind: pick the nearer side
	}else{
		*left = yaw < 0.0f;
		*right = !*left;
	}
}

bool
CManualDriveby::GetAimDirection(CVehicle *vehicle, const CVector &source, CVector *dir)
{
	CVector o, d;
	if(vehicle == nil || vehicle != FindPlayerVehicle() || !IsAiming() || !CameraRay(&o, &d))
		return false;
	CVector aimPoint = o + d * kAimDistance;
	CVector v = aimPoint - source;
	if(v.MagnitudeSqr() < 0.01f)
		return false;
	v.Normalise();
	*dir = v;
	return true;
}

void
CManualDriveby::DrawCrosshair(void)
{
	CVector o, d, dummy;
	CVehicle *veh = FindPlayerVehicle();
	if(veh == nil || !IsAiming() || !CameraRay(&o, &d))
		return;
	CVector world = o + d * kAimDistance;
	RwV3d out;
	float w, h;
	if(!CSprite::CalcScreenCoors(world, &out, &w, &h, true))
		return;
	RwRenderStateSet(rwRENDERSTATEVERTEXALPHAENABLE, (void*)TRUE);
	RwRenderStateSet(rwRENDERSTATETEXTURERASTER, nil);
	CRGBA col(255, 220, 60, 230);
	float x = out.x, y = out.y, s = SCREEN_SCALE_Y(7.0f), t = SCREEN_SCALE_Y(1.2f), g = SCREEN_SCALE_Y(2.5f);
	CSprite2d::DrawRect(CRect(x - s, y - t, x - g, y + t), col);
	CSprite2d::DrawRect(CRect(x + g, y - t, x + s, y + t), col);
	CSprite2d::DrawRect(CRect(x - t, y - s, x + t, y - g), col);
	CSprite2d::DrawRect(CRect(x - t, y + g, x + t, y + s), col);
}
