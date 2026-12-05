#include "common.h"
#include "ManualDriveby.h"
#include "Vehicle.h"
#include "PlayerPed.h"
#include "World.h"
#include "Sprite.h"
#include "Sprite2d.h"
#include "WeaponType.h"
#include <math.h>

namespace {
	bool aimHeld;
	float yaw = 1.5707963f;		// start looking out of the right window
	const float kDeadzone = 0.35f;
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
CManualDriveby::SetInput(bool held, float sx, float sy)
{
	aimHeld = held;
	if(held && sx*sx + sy*sy > kDeadzone*kDeadzone){
		// stick up = forward, right = right window, down = behind
		yaw = atan2f(sx, -sy);
	}
}

bool
CManualDriveby::IsAiming(void)
{
	CPlayerPed *p = FindPlayerPed();
	return aimHeld && p && p->InVehicle() && p->m_pMyVehicle && p->m_pMyVehicle->pDriver == p &&
		IsWeaponAllowed(p->GetWeapon()->m_eWeaponType);
}

float
CManualDriveby::GetYaw(void)
{
	return yaw;
}

void
CManualDriveby::GetSides(bool *left, bool *right)
{
	// a car driver can only lean out of a side window: forward counts as right
	// (bikes see both false = their forward animation)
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
CManualDriveby::GetAimDirection(CVehicle *vehicle, CVector *dir)
{
	if(vehicle == nil || vehicle != FindPlayerVehicle() || !IsAiming())
		return false;
	CVector d = vehicle->GetRight() * sinf(yaw) + vehicle->GetForward() * cosf(yaw);
	d.z += 0.03f;	// shots from the window carry slightly upward
	d.Normalise();
	*dir = d;
	return true;
}

void
CManualDriveby::DrawCrosshair(void)
{
	CVector dir;
	CVehicle *veh = FindPlayerVehicle();
	if(!GetAimDirection(veh, &dir))
		return;
	CVector world = veh->GetPosition() + CVector(0.0f, 0.0f, 0.9f) + dir * 35.0f;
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
