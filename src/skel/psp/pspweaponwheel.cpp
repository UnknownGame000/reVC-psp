// GTA VC style weapon wheel for the reVC PSP port (rebuilt from scratch; the
// original LSDCXX_WeaponWheelVC.asi is a Windows plugin and cannot run here).
//
// Open:   hold D-pad LEFT + RIGHT together (PPSSPP: bind one key / a custom
//         button to both; a real PSP's D-pad cannot press both, so the game
//         never uses that combination)  OR  hold SELECT for ~0.35 s.
//         A short SELECT tap still changes the camera as before.
// Pick:   analog stick = slice, L / R = previous / next slice.
// Apply:  release the open button. The game slows down while the wheel is open.
#include <pspctrl.h>
#include <math.h>
#include "common.h"
#include "Font.h"
#include "Text.h"
#include "Sprite2d.h"
#include "Frontend.h"
#include "CutsceneMgr.h"
#include "PlayerPed.h"
#include "World.h"
#include "Hud.h"
#include "Timer.h"
#include "Camera.h"
#include "ModelInfo.h"
#include "TxdStore.h"
#include "WeaponInfo.h"
#include "Vehicle.h"
#include "ManualDriveby.h"

namespace {
	const uint32 kHoldMs = 350;       // SELECT hold time that opens the wheel
	const uint32 kGraceMs = 200;      // ignore D-pad L/R right after closing
	const float kSlowScale = 0.2f;    // time scale while open
	const float kStickDeadzone = 0.4f;

	struct Item {
		int slot;
		int type;
		int ammo;
		bool melee;
	};
	Item items[TOTAL_WEAPON_SLOTS];
	int count;
	int selIndex;
	bool open, openedBySelect, selPending, prevSelDown;
	uint32 selDownMs, graceUntil, oldB;
	float savedScale = 1.0f;

	// GTA VC weapon names, indexed by eWeaponType.
	const char *weaponNames[] = {
		"Unarmed", "Brass Knuckles", "Screwdriver", "Golf Club", "Nightstick",
		"Knife", "Baseball Bat", "Hammer", "Meat Cleaver", "Machete", "Katana",
		"Chainsaw", "Grenade", "Remote Grenade", "Tear Gas", "Molotov Cocktail",
		"Rocket", "Pistol", ".357", "Shotgun", "SPAS-12", "Stubby Shotgun",
		"Tec-9", "Uzi", "Ingram SL", "MP5", "M4", "Ruger", "Sniper Rifle",
		"Laser Sniper", "RPG", "Flamethrower", "M60", "Minigun", "Detonator",
		"Heli Cannon", "Camera"
	};
	const int numNames = sizeof(weaponNames) / sizeof(weaponNames[0]);

	bool wheelAllowed(CPlayerPed *p)
	{
		if(p == nil || FrontEndMenuManager.m_bMenuActive || CCutsceneMgr::IsRunning() || CTimer::GetIsPaused())
			return false;
		if(p->DyingOrDead() || p->bDontAllowWeaponChange || p->m_pPointGunAt)
			return false;
		// driving: only the driver of a car / bike / boat-like ground vehicle (manual drive-by weapons)
		if(p->InVehicle()){
			CVehicle *v = p->m_pMyVehicle;
			if(v == nil || v->pDriver != p || v->IsHeli() || v->IsPlane())
				return false;
		}
		// first person / scoped weapon modes keep the game's own switching
		switch(TheCamera.PlayerWeaponMode.Mode){
		case CCam::MODE_M16_1STPERSON: case CCam::MODE_M16_1STPERSON_RUNABOUT:
		case CCam::MODE_SNIPER: case CCam::MODE_SNIPER_RUNABOUT:
		case CCam::MODE_ROCKETLAUNCHER: case CCam::MODE_ROCKETLAUNCHER_RUNABOUT:
		case CCam::MODE_CAMERA:
			return false;
		}
		return true;
	}

	void buildItems(CPlayerPed *p)
	{
		count = 0;
		selIndex = 0;
		for(int slot = 0; slot < TOTAL_WEAPON_SLOTS; slot++){
			CWeapon &w = p->GetWeapon(slot);
			bool melee = false;
			if(slot != WEAPONSLOT_UNARMED){
				if(!p->HasWeaponSlot(slot))
					continue;
				CWeaponInfo *info = CWeaponInfo::GetWeaponInfo(w.m_eWeaponType);
				melee = info->m_eWeaponFire == WEAPON_FIRE_MELEE;
				if(!melee && !w.HasWeaponAmmoToBeUsed())
					continue;
				if(p->InVehicle() && !CManualDriveby::IsWeaponAllowed(w.m_eWeaponType))
					continue;	// in a car only the drive-by weapons
			}else
				melee = true;
			items[count].slot = slot;
			items[count].type = w.m_eWeaponType;
			items[count].ammo = w.m_nAmmoTotal;
			items[count].melee = melee;
			if(slot == p->m_currentWeapon)
				selIndex = count;
			count++;
		}
	}

	void openWheel(CPlayerPed *p, bool bySelect)
	{
		buildItems(p);
		open = true;
		openedBySelect = bySelect;
		savedScale = CTimer::GetTimeScale();
		CTimer::SetTimeScale(kSlowScale);
	}

	void closeWheel(CPlayerPed *p, bool apply)
	{
		if(!open)
			return;
		open = false;
		CTimer::SetTimeScale(savedScale);
		if(apply && p && selIndex >= 0 && selIndex < count)
		{
			if(p->InVehicle())
				p->SetCurrentWeapon(items[selIndex].slot);	// no on-foot weapon switch code runs in a car
			else
				p->m_nSelectedWepSlot = items[selIndex].slot;	// ProcessWeaponSwitch does the rest
		}
	}
}

// Raw PSP buttons in, buttons for the game out. While the wheel is open the
// game gets no buttons and a centred stick (Tommy stands still).
uint32
pspWeaponWheelFilter(uint32 b, unsigned char *lx, unsigned char *ly)
{
	uint32 now = CTimer::GetTimeInMillisecondsPauseMode();
	uint32 pressed = b & ~oldB;
	oldB = b;
	CPlayerPed *p = FindPlayerPed();

	if(!wheelAllowed(p)){
		closeWheel(p, false);
		selPending = prevSelDown = false;
		return b;
	}

	bool combo = (b & PSP_CTRL_LEFT) && (b & PSP_CTRL_RIGHT);
	// L+R+Select is the cheat menu: leave it alone
	bool selDown = (b & PSP_CTRL_SELECT) && !(b & (PSP_CTRL_LTRIGGER | PSP_CTRL_RTRIGGER));

	if(!open){
		bool pulse = false;
		if(selDown && !prevSelDown){
			selDownMs = now;
			selPending = true;
		}
		if(selPending && selDown && now - selDownMs >= kHoldMs){
			selPending = false;
			openWheel(p, true);
		}else if(!selDown && prevSelDown && selPending){
			selPending = false;
			pulse = true;		// it was a tap: hand the press to the game now
		}
		prevSelDown = selDown;
		if(!open && combo && now >= graceUntil)
			openWheel(p, false);
		if(!open){
			if(selDown)
				b &= ~PSP_CTRL_SELECT;	// undecided: hold it back
			if(pulse)
				b |= PSP_CTRL_SELECT;
			if(now < graceUntil)
				b &= ~(PSP_CTRL_LEFT | PSP_CTRL_RIGHT);
			return b;
		}
	}
	prevSelDown = selDown;

	// ---- wheel is open ----
	bool trigger = openedBySelect ? selDown : combo;
	if(!trigger){
		closeWheel(p, true);
		graceUntil = now + kGraceMs;
		*lx = *ly = 128;
		return 0;
	}

	if(count > 0){
		if(pressed & PSP_CTRL_LTRIGGER) selIndex = (selIndex + count - 1) % count;
		if(pressed & PSP_CTRL_RTRIGGER) selIndex = (selIndex + 1) % count;
		float dx = ((int)*lx - 128) / 128.0f, dy = ((int)*ly - 128) / 128.0f;
		if(dx*dx + dy*dy > kStickDeadzone*kStickDeadzone){
			float step = 2.0f * 3.14159265f / count;
			float ang = atan2f(dx, -dy);		// 0 = up, clockwise
			if(ang < 0.0f) ang += 2.0f * 3.14159265f;
			selIndex = ((int)floorf(ang / step + 0.5f)) % count;
		}
	}
	*lx = *ly = 128;
	return 0;
}

void
pspWeaponWheelDraw(void)
{
	if(!open || count <= 0)
		return;

	float cx = SCREEN_WIDTH * 0.5f, cy = SCREEN_HEIGHT * 0.5f;
	float outer = SCREEN_HEIGHT * 0.44f, inner = outer * 0.45f;
	float step = 2.0f * 3.14159265f / count;
	const int sub = 4;	// segments per slice edge (a smooth-looking arc)

	RwRenderStateSet(rwRENDERSTATEVERTEXALPHAENABLE, (void*)TRUE);
	RwRenderStateSet(rwRENDERSTATETEXTURERASTER, nil);
	CSprite2d::DrawRect(CRect(0.0f, 0.0f, SCREEN_WIDTH, SCREEN_HEIGHT), CRGBA(0, 0, 0, 110));

	for(int i = 0; i < count; i++){
		float a0 = i * step - step * 0.5f + 0.02f;
		float a1 = i * step + step * 0.5f - 0.02f;
		bool sel = i == selIndex;
		CRGBA col = sel ? CRGBA(255, 120, 170, 200) : CRGBA(20, 20, 30, 170);
		float ro = sel ? outer * 1.06f : outer;
		for(int s = 0; s < sub; s++){
			float t0 = a0 + (a1 - a0) * s / sub, t1 = a0 + (a1 - a0) * (s + 1) / sub;
			// angle 0 = up, clockwise
			CSprite2d::Draw2DPolygon(
				cx + sinf(t0) * inner, cy - cosf(t0) * inner,
				cx + sinf(t0) * ro,    cy - cosf(t0) * ro,
				cx + sinf(t1) * ro,    cy - cosf(t1) * ro,
				cx + sinf(t1) * inner, cy - cosf(t1) * inner, col);
		}
	}

	// weapon icons on the slices
	float mid = (inner + outer) * 0.5f, half = outer * 0.17f;
	RwRenderStateSet(rwRENDERSTATETEXTUREFILTER, (void*)rwFILTERLINEAR);
	for(int i = 0; i < count; i++){
		float a = i * step;
		float ix = cx + sinf(a) * mid, iy = cy - cosf(a) * mid;
		float h = i == selIndex ? half * 1.2f : half;
		CRect r(ix - h, iy - h, ix + h, iy + h);
		CRGBA white(255, 255, 255, 255);
		CWeaponInfo *info = CWeaponInfo::GetWeaponInfo((eWeaponType)items[i].type);
		if(info->m_nModelId <= 0){
			CHud::Sprites[items[i].type].Draw(r, white, 0.015f, 0.015f, 1.0f, 0.0f, 0.015f, 1.0f, 1.0f, 1.0f);
		}else{
			CBaseModelInfo *mi = CModelInfo::GetModelInfo(info->m_nModelId);
			RwTexDictionary *txd = CTxdStore::GetSlot(mi->GetTxdSlot())->texDict;
			RwTexture *tex = txd ? RwTexDictionaryFindNamedTexture(txd, mi->GetModelName()) : nil;
			if(tex){
				static CSprite2d sprite;
				sprite.m_pTexture = tex;
				sprite.Draw(r, white, 0.015f, 0.015f, 1.0f, 0.0f, 0.015f, 1.0f, 1.0f, 1.0f);
				sprite.m_pTexture = nil;
			}
		}
	}
	RwRenderStateSet(rwRENDERSTATETEXTURERASTER, nil);

	// centre: weapon name + ammo
	CFont::SetBackgroundOff();
	CFont::SetPropOn();
	CFont::SetJustifyOff();
	CFont::SetRightJustifyOff();
	CFont::SetCentreOn();
	CFont::SetCentreSize(SCREEN_WIDTH);
	CFont::SetWrapx(SCREEN_WIDTH);
	CFont::SetFontStyle(FONT_STANDARD);
	CFont::SetDropShadowPosition(1);
	CFont::SetDropColor(CRGBA(0, 0, 0, 255));
	CFont::SetColor(CRGBA(255, 255, 255, 255));
	CFont::SetScale(SCREEN_SCALE_X(0.45f), SCREEN_SCALE_Y(0.9f));

	wchar wbuf[40];
	char str[40];
	int type = items[selIndex].type;
	AsciiToUnicode(type >= 0 && type < numNames ? weaponNames[type] : "Weapon", wbuf);
	CFont::PrintString(SCREEN_WIDTH * 0.5f, cy - SCREEN_SCALE_Y(14.0f), wbuf);
	if(!items[selIndex].melee){
		sprintf(str, "%d", items[selIndex].ammo > 9999 ? 9999 : items[selIndex].ammo);
		AsciiToUnicode(str, wbuf);
		CFont::SetColor(CRGBA(255, 200, 90, 255));
		CFont::PrintString(SCREEN_WIDTH * 0.5f, cy + SCREEN_SCALE_Y(4.0f), wbuf);
	}
	CFont::SetCentreOff();
}

// true while the wheel is open (other code can use this to hold back HUD etc.)
bool
pspWeaponWheelOpen(void)
{
	return open;
}
