#ifndef REVC_MANUAL_DRIVEBY_H
#define REVC_MANUAL_DRIVEBY_H

class CVehicle;
class CVector;

// Manual drive-by (rebuilt from the CLEO mod "Manual Driveby"): while driving,
// hold the aim button (PSP: L) and point the analog stick where you want to
// shoot. Bullets fly exactly that way (no auto-aim) and a crosshair shows it.
// Handguns, shotguns, SMGs, rifles, M60 and minigun can be used, each with its
// own fire delay (the mod's FIREDELAY values).
class CManualDriveby
{
public:
	// weapons the mod allows (pistol/.357, 3 shotguns, 4 SMGs, M4/Ruger, M60, minigun)
	static bool IsWeaponAllowed(int weaponType);
	// delay between shots in ms
	static int FireDelay(int weaponType);

	// called every frame from the PSP pad code while driving.
	// sx/sy: stick -1..1 (sy > 0 = down)
	static void SetInput(bool aimHeld, float sx, float sy);
	// is the player's current vehicle drive-by in manual-aim mode right now
	static bool IsAiming(void);
	// aim yaw relative to the vehicle in radians: 0 forward, +right, +-PI behind
	static float GetYaw(void);
	// side classification for animations (left, right or forward/back)
	static void GetSides(bool *left, bool *right);
	// world-space aim direction for this vehicle, only for the player's vehicle
	static bool GetAimDirection(CVehicle *vehicle, CVector *dir);

	static void DrawCrosshair(void);
};

#endif
