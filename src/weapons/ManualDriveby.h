#ifndef REVC_MANUAL_DRIVEBY_H
#define REVC_MANUAL_DRIVEBY_H

class CVehicle;
class CVector;

// Manual drive-by (rebuilt from the CLEO mod "Manual Driveby"): while driving
// with a drive-by weapon, hold the aim button (PSP: L). The analog stick then
// swings the vehicle camera freely around the car (SA style camera) and the
// bullets fly where the camera looks (crosshair in the middle of the screen),
// exactly like the PC mod where the mouse turns the camera and you shoot at the
// crosshair. Handguns, shotguns, SMGs, rifles, M60 and minigun can be used,
// each with its own fire delay (the mod's FIREDELAY values).
class CManualDriveby
{
public:
	// weapons the mod allows (pistol/.357, 3 shotguns, 4 SMGs, M4/Ruger, M60, minigun)
	static bool IsWeaponAllowed(int weaponType);
	// delay between shots in ms
	static int FireDelay(int weaponType);

	// called every frame from the PSP pad code while driving
	static void SetInput(bool aimHeld);
	// is the player's vehicle in manual-aim mode right now
	static bool IsAiming(void);
	// aim yaw relative to the vehicle in radians: 0 forward, +right, +-PI behind
	static float GetYaw(void);
	// side classification for the animations (left, right or forward/back)
	static void GetSides(bool *left, bool *right);
	// world-space direction from `source` to the crosshair point, only for the
	// player's vehicle while aiming
	static bool GetAimDirection(CVehicle *vehicle, const CVector &source, CVector *dir);

	static void DrawCrosshair(void);
};

#endif
