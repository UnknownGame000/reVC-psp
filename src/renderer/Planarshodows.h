#pragma once

// Real-time "cast" shadows for the PSP port.
//
// People: instead of the round blob texture, the person's own model is drawn
// again, squashed flat onto the ground along the direction of the sun, in
// dark see-through black. The shadow follows every pose (running, aiming,
// falling) and points away from the sun like the real thing.
// Cars: the existing shadow is pushed away from the sun by the height of the car.
//
// Setting: real_shadows in psp_settings.txt (0 off, 1 player only, 2 player and
// the people near the camera).

class CEntity;

class CPlanarShadows
{
public:
	enum { MAXCASTERS = 8 };

	// Called while the frame is prepared (from the blob shadow code).
	// true: this person will be drawn as a flat copy of the model, so the
	// blob shadow must not be added as well.
	static bool AddPed(CEntity *ped, int32 strength);

	// Called once per frame from CShadows::RenderStoredShadows, after the
	// world is drawn.
	static void Render(void);

	// Forget the people collected so far (new game, loading).
	static void Reset(void);

	// Moves a ground position away from the sun, for something `height`
	// metres tall (used for the shadow of cars and bikes).
	static void OffsetForSun(CVector &pos, float height);

private:
	static int32 ms_num;
	static uint32 ms_frame;
	static CEntity *ms_ped[MAXCASTERS];
	static int32 ms_strength[MAXCASTERS];
};