#pragma once

// A painted sky dome (the "Atmosphere Skydome" mod): four domes (night, dawn, day, sunset)
// around the camera, faded into each other by the time of day. Needs models/skydome/*.dff and
// *.txd; without them nothing is drawn and the old sky stays.
class CSkyDome
{
public:
	static void Render(void);
private:
	static bool Init(void);
	static bool ms_tried;
	static bool ms_ok;
};
