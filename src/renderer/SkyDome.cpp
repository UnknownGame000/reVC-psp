#include "common.h"
#ifdef PSP
#include "main.h"
#include "Camera.h"
#include "Clock.h"
#include "Weather.h"
#include "RwHelper.h"
#include "Draw.h"
#include "FileLoader.h"
#include "SkyDome.h"

enum { DOME_NIGHT, DOME_DAWN, DOME_DAY, DOME_SUNSET, NUMDOMES };
static const char *domeName[NUMDOMES] = { "skynight", "skyvosh", "skyday", "skyzakat" };

static RpClump *domeClump[NUMDOMES];
static float domeRadius[NUMDOMES];

bool CSkyDome::ms_tried;
bool CSkyDome::ms_ok;

static RpAtomic*
RadiusCB(RpAtomic *atomic, void *data)
{
	RpGeometry *geo = RpAtomicGetGeometry(atomic);
	float *r = (float*)data;
	if(geo && geo->numMorphTargets > 0){
		const RwV3d *v = geo->morphTargets[0].vertices;
		for(int32 i = 0; v && i < geo->numVertices; i++){
			float l = Sqrt(v[i].x*v[i].x + v[i].y*v[i].y + v[i].z*v[i].z);
			if(l > *r) *r = l;
		}
	}
	return atomic;
}

static RpClump*
LoadDome(const char *name, float *radius)
{
	char path[64];
	sprintf(path, "models\\skydome\\%s.txd", name);
	RwStream *stream = RwStreamOpen(rwSTREAMFILENAME, rwSTREAMREAD, path);
	if(stream == nil)
		return nil;
	RwTexDictionary *txd = nil;
	if(RwStreamFindChunk(stream, rwID_TEXDICTIONARY, nil, nil))
		txd = rw::TexDictionary::streamRead(stream);
	RwStreamClose(stream, nil);
	if(txd == nil)
		return nil;
	RwTexDictionary *old = RwTexDictionaryGetCurrent();
	RwTexDictionarySetCurrent(txd);
	sprintf(path, "models\\skydome\\%s.dff", name);
	RpClump *clump = CFileLoader::LoadAtomicFile2Return(path);
	RwTexDictionarySetCurrent(old);
	if(clump == nil)
		return nil;	// (the pictures stay loaded, a few KB)
	*radius = 0.0f;
	RpClumpForAllAtomics(clump, RadiusCB, radius);
	if(*radius < 0.1f)
		*radius = 1.0f;
	return clump;
}

bool
CSkyDome::Init(void)
{
	for(int32 i = 0; i < NUMDOMES; i++){
		domeClump[i] = LoadDome(domeName[i], &domeRadius[i]);
		if(domeClump[i] == nil)
			return false;
	}
	return true;
}

// 0 -> 1 between a and b, 1 until c, back to 0 at d
static float
Trap(float t, float a, float b, float c, float d)
{
	if(t <= a || t >= d) return 0.0f;
	if(t < b) return (t - a) / (b - a);
	if(t <= c) return 1.0f;
	return (d - t) / (d - c);
}

struct DomeCtx { uint8 alpha; uint8 shade; };

static RpAtomic*
DomeAtomicCB(RpAtomic *atomic, void *data)
{
	DomeCtx *ctx = (DomeCtx*)data;
	RpGeometry *geo = RpAtomicGetGeometry(atomic);
	if(geo == nil)
		return atomic;
	int32 num = geo->matList.numMaterials;
	if(num <= 0 || num > 8)
		return atomic;
	RpMaterial *mat[8];
	RwRGBA saved[8];
	RwRGBA col;
	col.red = col.green = col.blue = ctx->shade;
	col.alpha = ctx->alpha;
	for(int32 i = 0; i < num; i++){
		mat[i] = RpGeometryGetMaterial(geo, i);
		if(mat[i] == nil){
			for(int32 j = i-1; j >= 0; j--)
				RpMaterialSetColor(mat[j], &saved[j]);
			return atomic;
		}
		saved[i] = *RpMaterialGetColor(mat[i]);
		RpMaterialSetColor(mat[i], &col);
	}
	RwUInt32 flags = RpGeometryGetFlags(geo);
	RpGeometrySetFlags(geo, flags | rpGEOMETRYMODULATEMATERIALCOLOR);
	AtomicDefaultRenderCallBack(atomic);
	RpGeometrySetFlags(geo, flags);
	for(int32 i = num-1; i >= 0; i--)
		RpMaterialSetColor(mat[i], &saved[i]);
	return atomic;
}

void
CSkyDome::Render(void)
{
	if(!ms_tried){
		ms_tried = true;
		ms_ok = Init();
	}
	if(!ms_ok)
		return;

	float t = CClock::GetHours() + CClock::GetMinutes()/60.0f + CClock::GetSeconds()/3600.0f;
	float w[NUMDOMES];
	w[DOME_NIGHT]  = 1.0f;	// always there underneath, the others fade over it
	w[DOME_DAWN]   = Trap(t, 4.0f, 5.5f, 7.0f, 8.5f);
	w[DOME_DAY]    = Trap(t, 7.0f, 8.5f, 17.0f, 18.5f);
	w[DOME_SUNSET] = Trap(t, 17.0f, 18.5f, 20.0f, 22.0f);

	// bad weather darkens the painted clear sky
	float bad = Max(CWeather::Rain, CWeather::Foggyness);
	if(bad > 1.0f) bad = 1.0f;
	uint8 shade = (uint8)(255.0f * (1.0f - 0.5f*bad));

	const CVector &cam = TheCamera.GetPosition();
	float far = CDraw::GetFarClipZ();

	RwRenderStateSet(rwRENDERSTATEZTESTENABLE, (void *)FALSE);
	RwRenderStateSet(rwRENDERSTATEZWRITEENABLE, (void *)FALSE);
	RwRenderStateSet(rwRENDERSTATEFOGENABLE, (void *)FALSE);
	RwRenderStateSet(rwRENDERSTATECULLMODE, (void *)rwCULLMODECULLNONE);
	RwRenderStateSet(rwRENDERSTATEVERTEXALPHAENABLE, (void *)TRUE);
	RwRenderStateSet(rwRENDERSTATESRCBLEND, (void *)rwBLENDSRCALPHA);
	RwRenderStateSet(rwRENDERSTATEDESTBLEND, (void *)rwBLENDINVSRCALPHA);
	RwRenderStateSet(rwRENDERSTATETEXTUREFILTER, (void *)rwFILTERLINEAR);
	RwRenderStateSet(rwRENDERSTATETEXTUREADDRESS, (void *)rwTEXTUREADDRESSWRAP);

	for(int32 i = 0; i < NUMDOMES; i++){
		if(w[i] <= 0.01f)
			continue;
		RwFrame *frame = RpClumpGetFrame(domeClump[i]);
		float sc = far * 0.7f / domeRadius[i];
		RwV3d scale = { sc, sc, sc };
		RwV3d axis = { 0.0f, 0.0f, 1.0f };
		RwV3d pos = { cam.x, cam.y, cam.z };
		RwFrameScale(frame, &scale, rwCOMBINEREPLACE);
		if(i == DOME_NIGHT)
			RwFrameRotate(frame, &axis, t * 3.0f, rwCOMBINEPOSTCONCAT);	// the stars turn slowly
		RwFrameTranslate(frame, &pos, rwCOMBINEPOSTCONCAT);
		DomeCtx ctx;
		ctx.alpha = (uint8)(255.0f * w[i]);
		ctx.shade = shade;
		RpClumpForAllAtomics(domeClump[i], DomeAtomicCB, &ctx);
	}
	DefinedState();
}
#else
#include "SkyDome.h"
void CSkyDome::Render(void) {}
#endif
