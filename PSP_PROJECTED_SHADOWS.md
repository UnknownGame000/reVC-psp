# PSP projected character shadows (experimental)

This source patch adds a PSP-only projected-shadow path for pedestrians. It is
intended for the reVC PSP renderer and PPSSPP; it does not require programmable
pixel shaders, render-to-texture, a shadow-map pass, or hardware ray tracing.

## Method

- A 64x64 alpha mask is generated at startup from simple head, torso, arm, and
  leg capsules. If allocation fails, the original `shad_ped` texture is used.
- During the normal shadow collection pass, the player (and optionally nearby
  pedestrians) queues a projected shadow instead of only the stock flat blob.
- A directional projector is built from the current sun direction. Its image
  plane is oriented to the light ray and its height is compressed according to
  sun elevation.
- The renderer walks nearby building collision triangles and reuses the
  existing CPU triangle-to-texture projection path to draw the mask onto
  receiver surfaces. This includes upward-facing ground triangles and walls
  that face the light.
- The existing flat pedestrian shadow remains as a fallback when there is no
  usable daylight or when the projected shadow cannot be queued.

## Runtime setting

The PSP tuning option remains `shadows`:

- `shadows=0`: shadows disabled.
- `shadows=1`: player (and the port's normal vehicle shadow effects).
- `shadows=2`: nearby pedestrians as well; this is more expensive.

The regular PSP build defaults to `shadows=1`. Set `shadows=2` in
`psp_settings.txt` to test shadows on nearby NPCs. PSP-Lite keeps its existing
lower-memory defaults and setting limits.

## Limitations of this first pass

- The silhouette is a procedural standing-pose mask. It follows the caster's
  position and uses the sun direction, but it is not regenerated from the
  animated ped skeleton each frame; limbs do not match every animation.
- Receiver geometry is taken from the building collision lists. It does not
  project onto every moving prop, vehicle, or every possible material.
- This is a CPU triangle projection with a small texture, not modern RTX,
  screen-space ray tracing, or a hardware shadow map. Dense geometry and
  `shadows=2` can reduce frame rate.
- The patch is source-only until it is built with the PSPDEV cross-compiler and
  tested in PPSSPP. No bootable EBOOT is included in this archive.

## Test checklist

1. Build using the repository's PSP workflow (`psp-cmake`, then `cmake --build`).
2. Test `shadows=1` in a sunny outdoor area: check ground contact and wall-facing
   surfaces while moving Tommy around.
3. Test `shadows=2` with nearby NPCs and compare frame rate.
4. Test sunset/night: the stock flat pedestrian shadow should be used as the
   fallback.
5. Check interiors, water edges, stairs, and collision seams for projected
   shadow leakage or z-fighting.
