/* Shared EBOOT <-> ClassicAxisVC PRX handshake ABI.
 * Keep this C-compatible and append-only. No game addresses are exposed yet.
 */
#ifndef CLASSICAXIS_HOOK_API_H
#define CLASSICAXIS_HOOK_API_H
#include <stdint.h>
#define CAX_HOOK_MAGIC 0x58414343u /* "CCAX" little-endian */
#define CAX_HOOK_ABI_VERSION 1u
#define CAX_HOOK_STATE_NONE 0u
#define CAX_HOOK_STATE_ATTACHED 1u
#define CAX_HOOK_STATE_BAD_ABI 2u
#define CAX_HOOK_STATE_READY 3u

typedef struct CaxHookApi {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t struct_size;
    volatile uint32_t plugin_state;
    uint32_t game_build_tag; /* fixed tag for this reVC source integration */
    uint32_t reserved[11];
} CaxHookApi;

#define CAX_GAME_BUILD_TAG 0x52564355u /* "RVCU" */
#endif
