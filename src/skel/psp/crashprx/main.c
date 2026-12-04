/* ClassicAxisVC: initial PPSSPP/reVC attach handshake.
 * This deliberately does not patch code or alter camera memory yet.
 */
#include <pspkernel.h>
#include <stdint.h>
#include "../classicaxis_hook_api.h"

PSP_MODULE_INFO("ClassicAxisVC", PSP_MODULE_USER, 1, 0);
PSP_MAIN_THREAD_ATTR(0);

int module_start(SceSize args, void *argp)
{
    CaxHookApi *api;
    if (args < sizeof(api) || argp == 0)
        return -1;
    api = *(CaxHookApi **)argp;
    if (api == 0)
        return -2;
    if (api->magic != CAX_HOOK_MAGIC ||
        api->abi_version != CAX_HOOK_ABI_VERSION ||
        api->struct_size < sizeof(CaxHookApi) ||
        api->game_build_tag != CAX_GAME_BUILD_TAG) {
        api->plugin_state = CAX_HOOK_STATE_BAD_ABI;
        return -3;
    }
    api->plugin_state = CAX_HOOK_STATE_ATTACHED;
    /* Camera hooks are added only after this handshake is verified in PPSSPP. */
    api->plugin_state = CAX_HOOK_STATE_READY;
    return 0;
}

int module_stop(SceSize args, void *argp)
{
    (void)args; (void)argp;
    return 0;
}
