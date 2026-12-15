/* Example: capture the measured position and confirmed gains at entry.
 * cc -shared -fPIC -O2 -I../../duck-control/include hold_plugin.c -o hold_plugin.so
 * For demonstration only: native plugins run in the daemon process. */
#include "duckctrl_plugin.h"
#include <stdlib.h>
#include <string.h>

static int32_t create(void **context, const duckctrl_state_v1 *initial) {
    duckctrl_joint_v1 *saved = malloc(sizeof(initial->measured));
    if (!saved) return -1;
    memcpy(saved, initial->measured, sizeof(initial->measured));
    *context = saved;
    return 0;
}
static int32_t step(void *context, const duckctrl_state_v1 *state, duckctrl_command_v1 *output) {
    (void)state;
    memcpy(output->joints, context, sizeof(output->joints));
    return 0;
}
static void destroy(void *context) { free(context); }
static const duckctrl_descriptor_v1 descriptor = {
    sizeof(descriptor), DUCKCTRL_ABI_VERSION, sizeof(duckctrl_state_v1),
    sizeof(duckctrl_command_v1), create, step, destroy
};
const duckctrl_descriptor_v1 *duckctrl_plugin_v1(void) { return &descriptor; }
