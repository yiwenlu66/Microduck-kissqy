/* Capture the measured pose and hold at P10/D0/1000 on all 15 joints.
 * Native plugin: executes in robotd. No allocation/syscalls in step(). */
#include "duckctrl_plugin.h"
#include <stdlib.h>
#include <string.h>

static int32_t create(void **context, const duckctrl_state_v1 *initial) {
    duckctrl_joint_v1 *saved = malloc(sizeof(initial->measured));
    if (!saved) return -1;
    memcpy(saved, initial->measured, sizeof(initial->measured));
    for (unsigned i = 0; i < sizeof(initial->measured) / sizeof(saved[0]); ++i) {
        saved[i].kp = 10;
        saved[i].kd = 0;
        saved[i].torque_limit = 1000;
    }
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
