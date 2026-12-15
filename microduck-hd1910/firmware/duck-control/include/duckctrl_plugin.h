#ifndef DUCKCTRL_PLUGIN_H
#define DUCKCTRL_PLUGIN_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define DUCKCTRL_ABI_VERSION 1u
#define DUCKCTRL_JOINTS 15u
/* All arrays use the duck-ipc-proto JOINT_NAMES order. Gains are HD1910 RAM units. */
typedef struct {
    double position_rad;
    uint8_t kp, kd;
    uint16_t torque_limit;
} duckctrl_joint_v1;
typedef struct {
    uint32_t struct_size;
    uint32_t abi_version;
    uint64_t tick, dt_ns;
    double position_rad[DUCKCTRL_JOINTS];
    double velocity_rad_s[DUCKCTRL_JOINTS];
    double current_ma[DUCKCTRL_JOINTS];
    double gyro_rad_s[3], gravity[3], quat_wxyz[4];
    duckctrl_joint_v1 measured[DUCKCTRL_JOINTS]; /* position plus confirmed gains */
} duckctrl_state_v1;
typedef struct {
    uint32_t struct_size;
    uint32_t abi_version;
    duckctrl_joint_v1 joints[DUCKCTRL_JOINTS];
} duckctrl_command_v1;
typedef struct {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t state_size;
    uint32_t command_size;
    /* zero means success; context belongs to the plugin and may be NULL. */
    int32_t (*create)(void **context, const duckctrl_state_v1 *initial);
    int32_t (*step)(void *context, const duckctrl_state_v1 *state, duckctrl_command_v1 *output);
    void (*destroy)(void *context);
} duckctrl_descriptor_v1;
/* Descriptor is immutable and valid until the shared object is unloaded. */
const duckctrl_descriptor_v1 *duckctrl_plugin_v1(void);
#ifdef __cplusplus
}
#endif
#endif
