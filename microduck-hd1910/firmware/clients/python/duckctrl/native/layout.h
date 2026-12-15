/* Fixed-width Linux SHM ABI2; checked against ctypes on import and Rust in tests. */
#ifndef DUCK_SHM_LAYOUT_H
#define DUCK_SHM_LAYOUT_H
#include <stdint.h>
#include <stddef.h>
enum { DUCK_SHM_ABI_VERSION = 2, DUCK_NUM_JOINTS = 15 };
struct duck_command_outcome {
    double requested_targets_rad[15], bounded_targets_rad[15], transmitted_targets_rad[15];
    uint64_t t_apply_ns, applied_tick;
    uint32_t flags, pad;
};
struct duck_state_payload {
    uint64_t generation, tick, t_read_ns, t_publish_ns;
    uint32_t owned_mask, active_mode, flags, pad;
    double positions_rad[15], velocities_rad_s[15], currents_ma[15];
    struct duck_command_outcome command;
    double gyro_rad_s[3], gravity[3], quat_wxyz[4];
    uint8_t confirmed_kp[16], confirmed_kd[16];
    uint16_t confirmed_torque_limit[16];
};
struct duck_cmd_payload {
    uint64_t command_seq, lease_generation, target_tick, t_client_ns;
    uint32_t mask, flags;
    uint8_t token[16];
    double positions_rad[15];
    uint8_t kp[16], kd[16];
    uint16_t torque_limit[16];
    uint64_t reserved;
};
_Static_assert(sizeof(struct duck_command_outcome) == 384, "command outcome ABI");
_Static_assert(sizeof(struct duck_state_payload) == 936, "state payload ABI");
_Static_assert(offsetof(struct duck_state_payload, command) == 408, "state command offset");
_Static_assert(sizeof(struct duck_cmd_payload) == 248, "command payload ABI");
#endif
