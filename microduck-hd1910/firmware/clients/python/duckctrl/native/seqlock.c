/* Linux cross-process seqlock matching robotd/src/shm.rs. The slot is an
 * aligned u64 sequence immediately followed by the fixed-layout payload.
 * One producer per slot; readers may run concurrently in other processes.
 * Payload memcpy is deliberately inside the fenced protocol, never in Python. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "layout.h"

size_t duck_shm_abi_version(void) { return DUCK_SHM_ABI_VERSION; }
size_t duck_state_payload_size(void) { return sizeof(struct duck_state_payload); }
size_t duck_cmd_payload_size(void) { return sizeof(struct duck_cmd_payload); }

uint64_t duck_seq_load(const uint64_t *seq) {
    return __atomic_load_n(seq, __ATOMIC_ACQUIRE);
}

/* Returns 1 for a snapshot, 0 for unpublished, -1 on contention. */
int duck_seq_read(const uint64_t *seq, void *out, size_t size,
                  unsigned retries, uint64_t *accepted_seq) {
    for (unsigned i = 0; i < retries; ++i) {
        uint64_t before = __atomic_load_n(seq, __ATOMIC_ACQUIRE);
        if (!before) return 0;
        if (before & 1) continue;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        memcpy(out, (const char *)seq + sizeof(*seq), size);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint64_t after = __atomic_load_n(seq, __ATOMIC_ACQUIRE);
        if (before == after) {
            *accepted_seq = before;
            return 1;
        }
    }
    return -1;
}

void duck_seq_write(uint64_t *seq, const void *payload, size_t size,
                    uint64_t previous) {
    __atomic_store_n(seq, previous + 1, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy((char *)seq + sizeof(*seq), payload, size);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(seq, previous + 2, __ATOMIC_RELEASE);
}
