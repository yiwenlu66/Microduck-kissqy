/* Linux cross-process seqlock matching robotd/src/shm.rs. The slot is an
 * aligned u64 sequence immediately followed by the fixed-layout payload.
 * One producer per slot; readers may run concurrently in other processes.
 * Payload memcpy is deliberately inside the fenced protocol, never in Python. */
#define _POSIX_C_SOURCE 200809L
#include <sched.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <time.h>
#include "layout.h"

#define DUCK_SEQ_OK    1
#define DUCK_SEQ_EMPTY 0
#define DUCK_SEQ_BUSY (-1)
#define DUCK_SEQ_SPIN_ITERS 32U

static inline void cpu_relax(void) {
#if defined(__aarch64__) || defined(__arm__)
    __asm__ __volatile__("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
    __asm__ __volatile__("pause" ::: "memory");
#else
    __asm__ __volatile__("" ::: "memory");
#endif
}

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int try_read_once(const uint64_t *seq, void *out, size_t size,
                         uint64_t *accepted_seq) {
    uint64_t before = __atomic_load_n(seq, __ATOMIC_ACQUIRE);
    if (!before) return DUCK_SEQ_EMPTY;
    if (before & 1) return DUCK_SEQ_BUSY;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    memcpy(out, (const char *)seq + sizeof(*seq), size);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint64_t after = __atomic_load_n(seq, __ATOMIC_ACQUIRE);
    if (before == after) {
        *accepted_seq = before;
        return DUCK_SEQ_OK;
    }
    return DUCK_SEQ_BUSY;
}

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
        int rc = try_read_once(seq, out, size, accepted_seq);
        if (rc != DUCK_SEQ_BUSY) return rc;
        cpu_relax();
    }
    return DUCK_SEQ_BUSY;
}

/* Time-budgeted reader: one fast-path attempt without syscalls, then a short
 * spin followed by sched_yield() until budget_ns elapses.
 * Returns 1 (snapshot), 0 (unpublished), or -1 (writer remained busy). */
int duck_seq_read_timed(const uint64_t *seq, void *out, size_t size,
                        uint64_t budget_ns, uint64_t *accepted_seq) {
    int rc = try_read_once(seq, out, size, accepted_seq);
    if (rc != DUCK_SEQ_BUSY || budget_ns == 0) return rc;

    uint64_t start_ns = monotonic_ns();
    unsigned spins = 0;
    for (;;) {
        if (spins < DUCK_SEQ_SPIN_ITERS) {
            cpu_relax();
            ++spins;
        } else {
            sched_yield();
        }
        rc = try_read_once(seq, out, size, accepted_seq);
        if (rc != DUCK_SEQ_BUSY) return rc;
        if (spins >= DUCK_SEQ_SPIN_ITERS || (spins & 7U) == 0U) {
            if (monotonic_ns() - start_ns >= budget_ns) {
                return DUCK_SEQ_BUSY;
            }
        }
    }
}

void duck_seq_write(uint64_t *seq, const void *payload, size_t size,
                    uint64_t previous) {
    __atomic_store_n(seq, previous + 1, __ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy((char *)seq + sizeof(*seq), payload, size);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(seq, previous + 2, __ATOMIC_RELEASE);
}
