/* Cross-process stress for the same helper and exact state/command payload sizes.
 * Each payload byte is a function of the first 64-bit frame counter. */
#define _GNU_SOURCE
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include "../duckctrl/native/layout.h"
size_t duck_shm_abi_version(void);
size_t duck_state_payload_size(void);
size_t duck_cmd_payload_size(void);

int duck_seq_read(const uint64_t *, void *, size_t, unsigned, uint64_t *);
int duck_seq_read_timed(const uint64_t *, void *, size_t, uint64_t, uint64_t *);
void duck_seq_write(uint64_t *, const void *, size_t, uint64_t);
struct shared { uint64_t seq; unsigned char payload[sizeof(struct duck_state_payload)]; unsigned ready, done; };
static void pattern(unsigned char *p, size_t size, uint64_t n) {
    memcpy(p, &n, 8);
    for (size_t i = 8; i < size; ++i)
        p[i] = (unsigned char)((n * 31 + (n >> 8) * 17 + i * 13) ^ (n >> (i % 31)));
}
static void run(size_t size, unsigned frames) {
    struct shared *s = mmap(NULL, sizeof(*s), PROT_READ | PROT_WRITE,
                             MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (s == MAP_FAILED) { perror("mmap"); exit(1); }
    unsigned char tmp[sizeof(struct duck_state_payload)], expected[sizeof(struct duck_state_payload)]; uint64_t seq;
    if (duck_seq_read(&s->seq, tmp, size, 16, &seq) != 0) exit(2);
    if (duck_seq_read_timed(&s->seq, tmp, size, 2000000ULL, &seq) != 0) exit(2);
    __atomic_store_n(&s->seq, 1, __ATOMIC_RELEASE);
    if (duck_seq_read(&s->seq, tmp, size, 16, &seq) != -1) exit(3);
    if (duck_seq_read_timed(&s->seq, tmp, size, 200000ULL, &seq) != -1) exit(3);
    __atomic_store_n(&s->seq, 0, __ATOMIC_RELEASE);
    for (int r = 0; r < 3; ++r) {
        pid_t pid = fork();
        if (pid < 0) { perror("fork"); exit(4); }
        if (!pid) {
            unsigned long count = 0, retries = 0;
            __atomic_add_fetch(&s->ready, 1, __ATOMIC_RELEASE);
            while (!__atomic_load_n(&s->done, __ATOMIC_ACQUIRE)) {
                int ret = (r == 0)
                    ? duck_seq_read_timed(&s->seq, tmp, size, 2000000ULL, &seq)
                    : duck_seq_read(&s->seq, tmp, size, 16, &seq);
                if (ret < 0) { ++retries; continue; }
                if (!ret) continue;
                uint64_t n; memcpy(&n, tmp, 8);
                pattern(expected, size, n);
                if (memcmp(tmp, expected, size) || seq != n * 2) {
                    fprintf(stderr, "torn frame: size=%zu counter=%lu seq=%lu\n", size, (unsigned long)n, (unsigned long)seq);
                    _exit(5);
                }
                ++count;
            }
            fprintf(stderr, "size=%zu reader=%d accepted=%lu contention=%lu\n", size, r, count, retries);
            _exit(count ? 0 : 6);
        }
    }
    while (__atomic_load_n(&s->ready, __ATOMIC_ACQUIRE) != 3) { }
    for (uint64_t n = 1; n <= frames; ++n) {
        pattern(tmp, size, n);
        duck_seq_write(&s->seq, tmp, size, (n - 1) * 2);
    }
    __atomic_store_n(&s->done, 1, __ATOMIC_RELEASE);
    for (int r = 0; r < 3; ++r) {
        int status;
        if (wait(&status) < 0 || !WIFEXITED(status) || WEXITSTATUS(status)) exit(7);
    }
    munmap(s, sizeof(*s));
}
int main(int argc, char **argv) {
    unsigned frames = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 10) : 100000;
    if (duck_shm_abi_version() != DUCK_SHM_ABI_VERSION ||
        duck_state_payload_size() != sizeof(struct duck_state_payload) ||
        duck_cmd_payload_size() != sizeof(struct duck_cmd_payload)) return 8;
    run(sizeof(struct duck_state_payload), frames); /* StateRegion 1008 - 64 header - 8 seq */
    run(sizeof(struct duck_cmd_payload), frames); /* CmdRegion 320 - 64 header - 8 seq */
    return 0;
}
