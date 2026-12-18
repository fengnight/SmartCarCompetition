#ifndef FORK_CTRL_H
#define FORK_CTRL_H
#include <stdint.h>

typedef enum { F_IDLE, F_CONFIRM, F_SELECT, F_BRANCH, F_MERGE, F_COOLDOWN } fork_phase_t;
typedef struct {
    int enabled, first, entry_n, cool_ms, max_ms;
    float speed;
} fork_params_t;
typedef struct {
    int hex_entry, hex_exit, branch_x, road_x;
    int entry, merge, clear, paired, suppressed;
    int target[2], common; /* image columns, negative when unavailable */
} fork_frame_t;
typedef struct {
    fork_phase_t phase;
    int side, hits, clear, last_target;
    uint32_t block_start;
    struct {
        int side;
        uint32_t select_ms, branch_ms, blocks;
    } recent[2];
    unsigned confirm_count, merges, unpaired;
    int exit_only;
    uint32_t select_ms, branch_ms;
    uint32_t since, started, last_frame, passes, blocks, faults;
} fork_state_t;
extern fork_params_t fork_params;
extern volatile int fork_guard;
void fork_reset(fork_state_t *s);
int fork_tick(fork_state_t *s, uint32_t now, int run, int fresh,
              int ring_busy, int evidence, const fork_frame_t *f);
int fork_target(const fork_state_t *s, const fork_frame_t *f);
#endif
