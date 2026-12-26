/*
 * Breakup detection and repair for HDZero video, as a streaming C library.
 *
 * It has no dependencies and is meant to sit between a raw video source and an
 * encoder (the goggles' record/WiFi path). Feed frames in order; each one is
 * repaired in place.
 *
 * A frame is 8-bit YUV 4:2:0 with the colour as one plane of interleaved pairs,
 * NV12 or NV21: luma at full size, then height / 2 rows of width / 2 pairs.
 *
 * The frame must be the picture as the link sent it, not scaled: the method works
 * on the link's 8x8 pixel blocks, starting at the top left corner. Width must be a
 * multiple of 16 and height a multiple of 8 (1280x720 and 1920x1080 both are), each
 * from 32 to 4096.
 *
 * The library keeps no copy of the picture. Instead the caller hands back the
 * previous frame, as this library left it, with each new one: it is the "last good
 * picture" that every block is compared with, and what a broken block is repaired
 * from. The caller's frame is read once, front to back, and written only where a
 * block is repaired; the previous frame is only read, and only around blocks that
 * need a closer look.
 *
 * Threads: calls for one state must come one after the other, from whichever thread; states
 * do not know of each other. A thread inside bk_process_nv must not be cancelled, and with two
 * threads a state cannot be used in a child process after fork().
 */
#ifndef BREAKUP_H
#define BREAKUP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BK_BLOCK 8 /* the link's transform block, luma pixels */

typedef struct bk_state bk_state;

/* Returns NULL if the size is unsupported or memory runs out. All memory is taken here. */
bk_state *bk_create(int width, int height);
void bk_destroy(bk_state *state);

/* Forget the past: the next frame is treated as the first, whether a past comes with it or not.
 * Use after frames were skipped. */
void bk_reset(bk_state *state);

/* The longest a block may be held, in frames (1..250; default 30). Set it from the frame rate. */
void bk_set_max_hold(bk_state *state, int frames);

/*
 * Work on two cores: the top and the bottom half of each frame at the same time, the bottom on
 * a thread the library starts (and stops in bk_destroy). The results are the same as with one.
 * Needs a build with BK_THREADS defined (and -pthread). Returns 0 if that is how it will work,
 * nonzero if not (frames too small, no threads in this build, or the thread could not start).
 */
int bk_set_threads(bk_state *state, int threads);

/*
 * Limit the part of the work per frame that grows with the damage: comparing blocks with the past,
 * searching for motion, repairing. A badly damaged frame costs several times a clean one; this is
 * how a caller with a fixed time per frame keeps that bounded. Blocks that cannot be judged or
 * repaired for that reason are shown as received.
 *
 * Work is counted in units that take about equally long, whatever they are spent on (breakup.c,
 * BK_WORK_LOOK). A frame never takes more than bk_most_work units, which depends only on its
 * size, and never more than the limit. 0, the default: no limit.
 */
void bk_set_work_limit(bk_state *state, int units);
int bk_most_work(const bk_state *state);

/* Blocks per frame: (height / BK_BLOCK) rows of (width / BK_BLOCK). */
int bk_rows(const bk_state *state);
int bk_cols(const bk_state *state);

/* After a frame: how many units of work it took, and whether the limit left blocks unjudged. */
int bk_last_work(const bk_state *state);
int bk_last_limited(const bk_state *state);

/*
 * Judge one frame and repair it in place: every block found to be breakup is overwritten
 * with its content in the previous frame.
 *
 * past_luma / past_chroma: the frame passed in the previous call, as that call left it, and
 * unchanged since. NULL when there is none (the first frame, or after frames were skipped):
 * then nothing is judged, and the frame is only taken as the past for the next one. The same goes
 * for the first call and the first after bk_reset.
 *
 * flags, if not NULL, receives one byte per block, row by row: 1 = breakup.
 * Returns the number of blocks flagged; -1, with nothing done, if a plane of the frame is missing or
 * a stride is shorter than the picture is wide.
 */
int bk_process_nv(bk_state *state,
                  uint8_t *luma, int luma_stride, uint8_t *chroma, int chroma_stride,
                  const uint8_t *past_luma, int past_luma_stride,
                  const uint8_t *past_chroma, int past_chroma_stride,
                  uint8_t *flags);

#ifdef __cplusplus
}
#endif

#endif
