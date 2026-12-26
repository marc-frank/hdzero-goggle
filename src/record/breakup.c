/*
 * See breakup.h. The method, in short:
 *
 *   no neighbours  at least three of a block's four borders show a step that the
 *                  pixels beside the border do not prepare for
 *   no past        nothing like the block was at or near that place in the last
 *                  good picture, nor in the frame before
 *
 * A block failing both is breakup and keeps its last good content, for a limited
 * number of frames.
 *
 * How a frame is handled, and what it costs. On the goggles' processor (in-order
 * cores, about 1 GB/s of memory copy) every pass over a whole picture is expensive,
 * so there is exactly one:
 *   1. The frame is read once, band by band (one row of blocks), and the border
 *      steps of every block are measured on the way, and a half-size copy of the
 *      luma is made for the motion search. Nothing else is copied.
 *   2. The scene's motion is estimated from a few dozen macroblocks.
 *   3. Only blocks with a step on their borders, or next to flagged ones, are
 *      compared with the past: their macroblock's motion is searched then (on the
 *      half-size pictures, settled at full size), and the block is compared with
 *      the previous frame, which the caller still holds.
 *   4. Broken blocks are copied from the previous frame into this one.
 * The previous frame is read only around the few blocks that need it.
 */
#include "breakup.h"

#include <stdlib.h>
#include <string.h>

/* The goggles' compiler (GCC 6) does not turn the inner loops into SIMD by itself, so on ARM
 * they are written out with NEON. Define BK_NO_SIMD to get the plain C everywhere. */
#if defined(__ARM_NEON) && !defined(BK_NO_SIMD)
#include <arm_neon.h>
#define BK_NEON 1
#endif

/* Per-stage timing, for benchmarks; compiled out unless BK_PROFILE is defined. */
#ifdef BK_PROFILE
#include <time.h>
double bk_profile_seconds[16];
const char *bk_profile_names[16];
static double bk_now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}
#define BK_TIMED(slot, name, statement)             \
    do {                                            \
        double t0_ = bk_now();                      \
        statement;                                  \
        bk_profile_seconds[slot] += bk_now() - t0_; \
        bk_profile_names[slot] = name;              \
    } while (0)
#else
#define BK_TIMED(slot, name, statement) \
    do {                                \
        statement;                      \
    } while (0)
#endif
/* timed only in a part that counts (with two threads, the one on the caller's thread) */
#define BK_PART_TIMED(part, slot, name, statement) \
    do {                                           \
        if ((part)->timed)                         \
            BK_TIMED(slot, name, statement);       \
        else                                       \
            statement;                             \
    } while (0)

#ifdef BK_STATS
#include <stdio.h>
#define BK_STATS_KEPT 13
static long bk_stat[BK_STATS_KEPT];
static const char *bk_stat_name[BK_STATS_KEPT] = {"frames", "over floor", "over threshold", "calm checks", "no neighbours",
                                                  "no past measured", "coarse searches", "coarse sads", "quick compares", "motion settles",
                                                  "run checks", "flagged", "quick looks"};
#define BK_COUNT(k) (bk_stat[k]++)
#else
#define BK_COUNT(k) ((void)0)
#endif

#ifdef BK_THREADS
#include <pthread.h>
#include <signal.h>
#endif

#define BK_MB       16 /* motion is followed per macroblock: 2 x 2 blocks, one colour block wide */
#define BK_MAX_SIZE 4096

/*
 * Thresholds, in grey levels, kept as whole numbers so that nothing here needs floating
 * point. A border step is held in eighths of a grey level, the no-past measure in 64ths, and
 * a macroblock's motion residual as its sum over 64 pixels.
 */
#define BK_STEP_UNIT                    8
#define BK_UNEXPLAINED_UNIT             64
#define BK_MIN_BORDER_STEP              (6 * BK_STEP_UNIT)
#define BK_MIN_UNEXPLAINED              (24 * BK_UNEXPLAINED_UNIT)
#define BK_CALM_BORDER_STEP             (3 * BK_STEP_UNIT)
#define BK_CALM_UNEXPLAINED             (13 * BK_UNEXPLAINED_UNIT)
/* Garbage: a likely motion leaves so much unexplained, behind such a border, that no motion will do. */
#define BK_GARBAGE_UNEXPLAINED          (30 * BK_UNEXPLAINED_UNIT)
#define BK_GARBAGE_BORDER_STEP          (12 * BK_STEP_UNIT)
#define BK_BORDER_STEP_OVER_CALM        6 /* a step counts if it is more than this many times the calm level */
/* The no-past measure counts if it is more than 5 times the calm level, where the calm level is
 * 1.5 times a macroblock's mean motion residual: 7.5 in all, written as 15 / 2. */
#define BK_UNEXPLAINED_OVER_RESIDUAL_X2 15
#define BK_NEIGHBOURHOOD                9 /* blocks; the calm level is the lower quartile over this square */
#define BK_RUN_PASSES                   2
#define BK_DEFAULT_MAX_HOLD             30
#define BK_LONGEST_HOLD                 250 /* ages are kept in a byte */

#define BK_MAX_WALK     8  /* half-size pixels the motion search may walk from its best guess */
#define BK_MAX_COARSE   63 /* half-size pixels, either way */
#define BK_GOOD_ENOUGH  64 /* a match this close (summed over 64 pixels) is not searched further */
#define BK_HINT_FRAMES  8  /* for this many frames a macroblock's motion is still worth trying */
#define BK_SAMPLES_WIDE 8  /* macroblocks sampled to estimate the scene's motion: 8 x 5 */
#define BK_SAMPLES_HIGH 5

#define BK_JUDGE_LAG 5 /* bands between reading one and judging one: see run_part */

_Static_assert(BK_JUDGE_LAG == BK_NEIGHBOURHOOD / 2 + 1, "a band is judged once all its calm level looks at is complete");
_Static_assert(BK_NEIGHBOURHOOD / 4 * 2 < BK_JUDGE_LAG, "the same for the macroblocks around");
_Static_assert(2 * BK_MAX_COARSE + 1 <= INT8_MAX, "motion is kept in an int8_t, at full size plus one pixel");
_Static_assert(BK_LONGEST_HOLD < UINT8_MAX, "ages are kept in a uint8_t");

enum { BK_NOT_MEASURED = 0,
       BK_MEASURED = 1,
       BK_SKIPPED = 2 }; /* SKIPPED: wanted, but the work limit does not allow an answer */

/*
 * What each kind of work counts for against the limit (bk_set_work_limit): roughly the time it
 * takes on the goggles' processor, where a unit is about 0.6 us (measured on the gem5 model, on
 * damaged video, one core; see live/tools/gem5/README.md).
 */
#define BK_WORK_LOOK    1  /* look_coarse: a macroblock's likely motion */
#define BK_WORK_COMPARE 1  /* one block with the past, moved by that or by the motion searched for */
#define BK_WORK_MOTION  10 /* find_motion: a macroblock's motion, searched and settled to the pixel */
#define BK_WORK_REPAIR  5  /* flag: one block */

/*
 * The frame is worked on in two parts, the top and the bottom half, which may run at the same
 * time on the processor's two cores. Each reads, measures and judges its own bands; the few
 * bands along the seam, whose judgement needs both, are judged once both are done. A part only
 * takes motion guesses from its own macroblock rows, so that the result does not depend on how
 * the parts are timed: one thread and two give the same answer.
 */
typedef struct bk_part {
    int lo, hi;                /* bands it reads and measures */
    int mb_lo, mb_hi;          /* macroblock rows it finds the motion of */
    int judge_lo, judge_hi;    /* bands it judges */
    int work, work_left;       /* done, and still allowed: see BK_WORK_LOOK */
    int limited;               /* something was left undone for that reason */
    int32_t *flagged, *let_go; /* its own stretch of the frame's lists */
    int flagged_count, let_go_count;
    int timed; /* counts towards the per-stage timing (BK_PROFILE) */
} bk_part;

struct bk_state {
    int width, height; /* luma */
    int pairs;         /* colour pairs per row: width / 2 */
    int rows, cols;    /* blocks */
    int ccols;         /* colour blocks per row: cols / 2 */
    int hw, hh;        /* luma at half size */
    int mb_rows, mb_cols;
    int max_hold;
    int work_limit;         /* per frame, see bk_set_work_limit; never above what a frame can ask for */
    int half_valid;         /* half_past is the frame before (or was taken as the first) */
    int work, limited;      /* of the latest frame */
    int global_x, global_y; /* the scene's motion in this frame, half-size pixels */
    uint32_t frame;         /* counts frames; motion and residuals carry the frame they were found in */

    /* the frames of the current call */
    uint8_t *luma, *chroma;
    const uint8_t *past_luma, *past_chroma;
    int ls, cs, pls, pcs;

    void *memory;                     /* everything below lives in this one allocation */
    uint8_t *raw_luma;                /* what the blocks flagged last frame really contained (only those blocks are valid) */
    uint8_t *raw_chroma;              /* the same for the colour pairs; both have a row of `width` bytes */
    uint8_t *keep_luma, *keep_chroma; /* the same for the blocks flagged in this frame, for the next one */
    uint8_t *half, *half_past;        /* luma at half size, of this frame and of the previous one */
    int8_t *coarse_x, *coarse_y;      /* per macroblock, half-size pixels: where its content was in the previous frame */
    uint32_t *coarse_frame;           /* the frame that was found in */
    uint8_t *walked;                  /* found by a full search, not only by a quick look */
    int8_t *motion_x, *motion_y;      /* the same in luma pixels, settled to the pixel when first needed */
    uint32_t *motion_frame;
    uint16_t *residual; /* per macroblock: difference left after following its motion, summed over 64 pixels */

    uint16_t *border_step;   /* per block, in 1 / BK_STEP_UNIT grey levels */
    uint16_t *colour_step;   /* scratch: per colour block, the two colour planes one after the other */
    uint16_t *left_right[3]; /* per plane (luma, V, U): the step at each block's left border; rows of (blocks + 1) */
    uint16_t *top_bottom[3]; /* per plane: the step at each block's top border; (rows + 1) rows */
    int32_t *unexplained;    /* per block, in 1 / BK_UNEXPLAINED_UNIT grey levels; valid where measured */
    uint8_t *measured;       /* per block: BK_NOT_MEASURED / BK_MEASURED / BK_SKIPPED this frame */
    uint8_t *age, *broken, *seen;
    uint8_t *distrust; /* per block: shown as received although it may be damaged; not held again until seen clean */
    int any_distrust;
    int32_t *flagged, *flagged_before, *frontier, *let_go; /* lists of block numbers */
    int flagged_count, flagged_before_count, let_go_count;

    int seam;        /* the first band of the bottom part; 0 = the frame is too small to split */
    bk_part part[2]; /* top, bottom */
    bk_part whole;   /* the seam, the runs and the scene's motion: after the parts, on one thread */
    int threads;
#ifdef BK_THREADS
    pthread_t worker;
    pthread_mutex_t lock;
    pthread_cond_t wake, done;
    int started, job, finished, quit;
#endif
};

static int absdiff(int a, int b) { return a > b ? a - b : b - a; }
static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static int mini(int a, int b) { return a < b ? a : b; }

#ifdef BK_NEON
static int sum_lanes(uint16x8_t v) { /* one transfer to a core register, at the end */
    uint32x4_t w = vpaddlq_u16(v);
    uint32x2_t p = vpadd_u32(vget_low_u32(w), vget_high_u32(w));
    return (int)vget_lane_u32(vpadd_u32(p, p), 0);
}
#endif

/* The excess of the step between b and m over the larger step beside it: | m - b | - max(| b - a |, | d - m |), not below 0. */
static int excess(int a, int b, int m, int d) {
    int before = absdiff(b, a), after = absdiff(d, m), cross = absdiff(m, b);
    int beside = before > after ? before : after;
    return cross > beside ? cross - beside : 0;
}

/* ---- no neighbours: the border steps, measured as the frame is read ------------------------ */

/*
 * A border step is how much the difference across a border exceeds the larger of the two
 * differences right beside it, summed along the border; held in 1 / BK_STEP_UNIT grey levels.
 *
 * Side borders. The four pixels around border x are x - 2 .. x + 1. Loaded four bytes apart
 * from x - 2 (VLD4), every second lane of the four registers holds exactly those four pixels
 * of one border: half the arithmetic is wasted, against seven eighths when every column is
 * worked out. One load of 64 bytes covers eight borders of one row, and one cache line.
 */
static void luma_sides(const uint8_t *band, int stride, int width, uint16_t *lr, const uint8_t *next_band,
                       const uint8_t *past_next, int past_stride) {
    const int cols = width / BK_BLOCK;
    int y, c;
#ifdef BK_NEON
    if (width >= 80) {
        int s = 6, last = width - 66; /* the first chunk's borders are x = 8 .. 64; the last one ends at the row's end */
        for (;; s += 64) {
            uint16x8_t lo = vdupq_n_u16(0), hi = vdupq_n_u16(0);
            uint16x8x2_t even;
            if (s > last)
                s = last;
            for (y = 0; y < BK_BLOCK; y++) {
                uint8x16x4_t v = vld4q_u8(band + y * stride + s);
                uint8x16_t ex = vqsubq_u8(vabdq_u8(v.val[2], v.val[1]),
                                          vmaxq_u8(vabdq_u8(v.val[1], v.val[0]), vabdq_u8(v.val[3], v.val[2])));
                lo = vaddw_u8(lo, vget_low_u8(ex));
                hi = vaddw_u8(hi, vget_high_u8(ex));
                if (next_band)
                    __builtin_prefetch(next_band + y * stride + s);
                if (past_next)
                    __builtin_prefetch(past_next + y * past_stride + s + 2);
            }
            even = vuzpq_u16(lo, hi);
            vst1q_u16(lr + (s + 2) / BK_BLOCK, even.val[0]);
            if (s == last)
                break;
        }
        lr[0] = lr[cols] = 0;
        return;
    }
#endif
    (void)next_band;
    (void)past_next;
    (void)past_stride;
    for (c = 1; c < cols; c++) {
        const uint8_t *p = band + c * BK_BLOCK;
        int sum = 0;
        for (y = 0; y < BK_BLOCK; y++, p += stride)
            sum += excess(p[-2], p[-1], p[0], p[1]);
        lr[c] = (uint16_t)sum;
    }
    lr[0] = lr[cols] = 0;
}

/* Top borders of a band of luma blocks; `row` is the band's first row, the two above it were read just before. */
static void luma_tops(const uint8_t *row, int stride, int width, uint16_t *tb) {
    int x0 = 0, c;
#ifdef BK_NEON
    for (; x0 + 32 <= width; x0 += 32) {
        uint16x4_t sums[2];
        int k;
        for (k = 0; k < 2; k++) {
            const uint8_t *p = row + x0 + 16 * k;
            uint8x16_t a = vld1q_u8(p - 2 * stride), b = vld1q_u8(p - stride), m = vld1q_u8(p), d = vld1q_u8(p + stride);
            uint8x16_t ex = vqsubq_u8(vabdq_u8(m, b), vmaxq_u8(vabdq_u8(b, a), vabdq_u8(d, m)));
            uint16x8_t pairs = vpaddlq_u8(ex);
            sums[k] = vpadd_u16(vget_low_u16(pairs), vget_high_u16(pairs)); /* sums of four columns */
        }
        vst1_u16(tb + x0 / BK_BLOCK, vpadd_u16(sums[0], sums[1])); /* sums of eight: four blocks */
    }
#endif
    for (c = x0 / BK_BLOCK; c < width / BK_BLOCK; c++) {
        const uint8_t *p = row + c * BK_BLOCK;
        int sum = 0, i;
        for (i = 0; i < BK_BLOCK; i++, p++)
            sum += excess(p[-2 * stride], p[-stride], p[0], p[stride]);
        tb[c] = (uint16_t)sum;
    }
}

/*
 * The same for the colour: one plane of interleaved pairs, NV12 / NV21. A colour block is 8
 * pairs wide (16 luma pixels) and 4 rows high. Sums over 4 rows are doubled, so that both
 * kinds of border are in eighths. The two planes' steps go to lr_a / lr_b in the pairs' order.
 */
static void colour_sides(const uint8_t *band, int stride, int pairs, uint16_t *lr_a, uint16_t *lr_b, const uint8_t *next_band,
                         const uint8_t *past_next, int past_stride) {
    const int ccols = pairs / 8, hb = BK_BLOCK / 2;
    int y, c;
#ifdef BK_NEON
    if (pairs >= 48) {
        int s = 6, last = pairs - 34; /* in pairs; one chunk of 32 pairs holds four borders */
        for (;; s += 32) {
            uint16x8_t lo = vdupq_n_u16(0), hi = vdupq_n_u16(0);
            uint32x4x2_t even;
            uint16x8x2_t planes;
            if (s > last)
                s = last;
            for (y = 0; y < hb; y++) {
                uint16x8x4_t w = vld4q_u16((const uint16_t *)(const void *)(band + y * stride) + s);
                uint8x16_t v0 = vreinterpretq_u8_u16(w.val[0]), v1 = vreinterpretq_u8_u16(w.val[1]);
                uint8x16_t v2 = vreinterpretq_u8_u16(w.val[2]), v3 = vreinterpretq_u8_u16(w.val[3]);
                uint8x16_t ex = vqsubq_u8(vabdq_u8(v2, v1), vmaxq_u8(vabdq_u8(v1, v0), vabdq_u8(v3, v2)));
                lo = vaddw_u8(lo, vget_low_u8(ex));
                hi = vaddw_u8(hi, vget_high_u8(ex));
                if (next_band)
                    __builtin_prefetch(next_band + y * stride + 2 * s);
                if (past_next)
                    __builtin_prefetch(past_next + y * past_stride + 2 * s + 4);
            }
            /* lanes of lo, as 32 bits: the (first, second) sums of chunk lanes 0..3; hi: 4..7. Borders are the even ones. */
            even = vuzpq_u32(vreinterpretq_u32_u16(lo), vreinterpretq_u32_u16(hi));
            planes = vuzpq_u16(vreinterpretq_u16_u32(even.val[0]), vreinterpretq_u16_u32(even.val[0]));
            vst1_u16(lr_a + (s + 2) / 8, vshl_n_u16(vget_low_u16(planes.val[0]), 1));
            vst1_u16(lr_b + (s + 2) / 8, vshl_n_u16(vget_low_u16(planes.val[1]), 1));
            if (s == last)
                break;
        }
        lr_a[0] = lr_a[ccols] = lr_b[0] = lr_b[ccols] = 0;
        return;
    }
#endif
    (void)next_band;
    (void)past_next;
    (void)past_stride;
    for (c = 1; c < ccols; c++) {
        const uint8_t *p = band + 2 * 8 * c;
        int sa = 0, sb = 0;
        for (y = 0; y < hb; y++, p += stride) {
            sa += excess(p[-4], p[-2], p[0], p[2]);
            sb += excess(p[-3], p[-1], p[1], p[3]);
        }
        lr_a[c] = (uint16_t)(2 * sa);
        lr_b[c] = (uint16_t)(2 * sb);
    }
    lr_a[0] = lr_a[ccols] = lr_b[0] = lr_b[ccols] = 0;
}

static void colour_tops(const uint8_t *row, int stride, int pairs, uint16_t *tb_a, uint16_t *tb_b) {
    int x0 = 0, c;
#ifdef BK_NEON
    for (; x0 + 32 <= pairs; x0 += 32) { /* 32 pairs: four colour blocks */
        uint16x4_t sums[2][2];
        int k, p;
        for (k = 0; k < 2; k++) {
            const uint8_t *q = row + 2 * (x0 + 16 * k);
            uint8x16x2_t a = vld2q_u8(q - 2 * stride), b = vld2q_u8(q - stride), m = vld2q_u8(q), d = vld2q_u8(q + stride);
            for (p = 0; p < 2; p++) {
                uint8x16_t ex = vqsubq_u8(vabdq_u8(m.val[p], b.val[p]), vmaxq_u8(vabdq_u8(b.val[p], a.val[p]), vabdq_u8(d.val[p], m.val[p])));
                uint16x8_t two = vpaddlq_u8(ex);
                sums[p][k] = vpadd_u16(vget_low_u16(two), vget_high_u16(two));
            }
        }
        vst1_u16(tb_a + x0 / 8, vpadd_u16(sums[0][0], sums[0][1]));
        vst1_u16(tb_b + x0 / 8, vpadd_u16(sums[1][0], sums[1][1]));
    }
#endif
    for (c = x0 / 8; c < pairs / 8; c++) {
        const uint8_t *p = row + 2 * 8 * c;
        int sa = 0, sb = 0, i;
        for (i = 0; i < 8; i++, p += 2) {
            sa += excess(p[-2 * stride], p[-stride], p[0], p[stride]);
            sb += excess(p[1 - 2 * stride], p[1 - stride], p[1], p[1 + stride]);
        }
        tb_a[c] = (uint16_t)sa;
        tb_b[c] = (uint16_t)sb;
    }
}

/* Per block, the second smallest of its four border steps: a high value means at least three borders jump. */
static void second_smallest(const uint16_t *left_right, const uint16_t *top_bottom, int rows, int cols, uint16_t *out) {
    int r, c;
    for (r = 0; r < rows; r++) {
        const uint16_t *left = left_right + r * (cols + 1), *top = top_bottom + r * cols, *bottom = top + cols;
        uint16_t *to = out + r * cols;
        c = 0;
#ifdef BK_NEON
        for (; c + 8 <= cols; c += 8) {
            uint16x8_t l = vld1q_u16(left + c), rt = vld1q_u16(left + c + 1), t = vld1q_u16(top + c), b = vld1q_u16(bottom + c);
            uint16x8_t low1 = vminq_u16(l, rt), high1 = vmaxq_u16(l, rt), low2 = vminq_u16(t, b), high2 = vmaxq_u16(t, b);
            vst1q_u16(to + c, vminq_u16(vmaxq_u16(low1, low2), vminq_u16(high1, high2)));
        }
#endif
        for (; c < cols; c++) {
            int l = left[c], rt = left[c + 1], t = top[c], b = bottom[c];
            int low1 = l < rt ? l : rt, high1 = l < rt ? rt : l, low2 = t < b ? t : b, high2 = t < b ? b : t;
            int upper_low = low1 > low2 ? low1 : low2, lower_high = high1 < high2 ? high1 : high2;
            to[c] = (uint16_t)(upper_low < lower_high ? upper_low : lower_high);
        }
    }
}

/*
 * One half-size pixel from a 2 x 2 square, the pair in each row averaged first, then the two
 * rows (rounding up each time): how VRHADD works, three of them for sixteen pixels. Both frames
 * are made the same way, so the slight upward rounding does not show in their differences.
 */
static uint8_t quad(const uint8_t *a, const uint8_t *b) {
    return (uint8_t)((((a[0] + a[1] + 1) >> 1) + ((b[0] + b[1] + 1) >> 1) + 1) >> 1);
}

/* `rows` rows of the half-size picture, out of 2 * rows rows of luma. */
static void halve_rows(const uint8_t *src, int stride, int width, int rows, uint8_t *dst, const uint8_t *past_next) {
    int x, y;
    for (y = 0; y < rows; y++) {
        const uint8_t *a = src + (size_t)(2 * y) * stride, *b = a + stride;
        uint8_t *out = dst + (size_t)y * (width / 2);
        x = 0;
#ifdef BK_NEON
        for (; x + 16 <= width / 2; x += 16) { /* as quad() */
            uint8x16x2_t p = vld2q_u8(a + 2 * x), q = vld2q_u8(b + 2 * x);
            if (past_next && !(x & 63))
                __builtin_prefetch(past_next + (size_t)y * (width / 2) + x);
            vst1q_u8(out + x, vrhaddq_u8(vrhaddq_u8(p.val[0], p.val[1]), vrhaddq_u8(q.val[0], q.val[1])));
        }
#endif
        for (; x < width / 2; x++)
            out[x] = quad(a + 2 * x, b + 2 * x);
    }
    (void)past_next;
}

/*
 * Ask for the previous frame's band r (luma, colour, and the half-size rows) to be brought into
 * the cache while the current band is worked on. Reading two frames at once defeats the
 * processor's own prefetcher, which follows one stream; without this every line of the
 * previous frame would be a separate wait on memory.
 */
static void prefetch_past(const bk_state *s, int r) {
#ifdef BK_NEON
    int x, y;
    for (y = 0; y < BK_BLOCK; y++) {
        const uint8_t *row = s->past_luma + (size_t)(r * BK_BLOCK + y) * s->pls;
        for (x = 0; x < s->width; x += 64)
            __builtin_prefetch(row + x);
    }
    for (y = 0; y < BK_BLOCK / 2; y++) {
        const uint8_t *row = s->past_chroma + (size_t)(r * BK_BLOCK / 2 + y) * s->pcs;
        const uint8_t *half = s->half_past + (size_t)(r * BK_BLOCK / 2 + y) * s->hw;
        for (x = 0; x < s->width; x += 64)
            __builtin_prefetch(row + x);
        for (x = 0; x < s->hw; x += 64)
            __builtin_prefetch(half + x);
    }
#else
    (void)s;
    (void)r;
#endif
}

/* Read band r of the frame (luma rows 8r .. 8r + 7): the steps at its side borders and at its
 * top border, and its half-size picture. */
static void band_tops(bk_state *s, const bk_part *p, int r) {
    const uint8_t *band = s->luma + (size_t)(r * BK_BLOCK) * s->ls;
    const uint8_t *cband = s->chroma + (size_t)(r * BK_BLOCK / 2) * s->cs;
    BK_PART_TIMED(p, 11, "r.tops", luma_tops(band, s->ls, s->width, s->top_bottom[0] + r * s->cols));
    BK_PART_TIMED(p, 12, "r.ctops", colour_tops(cband, s->cs, s->pairs, s->top_bottom[1] + r * s->ccols, s->top_bottom[2] + r * s->ccols));
}

static void read_band(bk_state *s, const bk_part *p, int r, int tops) {
    const int lr_luma = s->cols + 1, lr_colour = s->ccols + 1;
    const uint8_t *band = s->luma + (size_t)(r * BK_BLOCK) * s->ls;
    const uint8_t *cband = s->chroma + (size_t)(r * BK_BLOCK / 2) * s->cs;
    int last = r == s->rows - 1;
    /* On the way, the next band of this frame is asked for, and the band of the past before this
     * one: band r - 1 is measured right after this band is read, and asked for any earlier, its
     * past would be pushed out of the second-level cache by then (shared with the other part at
     * 1080p). All of it: asking only around the blocks that may be measured costs more in
     * prefetch instructions than it saves in memory traffic (both tried in the gem5 model). */
    const uint8_t *past_luma = r ? s->past_luma + (size_t)((r - 1) * BK_BLOCK) * s->pls : NULL;
    const uint8_t *past_chroma = r ? s->past_chroma + (size_t)((r - 1) * BK_BLOCK / 2) * s->pcs : NULL;
    const uint8_t *past_half = last ? NULL : s->half_past + (size_t)((r + 1) * BK_BLOCK / 2) * s->hw;
    BK_PART_TIMED(p, 8, "r.sides", luma_sides(band, s->ls, s->width, s->left_right[0] + r * lr_luma, last ? NULL : band + BK_BLOCK * s->ls, past_luma, s->pls));
    BK_PART_TIMED(p, 9, "r.halve", halve_rows(band, s->ls, s->width, BK_BLOCK / 2, s->half + (size_t)(r * BK_BLOCK / 2) * s->hw, past_half)); /* still in the cache */
    BK_PART_TIMED(p, 10, "r.csides", colour_sides(cband, s->cs, s->pairs, s->left_right[1] + r * lr_colour, s->left_right[2] + r * lr_colour, last ? NULL : cband + (BK_BLOCK / 2) * s->cs, past_chroma, s->pcs));
    if (tops) /* the two rows above this band were read a moment ago */
        band_tops(s, p, r);
}

/* The border step of every block of band r; its bottom border is band r + 1's top, so this
 * comes once band r + 1 has been read. */
static void band_steps(bk_state *s, int r) {
    const int ccols = s->ccols;
    uint16_t *a = s->colour_step + r * ccols, *b = s->colour_step + (s->rows + r) * ccols;
    uint16_t *step = s->border_step + r * s->cols;
    int c;
    second_smallest(s->left_right[0] + r * (s->cols + 1), s->top_bottom[0] + r * s->cols, 1, s->cols, step);
    second_smallest(s->left_right[1] + r * (ccols + 1), s->top_bottom[1] + r * ccols, 1, ccols, a);
    second_smallest(s->left_right[2] + r * (ccols + 1), s->top_bottom[2] + r * ccols, 1, ccols, b);
    /* luma on the 8 x 8 grid, colour on its own; one colour block covers two luma blocks */
    for (c = 0; c < ccols; c++) {
        uint16_t both = (uint16_t)(a[c] + b[c]);
        if (both > step[2 * c])
            step[2 * c] = both;
        if (both > step[2 * c + 1])
            step[2 * c + 1] = both;
    }
}

/* ---- motion, found only where it is needed ------------------------------------------------ */

#ifdef BK_NEON
/* The lane sums of four accumulators, to out[0..3]. */
static void sums_of_four(uint16x8_t a, uint16x8_t b, uint16x8_t c, uint16x8_t d, int *out) {
    uint32x4_t wa = vpaddlq_u16(a), wb = vpaddlq_u16(b), wc = vpaddlq_u16(c), wd = vpaddlq_u16(d);
    uint32x2_t ab = vpadd_u32(vpadd_u32(vget_low_u32(wa), vget_high_u32(wa)), vpadd_u32(vget_low_u32(wb), vget_high_u32(wb)));
    uint32x2_t cd = vpadd_u32(vpadd_u32(vget_low_u32(wc), vget_high_u32(wc)), vpadd_u32(vget_low_u32(wd), vget_high_u32(wd)));
    vst1q_s32(out, vreinterpretq_s32_u32(vcombine_u32(ab, cd)));
}
#endif

/* Sums of absolute differences, with fixed sizes. */
static int sad_8x8(const uint8_t *a, int a_stride, const uint8_t *b, int b_stride) {
#ifdef BK_NEON
    uint16x8_t even = vdupq_n_u16(0), odd = vdupq_n_u16(0); /* two chains, so that one need not wait for the other */
    int y;
    for (y = 0; y < 8; y += 2, a += 2 * a_stride, b += 2 * b_stride) {
        even = vabal_u8(even, vld1_u8(a), vld1_u8(b));
        odd = vabal_u8(odd, vld1_u8(a + a_stride), vld1_u8(b + b_stride));
    }
    return sum_lanes(vaddq_u16(even, odd));
#else
    int x, y, sum = 0;
    for (y = 0; y < 8; y++, a += a_stride, b += b_stride)
        for (x = 0; x < 8; x++)
            sum += absdiff(a[x], b[x]);
    return sum;
#endif
}

/* 16 wide, every second row: enough to choose between neighbouring positions */
static int sad_16x8(const uint8_t *a, int a_stride, const uint8_t *b, int b_stride) {
#ifdef BK_NEON
    uint16x8_t sum = vdupq_n_u16(0);
    int y;
    for (y = 0; y < 8; y++, a += 2 * a_stride, b += 2 * b_stride)
        sum = vpadalq_u8(sum, vabdq_u8(vld1q_u8(a), vld1q_u8(b)));
    return sum_lanes(sum);
#else
    int x, y, sum = 0;
    for (y = 0; y < 8; y++, a += 2 * a_stride, b += 2 * b_stride)
        for (x = 0; x < 16; x++)
            sum += absdiff(a[x], b[x]);
    return sum;
#endif
}

/*
 * The same sums for the four positions next to b: one to the right, left, below and above (in
 * that order, into out). The rows of b are loaded once for all four. The caller makes sure all
 * four lie inside the picture.
 */
static void sad_8x8_cross(const uint8_t *a, int a_stride, const uint8_t *b, int b_stride, int *out) {
#ifdef BK_NEON
    uint16x8_t right = vdupq_n_u16(0), left = right, below = right, above = right;
    uint8x8_t centre_above = vld1_u8(b - b_stride), centre = vld1_u8(b);
    int y;
    for (y = 0; y < 8; y++, a += a_stride, b += b_stride) {
        uint8x8_t now = vld1_u8(a), centre_below = vld1_u8(b + b_stride);
        right = vabal_u8(right, now, vld1_u8(b + 1));
        left = vabal_u8(left, now, vld1_u8(b - 1));
        below = vabal_u8(below, now, centre_below);
        above = vabal_u8(above, now, centre_above);
        centre_above = centre;
        centre = centre_below;
    }
    sums_of_four(right, left, below, above, out);
#else
    out[0] = sad_8x8(a, a_stride, b + 1, b_stride);
    out[1] = sad_8x8(a, a_stride, b - 1, b_stride);
    out[2] = sad_8x8(a, a_stride, b + b_stride, b_stride);
    out[3] = sad_8x8(a, a_stride, b - b_stride, b_stride);
#endif
}

static void sad_16x8_cross(const uint8_t *a, int a_stride, const uint8_t *b, int b_stride, int *out) {
#ifdef BK_NEON
    uint16x8_t right = vdupq_n_u16(0), left = right, below = right, above = right;
    int y;
    for (y = 0; y < 8; y++, a += 2 * a_stride, b += 2 * b_stride) {
        uint8x16_t now = vld1q_u8(a);
        right = vpadalq_u8(right, vabdq_u8(now, vld1q_u8(b + 1)));
        left = vpadalq_u8(left, vabdq_u8(now, vld1q_u8(b - 1)));
        below = vpadalq_u8(below, vabdq_u8(now, vld1q_u8(b + b_stride)));
        above = vpadalq_u8(above, vabdq_u8(now, vld1q_u8(b - b_stride)));
    }
    sums_of_four(right, left, below, above, out);
#else
    out[0] = sad_16x8(a, a_stride, b + 1, b_stride);
    out[1] = sad_16x8(a, a_stride, b - 1, b_stride);
    out[2] = sad_16x8(a, a_stride, b + b_stride, b_stride);
    out[3] = sad_16x8(a, a_stride, b - b_stride, b_stride);
#endif
}

/*
 * Where macroblock (mr, mc) lies, at half size (8 x 8); the last row and column are moved inside
 * the picture. (Macroblocks go by row and column, never by number: the goggles' compiler targets
 * a processor without division, and turning a number into a row and column takes a slow call.)
 */
static void mb_half_origin(const bk_state *s, int mr, int mc, int *x0, int *y0) {
    *x0 = mini(mc * (BK_MB / 2), s->hw - BK_MB / 2);
    *y0 = mini(mr * (BK_MB / 2), s->hh - BK_MB / 2);
}

/* The difference between a macroblock and the previous frame moved by (dx, dy), at half size; -1 if that leaves the picture. */
static int coarse_cost(const bk_state *s, int x0, int y0, int dx, int dy) {
    const int half = BK_MB / 2;
    if (dx < -BK_MAX_COARSE || dx > BK_MAX_COARSE || dy < -BK_MAX_COARSE || dy > BK_MAX_COARSE ||
        x0 + dx < 0 || x0 + dx + half > s->hw || y0 + dy < 0 || y0 + dy + half > s->hh)
        return -1;
    BK_COUNT(7);
    return sad_8x8(s->half + (size_t)y0 * s->hw + x0, s->hw, s->half_past + (size_t)(y0 + dy) * s->hw + x0 + dx, s->hw);
}

/* Places to try for a macroblock, in half-size pixels. */
typedef struct {
    int x, y;
    int fit; /* how well it fitted where it comes from, at the end of a walk there; -1: not known */
} bk_guess;

typedef struct {
    bk_guess at[6]; /* the scene's, its own, four neighbours' */
    int count;
} bk_guesses;

/* Add a guess, unless it is staying put (always tried) or in the list already. */
static void add_guess(bk_guesses *g, int x, int y, int fit) {
    int j;
    if (x == 0 && y == 0)
        return;
    for (j = 0; j < g->count; j++)
        if (g->at[j].x == x && g->at[j].y == y)
            return;
    g->at[g->count].x = x;
    g->at[g->count].y = y;
    g->at[g->count++].fit = fit;
}

static int looked_at(const bk_state *s, int mb) { return s->coarse_frame[mb] == s->frame; }
static int searched(const bk_state *s, int mb) { return looked_at(s, mb) && s->walked[mb]; }
static int recent(const bk_state *s, int mb) { return s->frame - s->coarse_frame[mb] <= BK_HINT_FRAMES; }

/* The scene's motion, and the latest known of this macroblock and its neighbours. Neighbours of
 * the other part are left out: it may be running. */
static void collect_guesses(const bk_state *s, const bk_part *p, int mr, int mc, bk_guesses *g) {
    const int mb = mr * s->mb_cols + mc, neighbours[4] = {-1, -s->mb_cols, 1, s->mb_cols};
    const int there[4] = {mc > 0, mr > p->mb_lo, mc < s->mb_cols - 1, mr < p->mb_hi - 1};
    int k;
    g->count = 0;
    add_guess(g, s->global_x, s->global_y, -1);
    if (recent(s, mb))
        add_guess(g, s->coarse_x[mb], s->coarse_y[mb], -1);
    for (k = 0; k < 4; k++) {
        int other = mb + neighbours[k];
        if (there[k] && recent(s, other))
            add_guess(g, s->coarse_x[other], s->coarse_y[other], searched(s, other) ? s->residual[other] : -1);
    }
}

/* From (x, y), which costs `best`, to the cheapest of the four places next to it, and on from
 * there, until none is cheaper. Returns the cost there. */
static int walk_downhill(const bk_state *s, int x0, int y0, int *x, int *y, int best) {
    static const int step_x[4] = {1, -1, 0, 0}, step_y[4] = {0, 0, 1, -1};
    int walked, moved = 1, k;
    for (walked = 0; moved && walked < BK_MAX_WALK && best > BK_GOOD_ENOUGH; walked++) {
        const int from_x = *x, from_y = *y;
        int costs[4];
        moved = 0;
        if (from_x > -BK_MAX_COARSE && from_x < BK_MAX_COARSE && from_y > -BK_MAX_COARSE && from_y < BK_MAX_COARSE &&
            x0 + from_x > 0 && x0 + from_x + BK_MB / 2 < s->hw && y0 + from_y > 0 && y0 + from_y + BK_MB / 2 < s->hh) {
            BK_COUNT(7);
            sad_8x8_cross(s->half + (size_t)y0 * s->hw + x0, s->hw, s->half_past + (size_t)(y0 + from_y) * s->hw + x0 + from_x,
                          s->hw, costs); /* all four steps lie inside: worked out together */
        } else
            for (k = 0; k < 4; k++)
                costs[k] = coarse_cost(s, x0, y0, from_x + step_x[k], from_y + step_y[k]);
        for (k = 0; k < 4; k++)
            if (costs[k] >= 0 && costs[k] < best) {
                best = costs[k];
                *x = from_x + step_x[k];
                *y = from_y + step_y[k];
                moved = 1;
            }
    }
    return best;
}

/*
 * Find roughly where a macroblock's content was in the previous frame, at half size: a quick look
 * tries a few guesses; a search then walks downhill from the best one, a pixel at a time. Motion
 * in a scene is smooth, so the guesses are usually right and the walk is short.
 */
static void look_coarse(bk_state *s, const bk_part *p, int mr, int mc) {
    const int mb = mr * s->mb_cols + mc;
    int x0, y0, x = 0, y = 0, best, k, settled = 0;
    bk_guesses g;

    BK_COUNT(12);
    mb_half_origin(s, mr, mc, &x0, &y0);
    best = coarse_cost(s, x0, y0, 0, 0); /* staying put is always possible, and wins ties */
    collect_guesses(s, p, mr, mc, &g);
    for (k = 0; k < g.count && best > BK_GOOD_ENOUGH; k++) {
        int cost = coarse_cost(s, x0, y0, g.at[k].x, g.at[k].y), fit = g.at[k].fit;
        if (cost >= 0 && cost < best) {
            best = cost;
            x = g.at[k].x;
            y = g.at[k].y;
            /* A neighbour's motion, found by a walk that ended there, that fits here about as well
             * as it did there: the walk would almost always end where it starts. */
            settled = fit >= 0 && best <= fit + fit / 4 + BK_GOOD_ENOUGH / 4;
        }
    }
    s->coarse_x[mb] = (int8_t)x;
    s->coarse_y[mb] = (int8_t)y;
    s->coarse_frame[mb] = s->frame;
    s->residual[mb] = (uint16_t)best;
    s->walked[mb] = settled || best <= BK_GOOD_ENOUGH;
}

static void search_coarse(bk_state *s, const bk_part *p, int mr, int mc) {
    const int mb = mr * s->mb_cols + mc;
    int x0, y0, x, y;

    if (!looked_at(s, mb))
        look_coarse(s, p, mr, mc);
    if (s->walked[mb])
        return;
    BK_COUNT(6);
    mb_half_origin(s, mr, mc, &x0, &y0);
    x = s->coarse_x[mb];
    y = s->coarse_y[mb];
    s->residual[mb] = (uint16_t)walk_downhill(s, x0, y0, &x, &y, s->residual[mb]);
    s->coarse_x[mb] = (int8_t)x;
    s->coarse_y[mb] = (int8_t)y;
    s->walked[mb] = 1;
}

static int motion_known(const bk_state *s, int mb) { return s->motion_frame[mb] == s->frame; }

/* Settle a macroblock's motion to the pixel, at full size. Only needed where blocks are measured. */
static void find_motion(bk_state *s, const bk_part *p, int mr, int mc) {
    int mb = mr * s->mb_cols + mc, x0, y0, fx, fy, bx, by, dx, dy, best;
    if (motion_known(s, mb))
        return;
    BK_COUNT(9);
    search_coarse(s, p, mr, mc);
    x0 = mini(mc * BK_MB, s->width - BK_MB);
    y0 = mini(mr * BK_MB, s->height - BK_MB);
    fx = bx = 2 * s->coarse_x[mb];
    fy = by = 2 * s->coarse_y[mb];
    best = sad_16x8(s->luma + (size_t)y0 * s->ls + x0, s->ls, s->past_luma + (size_t)(y0 + fy) * s->pls + x0 + fx, s->pls);
    if (best > 2 * BK_GOOD_ENOUGH) {
        static const int order[4] = {3, 1, 0, 2}, step_x[4] = {1, -1, 0, 0}, step_y[4] = {0, 0, 1, -1};
        int costs[4], k;
        if (x0 + fx > 0 && x0 + fx + BK_MB < s->width && y0 + fy > 0 && y0 + fy + BK_MB < s->height)
            sad_16x8_cross(s->luma + (size_t)y0 * s->ls + x0, s->ls, s->past_luma + (size_t)(y0 + fy) * s->pls + x0 + fx,
                           s->pls, costs);
        else
            for (k = 0; k < 4; k++) {
                dx = fx + step_x[k];
                dy = fy + step_y[k];
                costs[k] = x0 + dx < 0 || x0 + dx + BK_MB > s->width || y0 + dy < 0 || y0 + dy + BK_MB > s->height
                               ? -1
                               : sad_16x8(s->luma + (size_t)y0 * s->ls + x0, s->ls,
                                          s->past_luma + (size_t)(y0 + dy) * s->pls + x0 + dx, s->pls);
            }
        /* the row above; then left and right (one row); then the row below: stopping between rows once close enough */
        for (k = 0; k < 4; k++) {
            int j = order[k];
            if (costs[j] >= 0 && costs[j] < best) {
                best = costs[j];
                bx = fx + step_x[j];
                by = fy + step_y[j];
            }
            if (k != 1 && best <= 2 * BK_GOOD_ENOUGH)
                break;
        }
    }
    s->motion_x[mb] = (int8_t)bx;
    s->motion_y[mb] = (int8_t)by;
    s->motion_frame[mb] = s->frame;
}

/* A block of this macroblock is about to be repaired: what is known of its motion now is final. */
static void keep_motion(bk_state *s, const bk_part *p, int mr, int mc) {
    const int mb = mr * s->mb_cols + mc;
    if (motion_known(s, mb))
        return;
    if (!looked_at(s, mb)) /* (only in the last row, at most once each: not counted as work) */
        look_coarse(s, p, mr, mc);
    s->walked[mb] = 1;
    s->motion_x[mb] = (int8_t)(2 * s->coarse_x[mb]);
    s->motion_y[mb] = (int8_t)(2 * s->coarse_y[mb]);
    s->motion_frame[mb] = s->frame;
}

/* A macroblock's half-size picture, ahead of the band that makes it: for the samples below. */
static void halve_mb(bk_state *s, int mr, int mc) {
    int x0, y0, x, y;
    mb_half_origin(s, mr, mc, &x0, &y0);
    for (y = 0; y < BK_MB / 2; y++) {
        const uint8_t *a = s->luma + (size_t)(2 * (y0 + y)) * s->ls + 2 * x0, *b = a + s->ls;
        uint8_t *out = s->half + (size_t)(y0 + y) * s->hw + x0;
        for (x = 0; x < BK_MB / 2; x++)
            out[x] = quad(a + 2 * x, b + 2 * x);
    }
}

/* The scene's motion: the middle of what a few dozen macroblocks spread over the picture find. */
static void estimate_global(bk_state *s) {
    int xs[BK_SAMPLES_WIDE * BK_SAMPLES_HIGH], ys[BK_SAMPLES_WIDE * BK_SAMPLES_HIGH];
    int n = 0, i, j;
    for (j = 0; j < BK_SAMPLES_HIGH; j++)
        for (i = 0; i < BK_SAMPLES_WIDE; i++) {
            int my = (2 * j + 1) * s->mb_rows / (2 * BK_SAMPLES_HIGH), mx = (2 * i + 1) * s->mb_cols / (2 * BK_SAMPLES_WIDE);
            int mb = my * s->mb_cols + mx;
            halve_mb(s, my, mx);
            search_coarse(s, &s->whole, my, mx); /* (always the same number: not counted as work) */
            xs[n] = s->coarse_x[mb];
            ys[n++] = s->coarse_y[mb];
        }
    /* the median of each: a little insertion sort, n is 40 */
    for (i = 1; i < n; i++) {
        int x = xs[i], y = ys[i];
        for (j = i; j > 0 && xs[j - 1] > x; j--)
            xs[j] = xs[j - 1];
        xs[j] = x;
        for (j = i; j > 0 && ys[j - 1] > y; j--)
            ys[j] = ys[j - 1];
        ys[j] = y;
    }
    s->global_x = xs[n / 2];
    s->global_y = ys[n / 2];
}

/* ---- no past ------------------------------------------------------------------------------- */

/*
 * How badly the previous frame explains a patch of `now`: per byte the better of the same place
 * and the place the motion points to, summed. 8 bytes wide (a luma block) or 16 (a colour block:
 * 8 pairs), h rows; the motion keeps the patch inside the picture.
 */
static int patch_8(const uint8_t *now, int ns, const uint8_t *same, const uint8_t *moved, int ps, int h) {
    int y;
#ifdef BK_NEON
    uint16x8_t total = vdupq_n_u16(0);
    for (y = 0; y < h; y++, now += ns, same += ps, moved += ps) {
        uint8x8_t n = vld1_u8(now);
        total = vaddw_u8(total, vmin_u8(vabd_u8(n, vld1_u8(same)), vabd_u8(n, vld1_u8(moved))));
    }
    return sum_lanes(total);
#else
    int x, sum = 0;
    for (y = 0; y < h; y++, now += ns, same += ps, moved += ps)
        for (x = 0; x < 8; x++) {
            int a = absdiff(now[x], same[x]), b = absdiff(now[x], moved[x]);
            sum += a < b ? a : b;
        }
    return sum;
#endif
}

static int patch_16(const uint8_t *now, int ns, const uint8_t *same, const uint8_t *moved, int ps, int h) {
    int y;
#ifdef BK_NEON
    uint16x8_t total = vdupq_n_u16(0);
    for (y = 0; y < h; y++, now += ns, same += ps, moved += ps) {
        uint8x16_t n = vld1q_u8(now), d = vminq_u8(vabdq_u8(n, vld1q_u8(same)), vabdq_u8(n, vld1q_u8(moved)));
        total = vpadalq_u8(total, d);
    }
    return sum_lanes(total);
#else
    int x, sum = 0;
    for (y = 0; y < h; y++, now += ns, same += ps, moved += ps)
        for (x = 0; x < 16; x++) {
            int a = absdiff(now[x], same[x]), b = absdiff(now[x], moved[x]);
            sum += a < b ? a : b;
        }
    return sum;
#endif
}

/*
 * The frame before, as it was received, is not kept: it equals the previous frame everywhere
 * except in the blocks that were flagged then, and those are kept in `raw`. These put it back
 * together for the rare patch that touches such a block. Luma pixel (x, y) is in block
 * (y / 8, x / 8); colour byte (x, y) in block (y / 4, x / 8).
 */
static int touches_flagged(const bk_state *s, int x0, int y0, int w, int h, int colour) {
    const int shift = colour ? 2 : 3; /* rows per block: 4 or 8 */
    int r0 = y0 >> shift, r1 = (y0 + h - 1) >> shift, c0 = x0 / 8, c1 = (x0 + w - 1) / 8, r, c;
    for (r = r0; r <= r1; r++)
        for (c = c0; c <= c1; c++)
            if (s->age[r * s->cols + c])
                return 1;
    return 0;
}

/* A patch of the frame before, put together in `patch` out of whole blocks' rows. Returns where in
 * it the patch begins; its rows are BK_PATCH_STRIDE apart. */
#define BK_PATCH_STRIDE 24 /* 16 bytes that begin inside a block touch three of them */

static const uint8_t *frame_before(const bk_state *s, int colour, int x0, int y0, int w, int h, uint8_t *patch) {
    const uint8_t *past = colour ? s->past_chroma : s->past_luma, *raw = colour ? s->raw_chroma : s->raw_luma;
    const int ps = colour ? s->pcs : s->pls, shift = colour ? 2 : 3, c0 = x0 / 8, c1 = (x0 + w - 1) / 8;
    int y, c;
    for (y = 0; y < h; y++) {
        const uint8_t *age = s->age + (size_t)((y0 + y) >> shift) * s->cols;
        const uint8_t *past_row = past + (size_t)(y0 + y) * ps, *raw_row = raw + (size_t)(y0 + y) * s->width;
        for (c = c0; c <= c1; c++)
            memcpy(patch + y * BK_PATCH_STRIDE + (c - c0) * 8, (age[c] ? raw_row : past_row) + c * 8, 8);
    }
    return patch + x0 - c0 * 8;
}

/* Where a block is, and where its content was: luma pixels; colour in bytes and rows. */
typedef struct {
    int lx, ly, dx, dy;
    int cx, cy, cdx, cdy;
} bk_place;

/* The measure below, against the frame before the previous one. */
static int unexplained_before(const bk_state *s, const bk_place *b) {
    uint8_t same[BK_PATCH_STRIDE * BK_BLOCK], moved[BK_PATCH_STRIDE * BK_BLOCK];
    int luma = patch_8(s->luma + (size_t)b->ly * s->ls + b->lx, s->ls,
                       frame_before(s, 0, b->lx, b->ly, 8, BK_BLOCK, same),
                       frame_before(s, 0, b->lx + b->dx, b->ly + b->dy, 8, BK_BLOCK, moved), BK_PATCH_STRIDE, BK_BLOCK);
    int colour = patch_16(s->chroma + (size_t)b->cy * s->cs + b->cx, s->cs,
                          frame_before(s, 1, b->cx, b->cy, 16, BK_BLOCK / 2, same),
                          frame_before(s, 1, b->cx + b->cdx, b->cy + b->cdy, 16, BK_BLOCK / 2, moved), BK_PATCH_STRIDE, BK_BLOCK / 2);
    return luma + 2 * colour;
}

/* Did the frame before differ from the previous one anywhere this block looks? */
static int differed_before(const bk_state *s, const bk_place *b) {
    return touches_flagged(s, b->lx, b->ly, 8, 8, 0) || touches_flagged(s, b->lx + b->dx, b->ly + b->dy, 8, 8, 0) ||
           touches_flagged(s, b->cx, b->cy, 16, 4, 1) || touches_flagged(s, b->cx + b->cdx, b->cy + b->cdy, 16, 4, 1);
}

static void place_block(bk_place *b, int r, int c, int dx, int dy) {
    b->lx = c * BK_BLOCK;
    b->ly = r * BK_BLOCK;
    b->dx = dx;
    b->dy = dy;
    b->cx = (c / 2) * 16;
    b->cy = r * (BK_BLOCK / 2);
    b->cdx = 2 * (dx / 2); /* whole pairs */
    b->cdy = dy / 2;
}

/* The measure below, against the previous frame. */
static int unexplained_by_past(const bk_state *s, const bk_place *b) {
    int luma = patch_8(s->luma + (size_t)b->ly * s->ls + b->lx, s->ls, s->past_luma + (size_t)b->ly * s->pls + b->lx,
                       s->past_luma + (size_t)(b->ly + b->dy) * s->pls + b->lx + b->dx, s->pls, BK_BLOCK);
    int colour = patch_16(s->chroma + (size_t)b->cy * s->cs + b->cx, s->cs, s->past_chroma + (size_t)b->cy * s->pcs + b->cx,
                          s->past_chroma + (size_t)(b->cy + b->cdy) * s->pcs + b->cx + b->cdx, s->pcs, BK_BLOCK / 2);
    return luma + 2 * colour; /* luma over 64 pixels, colour over 32 per plane: in 64ths of a grey level */
}

/* Take so much work out of what the part may still do; 0 if there is not that much left. */
static int spend(bk_part *p, int work) {
    if (p->work_left < work) {
        p->limited = 1;
        return 0;
    }
    p->work_left -= work;
    p->work += work;
    return 1;
}

/*
 * The no-past measure of one block, worked out when first asked for: the mean difference
 * (luma plus both colour planes) to the best explanation the past offers. The previous frame
 * or the frame before it (as received) may explain a block, whichever does it better. But a
 * block that was just flagged cannot vouch for this one: damage can repeat.
 *
 * Most blocks asked about are not broken, and move like what is around them; most of the others
 * are garbage, which came from nowhere. A quick look at the motion settles both. Only for what
 * lies between is the macroblock's motion searched.
 *
 * Returns 0 if the work limit does not allow it.
 */
static int measure_unexplained(bk_state *s, bk_part *p, int r, int c) {
    const int i = r * s->cols + c, mb = (r / 2) * s->mb_cols + c / 2;
    int value;
    bk_place b;

    if (s->measured[i] == BK_MEASURED)
        return 1;
    s->measured[i] = BK_SKIPPED; /* until it is known */
    if (!motion_known(s, mb)) {
        if (!looked_at(s, mb)) {
            if (!spend(p, BK_WORK_LOOK))
                return 0;
            look_coarse(s, p, r / 2, c / 2);
        }
        if (!spend(p, BK_WORK_COMPARE))
            return 0;
        BK_COUNT(8);
        place_block(&b, r, c, 2 * s->coarse_x[mb], 2 * s->coarse_y[mb]);
        value = unexplained_by_past(s, &b);
        if (value <= BK_CALM_UNEXPLAINED || (value > BK_GARBAGE_UNEXPLAINED && s->border_step[i] > BK_GARBAGE_BORDER_STEP)) {
            s->unexplained[i] = value;
            s->measured[i] = BK_MEASURED;
            return 1;
        }
        if (!spend(p, BK_WORK_MOTION))
            return 0;
        find_motion(s, p, r / 2, c / 2);
    }
    if (!spend(p, BK_WORK_COMPARE))
        return 0;
    BK_COUNT(5);
    place_block(&b, r, c, s->motion_x[mb], s->motion_y[mb]);
    value = unexplained_by_past(s, &b);
    /* At or below the calm floor the answer is already "has a past". */
    if (!s->age[i] && value > BK_CALM_UNEXPLAINED && differed_before(s, &b))
        value = mini(value, unexplained_before(s, &b));
    s->unexplained[i] = value;
    s->measured[i] = BK_MEASURED;
    return 1;
}

/* ---- the verdict --------------------------------------------------------------------------- */

static int mirrored(int i, int n) { return i < 0 ? -i - 1 : (i >= n ? 2 * n - i - 1 : i); }

/*
 * Is the calm level of the border steps around a block below `level`? The calm level is the lower
 * quartile over a square of BK_NEIGHBOURHOOD x BK_NEIGHBOURHOOD blocks (edges mirrored), so this
 * only takes counting how many of them lie below `level`.
 */
static int steps_calmer_than(const bk_state *s, int r, int c, int level) {
    const int size = BK_NEIGHBOURHOOD, reach = size / 2, needed = size * size / 4 + 1;
    int below = 0, dr, dc;
    if (r >= reach && r < s->rows - reach && c >= reach && c < s->cols - reach) { /* the usual case: no edge nearby */
#ifdef BK_NEON
        uint16x8_t limit = vdupq_n_u16((uint16_t)level), count = vdupq_n_u16(0);
        _Static_assert(BK_NEIGHBOURHOOD == 9, "a row is one vector of eight and one more");
        for (dr = -reach; dr <= reach; dr++) {
            const uint16_t *line = s->border_step + (r + dr) * s->cols + c - reach;
            count = vsubq_u16(count, vcltq_u16(vld1q_u16(line), limit)); /* a match is all ones: minus one */
            below += line[8] < level;
        }
        below += sum_lanes(count);
#else
        for (dr = -reach; dr <= reach; dr++) {
            const uint16_t *line = s->border_step + (r + dr) * s->cols + c - reach;
            for (dc = 0; dc < size; dc++)
                below += line[dc] < level;
        }
#endif
        return below >= needed;
    }
    for (dr = -reach; dr <= reach; dr++) {
        const uint16_t *line = s->border_step + mirrored(r + dr, s->rows) * s->cols;
        for (dc = -reach; dc <= reach; dc++)
            below += line[mirrored(c + dc, s->cols)] < level;
    }
    return below >= needed;
}

/*
 * Where the surroundings are calm, a fainter broken block stands out, so the thresholds drop:
 * to a multiple of the calm level, between a floor and the normal value. Most blocks are below
 * the floor or above the normal value, and need no look at their surroundings at all.
 */
static int no_neighbours(const bk_state *s, int r, int c) {
    int step = s->border_step[r * s->cols + c];
    if (step <= BK_CALM_BORDER_STEP)
        return 0;
    BK_COUNT(1);
    if (step > BK_MIN_BORDER_STEP) {
        BK_COUNT(2);
        return 1;
    }
    BK_COUNT(3);
    /* calm level * BK_BORDER_STEP_OVER_CALM < step: the calm level is below step / 6, rounded up */
    return steps_calmer_than(s, r, c, (step + BK_BORDER_STEP_OVER_CALM - 1) / BK_BORDER_STEP_OVER_CALM);
}

/*
 * Is the calm level of the residuals around macroblock (mr, mc) below `level`? Over 5 x 5 of them,
 * the lower quartile again. Those known in this frame are asked first; of the others, only as many
 * are looked at as it takes to know. (A quick look leaves as much as a search or more, seldom
 * more by enough to matter.) 1: yes, 0: no, -1: the work limit does not allow to know.
 */
static int residuals_calmer_than(bk_state *s, bk_part *p, int mr, int mc, int level) {
    enum { REACH = BK_NEIGHBOURHOOD / 4,
           SIZE = 2 * REACH + 1,
           NEEDED = SIZE * SIZE / 4 + 1 };
    int below = 0, open = 0, dr, dc;
    uint8_t known[SIZE][SIZE];
    for (dr = 0; dr < SIZE; dr++)
        for (dc = 0; dc < SIZE; dc++) {
            int mb = mirrored(mr + dr - REACH, s->mb_rows) * s->mb_cols + mirrored(mc + dc - REACH, s->mb_cols);
            known[dr][dc] = (uint8_t)looked_at(s, mb);
            if (known[dr][dc])
                below += s->residual[mb] < level;
            else
                open++;
        }
    for (dr = 0; dr < SIZE; dr++)
        for (dc = 0; dc < SIZE; dc++) {
            int r = mirrored(mr + dr - REACH, s->mb_rows), c = mirrored(mc + dc - REACH, s->mb_cols), mb = r * s->mb_cols + c;
            if (below >= NEEDED || below + open < NEEDED) /* whatever the others say */
                return below >= NEEDED;
            if (known[dr][dc])
                continue;
            if (!looked_at(s, mb)) { /* (at the picture's edge the same one may come up twice) */
                if (!spend(p, BK_WORK_LOOK))
                    return -1;
                look_coarse(s, p, r, c);
            }
            below += s->residual[mb] < level;
            open--;
        }
    return below >= NEEDED;
}

/* 1: no past. 0: it has one. -1: not known, the work limit was reached. The calm level here
 * comes from how well the macroblocks around are explained by the previous frame. */
static int no_past(bk_state *s, bk_part *p, int r, int c) {
    int i = r * s->cols + c, answer, unexplained;
    if (!measure_unexplained(s, p, r, c))
        return -1;
    unexplained = s->unexplained[i];
    if (unexplained <= BK_CALM_UNEXPLAINED)
        answer = 0;
    else if (unexplained > BK_MIN_UNEXPLAINED)
        answer = 1;
    else /* residual * 15 / 2 < unexplained, both over 64 pixels: residual below 2 * unexplained / 15, rounded up */
        answer = residuals_calmer_than(s, p, r / 2, c / 2,
                                       (2 * unexplained + BK_UNEXPLAINED_OVER_RESIDUAL_X2 - 1) / BK_UNEXPLAINED_OVER_RESIDUAL_X2);
    if (answer == 0)
        s->distrust[i] = 0; /* seen clean: it may be held again if it breaks */
    else if (answer < 0)
        s->measured[i] = BK_SKIPPED;
    return answer;
}

/*
 * The work goes band by band down the frame, so that each piece of the picture is read from
 * memory once and worked on while it is still in the cache:
 *
 *   band r      is read: its border steps (all but the bottom ones) and its half-size picture;
 *               meanwhile the previous frame's band r - 1 (luma and colour, measured next) and
 *               its half-size band r + 1 are asked into the cache.
 *   band r - 1  now has its bottom borders: its border steps are complete. Every block of it
 *               with a step that counts whatever its surroundings are is compared with the
 *               previous frame (the no-past measure), following the motion of its macroblock.
 *   band r - 5  is judged and repaired: the calm levels look four block rows down, which are
 *               complete by now; its pixels are still in the processor's second-level cache.
 *
 * Working out the no-past measure is most of the cost, and most blocks cannot be flagged
 * whatever it says: a block needs either a border step of its own, or two flagged neighbours.
 * So it is only worked out for blocks with a step of their own, and later, for the neighbours of
 * flagged blocks, only where needed. (A faint step that counts only in calm surroundings has to
 * wait for the verdict, which knows them.) The same goes for the motion: a macroblock's is only
 * searched for when one of its blocks is measured and a guess does not explain it. In a picture
 * that moves smoothly that is a fraction of them; a macroblock whose neighbours were not searched
 * uses their motion of the last few frames as a guess.
 *
 * A block under distrust (let go after being held too long, or never measured because the work
 * limit was reached) is not flagged until it has been seen clean, or nothing suggests damage
 * there any more. Otherwise a long breakup would be frozen again the moment it was let go.
 */

/* The no-past measure of every block of band r whose step counts whatever is around it. */
static void measure_band(bk_state *s, bk_part *p, int r) {
    const uint16_t *step = s->border_step + r * s->cols;
    int c;
    for (c = 0; c < s->cols; c++)
        if (step[c] > BK_MIN_BORDER_STEP) {
            if (p->work_left <= 0)
                return; /* the verdict asks again for those it needs, and is refused */
            measure_unexplained(s, p, r, c);
        }
}

/* ---- repair -------------------------------------------------------------------------------- */

static void copy_rows(uint8_t *dst, int dst_stride, const uint8_t *src, int src_stride, int width, int height) {
    int y;
    for (y = 0; y < height; y++)
        memcpy(dst + (size_t)y * dst_stride, src + (size_t)y * src_stride, (size_t)width);
}

/*
 * A flagged block: keep what was received (the next frame may ask for it), then put back the
 * previous frame's content. A block held too long is let go instead: a picture that looks
 * healthy but no longer updates is worse than one that looks broken. It stays flagged until
 * the frame is done, since the search for runs counts it.
 */
static void repair_block(bk_state *s, bk_part *p, int r, int c) {
    int i = r * s->cols + c;
    int lx = c * BK_BLOCK, ly = r * BK_BLOCK, cx = c * BK_BLOCK, cy = r * (BK_BLOCK / 2); /* colour: 4 pairs = 8 bytes */
    uint8_t *luma = s->luma + (size_t)ly * s->ls + lx, *chroma = s->chroma + (size_t)cy * s->cs + cx;
    if (s->age[i] >= s->max_hold) {
        p->let_go[p->let_go_count++] = i;
        return;
    }
    /* A search from now on would find the past in the past. With an odd number of block rows (1080p
     * has 135) the last macroblock row is moved up a band and covers this one too. */
    keep_motion(s, p, r / 2, c / 2);
    if ((s->rows & 1) && r == s->rows - 2)
        keep_motion(s, p, s->mb_rows - 1, c / 2);
    copy_rows(s->keep_luma + (size_t)ly * s->width + lx, s->width, luma, s->ls, BK_BLOCK, BK_BLOCK);
    copy_rows(s->keep_chroma + (size_t)cy * s->width + cx, s->width, chroma, s->cs, BK_BLOCK, BK_BLOCK / 2);
    copy_rows(luma, s->ls, s->past_luma + (size_t)ly * s->pls + lx, s->pls, BK_BLOCK, BK_BLOCK);
    copy_rows(chroma, s->cs, s->past_chroma + (size_t)cy * s->pcs + cx, s->pcs, BK_BLOCK, BK_BLOCK / 2);
    copy_rows(s->half + (size_t)(r * 4) * s->hw + c * 4, s->hw, s->half_past + (size_t)(r * 4) * s->hw + c * 4, s->hw, 4, 4);
}

/* ---- the whole frame's verdict ------------------------------------------------------------- */

static void flag(bk_state *s, bk_part *p, int r, int c) {
    int i = r * s->cols + c;
    if (!spend(p, BK_WORK_REPAIR)) {
        s->measured[i] = BK_SKIPPED; /* shown as received, like one that could not be judged */
        return;
    }
    s->broken[i] = 1;
    p->flagged[p->flagged_count++] = i;
    repair_block(s, p, r, c);
}

static void judge_band(bk_state *s, bk_part *p, int r) {
    const uint16_t *step = s->border_step + r * s->cols;
    int c;
    for (c = 0; c < s->cols; c++) {
        int i = r * s->cols + c;
        if (step[c] <= BK_CALM_BORDER_STEP) /* the usual case */
            continue;
        /* (one under distrust is asked about even if its surroundings excuse the step: it may be clean) */
        if ((s->distrust[i] || no_neighbours(s, r, c)) && (BK_COUNT(4), no_past(s, p, r, c) == 1) && !s->distrust[i])
            flag(s, p, r, c);
    }
}

/* Damage comes in runs: inside one, garbage hides the step to its garbage neighbours. So a
 * block with no past that touches two flagged blocks is flagged as well. Only neighbours of
 * blocks flagged in the round before can newly qualify. */
static void find_runs(bk_state *s) {
    bk_part *p = &s->whole;
    int k, pass, from = 0, until, found, i;
    if (p->flagged_count)
        memset(s->seen, 0, (size_t)s->rows * s->cols);
    for (pass = 0; pass < BK_RUN_PASSES && from < p->flagged_count; pass++) {
        until = p->flagged_count;
        found = 0;
        for (k = from; k < until; k++) {
            static const int dr[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
            int r = p->flagged[k] / s->cols, c = p->flagged[k] % s->cols, side;
            for (side = 0; side < 4; side++) {
                int nr = r + dr[side], nc = c + dc[side], touching;
                if (nr < 0 || nr >= s->rows || nc < 0 || nc >= s->cols)
                    continue;
                i = nr * s->cols + nc;
                if (s->broken[i] || s->seen[i] == pass + 1)
                    continue;
                s->seen[i] = (uint8_t)(pass + 1);
                touching = (nr > 0 && s->broken[i - s->cols]) + (nr < s->rows - 1 && s->broken[i + s->cols]) +
                           (nc > 0 && s->broken[i - 1]) + (nc < s->cols - 1 && s->broken[i + 1]);
                if (touching >= 2 && (BK_COUNT(10), no_past(s, p, nr, nc) == 1) && !s->distrust[i])
                    s->frontier[found++] = i;
            }
        }
        for (k = 0; k < found; k++) /* they count from the next round on */
            flag(s, p, s->frontier[k] / s->cols, s->frontier[k] % s->cols);
        from = until;
    }
}

/* Which blocks may not be held for now: those let go, and those that could not be judged. */
static void update_distrust(bk_state *s) {
    const int n = s->rows * s->cols;
    int i, k;
    if (s->any_distrust || s->limited) {
        s->any_distrust = 0;
        for (i = 0; i < n; i++) {
            if (s->measured[i] == BK_SKIPPED)
                s->distrust[i] = 1; /* unknown, shown as received */
            else if (s->measured[i] == BK_NOT_MEASURED || s->unexplained[i] <= BK_CALM_UNEXPLAINED)
                s->distrust[i] = 0; /* nothing pointed at it in this frame, or it was seen clean */
            s->any_distrust |= s->distrust[i];
        }
    }
    for (k = 0; k < s->let_go_count; k++) {
        s->distrust[s->let_go[k]] = 1;
        s->any_distrust = 1;
    }
}

/* Take the blocks let go off the list of flagged ones, and count for how many frames each block
 * has been held without a break. */
static void update_ages(bk_state *s) {
    int k, kept = 0;
    for (k = 0; k < s->let_go_count; k++)
        s->broken[s->let_go[k]] = 0;
    s->let_go_count = 0;
    for (k = 0; k < s->flagged_count; k++)
        if (s->broken[s->flagged[k]])
            s->flagged[kept++] = s->flagged[k];
    s->flagged_count = kept;
    for (k = 0; k < s->flagged_before_count; k++)
        if (!s->broken[s->flagged_before[k]])
            s->age[s->flagged_before[k]] = 0;
    for (k = 0; k < s->flagged_count; k++)
        s->age[s->flagged[k]]++;
}

static void swap_pictures(uint8_t **a, uint8_t **b) {
    uint8_t *was = *a;
    *a = *b;
    *b = was;
}

/* After the whole frame. Returns how many blocks were flagged and not let go. */
static int finish(bk_state *s) {
    int32_t *list = s->flagged_before;

    s->flagged_count = s->whole.flagged_count;
    s->let_go_count = s->whole.let_go_count;
    s->work = s->part[0].work + s->part[1].work + s->whole.work;
    s->limited = s->part[0].limited | s->part[1].limited | s->whole.limited;
    update_distrust(s);
    update_ages(s);
    s->flagged_before = s->flagged;
    s->flagged_before_count = s->flagged_count;
    s->flagged = list;
    s->flagged_count = 0;
    swap_pictures(&s->raw_luma, &s->keep_luma); /* what was received in the blocks held now */
    swap_pictures(&s->raw_chroma, &s->keep_chroma);
#ifdef BK_STATS
    bk_stat[11] += s->flagged_before_count;
#endif
    return s->flagged_before_count;
}

/* ---- the parts ----------------------------------------------------------------------------- */

/*
 * One part, band by band: read band r; complete, find the motion of and measure band r - 1;
 * judge band r - BK_JUDGE_LAG (its calm levels look four block rows down).
 */
static void run_part(bk_state *s, bk_part *p) {
    int r;
    if (p->lo > 0 && p->lo < p->hi) /* (the top part's first band was asked for before the scene's motion) */
        prefetch_past(s, p->lo);
    for (r = p->lo; r < p->hi + BK_JUDGE_LAG; r++) {
        int b = r - 1, v = r - BK_JUDGE_LAG;
        if (r < p->hi) {
            BK_PART_TIMED(p, 1, "read", read_band(s, p, r, r > 0));
        }
        /* the last band of the top part needs the bottom part's first top border: it is done with the seam */
        if (b >= p->lo && b < p->hi - (p->hi < s->rows)) {
            BK_PART_TIMED(p, 3, "steps", band_steps(s, b));
            BK_PART_TIMED(p, 4, "measure", measure_band(s, p, b));
        }
        if (v >= p->judge_lo && v < p->judge_hi)
            BK_PART_TIMED(p, 5, "judge", judge_band(s, p, v));
    }
}

#ifdef BK_THREADS
static void *worker_main(void *arg) {
    bk_state *s = (bk_state *)arg;
    pthread_mutex_lock(&s->lock);
    for (;;) {
        while (!s->job && !s->quit)
            pthread_cond_wait(&s->wake, &s->lock);
        if (s->quit)
            break;
        s->job = 0;
        pthread_mutex_unlock(&s->lock);
        run_part(s, &s->part[1]);
        pthread_mutex_lock(&s->lock);
        s->finished = 1;
        pthread_cond_signal(&s->done);
    }
    pthread_mutex_unlock(&s->lock);
    return NULL;
}
#endif

/* Set the parts up for this frame: which bands, which share of the work limit, which stretch of the lists. */
static void plan_parts(bk_state *s) {
    const int limit = s->work_limit;
    bk_part *top = &s->part[0], *bottom = &s->part[1], *whole = &s->whole;
    int h = s->seam ? s->seam : s->rows;
    memset(s->part, 0, sizeof s->part);
    memset(whole, 0, sizeof *whole);
    top->lo = 0;
    top->hi = h;
    top->mb_lo = 0;
    top->mb_hi = s->seam ? h / 2 : s->mb_rows;
    top->judge_lo = 0;
    top->judge_hi = s->seam ? h - BK_JUDGE_LAG : s->rows;
    bottom->lo = h;
    bottom->hi = s->rows;
    bottom->mb_lo = top->mb_hi;
    bottom->mb_hi = s->mb_rows;
    bottom->judge_lo = s->seam ? h + BK_JUDGE_LAG - 1 : s->rows;
    bottom->judge_hi = s->rows;
    whole->mb_lo = 0;
    whole->mb_hi = s->mb_rows;
    whole->judge_lo = top->judge_hi;
    whole->judge_hi = bottom->judge_lo;
    /* Each its share by the rows it judges. The rest is for those around the seam, the middle of the
     * picture, with whatever the halves leave (join_parts): judged last, they would otherwise get nothing
     * when both halves are badly damaged. (No overflow: see bk_most_work.) */
    top->work_left = limit * top->judge_hi / s->rows;
    bottom->work_left = limit * (bottom->judge_hi - bottom->judge_lo) / s->rows;
    top->flagged = s->flagged;
    top->let_go = s->let_go;
    bottom->flagged = s->flagged + h * s->cols; /* each part has at most its own blocks in its lists */
    bottom->let_go = s->let_go + h * s->cols;
    top->timed = 1;
    bottom->timed = s->threads < 2;
    whole->timed = 1;
}

/* After the parts: their lists one after the other; the top part's last band is completed. */
static void join_parts(bk_state *s) {
    bk_part *top = &s->part[0], *bottom = &s->part[1], *whole = &s->whole;
    memmove(s->flagged + top->flagged_count, bottom->flagged, sizeof(int32_t) * (size_t)bottom->flagged_count);
    memmove(s->let_go + top->let_go_count, bottom->let_go, sizeof(int32_t) * (size_t)bottom->let_go_count);
    whole->flagged = s->flagged;
    whole->let_go = s->let_go;
    whole->flagged_count = top->flagged_count + bottom->flagged_count;
    whole->let_go_count = top->let_go_count + bottom->let_go_count;
    whole->work_left = s->work_limit - top->work - bottom->work;
    if (s->seam) {
        band_steps(s, s->seam - 1);
        measure_band(s, whole, s->seam - 1);
    }
}

/* ---- public -------------------------------------------------------------------------------- */

typedef struct {
    uint8_t *base; /* NULL: only counting */
    size_t used;
} arena;

/* The next `bytes` of it, from a 16-byte boundary. */
static void *carve(arena *a, size_t bytes) {
    size_t at = (a->used + 15) & ~(size_t)15;
    a->used = at + bytes;
    return a->base ? a->base + at : NULL;
}

/* Hand out the state's memory from `base`, or with NULL only count it. Returns the size. */
static size_t lay_out(bk_state *s, uint8_t *base) {
    const size_t luma = (size_t)s->width * s->height, blocks = (size_t)s->rows * s->cols, mbs = (size_t)s->mb_rows * s->mb_cols;
    const size_t left_right = (size_t)s->rows * (s->cols + 1), top_bottom = (size_t)(s->rows + 1) * s->cols;
    arena a = {base, 0};
    int i;
    s->raw_luma = carve(&a, luma);
    s->raw_chroma = carve(&a, luma / 2);
    s->keep_luma = carve(&a, luma);
    s->keep_chroma = carve(&a, luma / 2);
    s->half = carve(&a, luma / 4);
    s->half_past = carve(&a, luma / 4);
    s->coarse_x = carve(&a, mbs);
    s->coarse_y = carve(&a, mbs);
    s->coarse_frame = carve(&a, mbs * sizeof(uint32_t));
    s->walked = carve(&a, mbs);
    s->motion_x = carve(&a, mbs);
    s->motion_y = carve(&a, mbs);
    s->motion_frame = carve(&a, mbs * sizeof(uint32_t));
    s->residual = carve(&a, mbs * sizeof(uint16_t));
    s->border_step = carve(&a, blocks * sizeof(uint16_t));
    s->colour_step = carve(&a, blocks * sizeof(uint16_t)); /* two grids of half the columns */
    for (i = 0; i < 3; i++) {
        s->left_right[i] = carve(&a, left_right * sizeof(uint16_t));
        s->top_bottom[i] = carve(&a, top_bottom * sizeof(uint16_t)); /* the first and last rows (the picture's edges) stay 0 */
    }
    s->unexplained = carve(&a, blocks * sizeof(int32_t));
    s->measured = carve(&a, blocks);
    s->age = carve(&a, blocks);
    s->broken = carve(&a, blocks);
    s->seen = carve(&a, blocks);
    s->distrust = carve(&a, blocks);
    s->flagged = carve(&a, blocks * sizeof(int32_t));
    s->flagged_before = carve(&a, blocks * sizeof(int32_t));
    s->frontier = carve(&a, blocks * sizeof(int32_t));
    s->let_go = carve(&a, blocks * sizeof(int32_t));
    return a.used;
}

/* The system may give a page its memory only when it is first written to. Do that now: the pages
 * for damaged blocks would otherwise all be asked for in the first badly damaged frame. */
static void claim(uint8_t *memory, size_t size) {
    volatile uint8_t *page = memory; /* (volatile: writing a 0 over a 0 must not be left out) */
    size_t at;
    for (at = 0; at < size; at += 4096)
        page[at] = 0;
}

bk_state *bk_create(int width, int height) {
    bk_state *s;
    size_t size;

    if (width < 2 * BK_MB || height < 2 * BK_MB || width > BK_MAX_SIZE || height > BK_MAX_SIZE ||
        width % BK_MB || height % BK_BLOCK)
        return NULL;
    s = (bk_state *)calloc(1, sizeof *s);
    if (!s)
        return NULL;
    s->width = width;
    s->height = height;
    s->pairs = width / 2;
    s->rows = height / BK_BLOCK;
    s->cols = width / BK_BLOCK;
    s->ccols = s->cols / 2;
    s->hw = width / 2;
    s->hh = height / 2;
    s->mb_rows = (height + BK_MB - 1) / BK_MB;
    s->mb_cols = width / BK_MB;
    s->max_hold = BK_DEFAULT_MAX_HOLD;
    s->frame = 1;
    s->threads = 1;
    bk_set_work_limit(s, 0);
    /* the seam: an even band (whole macroblock rows), so that the longer part is as short as can be
     * (1080p: 68 bands above, 67 below), with room for the bands judged after */
    s->seam = s->rows >= 4 * BK_JUDGE_LAG ? (s->rows + 3) / 4 * 2 : 0;

    size = lay_out(s, NULL);
    s->memory = calloc(1, size);
    if (!s->memory) {
        free(s);
        return NULL;
    }
    claim(s->memory, size);
    lay_out(s, s->memory);
    return s;
}

void bk_destroy(bk_state *s) {
    if (!s)
        return;
#ifdef BK_THREADS
    if (s->started) {
        pthread_mutex_lock(&s->lock);
        s->quit = 1;
        pthread_cond_signal(&s->wake);
        pthread_mutex_unlock(&s->lock);
        pthread_join(s->worker, NULL);
        pthread_cond_destroy(&s->wake);
        pthread_cond_destroy(&s->done);
        pthread_mutex_destroy(&s->lock);
    }
#endif
#ifdef BK_STATS
    {
        int k;
        for (k = 0; k < BK_STATS_KEPT; k++)
            fprintf(stderr, "stat %-18s %10ld  per frame %9.1f\n", bk_stat_name[k], bk_stat[k], bk_stat[0] ? (double)bk_stat[k] / bk_stat[0] : 0.0);
    }
#endif
    free(s->memory);
    free(s);
}

void bk_reset(bk_state *s) {
    size_t blocks = (size_t)s->rows * s->cols;
    s->frame += BK_HINT_FRAMES + 1; /* the motion of earlier frames is no longer worth trying */
    s->global_x = s->global_y = 0;
    s->work = s->limited = 0;
    s->any_distrust = 0;
    s->half_valid = 0;
    s->flagged_count = s->flagged_before_count = s->let_go_count = 0;
    memset(s->age, 0, blocks);
    memset(s->distrust, 0, blocks);
}

void bk_set_max_hold(bk_state *s, int frames) { s->max_hold = clampi(frames, 1, BK_LONGEST_HOLD); }

#ifdef BK_THREADS
/* The library needs little stack: no recursion, no large arrays, no printing. The size is given all
 * the same, as the C library's default differs (musl: 80 KB, less in older versions). */
#ifndef BK_THREAD_STACK
#define BK_THREAD_STACK (128 * 1024)
#endif

static int create_worker(bk_state *s) {
    pthread_attr_t attr;
    sigset_t all, before;
    int err = pthread_attr_init(&attr);
    if (err)
        return err;
    err = pthread_attr_setstacksize(&attr, BK_THREAD_STACK);
    if (!err) { /* it inherits this: the application's signals are not for the library's thread */
        sigfillset(&all);
        pthread_sigmask(SIG_SETMASK, &all, &before);
        err = pthread_create(&s->worker, &attr, worker_main, s);
        pthread_sigmask(SIG_SETMASK, &before, NULL);
    }
    pthread_attr_destroy(&attr);
    return err;
}

/* The second thread and what it is woken with. Returns 0, or an error number with nothing left
 * behind, so that a later call may try again. */
static int start_worker(bk_state *s) {
    int err = pthread_mutex_init(&s->lock, NULL);
    if (err)
        return err;
    err = pthread_cond_init(&s->wake, NULL);
    if (!err) {
        err = pthread_cond_init(&s->done, NULL);
        if (!err) {
            err = create_worker(s);
            if (!err) {
                s->started = 1;
                return 0;
            }
            pthread_cond_destroy(&s->done);
        }
        pthread_cond_destroy(&s->wake);
    }
    pthread_mutex_destroy(&s->lock);
    return err;
}
#endif

int bk_set_threads(bk_state *s, int threads) {
    s->threads = 1;
    if (threads <= 1)
        return 0;
#ifdef BK_THREADS
    /* (no seam: the picture is too small for two halves) */
    if (s->seam && (s->started || !start_worker(s))) {
        s->threads = 2;
        return 0;
    }
#endif
    return 1;
}

/* Every block compared by a guess and by its motion, and repaired; every macroblock's motion. (Small
 * enough to be multiplied by a number of rows.) */
int bk_most_work(const bk_state *s) {
    return s->rows * s->cols * (2 * BK_WORK_COMPARE + BK_WORK_REPAIR) + s->mb_rows * s->mb_cols * (BK_WORK_LOOK + BK_WORK_MOTION);
}

void bk_set_work_limit(bk_state *s, int units) {
    const int plenty = 2 * bk_most_work(s); /* so that rounding leaves neither part short */
    s->work_limit = units > 0 ? mini(units, plenty) : plenty;
}

int bk_rows(const bk_state *s) { return s->rows; }
int bk_cols(const bk_state *s) { return s->cols; }
int bk_last_work(const bk_state *s) { return s->work; }
int bk_last_limited(const bk_state *s) { return s->limited; }

/* Nothing to compare with: this frame only becomes the past. */
static void take_first_frame(bk_state *s) {
    int r;
    bk_reset(s);
    for (r = 0; r < s->rows; r++)
        halve_rows(s->luma + (size_t)(r * BK_BLOCK) * s->ls, s->ls, s->width, BK_BLOCK / 2,
                   s->half + (size_t)(r * BK_BLOCK / 2) * s->hw, NULL);
}

/* Both parts, on two threads or one after the other. */
static void run_parts(bk_state *s) {
#ifdef BK_THREADS
    if (s->threads > 1) {
        pthread_mutex_lock(&s->lock);
        s->job = 1;
        s->finished = 0;
        pthread_cond_signal(&s->wake);
        pthread_mutex_unlock(&s->lock);
        run_part(s, &s->part[0]);
        pthread_mutex_lock(&s->lock);
        BK_TIMED(14, "wait", while (!s->finished) pthread_cond_wait(&s->done, &s->lock));
        pthread_mutex_unlock(&s->lock);
        return;
    }
#endif
    run_part(s, &s->part[0]);
    run_part(s, &s->part[1]);
}

/* Returns the number of blocks flagged. */
static int judge_frame(bk_state *s) {
    const size_t blocks = (size_t)s->rows * s->cols;
    int flagged = 0, r;
    s->frame++;
    BK_COUNT(0);
    memset(s->measured, BK_NOT_MEASURED, blocks);
    memset(s->broken, 0, blocks);
    plan_parts(s);
    prefetch_past(s, 0);
    BK_TIMED(0, "global", estimate_global(s));
    run_parts(s);
    join_parts(s);
    for (r = s->whole.judge_lo; r < s->whole.judge_hi; r++)
        BK_TIMED(5, "judge", judge_band(s, &s->whole, r));
    BK_TIMED(6, "runs", find_runs(s));
    BK_TIMED(7, "finish", flagged = finish(s));
    return flagged;
}

int bk_process_nv(bk_state *s, uint8_t *luma, int luma_stride, uint8_t *chroma, int chroma_stride,
                  const uint8_t *past_luma, int past_luma_stride, const uint8_t *past_chroma, int past_chroma_stride,
                  uint8_t *flags) {
    const size_t blocks = (size_t)s->rows * s->cols;
    const int first = !past_luma || !past_chroma || !s->half_valid;
    int flagged = 0;

    if (!luma || !chroma || luma_stride < s->width || chroma_stride < s->width ||
        (!first && (past_luma_stride < s->width || past_chroma_stride < s->width)))
        return -1;
    s->luma = luma;
    s->chroma = chroma;
    s->ls = luma_stride;
    s->cs = chroma_stride;
    s->past_luma = past_luma;
    s->past_chroma = past_chroma;
    s->pls = past_luma_stride;
    s->pcs = past_chroma_stride;
    if (first)
        take_first_frame(s);
    else
        flagged = judge_frame(s);
    if (flags) {
        if (first)
            memset(flags, 0, blocks);
        else
            memcpy(flags, s->broken, blocks);
    }
    swap_pictures(&s->half, &s->half_past); /* this frame's half-size picture is the past of the next */
    s->half_valid = 1;
    return flagged;
}
