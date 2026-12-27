/*
 * How much time the breakup repair may take: half of the time there is, on average.
 *
 * Reading and judging a frame takes nearly all of that, whether it is damaged or not. So a badly damaged one may
 * take longer, up to a bit more than the time between two frames. What it takes too much is a debt; and when a
 * frame arrives while a whole half is owed, that frame is let go: neither repaired nor recorded, never two in a row. So heavy
 * breakup is repaired nearly as well as if there were time without end, and costs some of the frames instead.
 *
 * This measures the frame rate from the frames' timestamps. It learns from the frames what a clean one takes and what
 * a unit of work takes on top (bk_last_work), and allows each frame the work that fits. Should a clean frame take more than
 * half, then that is what counts instead of it: clean video is recorded in full. Only when the thread falls behind the
 * input for good does the repair stop for a while.
 *
 * Only numbers go in and out: no threads, no clock of its own, no frames. Times are in
 * microseconds.
 *
 *   for each frame:  repair_budget_paused, then repair_budget_let_go, then repair_budget_clock,
 *                    and after a frame was repaired repair_budget_spent
 */
#ifndef REPAIR_BUDGET_H
#define REPAIR_BUDGET_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int most_work;     /* the most units of work a frame can ask for */
    bool ticking;      /* last_pts is valid */
    uint64_t last_pts; /* of the frame before this one */
    int period_us;     /* time between two frames, smoothed; 0 until known */
    int gaps;          /* frames in a row that came much later than period_us says */
    int missing;       /* frames lost between the last two */
    int untimed;       /* frames in a row that came without a usable timestamp */
    int clean_us;      /* what a frame without damage takes, smoothed; 0 until known */
    int unit_ns;       /* what a unit of work takes on top, smoothed */
    int osd_us;        /* what the OSD took on the last frame */
    int owed_us;       /* time taken beyond the share; below 0, saved up */
    bool gone;         /* the frame before was let go */
    int behind_us;     /* how far the thread is behind the input */
    int strikes;       /* goes up when that is more than a frame, down when not */
    bool paused;
    int64_t pause_end_us;
    int pause_s; /* how long the next pause will be */
} repair_budget;

/* What one repaired frame took. */
typedef struct {
    int repair_us; /* the repair, with everything it needs (cache flush) */
    int other_us;  /* other work on frames in the same thread (the OSD) */
    int work;      /* units of work the repair did (bk_last_work) */
    bool limited;  /* the work limit left blocks unjudged */
    bool compared; /* with a frame before it; else it was only read, which says nothing about what others take */
} repair_cost;

/* Also when the picture size changes: forgets everything. */
void repair_budget_init(repair_budget *b);

/* The repair starts, or goes on with another part of the picture: from now on a frame takes at most this many units of
   work (bk_most_work). What else is known stays. */
void repair_budget_most_work(repair_budget *b, int most_work);

/* A frame with this timestamp has arrived. Returns false if frames are missing between it and
   the one before (or there was none): the one before is then too old to compare with. */
bool repair_budget_clock(repair_budget *b, uint64_t pts);

/* Is the repair stopped at this time? */
bool repair_budget_paused(repair_budget *b, int64_t now_us);

/* Is the frame that has just arrived, with this timestamp, to be let go, to make up for time taken? Never two in a row, nor
   one after a frame that was lost. Ask before repair_budget_clock. */
bool repair_budget_let_go(repair_budget *b, uint64_t pts);

/* Units of work the next frame may take. */
int repair_budget_work_limit(const repair_budget *b);

/* The longest a block may be held, in frames: half a second. */
int repair_budget_max_hold(const repair_budget *b);

/* The time between two frames, as measured; an assumed 60 per second until it is known. */
int repair_budget_period_us(const repair_budget *b);

/* A frame was read, and mostly compared with the one before and repaired, at this cost. Returns the length of the pause in
   seconds if the repair has to stop now, else 0: the thread is too slow, or */
int repair_budget_spent(repair_budget *b, const repair_cost *cost, int64_t now_us);

/* for a long time no timestamp has been of use: no frame can be compared, so reading them is a waste. */
bool repair_budget_untimed(const repair_budget *b);

/* Things have gone well for a good while: the next pause, if any, is a short one again. */
void repair_budget_forgive(repair_budget *b);

#endif
