/*
 * How much time the breakup repair may take: measures the frame rate from the frames'
 * timestamps, keeps the repair to half of the time between two frames by limiting its work, and
 * stops it for a while when even with the least work the thread could fall behind the input.
 *
 * Only numbers go in and out: no threads, no clock of its own, no frames. Times are in
 * microseconds.
 *
 *   for each frame:  repair_budget_clock, then repair_budget_paused,
 *                    and after a frame was repaired repair_budget_spent
 *
 *                  .---. over half of the time: allow less work
 *                  |   | well within it: allow more
 *                  v   |
 *     start ----> RUNNING ----- again and again over three quarters ------> PAUSED
 *                    ^          of the time, with the least work              |
 *                    |                                                        |
 *                    '----------- pause over (5 s, 10 s, .. 60 s) ------------'
 */
#ifndef REPAIR_BUDGET_H
#define REPAIR_BUDGET_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int most_work;         /* the most units of work a frame can ask for */
    bool ticking;          /* last_pts is valid */
    uint64_t last_pts;     /* of the frame before this one */
    int period_us;         /* time between two frames, smoothed; 0 until known */
    int gaps;              /* frames in a row that came much later than period_us says */
    int work_limit;        /* units of work a frame may take (bk_set_work_limit) */
    int calm;              /* frames in a row within the budget, since the work limit last changed */
    int strikes;           /* goes up when a frame took dangerously long, down when not */
    bool last_over_period; /* the frame before took longer than a whole frame period */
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
} repair_cost;

/* For pictures that take at most this many units of work (bk_most_work). Also when the picture
   size changes: forgets everything. */
void repair_budget_init(repair_budget *b, int most_work);

/* A frame with this timestamp has arrived. Returns false if frames are missing between it and
   the one before (or there was none): the one before is then too old to compare with. */
bool repair_budget_clock(repair_budget *b, uint64_t pts);

/* Is the repair stopped at this time? */
bool repair_budget_paused(repair_budget *b, int64_t now_us);

/* Units of work the next frame may take. */
int repair_budget_work_limit(const repair_budget *b);

/* The longest a block may be held, in frames: half a second. */
int repair_budget_max_hold(const repair_budget *b);

/* The time between two frames, as measured; an assumed 60 per second until it is known. */
int repair_budget_period_us(const repair_budget *b);

/* A frame was repaired at this cost. Returns the length of the pause in seconds if the repair
   has to stop now, else 0. */
int repair_budget_spent(repair_budget *b, const repair_cost *cost, int64_t now_us);

/* Things have gone well for a good while: the next pause, if any, is a short one again. */
void repair_budget_forgive(repair_budget *b);

#endif
