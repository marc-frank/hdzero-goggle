/* See repair_budget.h. */
#include "repair_budget.h"

#include <string.h>

#define SHARE_PERCENT 50 /* of the time between two frames the repair may use */

/* Timestamps this far apart are taken as a frame rate (5 to 500 per second). */
#define STEP_MIN_US       2000
#define STEP_MAX_US       200000
#define PERIOD_ASSUMED_US 16667
#define GAP_PERIODS       4 /* a frame later than this many periods: some are missing before it */
#define GAPS_IN_DOUBT     8 /* this many such frames in a row: the period was measured wrong */

#define HOLD_US         500000 /* a block is held this long at most, then shown as received */
#define HOLD_MIN_FRAMES 8
#define HOLD_MAX_FRAMES 60

/* The work limit, as parts of all blocks. */
#define LIMIT_START     4  /* a quarter to begin with */
#define LIMIT_LEAST     8  /* cut down to an eighth when a frame is over its budget, */
#define LIMIT_DESPERATE 32 /* and to a 32nd before the repair stops */

/* Strikes. A frame over its budget is worth 2, one within it takes 1 back. The second of two
   in a row that took longer than a whole frame period is worth 10: the pump falls behind the
   input. */
#define STRIKE_OVER_BUDGET    2
#define STRIKE_FALLING_BEHIND 10
#define STRIKES_MAX           30
#define STRIKES_AFTER_CUT     15

#define PAUSE_MIN_S 5
#define PAUSE_MAX_S 60

static int max_int(int a, int b) {
    return a > b ? a : b;
}

static int min_int(int a, int b) {
    return a < b ? a : b;
}

void repair_budget_init(repair_budget *b, int blocks) {
    memset(b, 0, sizeof *b);
    b->blocks = blocks;
    b->work_limit = max_int(blocks / LIMIT_START, 1);
    b->pause_s = PAUSE_MIN_S;
}

bool repair_budget_clock(repair_budget *b, uint64_t pts) {
    /* unsigned: a timestamp that jumps back gives a huge step, which is out of range too */
    uint64_t step = pts - b->last_pts;
    bool first = !b->ticking;
    int step_us;

    b->last_pts = pts;
    b->ticking = true;
    if (first || step <= STEP_MIN_US || step >= STEP_MAX_US)
        return false;

    step_us = (int)step;
    if (b->period_us == 0) {
        b->period_us = step_us;
        return true;
    }
    if (step_us > b->period_us * GAP_PERIODS) {
        if (++b->gaps >= GAPS_IN_DOUBT) {
            b->period_us = step_us;
            b->gaps = 0;
        }
        return false;
    }
    b->gaps = 0;
    b->period_us = (b->period_us * 7 + step_us) / 8;
    return true;
}

bool repair_budget_paused(repair_budget *b, int64_t now_us) {
    if (b->paused && now_us >= b->pause_end_us)
        b->paused = false;
    return b->paused;
}

int repair_budget_work_limit(const repair_budget *b) {
    return b->work_limit;
}

int repair_budget_period_us(const repair_budget *b) {
    return b->period_us != 0 ? b->period_us : PERIOD_ASSUMED_US;
}

int repair_budget_max_hold(const repair_budget *b) {
    return min_int(max_int(HOLD_US / repair_budget_period_us(b), HOLD_MIN_FRAMES), HOLD_MAX_FRAMES);
}

/* Halve the work limit, but not below one part in `least` of the blocks (nor to 0, which would be
   no limit at all to the library). Returns false if it is there already. */
static bool cut_work(repair_budget *b, int least) {
    int floor = max_int(b->blocks / least, 1);

    if (b->work_limit <= floor)
        return false;
    b->work_limit = max_int(b->work_limit / 2, floor);
    return true;
}

/*
 * Most of a frame's cost is the same for every frame; what varies is how many blocks are
 * compared with the past, and a badly damaged frame needs many of them. So when a frame was
 * over its budget and that comparing was a real part of it, the next frames compare fewer
 * blocks (the others are shown as received). Frames that are over again and again add up as
 * strikes. With too many, the repair first gives up more of the comparing, if there is any
 * left to give up, and only then stops for a while.
 */
int repair_budget_spent(repair_budget *b, const repair_cost *cost, int64_t now_us) {
    int budget = b->period_us * SHARE_PERCENT / 100;
    bool over_budget, over_period, comparing;
    int pause_s;

    if (b->period_us == 0 || b->gaps > 0)
        return 0; /* the frame rate is not known yet, or in doubt: nothing to judge against */

    over_budget = cost->repair_us > budget;
    over_period = cost->repair_us + cost->other_us > b->period_us;
    comparing = cost->compared * 2 >= b->work_limit;
    if (over_budget || over_period) {
        b->strikes += over_period && b->last_over_period ? STRIKE_FALLING_BEHIND : STRIKE_OVER_BUDGET;
        if (over_budget && comparing)
            cut_work(b, LIMIT_LEAST);
    } else {
        if (b->strikes > 0)
            b->strikes--;
        if (cost->limited && cost->repair_us < budget * 3 / 4 && b->work_limit < b->blocks)
            b->work_limit = min_int(b->work_limit + b->work_limit / 4 + 1, b->blocks);
    }
    b->last_over_period = over_period;

    if (b->strikes < STRIKES_MAX)
        return 0;
    if (comparing && cut_work(b, LIMIT_DESPERATE)) {
        b->strikes = STRIKES_AFTER_CUT;
        return 0;
    }
    pause_s = b->pause_s;
    b->paused = true;
    b->pause_end_us = now_us + (int64_t)pause_s * 1000000;
    b->pause_s = min_int(pause_s * 2, PAUSE_MAX_S);
    b->strikes = 0;
    b->last_over_period = false; /* by the time it goes on, that is no longer the frame before */
    return pause_s;
}

void repair_budget_forgive(repair_budget *b) {
    b->pause_s = PAUSE_MIN_S;
}
