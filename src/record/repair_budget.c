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

/* The work limit, as parts of the most a frame can ask for. */
#define LIMIT_START     8   /* an eighth to begin with: enough for all but the worst breakup */
#define LIMIT_LEAST     64  /* cut down to a 64th when a frame is over its budget, */
#define LIMIT_DESPERATE 256 /* and to a 256th before the repair stops */
#define ALLOW_BELOW     87  /* percent of its budget: a frame that took less, and was cut short, may do more */
#define CALM_FRAMES     60  /* so many frames within the budget: allow more again, up to LIMIT_START */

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

/* One part in `parts` of the most work, but at least 1 (0 would be no limit at all to the library). */
static int part_of(const repair_budget *b, int parts) {
    return max_int(b->most_work / parts, 1);
}

void repair_budget_init(repair_budget *b, int most_work) {
    memset(b, 0, sizeof *b);
    b->most_work = most_work;
    b->work_limit = part_of(b, LIMIT_START);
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

/* An eighth more, up to `most`. (From a frame within ALLOW_BELOW of its budget that cannot lead to
   one over it.) */
static void allow_more_work(repair_budget *b, int most) {
    if (b->work_limit < most)
        b->work_limit = min_int(b->work_limit + b->work_limit / 8 + 1, most);
    b->calm = 0;
}

/* The last frame took too long: allow less work than it did, by as much as it was over its budget
   and a bit more. That is not enough where much of its time was not work, but then the next frame
   is over by less, and so on. Not less than one part in `least` of the most, though. Returns false
   if the frame did no more than that: then less work is not what helps. */
static bool cut_work(repair_budget *b, const repair_cost *cost, int budget_us, int least) {
    int floor = part_of(b, least), fits = cost->work;

    if (cost->work <= floor)
        return false;
    if (cost->repair_us > budget_us)
        fits = (int)((int64_t)cost->work * budget_us / cost->repair_us);
    b->work_limit = max_int(fits - fits / 8, floor);
    return true;
}

/*
 * Most of a frame's cost is the same for every frame; what varies is the work on what looks
 * damaged. So after a frame that was over its budget the next ones may do less of that (blocks
 * that are left out are shown as received). Frames that are over again and again add up as
 * strikes. With too many, the repair first gives up more of the work, if there is any left to
 * give up, and only then stops for a while.
 *
 * The limit goes up again at once when a frame needed more and had time to spare. Otherwise it
 * creeps back while frames stay within their budget: at 1080p even a clean frame has little to
 * spare, and one burst of breakup must not leave the repair cut down for the rest of the flight.
 */
int repair_budget_spent(repair_budget *b, const repair_cost *cost, int64_t now_us) {
    int budget = b->period_us * SHARE_PERCENT / 100;
    bool over_budget, over_period;
    int pause_s;

    if (b->period_us == 0 || b->gaps > 0)
        return 0; /* the frame rate is not known yet, or in doubt: nothing to judge against */

    over_budget = cost->repair_us > budget;
    over_period = cost->repair_us + cost->other_us > b->period_us;
    if (over_budget || over_period) {
        b->strikes += over_period && b->last_over_period ? STRIKE_FALLING_BEHIND : STRIKE_OVER_BUDGET;
        if (over_budget)
            cut_work(b, cost, budget, LIMIT_LEAST);
        b->calm = 0;
    } else {
        if (b->strikes > 0)
            b->strikes--;
        if (cost->limited && cost->repair_us < budget / 100 * ALLOW_BELOW)
            allow_more_work(b, b->most_work);
        else if (++b->calm >= CALM_FRAMES)
            allow_more_work(b, max_int(b->work_limit, part_of(b, LIMIT_START)));
    }
    b->last_over_period = over_period;

    if (b->strikes < STRIKES_MAX)
        return 0;
    if (cut_work(b, cost, budget, LIMIT_DESPERATE)) {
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
