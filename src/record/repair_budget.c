/* See repair_budget.h. */
#include "repair_budget.h"

#include <string.h>

/* Percent of the time between two frames. */
#define SHARE_PERCENT   50 /* what the repair may use, on average */
#define LONGEST_PERCENT 90 /* for all work on one frame: beyond it, it does less */
#define DANGER_PERCENT  75 /* the same for a frame with the least work, when letting frames go saves nothing */

/* Timestamps this far apart are taken as a frame rate (5 to 500 per second). */
#define STEP_MIN_US       2000
#define STEP_MAX_US       200000
#define PERIOD_ASSUMED_US 16667
#define GAP_PERIODS       4 /* a frame later than this many periods: some are missing before it */
#define GAPS_IN_DOUBT     8 /* this many such frames in a row: the period was measured wrong */

#define HOLD_US         500000 /* a block is held this long at most, then shown as received */
#define HOLD_MIN_FRAMES 8
#define HOLD_MAX_FRAMES 60

/* The work limit, in units. One takes about 1 us on the goggles, both cores at work: by the model, and
   the budget finds its way if it is a third of that, or three times as much. */
#define WORK_PER_US 1
/* What it starts with, and returns to when things are calm: the work of a third of the period. A frame without
   damage takes up to half, so the first frame of a burst of breakup stays within LONGEST_PERCENT. */
#define START_PERCENT 35
/* It never goes below this part of the most: more than nearly every clean frame needs for the places it has to look at
   more closely (measured on real video). */
#define LEAST_PART  128
#define SPARE_PART  32 /* so much of the time unused, by a frame cut short: the next may do more */
#define CALM_FRAMES 20 /* so many frames that did not take too long for their work: allow more again, up to the start */

/* Strikes. A frame in danger (longer than a whole period, or than DANGER_PERCENT with the least work) is worth 2, any other takes 1 back. The second of two in a row that
   took longer than a whole frame period is worth 10: the pump falls behind the input. */
#define STRIKE_DANGER         2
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

/* The limit may not be 0: to the library that would be no limit at all. */
static int start_limit(const repair_budget *b) {
    return max_int(min_int(repair_budget_period_us(b) * START_PERCENT / 100 * WORK_PER_US, b->most_work), 1);
}

static int least_work(const repair_budget *b) {
    return max_int(b->most_work / LEAST_PART, 1);
}

void repair_budget_init(repair_budget *b, int most_work) {
    memset(b, 0, sizeof *b);
    b->most_work = most_work;
    b->work_limit = start_limit(b);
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
        b->work_limit = start_limit(b);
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
    if (b->paused && now_us >= b->pause_end_us) {
        b->paused = false;
        b->work_limit = start_limit(b); /* whatever took the time may be over; if not, it is cut again at once */
        b->owed_us = 0;
    }
    return b->paused;
}

static int share_us(const repair_budget *b) {
    return repair_budget_period_us(b) * SHARE_PERCENT / 100;
}

bool repair_budget_let_go(repair_budget *b) {
    if (b->owed_us < share_us(b))
        return false;
    b->owed_us -= share_us(b);
    return true;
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

/* An eighth more, up to `most`. */
static void allow_more_work(repair_budget *b, int most) {
    if (b->work_limit < most)
        b->work_limit = min_int(b->work_limit + b->work_limit / 8 + 1, most);
    b->calm = 0;
}

/* Keep the account. A frame with hardly any damage owes nothing, should it take more than its share all the same: letting
   frames of a clean picture go would only spoil the picture. What can be owed ends below two shares, so that after
   one frame is let go the next is not, and what can be saved up at one. */
static void account(repair_budget *b, const repair_cost *cost) {
    int share = share_us(b), over = cost->repair_us - share;

    if (over > 0 && cost->work <= least_work(b))
        return;
    b->owed_us = min_int(max_int(b->owed_us + over, -share), 2 * share - 1);
}

/* A frame that was cut short had this much time left: use a quarter of it (so that it does not
   take too much even where a unit takes three times as long as thought), but no more than twice the work. */
static void use_spare_time(repair_budget *b, int spare_us) {
    b->work_limit = min_int(b->work_limit + min_int(spare_us * WORK_PER_US / 4 + 1, b->work_limit), b->most_work);
    b->calm = 0;
}

/* The last frame took too long, and did more than the least work: allow less than it did, by the work of
   the time it was over; and, should a unit take longer than thought, at least by as much as it was over
   and a bit more. */
static void cut_work(repair_budget *b, const repair_cost *cost, int longest_us) {
    int fits = (int)((int64_t)cost->work * longest_us / cost->repair_us);
    int without_the_rest = cost->work - (cost->repair_us - longest_us) * WORK_PER_US;

    b->work_limit = max_int(min_int(fits - fits / 8, without_the_rest), least_work(b));
    b->calm = 0;
}

/*
 * Most of a frame's cost is the same for every frame; what varies is the work on what looks
 * damaged. So after a frame that took too long the next ones may do less of that (blocks
 * that are left out are shown as received).
 *
 * The limit goes up again at once when a frame needed more and had time to spare. Otherwise it
 * creeps back while frames do not take too long: one burst of breakup must not leave the
 * repair cut down for the rest of the flight.
 *
 * Being over the share with the least work is no reason to stop: a repair that is off
 * helps nobody, and the frames still arrive in time. Only frames that come close to the whole
 * period with it, or go beyond it, add up as strikes, and enough of those stop the repair for a while.
 */
int repair_budget_spent(repair_budget *b, const repair_cost *cost, int64_t now_us) {
    int longest = max_int(b->period_us / 100 * LONGEST_PERCENT - cost->other_us, 1), total = cost->repair_us + cost->other_us;
    bool least = cost->work <= least_work(b), over_period = total > b->period_us;
    int pause_s;

    if (b->period_us == 0 || b->gaps > 0)
        return 0; /* the frame rate is not known yet, or in doubt: nothing to judge against */

    account(b, cost);
    if (cost->repair_us > longest && !least) {
        cut_work(b, cost, longest);
    } else if (cost->limited && cost->repair_us < longest - longest / SPARE_PART)
        use_spare_time(b, longest - cost->repair_us);
    else if (++b->calm >= CALM_FRAMES)
        allow_more_work(b, max_int(b->work_limit, start_limit(b)));

    if (over_period || (least && total > b->period_us / 100 * DANGER_PERCENT))
        b->strikes += over_period && b->last_over_period ? STRIKE_FALLING_BEHIND : STRIKE_DANGER;
    else if (b->strikes > 0)
        b->strikes--;
    b->last_over_period = over_period;

    if (b->strikes < STRIKES_MAX)
        return 0;
    if (!least) { /* one last try, with the least work */
        b->work_limit = least_work(b);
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
