/* See repair_budget.h. */
#include "repair_budget.h"

#include <string.h>

/* Percent of the time between two frames. */
#define SHARE_PERCENT   50  /* what the repair may use, on average */
#define LONGEST_PERCENT 120 /* for all work on one frame: after such a one the next is let go, and that makes up for it */
#define MOST_OWED       3   /* shares */

/* Timestamps this far apart are taken as a frame rate (5 to 500 per second). */
#define STEP_MIN_US       2000
#define STEP_MAX_US       200000
#define PERIOD_ASSUMED_US 16667
#define GAP_PERIODS       4 /* a frame later than this many periods: some are missing before it */
#define GAPS_IN_DOUBT     8 /* this many such frames in a row: the period was measured wrong */

#define HOLD_US         500000 /* a block is held this long at most, then shown as received */
#define HOLD_MIN_FRAMES 8
#define HOLD_MAX_FRAMES 60

/* What a unit of work takes until that is known, and what can be believed. (By the model of the goggles it is 800 to 1000.) */
#define UNIT_NS     1500
#define UNIT_NS_MIN 200
#define UNIT_NS_MAX 10000
/* The least work a frame is allowed is this part of the most: more than nearly every clean frame needs for the places it has
   to look at more closely (measured on real video). A frame that did no more is taken as clean. */
#define LEAST_PART 128
#define TELLS_PART 64 /* a frame that did this part of the most tells what a unit takes */

/* Strikes: a frame after which the thread is behind by more than a whole period, and no less than before, is worth 2; any other
   takes 1 back. (One that was held up once, for however long, catches up from then on.) */
#define STRIKES_MAX 12

#define UNTIMED_MAX 100 /* frames in a row without a usable timestamp: there is no point in reading them */

#define PAUSE_MIN_S 5
#define PAUSE_MAX_S 60

static int max_int(int a, int b) {
    return a > b ? a : b;
}

static int min_int(int a, int b) {
    return a < b ? a : b;
}

static int64_t min_int64(int64_t a, int64_t b) {
    return a < b ? a : b;
}

static int least_work(const repair_budget *b) {
    return max_int(b->most_work / LEAST_PART, 1);
}

void repair_budget_init(repair_budget *b) {
    memset(b, 0, sizeof *b);
    b->unit_ns = UNIT_NS;
    b->pause_s = PAUSE_MIN_S;
}

void repair_budget_most_work(repair_budget *b, int most_work) {
    b->most_work = most_work;
    b->clean_us = 0;
}

bool repair_budget_clock(repair_budget *b, uint64_t pts) {
    /* unsigned: a timestamp that jumps back gives a huge step, which is out of range too */
    uint64_t step = pts - b->last_pts;
    bool first = !b->ticking;
    int step_us;

    b->last_pts = pts;
    b->ticking = true;
    b->missing = 0;
    b->untimed++;
    if (first || step <= STEP_MIN_US || step >= STEP_MAX_US)
        return false;

    step_us = (int)step;
    if (b->period_us == 0) {
        b->period_us = step_us;
        b->untimed = 0;
        return true;
    }
    if (step_us > b->period_us * GAP_PERIODS) {
        if (++b->gaps >= GAPS_IN_DOUBT) {
            b->period_us = step_us;
            b->gaps = 0;
        }
        return false;
    }
    b->gaps = b->untimed = 0;
    b->missing = max_int((step_us + b->period_us / 2) / b->period_us - 1, 0);
    b->period_us = (b->period_us * 7 + step_us) / 8;
    return true;
}

bool repair_budget_paused(repair_budget *b, int64_t now_us) {
    if (b->paused && now_us >= b->pause_end_us) {
        b->paused = false; /* whatever took the time may be over; if not, it stops again soon */
        b->owed_us = b->behind_us = b->strikes = b->untimed = 0;
    }
    return b->paused;
}

/* What a clean frame takes; as long as none was seen, half of the time. */
static int clean_us(const repair_budget *b) {
    return b->clean_us != 0 ? b->clean_us : repair_budget_period_us(b) * SHARE_PERCENT / 100;
}

/* What a frame may take on average: its share of the time, or what a clean one takes if that is more. */
static int allowance(const repair_budget *b) {
    return max_int(repair_budget_period_us(b) * SHARE_PERCENT / 100, b->clean_us);
}

bool repair_budget_let_go(repair_budget *b, uint64_t pts) {
    int allowed = allowance(b);

    if (b->period_us != 0 && pts - b->last_pts >= (uint64_t)b->period_us * 3 / 2) {
        /* one was lost at the input just before this one: that made up for it as well */
        b->owed_us = max_int(b->owed_us - allowed, min_int(b->owed_us, 0));
        b->gone = false;
        return false;
    }
    b->gone = !b->gone && b->owed_us >= allowed;
    if (!b->gone)
        return false;
    b->owed_us -= allowed;
    b->behind_us = max_int(b->behind_us - repair_budget_period_us(b), 0);
    return true;
}

/* As long as LONGEST_PERCENT, but no longer than what can be owed for it. */
int repair_budget_work_limit(const repair_budget *b) {
    int allowed = allowance(b), period = repair_budget_period_us(b);
    int longest = min_int(period / 100 * LONGEST_PERCENT - b->osd_us, allowed * (1 + MOST_OWED) - b->owed_us);
    int64_t units = (int64_t)max_int(longest - clean_us(b), 0) * 1000 / b->unit_ns;

    return units < b->most_work ? max_int((int)units, least_work(b)) : max_int(b->most_work, 1);
}

int repair_budget_period_us(const repair_budget *b) {
    return b->period_us != 0 ? b->period_us : PERIOD_ASSUMED_US;
}

int repair_budget_max_hold(const repair_budget *b) {
    return min_int(max_int(HOLD_US / repair_budget_period_us(b), HOLD_MIN_FRAMES), HOLD_MAX_FRAMES);
}

/* Learn from a frame what a clean one takes, or a unit of work. */
static void learn(repair_budget *b, const repair_cost *cost) {
    int off, one;

    if (cost->work <= least_work(b) || cost->repair_us < b->clean_us) {
        /* (a frame that was held up by something else must not count for much) */
        off = b->clean_us != 0 ? cost->repair_us - b->clean_us : 0;
        b->clean_us = b->clean_us != 0 ? b->clean_us + min_int(off, b->clean_us / 2) / 8 : max_int(cost->repair_us, 1);
    } else if (cost->work >= b->most_work / TELLS_PART || cost->limited) { /* (limited: else a limit that is too low would stay so) */
        one = (int)min_int64((int64_t)(cost->repair_us - clean_us(b)) * 1000 / cost->work, min_int(2 * b->unit_ns, UNIT_NS_MAX));
        /* dearer than thought is believed sooner than cheaper, but not all at once: the frame may have been held up */
        b->unit_ns += (max_int(one, UNIT_NS_MIN) - b->unit_ns) / (one > b->unit_ns ? 2 : 8);
    }
}

/* Keep the account. A clean frame owes nothing: letting frames of a clean picture go would only spoil the picture. */
static void account(repair_budget *b, const repair_cost *cost) {
    int allowed = allowance(b), over = cost->repair_us - allowed;

    if (cost->work <= least_work(b))
        over = min_int(over, 0);
    b->owed_us = min_int(max_int(b->owed_us + over, -allowed), allowed * MOST_OWED);
}

/*
 * Being over the share is no reason to stop: a repair that is off helps nobody, and the frames still arrive in
 * time. Only a thread that is behind the input again and again by more than a whole frame is stopped for a while: frames would get lost
 * at the input. The work on damage cannot lead there, as each frame is allowed only what is left of the time.
 */
int repair_budget_spent(repair_budget *b, const repair_cost *cost, int64_t now_us) {
    int period = repair_budget_period_us(b), before = b->behind_us, pause_s;

    if (!repair_budget_untimed(b)) {
        if (b->gaps > 0 || b->period_us == 0)
            return 0; /* the frame rate is in doubt, or not known yet: nothing to judge against */

        b->osd_us = cost->other_us;
        if (cost->compared) {
            account(b, cost);
            learn(b, cost);
        }
        b->behind_us = min_int(max_int(before + cost->repair_us + cost->other_us - period, 0), 4 * period);
        b->strikes = b->behind_us > period && b->behind_us >= before ? b->strikes + 2 : max_int(b->strikes - 1, 0);
        if (b->strikes < STRIKES_MAX)
            return 0;
    }
    pause_s = b->pause_s;
    b->paused = true;
    b->pause_end_us = now_us + (int64_t)pause_s * 1000000;
    b->pause_s = min_int(pause_s * 2, PAUSE_MAX_S);
    return pause_s;
}

bool repair_budget_untimed(const repair_budget *b) {
    return b->untimed > UNTIMED_MAX;
}

void repair_budget_forgive(repair_budget *b) {
    b->pause_s = PAUSE_MIN_S;
}
