/* See repair_pump.h. */
#include "repair_pump.h"

#include "repair_sys.h"

#include <pthread.h>
#include <string.h>
#include <unistd.h>

#include <log/log.h>
#include <media/mpi_venc.h>
#include <media/mpi_vi.h>

#define MAX_SINKS 2 /* the DVR and the WiFi stream */
#define MAX_HELD  8 /* the input has 7 buffers: no more frames than that can be out */

/* Frames one encoder may hold at once: one to encode, one queued. It gets the next one when it
   hands one back. The input lets at most 5 of its 7 buffers out: with both encoders holding two
   and one waiting in frame_repair, it skips frames until one comes back. */
#define MAX_PER_SINK 2

#define FETCH_IDLE_MS      200     /* how long to wait for a frame when there is nothing else to do: */
#define FETCH_BUSY_MS      20      /* and when frames are out, which must go back to the input soon */
#define WAITING_MAX_US     100000  /* a repaired frame waits this long for the next; then it is sent alone */
#define FRAME_LATE_US      2500000 /* an encoder that keeps a frame this long is worth a line in the log */
#define BACKOFF_FIRST_US   1000    /* the rest after a fetch that failed at once; doubled each time, */
#define BACKOFF_MAX_US     100000  /* up to this */
#define FAILURES_TO_REPORT 10      /* this many of those in a row are worth a line */
#define LOG_FRAMES         600     /* a line with figures every so many frames */

/*
 * An encoder that is fed by hand keeps the frame after AW_MPI_VENC_SendFrame and hands it back
 * later through MPP_EVENT_RELEASE_VIDEO_BUFFER (jpegenc.c does the same for snapshots). Only
 * then may the frame go back to the video input, which would otherwise capture into it under
 * the encoder's hands. So frames that are out are kept here until every encoder that took
 * them has returned them.
 */
typedef struct {
    VIDEO_FRAME_INFO_S frame;
    bool used;
    unsigned out; /* one bit per sink that still holds it */
    bool late;    /* out for so long that the log already says so */
    int64_t since_us;
} held_frame;

typedef enum {
    SINK_FREE,     /* nobody's */
    SINK_ATTACHED, /* belongs to an encoder that gets no frames: not yet, or no more */
    SINK_FED,
} sink_state;

typedef struct {
    sink_state state;
    VENC_CHN chn;
    unsigned missed; /* frames it did not get because it was behind, since the last log line */
} pump_sink;

/*
 * Two locks. `send_lock` is held while a frame is sent to the encoders, so that
 * repair_pump_unfeed can wait for that; it is taken before `lock`, never after. `lock` guards
 * the fields below it. An encoder's own thread takes `lock` too (repair_pump_frame_back), and
 * may hold locks of the media library while it does: so nothing of the media library is ever
 * called with `lock` held, and nothing that takes long is done under it.
 */
static struct {
    pthread_mutex_t send_lock;

    pthread_mutex_t lock;
    bool stop;
    pump_sink sinks[MAX_SINKS];
    held_frame held[MAX_HELD];

    /* the main thread's; the pump thread reads the first four, which do not change while it runs */
    VI_DEV dev;
    VI_CHN chn;
    repair_options options;
    frame_repair *repair;
    bool running;
    pthread_t thread;
} pump = {
    .send_lock = PTHREAD_MUTEX_INITIALIZER,
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .dev = MM_INVALID_DEV,
    .chn = MM_INVALID_CHN,
};

/* ---- frames out at the encoders ---------------------------------------------------------- */

void repair_pump_frame_back(VENC_CHN chn, const VIDEO_FRAME_INFO_S *frame) {
    unsigned bit = 0;
    int i;

    pthread_mutex_lock(&pump.lock);
    for (i = 0; i < MAX_SINKS; i++)
        if (pump.sinks[i].state != SINK_FREE && pump.sinks[i].chn == chn)
            bit = 1u << i;
    for (i = 0; i < MAX_HELD; i++) {
        held_frame *held = &pump.held[i];

        if (held->used && (held->out & bit) != 0 && held->frame.mId == frame->mId) {
            held->out &= ~bit;
            break;
        }
    }
    pthread_mutex_unlock(&pump.lock);
}

static void release_frame(VIDEO_FRAME_INFO_S *frame) {
    AW_S32 err = AW_MPI_VI_ReleaseFrame(pump.dev, pump.chn, frame);

    if (err != SUCCESS) /* that is one buffer less for the input */
        LOGE("breakup repair: the input does not take frame %u back (%x)", frame->mId, (unsigned)err);
}

/*
 * Give every frame that all encoders have returned back to the video input. A frame an encoder
 * still has stays out, however long. Returns how many are still out.
 */
static int give_back(void) {
    VIDEO_FRAME_INFO_S done[MAX_HELD];
    int nb_done = 0, still_out = 0, i;
    int64_t now_us = repair_now_us();
    unsigned late_id = 0, late_out = 0;

    pthread_mutex_lock(&pump.lock);
    for (i = 0; i < MAX_HELD; i++) {
        held_frame *held = &pump.held[i];

        if (!held->used)
            continue;
        if (held->out == 0) {
            done[nb_done++] = held->frame;
            held->used = false;
            continue;
        }
        still_out++;
        if (!held->late && now_us - held->since_us > FRAME_LATE_US) {
            held->late = true;
            late_id = held->frame.mId;
            late_out = held->out;
        }
    }
    pthread_mutex_unlock(&pump.lock);

    if (late_out != 0)
        LOGW("breakup repair: frame %u has been out for over %d ms (encoders: bits %x)", late_id, FRAME_LATE_US / 1000, late_out);
    for (i = 0; i < nb_done; i++)
        release_frame(&done[i]);
    return still_out;
}

/*
 * The encoders that take the next frame, one bit per sink: fed, and holding fewer than
 * MAX_PER_SINK. One that is behind (or stuck) misses frames until it returns one, and ties up
 * only that many of the input's buffers; it does not hold up the other encoder (which may miss
 * frames too, though, while the input is short of buffers). Call with pump.lock held.
 */
static unsigned takers(void) {
    unsigned bits = 0;
    int i, k;

    for (i = 0; i < MAX_SINKS; i++) {
        int holds = 0;

        for (k = 0; k < MAX_HELD; k++)
            holds += pump.held[k].used && (pump.held[k].out & (1u << i)) != 0;
        if (pump.sinks[i].state == SINK_FED && holds < MAX_PER_SINK)
            bits |= 1u << i;
    }
    return bits;
}

static bool anyone_takes(void) {
    bool any;

    pthread_mutex_lock(&pump.lock);
    any = takers() != 0;
    pthread_mutex_unlock(&pump.lock);
    return any;
}

/* Send a frame to every encoder that takes one now. With no taker, the next give_back returns
   it to the input. */
static void send_frame(VIDEO_FRAME_INFO_S *frame) {
    held_frame *slot = NULL;
    VENC_CHN chns[MAX_SINKS];
    unsigned out;
    int i;

    /* Note the frame as out before sending it: an encoder may hand it back, on its own thread,
       before AW_MPI_VENC_SendFrame even returns. */
    pthread_mutex_lock(&pump.send_lock);
    pthread_mutex_lock(&pump.lock);
    out = takers();
    for (i = 0; i < MAX_SINKS; i++) {
        chns[i] = pump.sinks[i].chn;
        if (pump.sinks[i].state == SINK_FED && (out & (1u << i)) == 0)
            pump.sinks[i].missed++;
    }
    for (i = 0; i < MAX_HELD && slot == NULL; i++)
        if (!pump.held[i].used)
            slot = &pump.held[i];
    if (slot != NULL) {
        slot->frame = *frame;
        slot->out = out;
        slot->late = false;
        slot->since_us = repair_now_us();
        slot->used = true;
    }
    pthread_mutex_unlock(&pump.lock);

    if (slot == NULL) { /* cannot happen: there are more slots than the input has buffers */
        LOGE("breakup repair: more frames out than the input has buffers");
        release_frame(frame);
        out = 0;
    }
    for (i = 0; i < MAX_SINKS; i++)
        if ((out & (1u << i)) != 0 && AW_MPI_VENC_SendFrame(chns[i], frame, 0) != SUCCESS)
            repair_pump_frame_back(chns[i], frame); /* it will not hand back what it did not take */
    pthread_mutex_unlock(&pump.send_lock);
}

/* ---- the pump thread ---------------------------------------------------------------------- */

static bool stopping(void) {
    bool stop;

    pthread_mutex_lock(&pump.lock);
    stop = pump.stop;
    pthread_mutex_unlock(&pump.lock);
    return stop;
}

/* The frame that waits for its next one goes out after all, if it has waited long enough. */
static void send_overdue(void) {
    VIDEO_FRAME_INFO_S ready;

    if (frame_repair_waiting_us(pump.repair) > WAITING_MAX_US && frame_repair_take(pump.repair, &ready)) {
        frame_repair_skipped(pump.repair);
        send_frame(&ready);
    }
}

/*
 * A fetch without a frame is normal when it took the whole time asked for: no signal. One that
 * fails at once would have this thread spin, so then it rests, longer each time in a row.
 */
static void after_failed_fetch(AW_S32 err, bool at_once, int *failures) {
    int us = BACKOFF_MAX_US;

    if (!at_once) {
        *failures = 0;
        return;
    }
    if (++*failures == FAILURES_TO_REPORT)
        LOGE("breakup repair: the input refuses to hand out frames (%x)", (unsigned)err);
    if (*failures < 8)
        us = BACKOFF_FIRST_US << (*failures - 1);
    usleep((useconds_t)(us < BACKOFF_MAX_US ? us : BACKOFF_MAX_US));
}

static void log_figures(unsigned let_go) {
    unsigned missed[MAX_SINKS];
    VENC_CHN chns[MAX_SINKS];
    int i;

    pthread_mutex_lock(&pump.lock);
    for (i = 0; i < MAX_SINKS; i++) {
        missed[i] = pump.sinks[i].state == SINK_FED ? pump.sinks[i].missed : 0;
        chns[i] = pump.sinks[i].chn;
        pump.sinks[i].missed = 0;
    }
    pthread_mutex_unlock(&pump.lock);

    frame_repair_log(pump.repair);
    if (let_go != 0)
        LOGW("breakup repair: every encoder was behind: %u frames let go", let_go);
    for (i = 0; i < MAX_SINKS; i++)
        if (missed[i] != 0)
            LOGW("breakup repair: encoder %d was behind and missed %u frames", chns[i], missed[i]);
}

static void *pump_main(void *arg) {
    VIDEO_FRAME_INFO_S frame, ready;
    unsigned frames = 0, let_go = 0;
    int failures = 0;

    (void)arg;
    repair_thread_setup("repair-pump", 0);
    LOGD("breakup repair: pump on dev[%d] chn[%d]", pump.dev, pump.chn);

    while (!stopping()) {
        bool busy = give_back() > 0 || frame_repair_waiting_us(pump.repair) >= 0;
        int timeout_ms = busy ? FETCH_BUSY_MS : FETCH_IDLE_MS;
        int64_t began_us = repair_now_us();
        AW_S32 err = AW_MPI_VI_GetFrame(pump.dev, pump.chn, &frame, timeout_ms);

        if (err != SUCCESS) {
            after_failed_fetch(err, repair_now_us() - began_us < timeout_ms * 1000 / 2, &failures);
            send_overdue();
            continue;
        }
        failures = 0;
        give_back();

        if (!anyone_takes()) {
            /* Every encoder is behind: this frame is not worth repairing. The one that waits
               stays, and goes out with the next frame an encoder takes, but is not that one's
               past any more. */
            release_frame(&frame);
            frame_repair_skipped(pump.repair);
            let_go++;
            send_overdue();
            continue;
        }
        if (frame_repair_push(pump.repair, &frame, &ready))
            send_frame(&ready);
        if (++frames >= LOG_FRAMES) {
            log_figures(let_go);
            frames = let_go = 0;
        }
    }

    /* every encoder has been stopped and emptied by now: all frames go back to the input */
    if (frame_repair_take(pump.repair, &ready))
        release_frame(&ready);
    if (give_back() != 0)
        LOGE("breakup repair: frames are still out");
    LOGD("breakup repair: pump stopped");
    return NULL;
}

/* ---- starting and stopping (the main thread) ----------------------------------------------- */

static void close_input(void) {
    AW_MPI_VI_DisableVirChn(pump.dev, pump.chn);
    AW_MPI_VI_DestoryVirChn(pump.dev, pump.chn);
    pump.chn = MM_INVALID_CHN;
}

/* An input channel of the pump's own: the first that is free. */
static bool open_input(void) {
    AW_S32 err = SUCCESS;
    VI_CHN chn;

    for (chn = 0; chn < VIU_MAX_CHN_NUM; chn++) {
        err = AW_MPI_VI_CreateVirChn(pump.dev, chn, NULL);
        if (err == SUCCESS)
            break;
    }
    if (chn == VIU_MAX_CHN_NUM) {
        LOGE("breakup repair: no input channel (%x)", (unsigned)err);
        return false;
    }
    pump.chn = chn;
    err = AW_MPI_VI_EnableVirChn(pump.dev, chn);
    if (err != SUCCESS) {
        LOGE("breakup repair: input channel %d does not start (%x)", chn, (unsigned)err);
        close_input();
        return false;
    }
    return true;
}

static bool start_pump(VI_DEV dev, const repair_options *options) {
    if (repair_crashed_before()) {
        LOGE("breakup repair: stays off until the next power cycle: the program crashed while it ran (" REPAIR_OFF_FILE ")");
        return false;
    }
    pump.dev = dev;
    pump.options = *options;
    pump.stop = false;
    pump.repair = frame_repair_create(options);
    if (pump.repair == NULL)
        return false;
    if (open_input()) {
        int err = repair_thread_start(&pump.thread, pump_main, NULL);
        if (err == 0) {
            pump.running = true;
            repair_note_running(true);
            return true;
        }
        LOGE("breakup repair: no thread (%s)", strerror(err));
        close_input();
    }
    frame_repair_destroy(pump.repair);
    pump.repair = NULL;
    return false;
}

static void stop_pump(void) {
    pthread_mutex_lock(&pump.lock);
    pump.stop = true;
    pthread_mutex_unlock(&pump.lock);
    pthread_join(pump.thread, NULL);
    pump.running = false;
    close_input();
    frame_repair_destroy(pump.repair);
    pump.repair = NULL;
    pump.dev = MM_INVALID_DEV;
    repair_note_running(false);
}

int repair_pump_attach(VI_DEV dev, const repair_options *options) {
    int i = 0;

    while (i < MAX_SINKS && pump.sinks[i].state != SINK_FREE) /* only this thread frees or takes one */
        i++;
    if (i == MAX_SINKS || (pump.running && pump.dev != dev)) {
        LOGE("breakup repair: the pump has no room for this encoder");
        return REPAIR_PUMP_NO_SINK;
    }
    if (!pump.running) {
        if (!start_pump(dev, options))
            return REPAIR_PUMP_NO_SINK;
    } else if (options->debug != pump.options.debug || options->osd != pump.options.osd)
        LOGW("breakup repair: repair_debug=%d, repair_osd=%d ignored: the pump runs with %d, %d until all encoders have stopped",
             options->debug, options->osd, pump.options.debug, pump.options.osd);

    pthread_mutex_lock(&pump.lock);
    pump.sinks[i].chn = MM_INVALID_CHN;
    pump.sinks[i].missed = 0;
    pump.sinks[i].state = SINK_ATTACHED;
    pthread_mutex_unlock(&pump.lock);
    return i + 1;
}

void repair_pump_feed(int sink, VENC_CHN chn) {
    pthread_mutex_lock(&pump.lock);
    pump.sinks[sink - 1].chn = chn;
    pump.sinks[sink - 1].state = SINK_FED;
    pthread_mutex_unlock(&pump.lock);
}

void repair_pump_unfeed(int sink) {
    pthread_mutex_lock(&pump.send_lock); /* waits for a frame that is being sent right now */
    pthread_mutex_lock(&pump.lock);
    pump.sinks[sink - 1].state = SINK_ATTACHED;
    pthread_mutex_unlock(&pump.lock);
    pthread_mutex_unlock(&pump.send_lock);
}

void repair_pump_detach(int sink) {
    bool last = true;
    int i;

    if (sink == REPAIR_PUMP_NO_SINK)
        return;
    pthread_mutex_lock(&pump.lock);
    for (i = 0; i < MAX_HELD; i++)
        pump.held[i].out &= ~(1u << (sink - 1)); /* after its reset it holds nothing, whatever it has said */
    pump.sinks[sink - 1].state = SINK_FREE;
    for (i = 0; i < MAX_SINKS; i++)
        last = last && pump.sinks[i].state == SINK_FREE;
    pthread_mutex_unlock(&pump.lock);
    if (last)
        stop_pump();
}

bool repair_pump_runs_on(VI_DEV dev) {
    return pump.running && pump.dev == dev;
}
