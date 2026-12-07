/******************************************************************************
  Copyright (C), 2001-2017, Allwinner Tech. Co., Ltd.
 ******************************************************************************
  File Name     : sample_virvi2venc.c
  Version       : Initial Draft
  Author        : Allwinner BU3-PD2 Team
  Created       : 2017/1/5
  Last Modified :
  Description   : mpp component implement
  Function List :
  History       :
******************************************************************************/

//#define LOG_NDEBUG 0
#define LOG_TAG "vi2enc"
#include <log/log.h>
#include <endian.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <linux/fb.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include "vi2venc.h"
#include "breakup.h"
#include "osd_mix.h"
#include "spspps_patch.h"

#define max(a, b)  ((a)>(b) ? (a) : (b))

static VencFrameType_e vi2venc_frameType(Vi2Venc_t* vv, VENC_PACK_S* vencPack)
{
    VencFrameType_e frameType = FRAME_typeO;

    switch(vv->veParams.codecType) {
    case PT_H264:
        switch (vencPack->mDataType.enH264EType) {
        case H264E_NALU_ISLICE:
            frameType = FRAME_typeI;
            break;
        case H264E_NALU_PSLICE:
            frameType = FRAME_typeP;
            break;
        default:
            break;
        }
        break;
    case PT_H265:
        switch (vencPack->mDataType.enH265EType) {
        case H265E_NALU_ISLICE:
            frameType = FRAME_typeI;
            break;
        case H265E_NALU_PSLICE:
            frameType = FRAME_typeP;
            break;
        default:
            break;
        }
        break;
    default:
        break;
    }

    return frameType;
}

static void* vi2venc_frameProc(void *arg)
{
    Vi2Venc_t* vv = (Vi2Venc_t*)arg;
    VI_DEV vipp_dev = vv->viDev;
    VI_CHN virvi_chn = vv->viChn;
    int ret = 0;
    int count = 0;

    VencFrameType_e frameType;
    VENC_CHN ve_chn = vv->veChn;
    VENC_STREAM_S VencFrame;
    VENC_PACK_S venc_pack;
    VencFrame.mPackCount = 1;
    VencFrame.mpPack = &venc_pack;

    LOGD("venc thread: dev[%d] chn[%d] ve[%d]", vipp_dev, virvi_chn, ve_chn);

    uint8_t* frameData = malloc(2*1024*1024);
    int frameLen = 0;

#if(0)
    VencHeaderData vencheader;
    if(PT_H264 == stContext.mConfigPara.EncoderType) {
        AW_MPI_VENC_GetH264SpsPpsInfo(ve_chn, &vencheader);
        if(vencheader.nLength) {
            //fwrite(vencheader.pBuffer,vencheader.nLength,1,OutputFile_Fd);
        }
    } else if(PT_H265 == stContext.mConfigPara.EncoderType) {
        AW_MPI_VENC_GetH265SpsPpsInfo(ve_chn, &vencheader);
        if(vencheader.nLength) {
        }
    }
#endif

    while( !vv->bExit ) {
        count++;
        if((ret = AW_MPI_VENC_GetStream(ve_chn,&VencFrame,4000)) < 0) { //6000(25fps) 4000(30fps)
            LOGE("get frame failed!");
            //continue;
            break;
        } else {
            if(VencFrame.mpPack != NULL && VencFrame.mpPack->mLen0) {
                memcpy(frameData, VencFrame.mpPack->mpAddr0, VencFrame.mpPack->mLen0);
                frameLen += VencFrame.mpPack->mLen0;
            }
            if(VencFrame.mpPack != NULL && VencFrame.mpPack->mLen1) {
                memcpy(frameData+frameLen, VencFrame.mpPack->mpAddr1, VencFrame.mpPack->mLen1);
                frameLen += VencFrame.mpPack->mLen1;
            }
            ret = AW_MPI_VENC_ReleaseStream(ve_chn,&VencFrame);
            if(ret < 0) {
                LOGW("release failed!");
            }

            if( frameLen > 0 ) {
                if( vv->cbOnFrame ) {
                    frameType = vi2venc_frameType(vv, VencFrame.mpPack);
                    //vv->cbOnFrame(vv, frameData, frameLen, frameType, count*30*90, vv->contextOfOnFrame);
                    vv->cbOnFrame(vv, frameData, frameLen, frameType, venc_pack.mPTS, vv->contextOfOnFrame);
                    //LOGD("%llu", venc_pack.mPTS);
                }
                frameLen = 0;
            }
        }
    }

    free(frameData);
    LOGD("venc thread exit");

    return NULL;
}

/*
 * Breakup repair.
 *
 * Normally each encoder (DVR, WiFi stream) has its own video input channel bound straight to
 * it. With repair on, the encoders are fed by the repair pump instead: one thread fetches each
 * frame from one input channel, repairs it in place once (see breakup.h), and sends it to
 * every encoder. The repair compares each frame with the one before, as repaired, so that one
 * is held back until then: the encoders get every frame one frame later than without repair.
 *
 * The picture comes without the OSD while the repair is on (the menu program sees to that): a
 * digit that changes would look like breakup. The OSD stays on the screens; with [vi] repair_osd
 * the pump lays it over every frame it sends, once the repair is done with that frame (see
 * RepairOsd_t below). Only what the pump sends gets it: the DVR file's thumbnail (jpegenc.c,
 * which takes its frame from the input) has no OSD while the repair is on.
 *
 * All input channels hand out the same buffers, so a frame cannot be repaired for one encoder
 * and left alone for another. Repair is therefore on for every encoder that runs, or for none:
 * whichever encoder starts first decides, the other follows.
 *
 * The repair needs the picture as the link sent it (its 8x8 blocks, unscaled). Whoever writes
 * record.conf decides whether that is the case; here, a frame the repair cannot handle is
 * passed on untouched, and so is every frame while the repair takes longer than the frame rate
 * allows.
 */
#define REPAIR_MAX_SINKS    2
#define REPAIR_MAX_HELD     8       // the input has 7 buffers: no more frames than that can be out
#define REPAIR_MAX_OUT      2       // frames one encoder may hold at once; it gets the next when it returns one
                                    // (one to encode, one queued. The input lets at most 5 of its 7 buffers out:
                                    // with both encoders holding two and the frame waiting, it skips frames
                                    // until one comes back)
#define REPAIR_FRAME_LATE   2500    // ms; an encoder that keeps a frame this long is worth a line in the log
#define REPAIR_SHARE        50      // percent of the time between two frames the repair may use
#define REPAIR_PAUSE        5       // seconds without repair once it has been too slow
#define REPAIR_PAUSE_MAX    60
#define REPAIR_LOG_FRAMES   600
#define REPAIR_PENDING_MAX  100     // ms a repaired frame waits for the next before it is sent anyway

// [vi] repair_debug in record.conf, for a first test on a device
#define REPAIR_DEBUG_TINT   1       // repaired blocks are tinted, so a recording shows where and that writes arrive
#define REPAIR_DEBUG_IDLE   2       // frames go through the pump untouched: the path alone, without the repair

// Allwinner's ION driver: write the CPU cache of a range of user memory out to memory, and
// forget it. Capture buffers are mapped cached, and nothing else syncs them.
#define REPAIR_ION_DEV          "/dev/ion"
#define REPAIR_ION_FLUSH_RANGE  5
typedef struct
{
    long start;
    long end;
} RepairIonRange_t;

/*
 * An encoder that is fed by hand keeps the frame after AW_MPI_VENC_SendFrame and hands it back
 * later through MPP_EVENT_RELEASE_VIDEO_BUFFER (jpegenc.c does the same for snapshots). Only
 * then may the frame go back to the video input. So frames that are out at the encoders are
 * kept here until every encoder that took them has returned them.
 */
typedef struct
{
    VIDEO_FRAME_INFO_S frame;
    unsigned    out;        // one bit per sink that still holds it
    bool        used;
    bool        late;       // out for so long that the log already says so
    int64_t     since;      // ms
} RepairHeld_t;

typedef struct
{
    VENC_CHN    chn;
    bool        used;
    bool        closed;     // being stopped: gets no more frames
    unsigned    missed;     // frames it did not get because it was behind, since the last log line
} RepairSink_t;

static struct
{
    pthread_mutex_t lock;       // guards everything below
    pthread_mutex_t sendLock;   // held while a frame is sent to the encoders; taken before `lock`
    pthread_t   thread;
    bool        running;
    bool        bExit;
    int         debug;
    bool        osd;        // [vi] repair_osd
    VI_DEV      viDev;
    VI_CHN      viChn;
    RepairSink_t sinks[REPAIR_MAX_SINKS];
    int         nbSinks;
    RepairHeld_t held[REPAIR_MAX_HELD];
} repairPump = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .sendLock = PTHREAD_MUTEX_INITIALIZER,
    .viDev = MM_INVALID_DEV,
    .viChn = MM_INVALID_CHN,
};

// encoders that run on an input channel of their own, without repair (main thread only)
static int vi2venc_nbDirect = 0;

static int64_t repairPump_nowUs(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

static bool repairPump_exiting(void)
{
    bool exiting;

    pthread_mutex_lock(&repairPump.lock);
    exiting = repairPump.bExit;
    pthread_mutex_unlock(&repairPump.lock);

    return exiting;
}

/* Called from the encoder's callback: encoder `chn` is done with this frame. */
static void repairPump_frameBack(VENC_CHN chn, VIDEO_FRAME_INFO_S* frame)
{
    unsigned bit = 0;
    int i;

    pthread_mutex_lock(&repairPump.lock);
    for( i = 0; i < REPAIR_MAX_SINKS; i++ ) {
        if( repairPump.sinks[i].used && repairPump.sinks[i].chn == chn ) {
            bit = 1u << i;
            break;
        }
    }
    for( i = 0; i < REPAIR_MAX_HELD; i++ ) {
        RepairHeld_t* held = &repairPump.held[i];
        if( held->used && (held->out & bit) && held->frame.mId == frame->mId ) {
            held->out &= ~bit;
            break;
        }
    }
    pthread_mutex_unlock(&repairPump.lock);
}

/*
 * Give back to the video input every frame all encoders have returned (with force: every
 * frame). A frame an encoder still has stays out, however long: the input would overwrite it
 * under the encoder's hands. Returns how many frames are still out.
 */
static int repairPump_giveBack(bool force)
{
    VIDEO_FRAME_INFO_S done[REPAIR_MAX_HELD];
    int nbDone = 0, stillOut = 0, i;
    int64_t now = repairPump_nowUs() / 1000;
    unsigned lateId = 0, lateOut = 0;

    pthread_mutex_lock(&repairPump.lock);
    for( i = 0; i < REPAIR_MAX_HELD; i++ ) {
        RepairHeld_t* held = &repairPump.held[i];
        if( !held->used ) {
            continue;
        }
        if( held->out == 0 || force ) {
            done[nbDone++] = held->frame;
            held->used = false;
            continue;
        }
        stillOut++;
        if( !held->late && now - held->since > REPAIR_FRAME_LATE ) {
            held->late = true;
            lateId = held->frame.mId;
            lateOut = held->out;
        }
    }
    pthread_mutex_unlock(&repairPump.lock);

    if( lateOut != 0 ) {
        LOGW("breakup repair: frame %u has been out for over %d ms (encoders: bits %x)", lateId, REPAIR_FRAME_LATE, lateOut);
    }
    for( i = 0; i < nbDone; i++ ) {
        AW_MPI_VI_ReleaseFrame(repairPump.viDev, repairPump.viChn, &done[i]);
    }
    return stillOut;
}

/*
 * The encoders that take the next frame: attached, not being stopped, and holding fewer than
 * REPAIR_MAX_OUT frames. One that is behind (or stuck) misses frames until it returns one, and
 * ties up only that many of the input's buffers; the other encoder is not blocked by it (but
 * may miss frames too while the input is short of buffers).
 * Call with repairPump.lock held. Returns how many; `out` gets one bit per sink.
 */
static int repairPump_takers(VENC_CHN* chns, unsigned* out)
{
    int nb = 0, i, k;

    *out = 0;
    for( i = 0; i < REPAIR_MAX_SINKS; i++ ) {
        int holds = 0;
        if( !repairPump.sinks[i].used || repairPump.sinks[i].closed ) {
            continue;
        }
        for( k = 0; k < REPAIR_MAX_HELD; k++ ) {
            if( repairPump.held[k].used && (repairPump.held[k].out & (1u << i)) ) {
                holds++;
            }
        }
        if( holds < REPAIR_MAX_OUT ) {
            chns[nb++] = repairPump.sinks[i].chn;
            *out |= 1u << i;
        }
    }
    return nb;
}

/*
 * The OSD, put back into the picture after the repair ([vi] repair_osd, written by the menu
 * program when "Record OSD" is on).
 *
 * The menu program draws the OSD into the frame buffer /dev/fb0, from which the FPGA lays it
 * over the screens (and, without the repair, over the recorder's picture). Its rows are as long
 * as the picture and start at the start of the memory (src/driver/fbtools.c, ui_porting.c);
 * a pixel of 0x7f7f7f is empty. See osd_mix.h for how it is laid over a frame.
 *
 * A thread of its own reads the frame buffer and converts it into one of two osd_mix; a complete
 * conversion is swapped with the one the pump lays over frames. To leave the repair's two
 * threads their cores, it runs at a lower priority, reads REPAIR_OSD_BAND rows at a time and
 * rests after each band so that it never takes more than REPAIR_OSD_DUTY percent of a core, and
 * starts a pass at most every REPAIR_OSD_PASS ms. The OSD in the recording lags the screens by
 * up to about two passes. The menu program writes the frame buffer while it is read: a pass may
 * catch an OSD half updated, as the FPGA may.
 *
 * Whatever goes wrong with the frame buffer: one line in the log, and the frames go out without
 * the OSD. The repair does not depend on it.
 */
#define REPAIR_OSD_DEV      "/dev/fb0"
#define REPAIR_OSD_PASS     100     // ms: the frame buffer is read once in this time at most
#define REPAIR_OSD_DUTY     10      // percent of one core the reading may take
#define REPAIR_OSD_BAND     16      // rows read at a time
#define REPAIR_OSD_REST     500     // us: the shortest rest after a band
#define REPAIR_OSD_NICE     10      // the reader's priority: below the repair's threads (0)

typedef struct
{
    // The reader rests under a lock of its own: the pump never waits on it. Were the pump's lock
    // taken for each rest, a reader preempted on waking (it runs at a lower priority) could keep
    // the pump waiting hundreds of times a second; now they share `lock` only for the swap.
    pthread_mutex_t stopLock;   // guards `stop`
    pthread_cond_t  wake;       // signalled when `stop` is set
    bool            stop;
    pthread_mutex_t lock;       // guards the fields from `ready` to `passUsWorst`
    osd_mix*        ready;      // the newest complete conversion: laid over frames, under `lock`
    unsigned        passes;     // conversions completed since the last log line
    int64_t         passUsSum, passUsWorst;    // CPU time they took

    // set before the thread starts, and not changed while it runs
    pthread_t       thread;
    int             fd;
    const uint8_t*  mem;        // the frame buffer, mapped as the menu program maps it
    size_t          mapLen;
    int             width, height;
    PIXEL_FORMAT_E  format;     // of the frames it is converted for
    osd_mix*        spare;      // the reader thread's: it converts into this one
} RepairOsd_t;

static int64_t repairOsd_cpuUs(void)
{
    struct timespec t;

    if( clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t) != 0 ) {
        return repairPump_nowUs();
    }
    return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

/* Wait `us` microseconds, or until told to stop. Returns true when told to stop. */
static bool repairOsd_rest(RepairOsd_t* osd, int64_t us)
{
    struct timespec until;
    bool stop;
    int ret = 0;

    clock_gettime(CLOCK_MONOTONIC, &until);
    until.tv_sec += (time_t)(us / 1000000);
    until.tv_nsec += (long)(us % 1000000) * 1000;
    if( until.tv_nsec >= 1000000000 ) {
        until.tv_sec++;
        until.tv_nsec -= 1000000000;
    }
    pthread_mutex_lock(&osd->stopLock);
    while( !osd->stop && ret == 0 ) {
        ret = pthread_cond_timedwait(&osd->wake, &osd->stopLock, &until);
    }
    stop = osd->stop;
    pthread_mutex_unlock(&osd->stopLock);

    return stop;
}

static void* repairOsd_proc(void* arg)
{
    RepairOsd_t* osd = (RepairOsd_t*)arg;
    int pitch = osd->width * 4;     // the menu program's rows: as long as the picture's

    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), REPAIR_OSD_NICE);

    for( ;; ) {
        int64_t began = repairPump_nowUs(), cpu = 0, rest;
        osd_mix* done;
        int row;

        osd_mix_begin(osd->spare);
        for( row = 0; row < osd->height; row += REPAIR_OSD_BAND ) {
            int count = osd->height - row < REPAIR_OSD_BAND ? osd->height - row : REPAIR_OSD_BAND;
            int64_t band = repairOsd_cpuUs();
            osd_mix_rows(osd->spare, osd->mem + (size_t)row * (size_t)pitch, pitch, row, count);
            band = repairOsd_cpuUs() - band;
            cpu += band;
            // rest so that this band took no more than REPAIR_OSD_DUTY percent of the time
            if( repairOsd_rest(osd, max(band * (100 - REPAIR_OSD_DUTY) / REPAIR_OSD_DUTY, REPAIR_OSD_REST)) ) {
                return NULL;
            }
        }
        osd_mix_end(osd->spare);

        pthread_mutex_lock(&osd->lock);
        done = osd->spare;
        osd->spare = osd->ready;    // the pump lays only `ready` over frames, under the lock
        osd->ready = done;
        osd->passes++;
        osd->passUsSum += cpu;
        if( cpu > osd->passUsWorst ) {
            osd->passUsWorst = cpu;
        }
        pthread_mutex_unlock(&osd->lock);

        rest = began + REPAIR_OSD_PASS * 1000 - repairPump_nowUs();
        if( repairOsd_rest(osd, max(rest, REPAIR_OSD_REST)) ) {
            return NULL;
        }
    }
}

/* Start reading the OSD for frames of this size and format. NULL (and a line in the log) if
   that cannot be done: frames then go out without it. */
static RepairOsd_t* repairOsd_start(int width, int height, PIXEL_FORMAT_E format)
{
    RepairOsd_t* osd = (RepairOsd_t*)calloc(1, sizeof(RepairOsd_t));
    struct fb_var_screeninfo var;
    struct fb_fix_screeninfo fix;
    pthread_condattr_t attr;
    long page = sysconf(_SC_PAGESIZE);
    void* mem;

    if( osd == NULL ) {
        LOGE("breakup repair: no OSD: out of memory; frames go out without it");
        return NULL;
    }
    osd->fd = open(REPAIR_OSD_DEV, O_RDONLY | O_CLOEXEC);
    if( osd->fd < 0 ) {
        LOGE("breakup repair: no OSD: cannot open " REPAIR_OSD_DEV " (%s); frames go out without it", strerror(errno));
        free(osd);
        return NULL;
    }
    memset(&var, 0, sizeof(var));
    memset(&fix, 0, sizeof(fix));
    if( ioctl(osd->fd, FBIOGET_VSCREENINFO, &var) != 0 || ioctl(osd->fd, FBIOGET_FSCREENINFO, &fix) != 0 ) {
        LOGE("breakup repair: no OSD: " REPAIR_OSD_DEV " does not tell its size (%s); frames go out without it", strerror(errno));
        goto fail;
    }
    LOGD("breakup repair: OSD frame buffer %ux%u (virtual %ux%u), %u bits per pixel, rows of %u bytes, %u bytes",
         var.xres, var.yres, var.xres_virtual, var.yres_virtual, var.bits_per_pixel, fix.line_length, fix.smem_len);
    if( var.bits_per_pixel != 32 || (uint64_t)fix.smem_len < (uint64_t)width * (uint64_t)height * 4 ) {
        LOGE("breakup repair: no OSD: the frame buffer does not hold a %dx%d picture of 32-bit pixels; frames go out without it",
             width, height);
        goto fail;
    }
    if( page <= 0 ) {
        page = 4096;
    }
    // as the menu program maps it (fb_open): its rows start at the start of this
    osd->mapLen = (size_t)fix.smem_len + (size_t)(fix.smem_start & (unsigned long)(page - 1));
    mem = mmap(NULL, osd->mapLen, PROT_READ, MAP_SHARED, osd->fd, 0);
    if( mem == MAP_FAILED ) {
        LOGE("breakup repair: no OSD: cannot map the frame buffer (%s); frames go out without it", strerror(errno));
        goto fail;
    }
    osd->mem = (const uint8_t*)mem;
    osd->width = width;
    osd->height = height;
    osd->format = format;
    osd->ready = osd_mix_create(width, height, format == MM_PIXEL_FORMAT_YVU_SEMIPLANAR_420 ? 1 : 0);
    osd->spare = osd_mix_create(width, height, format == MM_PIXEL_FORMAT_YVU_SEMIPLANAR_420 ? 1 : 0);
    if( osd->ready == NULL || osd->spare == NULL ) {
        LOGE("breakup repair: no OSD: not for a %dx%d picture, or out of memory; frames go out without it", width, height);
        goto fail;
    }
    pthread_mutex_init(&osd->lock, NULL);
    pthread_mutex_init(&osd->stopLock, NULL);
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);     // repairOsd_rest waits on this clock
    pthread_cond_init(&osd->wake, &attr);
    pthread_condattr_destroy(&attr);
    if( pthread_create(&osd->thread, NULL, repairOsd_proc, osd) != 0 ) {
        LOGE("breakup repair: no OSD: no thread for it; frames go out without it");
        pthread_cond_destroy(&osd->wake);
        pthread_mutex_destroy(&osd->stopLock);
        pthread_mutex_destroy(&osd->lock);
        goto fail;
    }
    LOGD("breakup repair: the OSD goes into the picture");
    return osd;

fail:
    if( osd->ready != NULL ) {
        osd_mix_destroy(osd->ready);
    }
    if( osd->spare != NULL ) {
        osd_mix_destroy(osd->spare);
    }
    if( osd->mem != NULL ) {
        munmap((void*)osd->mem, osd->mapLen);
    }
    close(osd->fd);
    free(osd);
    return NULL;
}

/* Stop the reader, wait for it, and let go of everything. */
static void repairOsd_stop(RepairOsd_t** osdp)
{
    RepairOsd_t* osd = *osdp;

    if( osd == NULL ) {
        return;
    }
    *osdp = NULL;
    pthread_mutex_lock(&osd->stopLock);
    osd->stop = true;
    pthread_cond_signal(&osd->wake);
    pthread_mutex_unlock(&osd->stopLock);
    pthread_join(osd->thread, NULL);    // it stops after the band it is converting

    pthread_cond_destroy(&osd->wake);
    pthread_mutex_destroy(&osd->stopLock);
    pthread_mutex_destroy(&osd->lock);
    osd_mix_destroy(osd->ready);
    osd_mix_destroy(osd->spare);
    munmap((void*)osd->mem, osd->mapLen);
    close(osd->fd);
    free(osd);
}

/* What the pump thread knows about the picture and about how the repair is doing. */
typedef struct
{
    bk_state*   state;
    uint8_t*    flags;          // per block: repaired in this frame (only kept for REPAIR_DEBUG_TINT)
    uint8_t*    pendingFlags;   // the same for the frame waiting in `pending`
    bool        tintNew;        // this frame has repaired blocks to tint, once it has served as the past
    bool        pendingTint;    // the frame waiting has them: pendingFlags says where
    bool        disabled;       // this picture cannot be repaired: frames pass through
    bool        restart;        // the frame before this one was not repaired: there is no past to compare with
    bool        noAddress;      // frames came without addresses, and the log says so
    bool        flushFailed;    // the cache flush was refused: no more OSD (what the CPU writes might not arrive whole)
    int         debug;
    unsigned    width, height;
    int         ionFd;
    bool        osdWanted;      // [vi] repair_osd
    RepairOsd_t* osd;           // reads the OSD for frames of this size; NULL: frames go out without it
    unsigned    osdFrames;      // since the last log line: frames the OSD was laid over,
    int         osdPixels;      // the pixels it covered in the last of them,
    int64_t     osdUsSum, osdUsWorst;  // and the time that took
    uint64_t    lastPts;
    int64_t     periodUs;       // time between two frames, smoothed; 0 until known
    int         gaps;           // frames in a row that came much later than periodUs says
    int         workLimit;      // blocks the repair may compare with the past, per frame
    int         over;           // goes up when a frame took too long, down when not
    uint64_t    pauseUntil;     // frames stamped before this pass through untouched
    bool        lastOverPeriod; // the frame before took longer than a whole frame period
    int         pauseSeconds;   // how long the next pause is
    unsigned    frames, repaired, passed, dropped, limited;     // since the last log line
    int64_t     usSum, usWorst;

    // The frame repaired last waits here until the next one has been repaired: it is that
    // one's past (see breakup.h), so it must not change, or go back to the input, before.
    // Then it goes to the encoders. This holds every frame back by one.
    bool        havePending;
    bool        pendingCached;  // the CPU has read or written it: its cache lines must go before it is sent
    bool        pendingOsd;     // the OSD has yet to be laid over it (once it is nobody's past)
    VIDEO_FRAME_INFO_S pending;
    int64_t     pendingSince;   // us
} RepairJob_t;

/*
 * Write a frame's cache lines out to memory and drop them. Capture buffers are mapped cached:
 * without this the encoder could miss part of a repair, and once the buffer has gone back to
 * the input, stale lines could be read in place of the next picture captured into it.
 */
static bool repairJob_flush(RepairJob_t* job, const VIDEO_FRAME_S* f)
{
    RepairIonRange_t luma, chroma;
    int err;

    luma.start = (long)f->mpVirAddr[0];
    luma.end = luma.start + (long)(f->mWidth * f->mHeight);
    chroma.start = (long)f->mpVirAddr[1];
    chroma.end = chroma.start + (long)(f->mWidth * f->mHeight / 2);
    if( ioctl(job->ionFd, REPAIR_ION_FLUSH_RANGE, &luma) == 0 && ioctl(job->ionFd, REPAIR_ION_FLUSH_RANGE, &chroma) == 0 ) {
        return true;
    }
    err = errno;    // before any line in the log, which may change it
    if( !job->disabled ) {
        LOGE("breakup repair: cache flush failed (%s), repair is off", strerror(err));
        job->disabled = true;
    }
    if( !job->flushFailed && job->osd != NULL ) {
        // no more OSD from here on (repairJob_osdPending): its reader can stop too
        LOGE("breakup repair: cache flush failed (%s), frames go out without the OSD", strerror(err));
        repairOsd_stop(&job->osd);
    }
    job->flushFailed = true;
    return false;
}

/*
 * Lay the OSD over the frame waiting in job->pending: once, and only once it can no longer be the
 * next frame's past (the repair compares with the past as it left it, and an OSD laid over it
 * would look like damage). After repairJob_tintPending, so that the OSD is on top. The frame
 * must then be flushed before it is sent (pendingCached). Returns the time this took, in us.
 *
 * Frames that come without addresses, or of another size or format than the reader was started
 * for, go out without the OSD, and so does everything once a cache flush has been refused.
 */
static int64_t repairJob_osdPending(RepairJob_t* job)
{
    VIDEO_FRAME_S* f = &job->pending.VFrame;
    RepairOsd_t* osd = job->osd;
    int64_t start, spent;
    int pixels;

    if( !job->pendingOsd ) {
        return 0;
    }
    job->pendingOsd = false;
    if( osd == NULL || job->flushFailed || f->mpVirAddr[0] == NULL || f->mpVirAddr[1] == NULL ||
        (int)f->mWidth != osd->width || (int)f->mHeight != osd->height || f->mPixelFormat != osd->format ) {
        return 0;
    }

    start = repairPump_nowUs();
    pthread_mutex_lock(&osd->lock);     // the reader swaps `ready` only under it
    pixels = osd_mix_pixels(osd->ready);
    if( pixels > 0 ) {
        osd_mix_apply(osd->ready, (uint8_t*)f->mpVirAddr[0], (int)f->mWidth, (uint8_t*)f->mpVirAddr[1], (int)f->mWidth);
    }
    pthread_mutex_unlock(&osd->lock);
    spent = repairPump_nowUs() - start;

    if( pixels > 0 ) {
        job->pendingCached = true;      // written by the CPU: its cache lines must go before it is sent
        job->osdFrames++;
        job->osdPixels = pixels;
        job->osdUsSum += spent;
        if( spent > job->osdUsWorst ) {
            job->osdUsWorst = spent;
        }
    }
    return spent;
}

/* Is this a picture the repair can work on? Called for the first frame and when the size changes. */
static void repairJob_setup(RepairJob_t* job, const VIDEO_FRAME_S* f)
{
    bool twoPlanes, knownRows;

    // The frame waiting is of the old size: nobody's past any more. It gets the OSD now, from
    // the reader for its size, which then makes way for one for the new size.
    repairJob_osdPending(job);
    repairOsd_stop(&job->osd);

    if( job->state != NULL ) {
        bk_destroy(job->state);
        job->state = NULL;
    }
    free(job->flags);
    free(job->pendingFlags);
    job->flags = job->pendingFlags = NULL;
    job->pendingTint = false;   // a frame of the old size: its flags no longer fit
    job->width = f->mWidth;
    job->height = f->mHeight;
    job->disabled = true;
    job->restart = true;
    job->periodUs = 0;
    job->gaps = job->over = 0;
    job->pauseUntil = 0;
    job->lastOverPeriod = false;

    LOGD("breakup repair: frame %ux%u format %d stride %u,%u at %p,%p (phys %x,%x) pts %llu",
         f->mWidth, f->mHeight, (int)f->mPixelFormat, f->mStride[0], f->mStride[1],
         f->mpVirAddr[0], f->mpVirAddr[1], f->mPhyAddr[0], f->mPhyAddr[1], (unsigned long long)f->mpts);

    twoPlanes = f->mPixelFormat == MM_PIXEL_FORMAT_YVU_SEMIPLANAR_420 || f->mPixelFormat == MM_PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    // Rows follow each other without gaps (1280 and 1920 need no padding). The vendor library
    // puts the size of the plane into mStride, not the length of a row; anything else is a
    // layout this code does not know.
    knownRows = f->mStride[0] == 0 || f->mStride[0] == f->mWidth || f->mStride[0] >= f->mWidth * f->mHeight;

    // The OSD goes over every frame sent, repaired or not (repair_debug=2 too), as long as the
    // CPU can write into the frames and flush them.
    if( job->osdWanted ) {
        if( !twoPlanes || !knownRows ) {
            LOGE("breakup repair: no OSD: a picture layout this code does not know; frames go out without it");
        }
        else if( job->ionFd < 0 ) {
            LOGE("breakup repair: no OSD: no " REPAIR_ION_DEV " for the cache flush; frames go out without it");
        }
        else if( !job->flushFailed ) {
            job->osd = repairOsd_start((int)f->mWidth, (int)f->mHeight, f->mPixelFormat);
        }
    }

    if( job->debug == REPAIR_DEBUG_IDLE ) {
        LOGW("breakup repair: repair_debug=%d, frames pass through the pump untouched", job->debug);
        return;
    }
    if( !twoPlanes ) {
        LOGE("breakup repair: not a two-plane 4:2:0 picture, frames pass through unrepaired");
        return;
    }
    if( !knownRows ) {
        LOGE("breakup repair: unknown row layout, frames pass through unrepaired");
        return;
    }
    if( job->ionFd < 0 ) {
        LOGE("breakup repair: no " REPAIR_ION_DEV ", frames pass through unrepaired");
        return;
    }
    job->state = bk_create((int)f->mWidth, (int)f->mHeight);
    if( job->state == NULL ) {
        LOGE("breakup repair: cannot handle this size, frames pass through unrepaired");
        return;
    }
    // the top and the bottom half of each frame at the same time, one on each core
    if( bk_set_threads(job->state, 2) != 0 ) {
        LOGW("breakup repair: on one core only");
    }
    if( job->debug == REPAIR_DEBUG_TINT ) {
        job->flags = malloc((size_t)(bk_rows(job->state) * bk_cols(job->state)));
        job->pendingFlags = malloc((size_t)(bk_rows(job->state) * bk_cols(job->state)));
        if( job->flags == NULL || job->pendingFlags == NULL ) {
            free(job->flags);
            free(job->pendingFlags);
            job->flags = job->pendingFlags = NULL;
        }
        LOGW("breakup repair: repair_debug=%d, repaired blocks are tinted", job->debug);
    }
    job->workLimit = bk_rows(job->state) * bk_cols(job->state) / 4;
    bk_set_work_limit(job->state, job->workLimit);
    job->disabled = false;
}

/* Frames arrive at their own rate, whatever record.conf says: measure it. */
static void repairJob_clock(RepairJob_t* job, uint64_t pts)
{
    int64_t step = (int64_t)(pts - job->lastPts);

    if( job->lastPts != 0 && step > 2000 && step < 200000 ) {
        if( job->periodUs == 0 ) {
            job->periodUs = step;
        }
        else if( step > job->periodUs * 4 ) {
            job->restart = true;    // frames are missing: the last picture is too old to compare with
            if( ++job->gaps >= 8 ) {
                job->periodUs = step;   // eight in a row: this is the rate, the first measure was off
                job->gaps = 0;
            }
        }
        else {
            job->gaps = 0;
            job->periodUs = (job->periodUs * 7 + step) / 8;
        }
    }
    else if( job->lastPts != 0 ) {
        job->restart = true;
    }
    job->lastPts = pts;
}

/*
 * REPAIR_DEBUG_TINT: give every repaired block of the frame waiting a colour cast, so it shows in
 * the recording. Only once that frame has served as the next one's past: the repair compares
 * with the past's colour, so a tint written earlier would look like damage.
 */
static void repairJob_tintPending(RepairJob_t* job)
{
    VIDEO_FRAME_S* f = &job->pending.VFrame;
    int rows, cols, r, c, y;

    if( !job->pendingTint ) {
        return;
    }
    job->pendingTint = false;
    job->pendingCached = true;      // written by the CPU: its cache lines must go before it is sent
    rows = bk_rows(job->state);
    cols = bk_cols(job->state);
    for( r = 0; r < rows; r++ ) {
        for( c = 0; c < cols; c++ ) {
            if( job->pendingFlags[r * cols + c] ) {
                // one block is 8 x 8 luma pixels: 4 rows of 4 colour pairs
                for( y = 0; y < 4; y++ ) {
                    memset((uint8_t*)f->mpVirAddr[1] + (size_t)(r * 4 + y) * f->mWidth + c * 8, 240, 8);
                }
            }
        }
    }
}

/*
 * Repair one frame in place, unless that is not possible or not affordable right now. Its past
 * is the frame waiting in job->pending, if that was repaired right before. `cached` tells
 * whether the CPU has touched this frame.
 */
static void repairJob_frame(RepairJob_t* job, VIDEO_FRAME_INFO_S* frame, bool* cached)
{
    VIDEO_FRAME_S* f = &frame->VFrame;
    const VIDEO_FRAME_S* past;
    int64_t start, spent, period, budget, osdUs = 0, whole;
    int blocks, flagged;
    bool comparing;

    *cached = false;
    job->tintNew = false;
    if( f->mWidth != job->width || f->mHeight != job->height ) {
        repairJob_setup(job, f);
    }
    repairJob_clock(job, f->mpts);
    job->frames++;

    if( job->disabled ) {
        job->passed++;
        job->restart = true;
        return;
    }
    if( f->mpVirAddr[0] == NULL || f->mpVirAddr[1] == NULL ) {
        if( !job->noAddress ) {
            LOGE("breakup repair: frames arrive without addresses, they pass through unrepaired");
            job->noAddress = true;
        }
        job->passed++;
        job->restart = true;
        return;
    }
    if( f->mpts < job->pauseUntil ) {
        job->passed++;
        job->restart = true;
        return;
    }
    past = job->havePending && !job->restart ? &job->pending.VFrame : NULL;   // with none, the library starts afresh
    job->restart = false;
    period = job->periodUs ? job->periodUs : 16667;
    if( job->periodUs ) {
        // a block is held for half a second at most, then shown as received
        int hold = (int)(500000 / job->periodUs);
        bk_set_max_hold(job->state, hold < 8 ? 8 : (hold > 60 ? 60 : hold));
    }

    // The frame waiting is not this one's past: it can have its tint and OSD at once.
    if( past == NULL ) {
        repairJob_tintPending(job);
        osdUs = repairJob_osdPending(job);
    }

    start = repairPump_nowUs();
    flagged = bk_process_nv(job->state, (uint8_t*)f->mpVirAddr[0], (int)f->mWidth, (uint8_t*)f->mpVirAddr[1], (int)f->mWidth,
                            past ? (const uint8_t*)past->mpVirAddr[0] : NULL, (int)f->mWidth,
                            past ? (const uint8_t*)past->mpVirAddr[1] : NULL, (int)f->mWidth, job->flags);
    *cached = true;
    job->tintNew = job->flags != NULL && flagged > 0;
    // The past has been read for the last time (and written when it was repaired): now it gets
    // its tint and OSD, and its cache lines go, before it is sent. This frame's go once the next
    // one has been repaired.
    if( past != NULL ) {
        repairJob_tintPending(job);
        osdUs = repairJob_osdPending(job);
        if( repairJob_flush(job, past) ) {
            job->pendingCached = false;
        }
    }
    // The OSD is not the repair's work: it is left out of the repair's share below, but counts
    // when a frame took longer than a whole frame period (the pump falls behind the input).
    spent = repairPump_nowUs() - start - (past != NULL ? osdUs : 0);
    whole = spent + osdUs;

    job->repaired += (unsigned)flagged;
    job->limited += bk_last_limited(job->state) ? 1 : 0;
    job->usSum += spent;
    if( spent > job->usWorst ) {
        job->usWorst = spent;
    }

    // The repair may use a share of the time between two frames. Most of a frame's cost is the
    // same for every frame; what varies is how many blocks are compared with the past, which a
    // badly damaged frame needs many of. So when a frame was over and that comparing was a real
    // part of it, the next frames compare fewer blocks (the rest are shown as received), down
    // to an eighth of the picture.
    //
    // Frames that are over again and again add up in `over`. Two in a row that took longer than
    // a whole frame period count heavily: the pump is falling behind the input. At 30 the
    // repair first gives up more of the comparing, if there is any left to give up, and only
    // then stops for a while.
    if( job->periodUs == 0 || job->gaps > 0 ) {
        return;     // the frame rate is not known yet, or in doubt: nothing to judge against
    }
    budget = period * REPAIR_SHARE / 100;
    blocks = bk_rows(job->state) * bk_cols(job->state);
    comparing = bk_last_work(job->state) * 2 >= job->workLimit;
    if( spent > budget || whole > period ) {
        job->over += (whole > period && job->lastOverPeriod) ? 10 : 2;
        if( spent > budget && job->workLimit > blocks / 8 && comparing ) {
            job->workLimit = job->workLimit / 2 > blocks / 8 ? job->workLimit / 2 : blocks / 8;
            bk_set_work_limit(job->state, job->workLimit);
        }
    }
    else {
        if( job->over > 0 ) {
            job->over--;
        }
        if( bk_last_limited(job->state) && spent < budget * 3 / 4 && job->workLimit < blocks ) {
            job->workLimit += job->workLimit / 4 + 1;
            bk_set_work_limit(job->state, job->workLimit);
        }
    }
    job->lastOverPeriod = whole > period;

    if( job->over >= 30 && comparing && job->workLimit > blocks / 32 ) {
        job->workLimit = job->workLimit / 2 > blocks / 32 ? job->workLimit / 2 : blocks / 32;
        bk_set_work_limit(job->state, job->workLimit);
        job->over = 15;
    }
    else if( job->over >= 30 ) {
        LOGW("breakup repair: too slow (%d us for a frame every %d us, %d of them for the OSD), off for %d s",
             (int)whole, (int)period, (int)osdUs, job->pauseSeconds);
        job->pauseUntil = f->mpts + (uint64_t)job->pauseSeconds * 1000000;
        job->pauseSeconds = job->pauseSeconds * 2 > REPAIR_PAUSE_MAX ? REPAIR_PAUSE_MAX : job->pauseSeconds * 2;
        job->over = 0;
    }
}

static void repairJob_log(RepairJob_t* job)
{
    unsigned done = job->frames - job->passed;

    LOGD("breakup repair: %u frames (one every %d us), %u passed through, %u not sent; %u blocks repaired; "
         "%d us per frame, worst %d us; %u frames cut short, limit %d blocks",
         job->frames, (int)job->periodUs, job->passed, job->dropped, job->repaired,
         done ? (int)(job->usSum / done) : 0, (int)job->usWorst, job->limited, job->workLimit);
    if( job->osd != NULL ) {
        unsigned passes;
        int64_t passSum, passWorst;

        pthread_mutex_lock(&job->osd->lock);
        passes = job->osd->passes;
        passSum = job->osd->passUsSum;
        passWorst = job->osd->passUsWorst;
        job->osd->passes = 0;
        job->osd->passUsSum = job->osd->passUsWorst = 0;
        pthread_mutex_unlock(&job->osd->lock);
        if( passes != 0 ) {
            passSum /= passes;
        }
        LOGD("breakup repair: OSD over %u frames, %d pixels; %d us per frame, worst %d us; "
             "%u reads of the frame buffer, %d.%d ms each, worst %d.%d ms",
             job->osdFrames, job->osdPixels, job->osdFrames ? (int)(job->osdUsSum / job->osdFrames) : 0, (int)job->osdUsWorst,
             passes, (int)(passSum / 1000), (int)(passSum % 1000 / 100), (int)(passWorst / 1000), (int)(passWorst % 1000 / 100));
    }
    job->osdFrames = 0;
    job->osdUsSum = job->osdUsWorst = 0;
    if( job->passed == 0 ) {
        job->pauseSeconds = REPAIR_PAUSE;   // a good stretch: the next pause, if any, is short again
    }
    job->frames = job->repaired = job->passed = job->dropped = job->limited = 0;
    job->usSum = job->usWorst = 0;
}

/* Send a frame to every encoder that takes one now; if none does, it goes back to the input. */
static void repairPump_send(VIDEO_FRAME_INFO_S* frame)
{
    RepairHeld_t* slot = NULL;
    VENC_CHN sinks[REPAIR_MAX_SINKS];
    unsigned out = 0;
    int nbSinks, i;

    // Note the frame as out at every encoder before sending: an encoder may hand it back
    // (repairPump_frameBack, on its own thread) before AW_MPI_VENC_SendFrame even returns.
    pthread_mutex_lock(&repairPump.sendLock);
    pthread_mutex_lock(&repairPump.lock);
    nbSinks = repairPump_takers(sinks, &out);
    for( i = 0; i < REPAIR_MAX_SINKS; i++ ) {
        if( repairPump.sinks[i].used && !repairPump.sinks[i].closed && !(out & (1u << i)) ) {
            repairPump.sinks[i].missed++;
        }
    }
    for( i = 0; i < REPAIR_MAX_HELD; i++ ) {
        if( !repairPump.held[i].used ) {
            slot = &repairPump.held[i];
            break;
        }
    }
    if( slot != NULL ) {
        slot->frame = *frame;
        slot->out = out;
        slot->late = false;
        slot->since = repairPump_nowUs() / 1000;
        slot->used = true;      // with nobody to take it, the next repairPump_giveBack returns it
    }
    pthread_mutex_unlock(&repairPump.lock);

    if( slot == NULL ) {    // cannot happen: there are more slots than input buffers
        AW_MPI_VI_ReleaseFrame(repairPump.viDev, repairPump.viChn, frame);
        nbSinks = 0;
    }
    for( i = 0; i < nbSinks; i++ ) {
        if( AW_MPI_VENC_SendFrame(sinks[i], frame, 0) != SUCCESS ) {
            repairPump_frameBack(sinks[i], frame);     // it will not hand back what it did not take
        }
    }
    pthread_mutex_unlock(&repairPump.sendLock);
}

/* The frame waiting in job->pending goes to the encoders, out of the CPU cache first. */
static void repairPump_sendPending(RepairJob_t* job)
{
    if( !job->havePending ) {
        return;
    }
    job->havePending = false;
    repairJob_tintPending(job);
    repairJob_osdPending(job);
    if( job->pendingCached ) {
        repairJob_flush(job, &job->pending.VFrame);
        job->pendingCached = false;
    }
    repairPump_send(&job->pending);
}

static void* repairPump_proc(void *arg)
{
    VIDEO_FRAME_INFO_S frame;
    RepairJob_t job;
    int i;

    (void)arg;
    LOGD("repair pump: dev[%d] chn[%d]", repairPump.viDev, repairPump.viChn);

    memset(&job, 0, sizeof(job));
    job.pauseSeconds = REPAIR_PAUSE;
    job.debug = repairPump.debug;
    job.osdWanted = repairPump.osd;
    job.restart = true;
    job.ionFd = open(REPAIR_ION_DEV, O_RDONLY | O_CLOEXEC);

    while( !repairPump_exiting() ) {
        VENC_CHN sinks[REPAIR_MAX_SINKS];
        unsigned out = 0;
        bool cached;
        int nbSinks;

        // While frames are out, look again soon: one that has come back must return to the
        // input, which has few buffers. (A timeout here is silent.)
        int stillOut = repairPump_giveBack(false);
        if( AW_MPI_VI_GetFrame(repairPump.viDev, repairPump.viChn, &frame, stillOut || job.havePending ? 20 : 200) != SUCCESS ) {
            // No new frame for a while: the one waiting goes out after all, and the next starts afresh.
            if( job.havePending && repairPump_nowUs() - job.pendingSince > REPAIR_PENDING_MAX * 1000 ) {
                repairPump_sendPending(&job);
                job.restart = true;
            }
            continue;
        }
        repairPump_giveBack(false);

        pthread_mutex_lock(&repairPump.lock);
        nbSinks = repairPump_takers(sinks, &out);
        pthread_mutex_unlock(&repairPump.lock);
        if( nbSinks == 0 ) {
            // every encoder is behind: nobody would take this frame, so it is not worth repairing.
            // The frame waiting stays: it goes out with the next frame an encoder takes (or after
            // REPAIR_PENDING_MAX), but is no longer the one right before the next.
            AW_MPI_VI_ReleaseFrame(repairPump.viDev, repairPump.viChn, &frame);
            job.dropped++;
            job.restart = true;
            if( job.havePending && repairPump_nowUs() - job.pendingSince > REPAIR_PENDING_MAX * 1000 ) {
                repairPump_sendPending(&job);
            }
            continue;
        }

        repairJob_frame(&job, &frame, &cached);
        if( job.frames >= REPAIR_LOG_FRAMES ) {
            repairJob_log(&job);
            for( i = 0; i < REPAIR_MAX_SINKS; i++ ) {
                unsigned missed;
                VENC_CHN chn;
                pthread_mutex_lock(&repairPump.lock);
                missed = repairPump.sinks[i].used ? repairPump.sinks[i].missed : 0;
                chn = repairPump.sinks[i].chn;
                repairPump.sinks[i].missed = 0;
                pthread_mutex_unlock(&repairPump.lock);
                if( missed != 0 ) {
                    LOGW("breakup repair: encoder %d was behind and missed %u frames", chn, missed);
                }
            }
        }

        // The frame waiting has served as this one's past: now it can go. This one waits instead.
        repairPump_sendPending(&job);
        job.pending = frame;
        job.pendingCached = cached;
        job.pendingOsd = true;
        job.pendingSince = repairPump_nowUs();
        job.havePending = true;
        if( job.tintNew ) {     // its flags wait with it; the other array is free for the next frame
            uint8_t* t = job.flags;
            job.flags = job.pendingFlags;
            job.pendingFlags = t;
            job.pendingTint = true;
        }
    }

    // every encoder has been stopped and emptied by now (repairPump_detach): this only returns it
    repairPump_sendPending(&job);
    repairPump_giveBack(true);
    repairOsd_stop(&job.osd);

    if( job.state != NULL ) {
        bk_destroy(job.state);
    }
    free(job.flags);
    free(job.pendingFlags);
    if( job.ionFd >= 0 ) {
        close(job.ionFd);
    }
    LOGD("repair pump exit");

    return NULL;
}

/* Should an encoder that is about to be set up go through the pump? The first one decides. */
static bool repairPump_wanted(bool asked)
{
    bool wanted;

    pthread_mutex_lock(&repairPump.lock);
    wanted = repairPump.nbSinks > 0 ? true : (vi2venc_nbDirect > 0 ? false : asked);
    pthread_mutex_unlock(&repairPump.lock);
    if( wanted != asked ) {
        // Off here means without the OSD, too: record.conf asks for the repair, so the menu
        // program has the FPGA leave the OSD out of the picture, and only the pump lays it over.
        LOGW("breakup repair: %s, like the encoder already running%s", wanted ? "on" : "off",
             wanted ? "" : " (and the picture has no OSD)");
    }

    return wanted;
}

/* Is the pump already feeding an encoder from this input device? */
static bool repairPump_feeds(VI_DEV viDev)
{
    bool feeds;

    pthread_mutex_lock(&repairPump.lock);
    feeds = repairPump.nbSinks > 0 && repairPump.viDev == viDev;
    pthread_mutex_unlock(&repairPump.lock);

    return feeds;
}

/* Feed vv's encoder from the pump, starting the pump if this is its first encoder. */
static ERRORTYPE repairPump_attach(Vi2Venc_t* vv)
{
    ERRORTYPE ret = FAILURE;
    VI_CHN chn;
    int i;

    pthread_mutex_lock(&repairPump.sendLock);
    pthread_mutex_lock(&repairPump.lock);
    for( i = 0; i < REPAIR_MAX_SINKS; i++ ) {
        if( !repairPump.sinks[i].used ) {
            repairPump.sinks[i].chn = vv->veChn;
            repairPump.sinks[i].closed = false;
            repairPump.sinks[i].missed = 0;
            repairPump.sinks[i].used = true;
            repairPump.nbSinks++;
            vv->repairAttached = true;
            ret = SUCCESS;
            break;
        }
    }
    pthread_mutex_unlock(&repairPump.lock);
    pthread_mutex_unlock(&repairPump.sendLock);

    if( ret != SUCCESS || repairPump.running ) {
        if( ret == SUCCESS && vv->viParams.repairDebug != repairPump.debug ) {
            LOGW("breakup repair: repair_debug=%d ignored, the pump runs with %d until all encoders have stopped",
                 vv->viParams.repairDebug, repairPump.debug);
        }
        if( ret == SUCCESS && vv->viParams.repairOsd != repairPump.osd ) {
            LOGW("breakup repair: repair_osd=%d ignored, the pump runs with %d until all encoders have stopped",
                 vv->viParams.repairOsd ? 1 : 0, repairPump.osd ? 1 : 0);
        }
        return ret;
    }

    // the first encoder: start the pump (only the main thread starts and stops it)
    repairPump.viDev = vv->viDev;
    repairPump.viChn = MM_INVALID_CHN;
    repairPump.bExit = false;
    repairPump.debug = vv->viParams.repairDebug;
    repairPump.osd = vv->viParams.repairOsd;
    for( chn = 0; chn < VIU_MAX_CHN_NUM; chn++ ) {
        if( AW_MPI_VI_CreateVirChn(repairPump.viDev, chn, NULL) == SUCCESS ) {
            repairPump.viChn = chn;
            break;
        }
    }
    if( repairPump.viChn == MM_INVALID_CHN ) {
        ret = FAILURE;
    }
    else if( AW_MPI_VI_EnableVirChn(repairPump.viDev, repairPump.viChn) != SUCCESS ) {
        AW_MPI_VI_DestoryVirChn(repairPump.viDev, repairPump.viChn);
        ret = FAILURE;
    }
    else if( pthread_create(&repairPump.thread, NULL, repairPump_proc, NULL) != 0 ) {
        AW_MPI_VI_DisableVirChn(repairPump.viDev, repairPump.viChn);
        AW_MPI_VI_DestoryVirChn(repairPump.viDev, repairPump.viChn);
        ret = FAILURE;
    }
    else {
        repairPump.running = true;
    }

    if( ret != SUCCESS ) {
        pthread_mutex_lock(&repairPump.lock);
        repairPump.sinks[i].used = false;
        repairPump.nbSinks--;
        repairPump.viChn = MM_INVALID_CHN;
        vv->repairAttached = false;
        pthread_mutex_unlock(&repairPump.lock);
    }

    return ret;
}

/*
 * Stop feeding vv's encoder, empty it, and stop the pump when no encoder is left. The encoder
 * must still exist: it hands back the frames it holds while it is being reset.
 */
static void repairPump_detach(Vi2Venc_t* vv)
{
    bool last;
    int i, sink = -1;

    if( !vv->repairAttached ) {
        return;
    }
    vv->repairAttached = false;

    // no more frames for it; taking sendLock waits for a frame that is being sent right now
    pthread_mutex_lock(&repairPump.sendLock);
    pthread_mutex_lock(&repairPump.lock);
    for( i = 0; i < REPAIR_MAX_SINKS; i++ ) {
        if( repairPump.sinks[i].used && repairPump.sinks[i].chn == vv->veChn ) {
            repairPump.sinks[i].closed = true;
            sink = i;
            break;
        }
    }
    pthread_mutex_unlock(&repairPump.lock);
    pthread_mutex_unlock(&repairPump.sendLock);

    // the encoder returns what it holds (through the callback) while it stops and resets
    AW_MPI_VENC_StopRecvPic(vv->veChn);
    AW_MPI_VENC_ResetChn(vv->veChn);

    pthread_mutex_lock(&repairPump.lock);
    if( sink >= 0 ) {
        for( i = 0; i < REPAIR_MAX_HELD; i++ ) {
            repairPump.held[i].out &= ~(1u << sink);    // after the reset it holds nothing
        }
        repairPump.sinks[sink].used = false;
        repairPump.nbSinks--;
    }
    last = repairPump.running && repairPump.nbSinks == 0;
    if( last ) {
        repairPump.bExit = true;
    }
    pthread_mutex_unlock(&repairPump.lock);

    if( last ) {
        pthread_join(repairPump.thread, NULL);  // it gives every frame back to the input on its way out
        AW_MPI_VI_DisableVirChn(repairPump.viDev, repairPump.viChn);
        AW_MPI_VI_DestoryVirChn(repairPump.viDev, repairPump.viChn);
        repairPump.running = false;
        repairPump.viChn = MM_INVALID_CHN;
    }
}

static ERRORTYPE MPPCallbackWrapper(void *cookie, MPP_CHN_S *pChn, MPP_EVENT_TYPE event, void *pEventData)
{
    (void)cookie;

    if( event != MPP_EVENT_RELEASE_VIDEO_BUFFER ) {     // comes once per frame when the repair pump feeds the encoder
        LOGD("MPPCallbackWrapper: %d\n", event);
    }

    if(MOD_ID_VENC == pChn->mModId)
    {
        switch(event)
        {
            case MPP_EVENT_RELEASE_VIDEO_BUFFER:
            {
                // only an encoder fed by the repair pump is handed frames to give back
                if( pEventData != NULL ) {
                    repairPump_frameBack(pChn->mChnId, (VIDEO_FRAME_INFO_S*)pEventData);
                }
                break;
            }
            default:
            {
                break;
            }
        }
    }

    return SUCCESS;
}

static ERRORTYPE vi2venc_initSys0(void)
{
    ERRORTYPE ret;

    MPP_SYS_CONF_S mSysConf;
    memset(&mSysConf, 0, sizeof(MPP_SYS_CONF_S));
    mSysConf.nAlignWidth = 32;

    AW_MPI_SYS_SetConf(&mSysConf);
    ret = AW_MPI_SYS_Init();

    LOGE("sys init: ret=%x", ret);

#if(0)
    if( ret == SUCCESS ) {
        //AW_MPI_VI_SetVIFreq(0,480000000);
        ret = AW_MPI_VENC_SetVEFreq(MM_INVALID_CHN, 632);
        LOGD("set vefreq %dMHz, ret=%d", 632, ret);
    }
#endif

    return ret;
}

Vi2Venc_t* vi2venc_initSys(CB_onFrame onFrame, void* context)
{
    Vi2Venc_t* vv = (Vi2Venc_t*)malloc( sizeof(Vi2Venc_t) );

    if( vv == NULL ) {
        LOGE("sys init: out of memory");
        return NULL;
    }

    memset( vv, 0, sizeof(Vi2Venc_t) );

    if( vi2venc_initSys0() != SUCCESS ) {
        free( vv );
        return NULL;
    }

    vv->cbOnFrame = onFrame;
    vv->contextOfOnFrame = context;
    vv->bExit = false;
    vv->viDev = MM_INVALID_DEV;
    vv->viChn = MM_INVALID_CHN;
    vv->veChn = MM_INVALID_CHN;
    vv->ispDev = MM_INVALID_DEV;

#if(VENC_spsppsPATCH)
    vv->spsppsBuff = malloc(VENC_spsppsLEN);
#endif

    return vv;
}

void vi2venc_deinitSys(Vi2Venc_t* vv)
{
    LOGD("begin");

    /* exit mpp systerm */
    AW_MPI_SYS_Exit();

    if( vv->spsppsBuff != NULL ) {
        free(vv->spsppsBuff);
    }

    free(vv);

    LOGD("done");
}

ERRORTYPE vi2venc_getSpsPpsInfo(Vi2Venc_t* vv, VencSpspps_t* spsppsInfo, bool patch)
{
    int ret = -1;
    VENC_CHN mVeChn = vv->veChn;
    PAYLOAD_TYPE_E codecType = vv->veParams.codecType;
    VencHeaderData veHeader = { NULL, 0 };
    int nLength = 0;
    uint8_t* spsppsData = vv->spsppsBuff;

    if(PT_H264 == codecType) {
        ret = AW_MPI_VENC_GetH264SpsPpsInfo(mVeChn, &veHeader);
        if( ret == SUCCESS ) {
            //LOGD("h264sps: %d, %p", veHeader.nLength, veHeader.pBuffer);
#if(VENC_spsppsPATCH)
            if ( patch ) {
                nLength = max(veHeader.nLength*2, VENC_spsppsLEN);

                memset(spsppsData, 0, nLength);
                memcpy(spsppsData, veHeader.pBuffer, veHeader.nLength);
                nLength = H264_Modify_SPS(spsppsData, veHeader.nLength-1, vv->veParams.fps);
                if( nLength < 0 ) {
                    nLength = veHeader.nLength;
                    spsppsData = veHeader.pBuffer;
                }
            } else
#endif
            {
                nLength = veHeader.nLength;
                spsppsData = veHeader.pBuffer;
            }
        }
    } else if(PT_H265 == codecType) {
        ret = AW_MPI_VENC_GetH265SpsPpsInfo(mVeChn, &veHeader);
        if( ret == SUCCESS ) {
#if(VENC_spsppsPATCH)
            if ( patch ) {
                nLength = max(veHeader.nLength*2, VENC_spsppsLEN);

                memset(spsppsData, 0, nLength);
                memcpy(spsppsData, veHeader.pBuffer, veHeader.nLength);
                nLength = H265_Modify_SPS(spsppsData, veHeader.nLength, vv->veParams.fps);
                if( nLength < 0 ) {
                    nLength = veHeader.nLength;
                    spsppsData = veHeader.pBuffer;
                }
            } else
#endif
            {
                nLength = veHeader.nLength;
                spsppsData = veHeader.pBuffer;
            }
        }
    }

    spsppsInfo->nLength = nLength;
    spsppsInfo->pBuffer = spsppsData;

    return ret;
}

char* vi2venc_getRcModeName(VencRateControlMode_e rcMode)
{
    if ( (rcMode < VENC_rcCBR) || (rcMode > VENC_rcQPMAP) ) {
        return "";
    }

    char* rcModeName[] = VE_rcModeNAME;
    return rcModeName[rcMode];
}

char* vi2venc_getProfileName(VencProfile_e profile, bool h265)
{
    if ( (profile < VENC_profileBASELINE) || (profile > VENC_profileSVC) ) {
        return "";
    }

    if( h265 ) {
        char* profileName[] = VE_h265profileNAME;
        return profileName[profile];
    }

    char* profileName[] = VE_h264profileNAME;
    return profileName[profile];
}

static ERRORTYPE vi2venc_configVencChnAttr(ViParams_t* viParams, VencParams_t* veParams, VENC_CHN_ATTR_S* veChnAttr)
{
    memset(veChnAttr, 0, sizeof(VENC_CHN_ATTR_S));

    veChnAttr->VeAttr.Type = veParams->codecType;
    veChnAttr->VeAttr.MaxKeyInterval = veParams->maxKeyItl;
    veChnAttr->VeAttr.SrcPicWidth  = viParams->width;
    veChnAttr->VeAttr.SrcPicHeight = viParams->height;
    veChnAttr->VeAttr.PixelFormat = veParams->picFormat;
    veChnAttr->VeAttr.Field = VIDEO_FIELD_FRAME;

    if (PT_H264 == veChnAttr->VeAttr.Type)
    {
        veChnAttr->VeAttr.AttrH264e.bByFrame = TRUE;
        veChnAttr->VeAttr.AttrH264e.Profile = veParams->veAttr.mAttrH264.mProfile;// 2;//0:base 1:main 2:high
        veChnAttr->VeAttr.AttrH264e.PicWidth  = veParams->width;
        veChnAttr->VeAttr.AttrH264e.PicHeight = veParams->height;
        switch (veParams->rcMode)
        {
        case VENC_rcVBR:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H264VBR;
            veChnAttr->RcAttr.mAttrH264Vbr.mSrcFrmRate = veParams->fps;
            veChnAttr->RcAttr.mAttrH264Vbr.mMinQp = veParams->rcAttr.mAttrH264Vbr.mMinQp;//10;
            veChnAttr->RcAttr.mAttrH264Vbr.mMaxQp = veParams->rcAttr.mAttrH264Vbr.mMaxQp;//52;
            veChnAttr->RcAttr.mAttrH264Vbr.mMaxBitRate = veParams->rcAttr.mAttrH264Vbr.mMaxBitRate;
            break;
        case VENC_rcFIXQP:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H264FIXQP;
            veChnAttr->RcAttr.mAttrH264FixQp.mSrcFrmRate = veParams->fps;
            veChnAttr->RcAttr.mAttrH264FixQp.mIQp = veParams->rcAttr.mAttrH264FixQp.mIQp;//28;
            veChnAttr->RcAttr.mAttrH264FixQp.mPQp = veParams->rcAttr.mAttrH264FixQp.mPQp;//28;
            break;
        case VENC_rcQPMAP:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H264QPMAP;
            break;
        default:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H264CBR;
            veChnAttr->RcAttr.mAttrH264Cbr.mSrcFrmRate = veParams->fps;
            veChnAttr->RcAttr.mAttrH264Cbr.mBitRate = veParams->bps;
            break;
        }
        if (veParams->fastEnc)
        {
            veChnAttr->VeAttr.AttrH264e.FastEncFlag = TRUE;
        }
    }
    else if (PT_H265 == veChnAttr->VeAttr.Type)
    {
        veChnAttr->VeAttr.AttrH265e.mbByFrame = TRUE;
        veChnAttr->VeAttr.AttrH265e.mProfile = veParams->veAttr.mAttrH265.mProfile;//0;//0:main 1:main10 2:sti11
        veChnAttr->VeAttr.AttrH265e.mPicWidth = veParams->width;
        veChnAttr->VeAttr.AttrH265e.mPicHeight = veParams->height;
        veChnAttr->RcAttr.mAttrH265Cbr.mBitRate = veParams->bps;
        switch (veParams->rcMode)
        {
        case VENC_rcVBR:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H265VBR;
            veChnAttr->RcAttr.mAttrH265Vbr.mSrcFrmRate = veParams->fps;
            veChnAttr->RcAttr.mAttrH265Vbr.mMinQp = veParams->rcAttr.mAttrH265Vbr.mMinQp;//10;
            veChnAttr->RcAttr.mAttrH265Vbr.mMaxQp = veParams->rcAttr.mAttrH265Vbr.mMaxQp;//52;
            veChnAttr->RcAttr.mAttrH265Vbr.mMaxBitRate = veParams->rcAttr.mAttrH265Vbr.mMaxBitRate;
            break;
        case VENC_rcFIXQP:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H265FIXQP;
            veChnAttr->RcAttr.mAttrH265FixQp.mSrcFrmRate = veParams->fps;
            veChnAttr->RcAttr.mAttrH265FixQp.mIQp = veParams->rcAttr.mAttrH265FixQp.mIQp;//28;
            veChnAttr->RcAttr.mAttrH265FixQp.mPQp = veParams->rcAttr.mAttrH265FixQp.mPQp;//28;
            break;
        case VENC_rcQPMAP:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H265QPMAP;
            break;
        default:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_H265CBR;
            veChnAttr->RcAttr.mAttrH265Cbr.mSrcFrmRate = veParams->fps;
            veChnAttr->RcAttr.mAttrH265Cbr.mBitRate = veParams->bps;
            break;
        }
        if (veParams->fastEnc)
        {
            veChnAttr->VeAttr.AttrH265e.mFastEncFlag = TRUE;
        }
    }
    else if (PT_MJPEG == veChnAttr->VeAttr.Type)
    {
        veChnAttr->VeAttr.AttrMjpeg.mbByFrame = TRUE;
        veChnAttr->VeAttr.AttrMjpeg.mPicWidth = veParams->width;
        veChnAttr->VeAttr.AttrMjpeg.mPicHeight = veParams->height;
        switch (veParams->rcMode)
        {
        case VENC_rcFIXQP:
        case VENC_rcQPMAP:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_MJPEGFIXQP;
        default:
            veChnAttr->RcAttr.mRcMode = VENC_RC_MODE_MJPEGCBR;
            break;
        }
        veChnAttr->RcAttr.mAttrMjpegeCbr.mBitRate = veParams->bps;
    }

    LOGD("venc ste Rcmode=%d", veChnAttr->RcAttr.mRcMode);

    return SUCCESS;
}

static ERRORTYPE vi2venc_createVencChn(Vi2Venc_t* vv, ViParams_t* viParams, VencParams_t* veParams)
{
    ERRORTYPE ret;
    BOOL nSuccessFlag = FALSE;
    VENC_CHN_ATTR_S mVencChnAttr;
    VENC_CHN mVeChn;

    vi2venc_configVencChnAttr(viParams, veParams, &mVencChnAttr);
    mVeChn = 0;
    while (mVeChn < VENC_MAX_CHN_NUM)
    {
        ret = AW_MPI_VENC_CreateChn(mVeChn, &mVencChnAttr);
        if (SUCCESS == ret)
        {
            nSuccessFlag = TRUE;
            LOGD("create venc channel[%d] success!", mVeChn);
            break;
        }
        else if (ERR_VENC_EXIST == ret)
        {
            LOGD("venc channel[%d] is exist, find next!", mVeChn);
            mVeChn++;
        }
        else
        {
            LOGD("create venc channel[%d] ret[0x%x], find next!", mVeChn, ret);
            mVeChn++;
        }
    }

    if (nSuccessFlag == FALSE)
    {
        mVeChn = MM_INVALID_CHN;
        LOGE("fatal error! create venc channel fail!");
        return FAILURE;
    }
    else
    {
        VENC_FRAME_RATE_S stFrameRate;
        stFrameRate.SrcFrmRate = viParams->fps;
        stFrameRate.DstFrmRate = veParams->fps;

        LOGD("set venc framerate:%d", stFrameRate.DstFrmRate);
        AW_MPI_VENC_SetFrameRate(mVeChn, &stFrameRate);

#if( !VENC_spsppsPATCH )
        if(PT_H265 == mVencChnAttr.VeAttr.Type) {
            VENC_PARAM_H265_TIMING_S timing = { 0 };
            ret = AW_MPI_VENC_GetH265Timing(mVeChn, &timing);
            if( ret == SUCCESS ) {
                timing.timing_info_present_flag = 1;
                timing.num_units_in_tick = 1;
                timing.time_scale = veParams->fps << 1;
                timing.num_ticks_poc_diff_one = 1;

                ret = AW_MPI_VENC_SetH265Timing(mVeChn, &timing);
                if( ret == SUCCESS ) {
                    LOGD("h265 timing");
                    LOGD("timing_info_present_flag=%d", timing.timing_info_present_flag);
                    LOGD("num_units_in_tick=%d", timing.num_units_in_tick);
                    LOGD("time_scale=%d", timing.time_scale);
                    LOGD("num_ticks_poc_diff_one=%d", timing.num_ticks_poc_diff_one);
                }
            }
            else if ( ret == ERR_VENC_NOT_SUPPORT ) {
                LOGE("require h265 timing not support", ret);
            }
            else {
                LOGE("require h265 timing failed %x", ret);
            }
        }
        else if (PT_H264 == mVencChnAttr.VeAttr.Type) {
            VENC_PARAM_H264_VUI_S vui;
            memset(&vui, 0, sizeof(vui));

            ret = AW_MPI_VENC_GetH264Vui(mVeChn, &vui);
            if( ret == SUCCESS ) {
                VENC_PARAM_VUI_H264_TIME_INFO_S timing;

                timing.timing_info_present_flag = 1;
                timing.num_units_in_tick = 1;
                timing.time_scale = veParams->fps << 1;
                timing.fixed_frame_rate_flag = 1;

                vui.VuiTimeInfo = timing;
                ret = AW_MPI_VENC_SetH264Vui(mVeChn, &vui);
                if( ret == SUCCESS ) {
                    LOGD("h264 timing");
                    LOGD("timing_info_present_flag=%d", timing.timing_info_present_flag);
                    LOGD("num_units_in_tick=%d", timing.num_units_in_tick);
                    LOGD("time_scale=%d", timing.time_scale);
                    LOGD("fixed_frame_rate_flag=%d", timing.fixed_frame_rate_flag);
                }
            }
            else if ( ret == ERR_VENC_NOT_SUPPORT ) {
                LOGE("require h264 timing not support", ret);
            }
            else {
                LOGE("require h264 timing failed %x", ret);
            }
        }
#endif

        MPPCallbackInfo cbInfo;
        cbInfo.cookie = (void*)vv;
        cbInfo.callback = (MPPCallbackFuncType)&MPPCallbackWrapper;
        AW_MPI_VENC_RegisterCallback(mVeChn, &cbInfo);

        if ( ((PT_H264 == mVencChnAttr.VeAttr.Type) || (PT_H265 == mVencChnAttr.VeAttr.Type))
            && ((VENC_RC_MODE_H264QPMAP == mVencChnAttr.RcAttr.mRcMode) || (VENC_RC_MODE_H265QPMAP == mVencChnAttr.RcAttr.mRcMode))
           )
        {
            LOGE("fatal error! not support qpmap currently!");
            /*
            unsigned int width, heigth;
            int num;
            VENC_PARAM_H264_QPMAP_S QpMap;

            width = mVencChnAttr.VeAttr.AttrH264e.PicWidth;
            heigth = mVencChnAttr.VeAttr.AttrH264e.PicHeight;
            num = (ALIGN(width, 16) >> 4) * (ALIGN(heigth, 16) >> 4);

            QpMap.num = num;
            QpMap.p_info = (VENC_QPMAP_BLOCK_QP_INFO *)malloc(sizeof(VENC_QPMAP_BLOCK_QP_INFO) * num);
            if (QpMap.p_info == NULL)
            {
                LOGE("QPmap buffer malloc fail!!");
            }
            else
            {
                int i;
                for (i = 0; i < num / 2; i++)
                {
                    QpMap.p_info[i].mb_en = 1;
                    QpMap.p_info[i].mb_skip_flag = 0;
                    QpMap.p_info[i].mb_qp = 10;
                }
                for (; i < num; i++)
                {
                    QpMap.p_info[i].mb_en = 1;
                    QpMap.p_info[i].mb_skip_flag = 0;
                    QpMap.p_info[i].mb_qp = 42;
                }

                LOGD("set QPMAP");
                AW_MPI_VENC_SetH264QPMAP(mVeChn, (const VENC_PARAM_H264_QPMAP_S *)&QpMap);
                free(QpMap.p_info);
            }
            */
        }

        vv->veChn = mVeChn;
        memcpy(&vv->veParams, veParams, sizeof(VencParams_t));

        return SUCCESS;
    }
}

static ERRORTYPE vi2venc_createVipp(Vi2Venc_t* vv, ViParams_t* viParams)
{
    ERRORTYPE ret;
    VI_DEV  mViDev;
    ISP_DEV mIspDev;
    VI_ATTR_S mViAttr;

    //create vi channel
    mViDev = viParams->devNum;
    mIspDev = 0;

    vv->viDev = mViDev;
    vv->ispDev= mIspDev;
    memcpy(&vv->viParams, viParams, sizeof(ViParams_t));

    ret = AW_MPI_VI_CreateVipp(mViDev);
    if (ret != SUCCESS)
    {
        LOGE("fatal error! AW_MPI_VI CreateVipp failed: %x", ret);
        return ret;
    }

    memset(&mViAttr, 0, sizeof(VI_ATTR_S));
    mViAttr.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    mViAttr.memtype = V4L2_MEMORY_MMAP;
    //mViAttr.format.pixelformat = map_PIXEL_FORMAT_E_to_V4L2_PIX_FMT();
    mViAttr.format.pixelformat = V4L2_PIX_FMT_NV21M;
    mViAttr.format.field = V4L2_FIELD_NONE;
    //mViAttr.format.colorspace = V4L2_COLORSPACE_JPEG;
    mViAttr.format.width = viParams->width;
    mViAttr.format.height = viParams->height;
    mViAttr.nbufs = 7; //5
    LOGE("use %d v4l2 buffers!!!", mViAttr.nbufs);
    mViAttr.nplanes = 2;
    mViAttr.fps = viParams->fps;

    ret = AW_MPI_VI_SetVippAttr(mViDev, &mViAttr);
    if (ret != SUCCESS)
    {
        LOGE("fatal error! AW_MPI_VI SetVippAttr failed");
    }

    ret = AW_MPI_VI_EnableVipp(mViDev);
    if (ret != SUCCESS)
    {
        LOGE("fatal error! enableVipp fail!");
    }
    AW_MPI_ISP_Run(mIspDev);

    return ret;
}

static ERRORTYPE vi2venc_createViChn(Vi2Venc_t* vv)
{
    ERRORTYPE ret;
    VI_DEV  mViDev = vv->viDev;
    VI_CHN  mViChn = 0;
    BOOL nSuccessFlag = FALSE;

    mViChn = 0;
    while (mViChn < VIU_MAX_CHN_NUM)
    {
        ret = AW_MPI_VI_CreateVirChn(mViDev, mViChn, NULL);
        if (SUCCESS == ret)
        {
            nSuccessFlag = TRUE;
            LOGD("create vir channel[%d] success!", mViChn);
            break;
        }
        else if (ERR_VI_EXIST == ret)
        {
            LOGD("vir channel[%d] is exist, find next!", mViChn);
            mViChn++;
        }
        else
        {
            LOGD("create vir channel[%d] ret[0x%x], find next!", mViChn, ret);
            mViChn++;
        }
    }

    if (nSuccessFlag == FALSE)
    {
        mViChn = MM_INVALID_CHN;
        LOGE("fatal error! create vir channel fail!");
    }

    vv->viChn = mViChn;

    return ret;
}

static ERRORTYPE vi2venc_createVippChn(Vi2Venc_t* vv, ViParams_t* viParams)
{
    ERRORTYPE ret;
    VI_DEV  mViDev;
    ISP_DEV mIspDev;
    VI_CHN  mViChn;
    VI_ATTR_S mViAttr;

    //create vi channel
    mViDev = viParams->devNum;
    mIspDev = 0;
    mViChn = 0;

    ret = AW_MPI_VI_CreateVipp(mViDev);
    if (ret != SUCCESS)
    {
        LOGE("fatal error! AW_MPI_VI CreateVipp failed");
    }

    memset(&mViAttr, 0, sizeof(VI_ATTR_S));
    mViAttr.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    mViAttr.memtype = V4L2_MEMORY_MMAP;
    //mViAttr.format.pixelformat = map_PIXEL_FORMAT_E_to_V4L2_PIX_FMT();
    mViAttr.format.pixelformat = V4L2_PIX_FMT_NV21M;
    mViAttr.format.field = V4L2_FIELD_NONE;
    //mViAttr.format.colorspace = V4L2_COLORSPACE_JPEG;
    mViAttr.format.width = viParams->width;
    mViAttr.format.height = viParams->height;
    mViAttr.nbufs = 7; //5
    LOGD("use %d v4l2 buffers!!!", mViAttr.nbufs);
    mViAttr.nplanes = 2;
    mViAttr.fps = viParams->fps;

    ret = AW_MPI_VI_SetVippAttr(mViDev, &mViAttr);
    if (ret != SUCCESS)
    {
        LOGE("fatal error! AW_MPI_VI SetVippAttr failed");
    }

    ret = AW_MPI_VI_EnableVipp(mViDev);
    if (ret != SUCCESS)
    {
        LOGE("fatal error! enableVipp fail!");
    }
    AW_MPI_ISP_Run(mIspDev);

    ret = AW_MPI_VI_CreateVirChn(mViDev, mViChn, NULL);
    if (ret != SUCCESS)
    {
        LOGE("fatal error! createVirChn[%d] fail!", mViChn);
    }

    vv->viDev = mViDev;
    vv->viChn = mViChn;
    vv->ispDev= mIspDev;
    memcpy(&vv->viParams, viParams, sizeof(ViParams_t));

    return ret;
}

static ERRORTYPE vi2venc_configRoi(Vi2Venc_t* vv, VencParams_t* veParams)
{
#if(0)
    if (veParams->enableRoi)
    {
LOGD("------------------ROI begin-----------------------");
        VENC_ROI_CFG_S VencRoiCfg;

        VencRoiCfg.bEnable = TRUE;
        VencRoiCfg.Index = 0;
        VencRoiCfg.Qp = 10;
        VencRoiCfg.bAbsQp = 0;
        VencRoiCfg.Rect.X = 20;
        VencRoiCfg.Rect.Y = 0;
        VencRoiCfg.Rect.Width = 1280;
        VencRoiCfg.Rect.Height = 320;
        AW_MPI_VENC_SetRoiCfg(vv->veChn, &VencRoiCfg);

        VencRoiCfg.Index = 1;
        VencRoiCfg.Rect.X = 200;
        VencRoiCfg.Rect.Y = 600;
        VencRoiCfg.Rect.Width = 1000;
        VencRoiCfg.Rect.Height = 200;
        AW_MPI_VENC_SetRoiCfg(vv->veChn, &VencRoiCfg);

        VencRoiCfg.Index = 2;
        VencRoiCfg.Rect.X = 640;
        VencRoiCfg.Rect.Y = 384;
        VencRoiCfg.Rect.Width = 640;
        VencRoiCfg.Rect.Height = 360;
        VencRoiCfg.Qp = 40;
        VencRoiCfg.bAbsQp = 0;
        AW_MPI_VENC_SetRoiCfg(vv->veChn, &VencRoiCfg);

//        VencRoiCfg.Index = 4;
//        VencRoiCfg.Rect.X = 640;
//        VencRoiCfg.Rect.Y = 320;
//        VencRoiCfg.Rect.Width = 160;
//        VencRoiCfg.Rect.Height = 160;
//        AW_MPI_VENC_SetRoiCfg(vv->veChn, &VencRoiCfg);

        LOGD("------------------ROI end-----------------------");
    }
#endif

    return SUCCESS;
}

ERRORTYPE vi2venc_prepare(Vi2Venc_t* vv, ViParams_t* viParams, VencParams_t* veParams, VencParams_t* jpgParams)
{
    ERRORTYPE ret;

    if (repairPump_feeds(viParams->devNum))
    {
        // The input is already running for the repair pump. Setting it up a second time makes
        // the vendor library replace its table of buffers with an empty one, and the frames
        // the pump fetches then come without addresses.
        vv->viDev = viParams->devNum;
        vv->ispDev = 0;
        memcpy(&vv->viParams, viParams, sizeof(ViParams_t));
    }
    else
    {
        ret = vi2venc_createVipp(vv, viParams);
        if (ret != SUCCESS)
        {
            LOGE("create vipp fail");
            //return ret;
        }
    }

    vv->repairBreakup = repairPump_wanted(viParams->repairBreakup);
    if (vv->repairBreakup)
    {
        // no input channel of its own: the repair pump will feed this encoder (vi2venc_start)
        vv->viChn = MM_INVALID_CHN;
    }
    else
    {
        ret = vi2venc_createViChn(vv);
        if (ret != SUCCESS)
        {
            LOGE("create vi chn fail");
            return ret;
        }
        vi2venc_nbDirect++;
    }

    ret = vi2venc_createVencChn(vv, viParams, veParams);
    if (ret != SUCCESS)
    {
        LOGE("create venc chn fail");
        return ret;
    }

    //config roi
    vi2venc_configRoi(vv, veParams);

    if ((vv->viDev >= 0 && vv->viChn >= 0) && vv->veChn >= 0)
    {
        MPP_CHN_S ViChn = {MOD_ID_VIU, vv->viDev, vv->viChn};
        MPP_CHN_S VeChn = {MOD_ID_VENC, 0, vv->veChn};

        ret = AW_MPI_SYS_Bind(&ViChn, &VeChn);
    }

    return ret;
}

ERRORTYPE vi2venc_start(Vi2Venc_t* vv, vi2venc_threadProc proc)
{
    ERRORTYPE ret = SUCCESS;

    LOGD("start");

    if (vv->viChn >= 0)
    {
        ret = AW_MPI_VI_EnableVirChn(vv->viDev, vv->viChn);
        if (ret != SUCCESS)
        {
            LOGE("VI enable error: %d", ret);
            return FAILURE;
        }
    }

    if (vv->veChn >= 0)
    {
        ret = AW_MPI_VENC_StartRecvPic(vv->veChn);
        if( ret != SUCCESS ) {
            LOGE("start recv pic error: %d", ret);
            return FAILURE;
        }

        // frames must be on their way before the thread below starts waiting for them
        if( vv->repairBreakup && repairPump_attach(vv) != SUCCESS ) {
            LOGE("breakup repair: could not start");
            return FAILURE;
        }

        vv->bExit = false;
        if( proc == NULL ) {
            proc = vi2venc_frameProc;
        }
        ret = pthread_create(&vv->threadId, NULL, proc, (void *)vv);
        LOGD("venc pthread: dev[%d] chn[%d] veChn[%d]", vv->viDev, vv->viChn, vv->veChn);
    }

    return ret;
}

ERRORTYPE vi2venc_stop(Vi2Venc_t* vv, bool all)
{
    LOGD("stop");

    vv->bExit = true;
    if( vv->threadId > 0 ) {
        pthread_join(vv->threadId, NULL);
        vv->threadId = 0;
    }

    // after the thread above: it only ends once another encoded frame has arrived
    repairPump_detach(vv);

    if (vv->viChn >= 0)
    {
        AW_MPI_VI_DisableVirChn(vv->viDev, vv->viChn);
    }

    if( vv->veChn >= 0 )
    {
        LOGD("stop venc");
        AW_MPI_VENC_StopRecvPic(vv->veChn);
    }

    if( vv->viChn >= 0 )
    {
        AW_MPI_VI_DestoryVirChn(vv->viDev, vv->viChn);
        vv->viChn = MM_INVALID_CHN;
        vi2venc_nbDirect--;
    }

    if( vv->veChn >= 0 )
    {
        LOGD("destory venc");
        AW_MPI_VENC_ResetChn(vv->veChn);
        AW_MPI_VENC_DestroyChn(vv->veChn);
        vv->veChn = MM_INVALID_CHN;
    }

    if( all && (vv->viDev>=0) )
    {
        AW_MPI_VI_DisableVipp(vv->viDev);
        AW_MPI_VI_DestoryVipp(vv->viDev);
        AW_MPI_ISP_Stop(vv->ispDev);
        LOGD("destory vipp");
    }
    vv->viDev = MM_INVALID_DEV;
    vv->ispDev = MM_INVALID_DEV;

    return SUCCESS;
}

static int vi2venc_startVirvi(VI_DEV ViDev, VI_CHN ViCh, void *pAttr)
{
    int ret = -1;

    ret = AW_MPI_VI_CreateVirChn(ViDev, ViCh, pAttr);
    if(ret < 0)
    {
        LOGE("Create VI Chn failed,VIDev = %d,VIChn = %d",ViDev,ViCh);
        return ret ;
    }
    ret = AW_MPI_VI_SetVirChnAttr(ViDev, ViCh, pAttr);
    if(ret < 0)
    {
        LOGE("Set VI ChnAttr failed,VIDev = %d,VIChn = %d",ViDev,ViCh);
        return ret ;
    }
    ret = AW_MPI_VI_EnableVirChn(ViDev, ViCh);
    if(ret < 0)
    {
        LOGE("VI Enable VirChn failed,VIDev = %d,VIChn = %d",ViDev,ViCh);
        return ret ;
    }

    return 0;
}

static int vi2venc_stopVirvi(VI_DEV ViDev, VI_CHN ViCh)
{
    int ret = -1;
    ret = AW_MPI_VI_DisableVirChn(ViDev, ViCh);
    if(ret < 0)
    {
        LOGE("Disable VI Chn failed,VIDev = %d,VIChn = %d",ViDev,ViCh);
        return ret ;
    }
    ret = AW_MPI_VI_DestoryVirChn(ViDev, ViCh);
    if(ret < 0)
    {
        LOGE("Destory VI Chn failed,VIDev = %d,VIChn = %d",ViDev,ViCh);
        return ret ;
    }
    return 0;
}

//-------------------------------------------------------------
//-------------------------------------------------------------

ERRORTYPE vi2venc_setVencRateControlAttr(Vi2Venc_t* vv, VencRateControlAttr_t* RcAttr)
{
    ERRORTYPE ret = SUCCESS;
    VencRateControlAttr_t* mVEncRcAttr = &vv->veParams.rcAttr;
    VENC_CHN mVeChn = vv->veChn;

    //update bitRate when cbr.
    if(VENC_rcCBR == RcAttr->mRcMode)
    {
        if(PT_H264 == RcAttr->mVEncType)
        {
            if(mVEncRcAttr->mAttrH264Cbr.mBitRate != RcAttr->mAttrH264Cbr.mBitRate
                || mVEncRcAttr->mAttrH264Cbr.mMaxQp != RcAttr->mAttrH264Cbr.mMaxQp
                || mVEncRcAttr->mAttrH264Cbr.mMinQp != RcAttr->mAttrH264Cbr.mMinQp)
            {
                LOGD("need update h264 cbr bitRate[%d]->[%d], maxQp[%d]->[%d], minQp[%d]->[%d]",
                    mVEncRcAttr->mAttrH264Cbr.mBitRate, RcAttr->mAttrH264Cbr.mBitRate,
                    mVEncRcAttr->mAttrH264Cbr.mMaxQp, RcAttr->mAttrH264Cbr.mMaxQp,
                    mVEncRcAttr->mAttrH264Cbr.mMinQp, RcAttr->mAttrH264Cbr.mMinQp);
                mVEncRcAttr->mAttrH264Cbr.mBitRate = RcAttr->mAttrH264Cbr.mBitRate;
                mVEncRcAttr->mAttrH264Cbr.mMaxQp = RcAttr->mAttrH264Cbr.mMaxQp;
                mVEncRcAttr->mAttrH264Cbr.mMinQp = RcAttr->mAttrH264Cbr.mMinQp;
                VENC_CHN_ATTR_S attr;
                ret = AW_MPI_VENC_GetChnAttr(mVeChn, &attr);
                if(attr.RcAttr.mRcMode!=VENC_RC_MODE_H264CBR)
                {
                    LOGE("fatal error! check mpp_rcMode[0x%x]", attr.RcAttr.mRcMode);
                }
                attr.RcAttr.mAttrH264Cbr.mBitRate = RcAttr->mAttrH264Cbr.mBitRate;
                attr.RcAttr.mAttrH264Cbr.mMaxQp = RcAttr->mAttrH264Cbr.mMaxQp;
                attr.RcAttr.mAttrH264Cbr.mMinQp = RcAttr->mAttrH264Cbr.mMinQp;
                ret = AW_MPI_VENC_SetChnAttr(mVeChn, &attr);
            }
        }
        else if(PT_H265 == RcAttr->mVEncType)
        {
            if(mVEncRcAttr->mAttrH265Cbr.mBitRate != RcAttr->mAttrH265Cbr.mBitRate)
            {
                LOGD("need update h265 cbr bitRate[%d]->[%d]", mVEncRcAttr->mAttrH265Cbr.mBitRate, RcAttr->mAttrH265Cbr.mBitRate);
                mVEncRcAttr->mAttrH265Cbr.mBitRate = RcAttr->mAttrH265Cbr.mBitRate;
                VENC_CHN_ATTR_S attr;
                AW_MPI_VENC_GetChnAttr(mVeChn, &attr);
                if(attr.RcAttr.mRcMode!=VENC_RC_MODE_H265CBR)
                {
                    LOGE("fatal error! check mpp_rcMode[0x%x]", attr.RcAttr.mRcMode);
                }
                attr.RcAttr.mAttrH265Cbr.mBitRate = RcAttr->mAttrH265Cbr.mBitRate;
                ret = AW_MPI_VENC_SetChnAttr(mVeChn, &attr);
            }
        }
        else if(PT_MJPEG == RcAttr->mVEncType)
        {
            if(mVEncRcAttr->mAttrMjpegCbr.mBitRate != RcAttr->mAttrMjpegCbr.mBitRate)
            {
                LOGD("need update mjpeg cbr bitRate[%d]->[%d]", mVEncRcAttr->mAttrMjpegCbr.mBitRate, RcAttr->mAttrMjpegCbr.mBitRate);
                mVEncRcAttr->mAttrMjpegCbr.mBitRate = RcAttr->mAttrMjpegCbr.mBitRate;
                VENC_CHN_ATTR_S attr;
                AW_MPI_VENC_GetChnAttr(mVeChn, &attr);
                if(attr.RcAttr.mRcMode!=VENC_RC_MODE_MJPEGCBR)
                {
                    LOGE("fatal error! check mpp_rcMode[0x%x]", attr.RcAttr.mRcMode);
                }
                attr.RcAttr.mAttrMjpegeCbr.mBitRate = RcAttr->mAttrMjpegCbr.mBitRate;
                ret = AW_MPI_VENC_SetChnAttr(mVeChn, &attr);
            }
        }
        else
        {
            LOGE("fatal error! unsupport vencType[0x%x]", RcAttr->mVEncType);
        }
    }

    return ret;
}

ERRORTYPE vi2venc_setVideoFrameRate(Vi2Venc_t* vv, int srcRate, int rate)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    VENC_FRAME_RATE_S stFrameRate;
    stFrameRate.SrcFrmRate = srcRate;
    stFrameRate.DstFrmRate = rate;
    ret = AW_MPI_VENC_SetFrameRate(mVeChn, &stFrameRate);

    return ret;
}

ERRORTYPE vi2venc_setVideoEncodingIFramesNumberInterval(Vi2Venc_t* vv, int nMaxKeyItl)
{
    VENC_CHN_ATTR_S attr;
    VENC_CHN mVeChn = vv->veChn;

    AW_MPI_VENC_GetChnAttr(mVeChn, &attr);
    attr.VeAttr.MaxKeyInterval = nMaxKeyItl;
    return AW_MPI_VENC_SetChnAttr(mVeChn, &attr);
}

ERRORTYPE vi2venc_requestIFrame(Vi2Venc_t* vv)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    if(mVeChn >= 0)
    {
        ret = AW_MPI_VENC_RequestIDR(mVeChn, TRUE);
        LOGD("done");
    }

    return ret;
}

ERRORTYPE vi2venc_setVideoEncodingIntraRefresh(Vi2Venc_t* vv, VENC_PARAM_INTRA_REFRESH_S *pIntraRefresh)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    if(PT_H264 == vv->veParams.codecType || PT_H265 == vv->veParams.codecType)
    {
        ret = AW_MPI_VENC_SetIntraRefresh(mVeChn, pIntraRefresh);
    }
    else
    {
        LOGE("fatal error! encoder[0x%x] don't support IntraRefresh!", vv->veParams.codecType);
    }

    return ret;
}

ERRORTYPE vi2venc_setVideoEncodingSmartP(Vi2Venc_t* vv, VencSmartFun *pParam)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    if(PT_H264 == vv->veParams.codecType || PT_H265 == vv->veParams.codecType)
    {
        ret = AW_MPI_VENC_SetSmartP(mVeChn, pParam);
    }
    else
    {
        LOGE("fatal error! encoder[0x%x] don't support smartP!", vv->veParams.codecType);
    }

    return ret;
}

ERRORTYPE vi2venc_enableHorizonFlip(Vi2Venc_t* vv, bool enable)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    vv->veParams.enableHorizonfilp = enable;

    BOOL bHorizonFlipFlag;
    if(enable)
    {
        bHorizonFlipFlag = TRUE;
    }
    else
    {
        bHorizonFlipFlag = FALSE;
    }

    ret = AW_MPI_VENC_SetHorizonFlip(mVeChn, bHorizonFlipFlag);

    return ret;
}

 ERRORTYPE vi2venc_enable3DNR(Vi2Venc_t* vv, int nLevel)
 {
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    vv->veParams.level3DNR = nLevel;

    ret = AW_MPI_VENC_Set3DNR(mVeChn, nLevel);
    return ret;
 }

ERRORTYPE vi2venc_setProcSet(Vi2Venc_t* vv, VeProcSet *pVeProcSet)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    //vv->veParams.procSet = *pVeProcSet;

    ret = AW_MPI_VENC_SetProcSet(mVeChn, pVeProcSet);
    return ret;
}

ERRORTYPE vi2venc_enableColor2Grey(Vi2Venc_t* vv, bool enable)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    vv->veParams.enableColor2Grey = enable;

    VENC_COLOR2GREY_S bColor2GreyFlag;
    if(enable)
    {
        bColor2GreyFlag.bColor2Grey = TRUE;
    }
    else
    {
        bColor2GreyFlag.bColor2Grey = FALSE;
    }
    ret = AW_MPI_VENC_SetColor2Grey(mVeChn, &bColor2GreyFlag);

    return ret;
}

ERRORTYPE vi2venc_enableAdaptiveIntraInp(Vi2Venc_t* vv, bool enable)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    vv->veParams.enableAdaptiveintrainp = enable;

    BOOL bAdaptiveIntraInpFlag;
    if(enable)
    {
        bAdaptiveIntraInpFlag = TRUE;
    }
    else
    {
        bAdaptiveIntraInpFlag = FALSE;
    }
    ret = AW_MPI_VENC_SetAdaptiveIntraInP(mVeChn, bAdaptiveIntraInpFlag);

    return ret;
}

ERRORTYPE vi2venc_setVencSuperFrameConfig(Vi2Venc_t* vv, VENC_SUPERFRAME_CFG_S *pSuperFrameConfig)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    //vv->veParams.mVencSuperFrameCfg = *pSuperFrameConfig;

    ret = AW_MPI_VENC_SetSuperFrameCfg(mVeChn, pSuperFrameConfig);

    return ret;
}

ERRORTYPE vi2venc_config_VENC_CHN_ATTR_S(Vi2Venc_t* vv, VENC_CHN_ATTR_S* veChnAttr)
{
    VENC_CHN_ATTR_S mVEncChnAttr;

    memset(veChnAttr, 0, sizeof(VENC_CHN_ATTR_S));
    memset(&mVEncChnAttr, 0, sizeof(VENC_CHN_ATTR_S));

    mVEncChnAttr.VeAttr.Type = vv->veParams.codecType;

    mVEncChnAttr.VeAttr.MaxKeyInterval = vv->veParams.maxKeyItl;
    SIZE_S frameBufSize = {
        .Width = vv->viParams.width,
        .Height= vv->viParams.height,
    };
    mVEncChnAttr.VeAttr.SrcPicWidth = frameBufSize.Width;
    mVEncChnAttr.VeAttr.SrcPicHeight = frameBufSize.Height;
    mVEncChnAttr.VeAttr.Field = VIDEO_FIELD_FRAME;
    mVEncChnAttr.VeAttr.PixelFormat = vv->veParams.picFormat;
    //mVEncChnAttr.VeAttr.mColorSpace = vv->veParams.colorSpace();

    if(PT_H264 == mVEncChnAttr.VeAttr.Type)
    {
        VencAttr_t mVEncAttr = {
            .mType = PT_H264,
            .mBufSize = 0,
            .mThreshSize = 0,
            {
                .mAttrH264 = {
                    .mProfile = 1,
                    .mLevel = H264_LEVEL_51,
                },
            },
        };

        mVEncChnAttr.VeAttr.AttrH264e.BufSize = mVEncAttr.mBufSize;
        mVEncChnAttr.VeAttr.AttrH264e.mThreshSize = mVEncAttr.mThreshSize;
        mVEncChnAttr.VeAttr.AttrH264e.Profile = mVEncAttr.mAttrH264.mProfile;
        mVEncChnAttr.VeAttr.AttrH264e.mLevel = mVEncAttr.mAttrH264.mLevel;
        mVEncChnAttr.VeAttr.AttrH264e.bByFrame = TRUE;
        mVEncChnAttr.VeAttr.AttrH264e.PicWidth = vv->veParams.width;
        mVEncChnAttr.VeAttr.AttrH264e.PicHeight = vv->veParams.height;
        mVEncChnAttr.VeAttr.AttrH264e.IQpOffset = 0;//vv->veParams.mIQpOffset;
       // mVEncChnAttr.VeAttr.AttrH264e.mbLongTermRef = vv->veParams.mbLongTermRef;
        mVEncChnAttr.VeAttr.AttrH264e.FastEncFlag = vv->veParams.fastEnc;
       // mVEncChnAttr.VeAttr.AttrH264e.mVirtualIFrameInterval = vv->veParams.mVirtualIFrameInterval;
        mVEncChnAttr.VeAttr.AttrH264e.mbPIntraEnable = TRUE;//vv->veParams.enablePIntra;
        LOGD("config venc bufSize[%d], threshSize[%d]", mVEncChnAttr.VeAttr.AttrH264e.BufSize, mVEncChnAttr.VeAttr.AttrH264e.mThreshSize);
    }
    else if(PT_H265 == mVEncChnAttr.VeAttr.Type)
    {
        VencAttr_t mVEncAttr = {
            .mType = PT_H265,
            .mBufSize = 0,
            .mThreshSize = 0,
            {
                .mAttrH265 = {
                    .mProfile = 1,
                    .mLevel = H265_LEVEL_51,
                },
            },
        };

        mVEncChnAttr.VeAttr.AttrH265e.mBufSize = mVEncAttr.mBufSize;
        mVEncChnAttr.VeAttr.AttrH265e.mThreshSize = mVEncAttr.mThreshSize;
        mVEncChnAttr.VeAttr.AttrH265e.mProfile = mVEncAttr.mAttrH265.mProfile;
        mVEncChnAttr.VeAttr.AttrH265e.mLevel = mVEncAttr.mAttrH265.mLevel;
        mVEncChnAttr.VeAttr.AttrH265e.mbByFrame = TRUE;
        mVEncChnAttr.VeAttr.AttrH265e.mPicWidth = vv->veParams.width;
        mVEncChnAttr.VeAttr.AttrH265e.mPicHeight = vv->veParams.height;
        mVEncChnAttr.VeAttr.AttrH265e.IQpOffset = 0;//vv->veParams.mIQpOffset;
        //mVEncChnAttr.VeAttr.AttrH265e.mbLongTermRef = vv->veParams.mbLongTermRef;
        mVEncChnAttr.VeAttr.AttrH265e.mFastEncFlag = vv->veParams.fastEnc;
        //mVEncChnAttr.VeAttr.AttrH265e.mVirtualIFrameInterval = vv->veParams.mVirtualIFrameInterval;
        mVEncChnAttr.VeAttr.AttrH265e.mbPIntraEnable = TRUE;//vv->veParams.enablePIntra;
    }
    else if(PT_MJPEG == mVEncChnAttr.VeAttr.Type)
    {
        mVEncChnAttr.VeAttr.AttrMjpeg.mBufSize = 0;
        mVEncChnAttr.VeAttr.AttrMjpeg.mbByFrame = TRUE;
        mVEncChnAttr.VeAttr.AttrMjpeg.mPicWidth = vv->veParams.width;
        mVEncChnAttr.VeAttr.AttrMjpeg.mPicHeight = vv->veParams.height;
    }
    else
    {
        LOGE("fatal error! unsupported temporary");
    }
    if(PT_H264 == mVEncChnAttr.VeAttr.Type)
    {
        switch(vv->veParams.rcMode)
        {
            case VENC_rcCBR:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H264CBR;
                break;
            case VENC_rcVBR:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H264VBR;
                break;
            case VENC_rcFIXQP:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H264FIXQP;
                break;
            case VENC_rcABR:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H264ABR;
                break;
            case VENC_rcQPMAP:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H264QPMAP;
                break;
            default:
                LOGE("fatal error! unknown rcMode[%d]", vv->veParams.rcMode);
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H264CBR;
                break;
        }
        if(VENC_RC_MODE_H264CBR == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH264Cbr.mBitRate = vv->veParams.rcAttr.mAttrH264Cbr.mBitRate;
            mVEncChnAttr.RcAttr.mAttrH264Cbr.mMaxQp = vv->veParams.rcAttr.mAttrH264Cbr.mMaxQp;
            mVEncChnAttr.RcAttr.mAttrH264Cbr.mMinQp = vv->veParams.rcAttr.mAttrH264Cbr.mMinQp;
        }
        else if(VENC_RC_MODE_H264VBR == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH264Vbr.mMaxBitRate = vv->veParams.rcAttr.mAttrH264Vbr.mMaxBitRate;
            mVEncChnAttr.RcAttr.mAttrH264Vbr.mMaxQp = vv->veParams.rcAttr.mAttrH264Vbr.mMaxQp;
            mVEncChnAttr.RcAttr.mAttrH264Vbr.mMinQp = vv->veParams.rcAttr.mAttrH264Vbr.mMinQp;
            mVEncChnAttr.RcAttr.mAttrH264Vbr.mRatioChangeQp = vv->veParams.rcAttr.mAttrH264Vbr.mRatioChangeQp;
            mVEncChnAttr.RcAttr.mAttrH264Vbr.mQuality = vv->veParams.rcAttr.mAttrH264Vbr.mQuality;
        }
        else if(VENC_RC_MODE_H264FIXQP == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH264FixQp.mIQp = vv->veParams.rcAttr.mAttrH264FixQp.mIQp;
            mVEncChnAttr.RcAttr.mAttrH264FixQp.mPQp = vv->veParams.rcAttr.mAttrH264FixQp.mPQp;
        }
        else if(VENC_RC_MODE_H264ABR == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH264Abr.mMaxBitRate = vv->veParams.rcAttr.mAttrH264Abr.mMaxBitRate;
            mVEncChnAttr.RcAttr.mAttrH264Abr.mRatioChangeQp = vv->veParams.rcAttr.mAttrH264Abr.mRatioChangeQp;
            mVEncChnAttr.RcAttr.mAttrH264Abr.mQuality = vv->veParams.rcAttr.mAttrH264Abr.mQuality;
            mVEncChnAttr.RcAttr.mAttrH264Abr.mMinIQp = vv->veParams.rcAttr.mAttrH264Abr.mMinIQp;
            mVEncChnAttr.RcAttr.mAttrH264Abr.mMaxIQp = vv->veParams.rcAttr.mAttrH264Abr.mMaxIQp;
            mVEncChnAttr.RcAttr.mAttrH264Abr.mMaxQp = vv->veParams.rcAttr.mAttrH264Abr.mMaxQp;
            mVEncChnAttr.RcAttr.mAttrH264Abr.mMinQp = vv->veParams.rcAttr.mAttrH264Abr.mMinQp;
        }
        else if(VENC_RC_MODE_H264QPMAP == mVEncChnAttr.RcAttr.mRcMode)
        {
            LOGE("QPMap not support now!");
        }
        else
        {
            LOGE("fatal error! unknown rcMode[%d]", mVEncChnAttr.RcAttr.mRcMode);
        }
    }
    else if(PT_H265 == mVEncChnAttr.VeAttr.Type)
    {
        switch(vv->veParams.rcMode)
        {
            case VENC_rcCBR:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H265CBR;
                break;
            case VENC_rcVBR:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H265VBR;
                break;
            case VENC_rcFIXQP:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H265FIXQP;
                break;
            case VENC_rcABR:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H265ABR;
                break;
            case VENC_rcQPMAP:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H265QPMAP;
                break;
            default:
                LOGE("fatal error! unknown rcMode[%d]", vv->veParams.rcMode);
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_H265CBR;
                break;
        }
        if(VENC_RC_MODE_H265CBR == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH265Cbr.mBitRate = vv->veParams.rcAttr.mAttrH265Cbr.mBitRate;
            mVEncChnAttr.RcAttr.mAttrH265Cbr.mMaxQp = vv->veParams.rcAttr.mAttrH265Cbr.mMaxQp;
            mVEncChnAttr.RcAttr.mAttrH265Cbr.mMinQp = vv->veParams.rcAttr.mAttrH265Cbr.mMinQp;
        }
        else if(VENC_RC_MODE_H265VBR == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH265Vbr.mMaxBitRate = vv->veParams.rcAttr.mAttrH265Vbr.mMaxBitRate;
            mVEncChnAttr.RcAttr.mAttrH265Vbr.mMaxQp = vv->veParams.rcAttr.mAttrH265Vbr.mMaxQp;
            mVEncChnAttr.RcAttr.mAttrH265Vbr.mMinQp = vv->veParams.rcAttr.mAttrH265Vbr.mMinQp;
            mVEncChnAttr.RcAttr.mAttrH265Vbr.mRatioChangeQp = vv->veParams.rcAttr.mAttrH265Vbr.mRatioChangeQp;
            mVEncChnAttr.RcAttr.mAttrH265Vbr.mQuality = vv->veParams.rcAttr.mAttrH265Vbr.mQuality;
        }
        else if(VENC_RC_MODE_H265FIXQP == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH265FixQp.mIQp = vv->veParams.rcAttr.mAttrH265FixQp.mIQp;
            mVEncChnAttr.RcAttr.mAttrH265FixQp.mPQp = vv->veParams.rcAttr.mAttrH265FixQp.mPQp;
        }
        else if(VENC_RC_MODE_H265ABR == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrH265Abr.mMaxBitRate = vv->veParams.rcAttr.mAttrH265Abr.mMaxBitRate;
            mVEncChnAttr.RcAttr.mAttrH265Abr.mRatioChangeQp = vv->veParams.rcAttr.mAttrH265Abr.mRatioChangeQp;
            mVEncChnAttr.RcAttr.mAttrH265Abr.mQuality = vv->veParams.rcAttr.mAttrH265Abr.mQuality;
            mVEncChnAttr.RcAttr.mAttrH265Abr.mMinIQp = vv->veParams.rcAttr.mAttrH265Abr.mMinIQp;
            mVEncChnAttr.RcAttr.mAttrH265Abr.mMaxIQp = vv->veParams.rcAttr.mAttrH265Abr.mMaxIQp;
            mVEncChnAttr.RcAttr.mAttrH265Abr.mMaxQp = vv->veParams.rcAttr.mAttrH265Abr.mMaxQp;
            mVEncChnAttr.RcAttr.mAttrH265Abr.mMinQp = vv->veParams.rcAttr.mAttrH265Abr.mMinQp;
        }
        else if(VENC_RC_MODE_H265QPMAP == mVEncChnAttr.RcAttr.mRcMode)
        {
            LOGE("QPMap not support now!");
        }
        else
        {
            LOGE("fatal error! unknown rcMode[%d]", mVEncChnAttr.RcAttr.mRcMode);
        }
    }
    else if(PT_MJPEG == mVEncChnAttr.VeAttr.Type)
    {
        switch(vv->veParams.rcMode)
        {
            case VENC_rcCBR:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_MJPEGCBR;
                break;
            case VENC_rcFIXQP:
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_MJPEGFIXQP;
                break;
            default:
                LOGE("fatal error! unknown rcMode[%d]", vv->veParams.rcMode);
                mVEncChnAttr.RcAttr.mRcMode = VENC_RC_MODE_MJPEGCBR;
                break;
        }
        if(VENC_RC_MODE_MJPEGCBR == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrMjpegeCbr.mBitRate = vv->veParams.rcAttr.mAttrMjpegCbr.mBitRate;
        }
        else if(VENC_RC_MODE_MJPEGFIXQP == mVEncChnAttr.RcAttr.mRcMode)
        {
            mVEncChnAttr.RcAttr.mAttrMjpegeFixQp.mQfactor = vv->veParams.rcAttr.mAttrMjpegFixQp.mQfactor;
        }
        else
        {
            LOGE("fatal error! unknown rcMode[%d]", mVEncChnAttr.RcAttr.mRcMode);
        }
    }
    else
    {
        LOGE("fatal error! unsupported temporary");
    }

    return SUCCESS;
}


ERRORTYPE vi2venc_prepare2(Vi2Venc_t* vv, ViParams_t* viParams, VencParams_t* veParams)
{
    //create venc channel.
    bool nSuccessFlag = false;
    ERRORTYPE ret;
    VENC_CHN_ATTR_S mVEncChnAttr;

    vi2venc_config_VENC_CHN_ATTR_S(vv, &mVEncChnAttr);

    VENC_CHN mVeChn = 0;
    while(mVeChn < VENC_MAX_CHN_NUM)
    {
        ret = AW_MPI_VENC_CreateChn(mVeChn, &mVEncChnAttr);
        if(SUCCESS == ret)
        {
            nSuccessFlag = true;
            LOGD("create venc channel[%d] success!", mVeChn);
            break;
        }
        else if(ERR_VENC_EXIST == ret)
        {
            LOGD("venc channel[%d] is exist, find next!", mVeChn);
            mVeChn++;
        }
        else
        {
            LOGD("create venc channel[%d] ret[0x%x], find next!", mVeChn, ret);
            mVeChn++;
        }
    }
    if(false == nSuccessFlag)
    {
        mVeChn = MM_INVALID_CHN;
        LOGE("fatal error! create venc channel fail!");
        goto _err0;
    }

    MPPCallbackInfo cbInfo;
    cbInfo.cookie = (void*)vv;
    cbInfo.callback = (MPPCallbackFuncType)&MPPCallbackWrapper;
    AW_MPI_VENC_RegisterCallback(mVeChn, &cbInfo);

    VENC_FRAME_RATE_S stFrameRate;
    stFrameRate.SrcFrmRate = vv->viParams.fps;
    stFrameRate.DstFrmRate = vv->veParams.fps;
    AW_MPI_VENC_SetFrameRate(mVeChn, &stFrameRate);
    if(veParams->timeLapseEnable)
    {
        AW_MPI_VENC_SetTimeLapse(mVeChn, veParams->timeBetweenFrameCapture);
    }
    //IntraRefresh
    VENC_PARAM_INTRA_REFRESH_S stIntraRefresh = {FALSE, FALSE, 0, 0};
    if(veParams->intraRefreshBlockNum > 0)
    {
        VENC_PARAM_INTRA_REFRESH_S newIntraRefresh = {TRUE, FALSE, (unsigned int)veParams->intraRefreshBlockNum, 0};
        stIntraRefresh = newIntraRefresh;
    }
    AW_MPI_VENC_SetIntraRefresh(mVeChn, &stIntraRefresh);
    //smartP
    if(PT_H264 == veParams->codecType || PT_H265 == veParams->codecType)
    {
        VencSmartFun smartParam;
        memset(&smartParam, 0, sizeof(VencSmartFun));

        if( veParams->enableSmartP )
        {
            smartParam.smart_fun_en = 1;
            smartParam.img_bin_en = 1;
            smartParam.img_bin_th = 0;
            smartParam.shift_bits = 2;
            LOGD("setSmartP shift_bits=[%d]", smartParam.shift_bits);
        }
        AW_MPI_VENC_SetSmartP(mVeChn, &smartParam);
    }

    //AW_MPI_VENC_SetVEFreq(mVeChn, 534);

    VENC_PARAM_REF_S RefParam;
    memset(&RefParam, 0, sizeof(RefParam));
#if(0)
    if(veParams->enableAdvanceRef)
    {
        RefParam.Base = veParam->nBase;
        RefParam.Enhance = veParam->nEnhance;
        RefParam.bEnablePred = veParam->bRefBaseEn;
    }
#endif
    AW_MPI_VENC_SetRefParam(mVeChn, &RefParam);

    AW_MPI_VENC_SetHorizonFlip(mVeChn, veParams->enableHorizonfilp);
    AW_MPI_VENC_SetAdaptiveIntraInP(mVeChn, veParams->enableAdaptiveintrainp);
    AW_MPI_VENC_Set3DNR(mVeChn, veParams->level3DNR);

    VENC_SUPERFRAME_CFG_S stSuperFrameConfig = {
#if(1)
        .enSuperFrmMode = SUPERFRM_NONE,
        .SuperIFrmBitsThr = 0,
        .SuperPFrmBitsThr = 0,
        .SuperBFrmBitsThr = 0,
#else
        .enSuperFrmMode = veParams->mSuperFrmMode,
        .SuperIFrmBitsThr = veParams->mSuperIFrmBitsThr,
        .SuperPFrmBitsThr = veParams->mSuperPFrmBitsThr,
        .SuperBFrmBitsThr = 0,
#endif
    };
    AW_MPI_VENC_SetSuperFrameCfg(mVeChn, &stSuperFrameConfig);

    VencSaveBSFile mSaveBSFileParam;
    memset(&mSaveBSFileParam, 0, sizeof(mSaveBSFileParam));
    AW_MPI_VENC_SaveBsFile(mVeChn, &mSaveBSFileParam);

    VeProcSet mVeProcSet;
    memset(&mVeProcSet, 0, sizeof(mVeProcSet));
#if(0)
    mVeProcSet.bProcEnable = 1;
    mVeProcSet.nProcFreq = 30;
    mVeProcSet.nStatisBitRateTime = 1000;
    mVeProcSet.nStatisFrRateTime = 1000;
#endif
    AW_MPI_VENC_SetProcSet(mVeChn, &mVeProcSet);

    VENC_COLOR2GREY_S  tColor2Grey;
    tColor2Grey.bColor2Grey = veParams->enableColor2Grey;
    AW_MPI_VENC_SetColor2Grey(mVeChn, &tColor2Grey);

    if(veParams->enableNullSkip)
    {
        AW_MPI_VENC_EnableNullSkip(mVeChn, (BOOL)veParams->enableNullSkip);
    }
    if(veParams->enablePSkip)
    {
        AW_MPI_VENC_EnablePSkip(mVeChn, (BOOL)veParams->enablePSkip);
    }

    vv->startTimestamp = -1;

#if(0)
    if (!veParams->timeLapseEnable && vv->aeParams.codecType != PT_MAX)
    {
        AUDIO_DEV mAiDev = 0;
        config_AIO_ATTR_S();
        AW_MPI_AI_SetPubAttr(mAiDev, &mAioAttr);

        //enable audio_hw_ai
        AW_MPI_AI_Enable(mAiDev);

        //create ai channel.
        ERRORTYPE ret;
        BOOL nSuccessFlag = FALSE;
        mAiChn = 0;
        while (mAiChn < AIO_MAX_CHN_NUM) {
            ret = AW_MPI_AI_CreateChn(mAiDev, mAiChn);
            if (SUCCESS == ret)
            {
                nSuccessFlag = TRUE;
                LOGD("create ai channel[%d] success!", mAiChn);
                break;
            }
            else if (ERR_AI_EXIST == ret)
            {
                alogv("ai channel[%d] exist, find next!", mAiChn);
                mAiChn++;
            }
            else if (ERR_AI_NOT_ENABLED == ret)
            {
                LOGE("audio_hw_ai not started!");
                break;
            }
            else
            {
                LOGE("create ai channel[%d] fail! ret[0x%x]!", mAiChn, ret);
                break;
            }
        }
        if(FALSE == nSuccessFlag)
        {
            mAiChn = MM_INVALID_CHN;
            LOGE("fatal error! create ai channel fail!");
            result = UNKNOWN_ERROR;
            goto _err0;
        }
        MPPCallbackInfo cbInfo;
        cbInfo.cookie = (void*)this;
        cbInfo.callback = (MPPCallbackFuncType)&MPPCallbackWrapper;
        AW_MPI_AI_RegisterCallback(mAiDev, mAiChn, &cbInfo);
        AW_MPI_AI_SetChnMute(mAiDev, mAiChn, mMuteMode?TRUE:FALSE);

        //create aenc channel.
        nSuccessFlag = FALSE;
        config_AENC_CHN_ATTR_S();
        mAeChn = 0;
        while(mAeChn < AENC_MAX_CHN_NUM)
        {
            ret = AW_MPI_AENC_CreateChn(mAeChn, &mAEncChnAttr);
            if(SUCCESS == ret)
            {
                nSuccessFlag = TRUE;
                LOGD("create aenc channel[%d] success!", mAeChn);
                break;
            }
            else if(ERR_AENC_EXIST == ret)
            {
                alogv("aenc channel[%d] exist, find next!", mAeChn);
                mAeChn++;
            }
            else
            {
                LOGD("create aenc channel[%d] ret[0x%x], find next!", mAeChn, ret);
                mAeChn++;
            }
        }
        if(FALSE == nSuccessFlag)
        {
            mAeChn = MM_INVALID_CHN;
            LOGE("fatal error! create aenc channel fail!");
            result = UNKNOWN_ERROR;
            goto _err0;
        }
        AW_MPI_AENC_RegisterCallback(mAeChn, &cbInfo);
    }
#endif

    return ret;
_err0:
    return ret;
}

ERRORTYPE vi2venc_start2(Vi2Venc_t* vv)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    if(mVeChn >= 0)
    {
        ret = AW_MPI_VENC_StartRecvPic(mVeChn);
        if(SUCCESS != ret)
        {
            LOGE("fatal error:%x rec AW_MPI_VENC_StartRecvPic",ret);
        }
    }

    return ret;
}

ERRORTYPE vi2venc_stop2(Vi2Venc_t* vv)
{
    ERRORTYPE ret = SUCCESS;
    VENC_CHN mVeChn = vv->veChn;

    if(mVeChn >= 0)
    {
        ret = AW_MPI_VENC_StopRecvPic(mVeChn);
    }
    if(mVeChn >= 0)
    {
        ret = AW_MPI_VENC_ResetChn(mVeChn);
        ret = AW_MPI_VENC_DestroyChn(mVeChn);
        mVeChn = MM_INVALID_CHN;
    }
    vv->veChn = mVeChn;

    return ret;
}
