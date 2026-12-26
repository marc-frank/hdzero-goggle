/*
 * What the breakup repair modules (repair_pump, frame_repair, osd_reader) need from the
 * system: a clock, threads, and a note of whether the repair was running, for the time after a
 * crash. Kept apart so that a test can put its own clock here.
 */
#ifndef REPAIR_SYS_H
#define REPAIR_SYS_H

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>

/* The stack of every thread of the repair. musl's default is 80 KB. The deepest path is a log
   line (vfprintf and what log_printf puts on the stack), which stays below 16 KB; only pages
   that are touched take memory. */
#define REPAIR_STACK (128 * 1024)

/* Microseconds on a clock that is never set back. */
int64_t repair_now_us(void);

/* Processor time the calling thread has used, in microseconds. */
int64_t repair_thread_cpu_us(void);

/* pthread_create with REPAIR_STACK bytes of stack. Returns 0, or an error number. */
int repair_thread_start(pthread_t *thread, void *(*run)(void *), void *arg);

/* For the calling thread: the name `top -H` and /proc/PID/task/TID/comm show (15 characters
   at most), and its niceness (0: as created). */
void repair_thread_setup(const char *name, int nice);

/*
 * After a crash of the record program, script/record.sh starts it again. If REPAIR_ON_FILE
 * exists then, the repair was running, and is suspected: the script renames the file to
 * REPAIR_OFF_FILE, and the repair stays off for as long as that exists (/tmp is empty again
 * after a power cycle).
 */
#define REPAIR_ON_FILE  "/tmp/repair_breakup.on"
#define REPAIR_OFF_FILE "/tmp/repair_breakup.off"

/* Note that the repair runs, or that it was stopped in good order. */
void repair_note_running(bool running);

/* Did the record program crash while the repair was running, since power-on? */
bool repair_crashed_before(void);

#endif
