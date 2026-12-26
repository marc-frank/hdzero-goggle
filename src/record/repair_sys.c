/* See repair_sys.h. */
#include "repair_sys.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <log/log.h>

static int64_t clock_us(clockid_t clock) {
    struct timespec t = {0, 0};

    clock_gettime(clock, &t); /* cannot fail for the two clocks used here */
    return (int64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

int64_t repair_now_us(void) {
    return clock_us(CLOCK_MONOTONIC);
}

int64_t repair_thread_cpu_us(void) {
    return clock_us(CLOCK_THREAD_CPUTIME_ID);
}

int repair_thread_start(pthread_t *thread, void *(*run)(void *), void *arg) {
    pthread_attr_t attr;
    int err = pthread_attr_init(&attr);

    if (err != 0)
        return err;
    err = pthread_attr_setstacksize(&attr, REPAIR_STACK);
    if (err == 0)
        err = pthread_create(thread, &attr, run, arg);
    pthread_attr_destroy(&attr);
    return err;
}

void repair_thread_setup(const char *name, int nice) {
    char comm[16] = "";

    strncpy(comm, name, sizeof(comm) - 1);
    prctl(PR_SET_NAME, comm, 0, 0, 0); /* for whoever debugs it: no harm if it fails */
    /* Linux keeps the niceness per thread, although POSIX has it per process */
    if (nice != 0 && setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), nice) != 0)
        LOGW("breakup repair: thread %s runs at the normal priority", comm);
}

static void make_file(const char *path) {
    int fd = open(path, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);

    if (fd < 0)
        LOGW("breakup repair: cannot write %s (%s)", path, strerror(errno));
    else
        close(fd);
}

void repair_note_running(bool running) {
    if (running)
        make_file(REPAIR_ON_FILE);
    else if (unlink(REPAIR_ON_FILE) != 0 && errno != ENOENT)
        LOGW("breakup repair: cannot remove " REPAIR_ON_FILE " (%s)", strerror(errno));
}

void repair_give_up(void) {
    make_file(REPAIR_OFF_FILE);
}

bool repair_given_up(void) {
    return access(REPAIR_OFF_FILE, F_OK) == 0;
}
