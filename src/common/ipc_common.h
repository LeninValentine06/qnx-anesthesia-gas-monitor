/*
 * ipc_common.h  —  IPC constants shared across all AGM processes
 *
 * Channel names, shared memory names, message type codes, pulse codes,
 * timing constants, and watchdog process IDs.
 *
 * CHANGES FROM v2:
 *   - Added AGM_LOG_SHM_NAME: second SHM region for logger snapshots.
 *     compute_process writes here; logger_process reads here.
 *     This decouples logger I/O from the compute pipeline entirely.
 *   - Added PULSE_CODE_LOG_READY: compute pulses logger when a new
 *     snapshot is ready in /agm_log. Replaces blocking MsgSend.
 *
 * CHANGES FROM v1:
 *   - PULSE_CODE_WD_TIMER moved here from watchdog_process.c.
 *
 * PULSE CODE ALLOCATION TABLE (never reuse an offset):
 *   +0  PARAMS_READY   compute → safety         (50 Hz)
 *   +1  ALARM_ACTIVE   safety  → GUI (future)
 *   +2  WD_FEED        any     → watchdog
 *   +3  SHUTDOWN       any     → any
 *   +4  WD_TIMER       watchdog internal timer
 *   +5  LOG_READY      compute → logger          (1 Hz)
 */

#ifndef IPC_COMMON_H
#define IPC_COMMON_H

#include <stdint.h>

/* =========================================================
 * QNX Name Service — channel names
 * ========================================================= */
#define AGM_COMPUTE_CHANNEL     "agm_compute"
#define AGM_SAFETY_CHANNEL      "agm_safety"
#define AGM_LOGGER_CHANNEL      "agm_logger"
#define AGM_WATCHDOG_CHANNEL    "agm_watchdog"

/* =========================================================
 * Shared Memory Names
 *   /agm_params — main parameter SHM (compute writes, safety+gui read)
 *   /agm_log    — log snapshot SHM   (compute writes, logger reads)
 *
 * Two separate regions prevent logger I/O latency from ever touching
 * the main parameter SHM used by the safety and GUI processes.
 * ========================================================= */
#define AGM_SHM_NAME            "/agm_params"
#define AGM_LOG_SHM_NAME        "/agm_log"

/* =========================================================
 * Message Types
 * ========================================================= */
#define MSG_TYPE_SENSOR_DATA    0x0001
#define MSG_TYPE_COMPUTED_DATA  0x0002
#define MSG_TYPE_SHUTDOWN       0x00FF

/* =========================================================
 * Pulse Codes
 * ========================================================= */
#include <sys/neutrino.h>
#include <sys/dispatch.h>

#define PULSE_CODE_PARAMS_READY  (_PULSE_CODE_MINAVAIL + 0)
#define PULSE_CODE_ALARM_ACTIVE  (_PULSE_CODE_MINAVAIL + 1)
#define PULSE_CODE_WD_FEED       (_PULSE_CODE_MINAVAIL + 2)
#define PULSE_CODE_SHUTDOWN      (_PULSE_CODE_MINAVAIL + 3)
#define PULSE_CODE_WD_TIMER      (_PULSE_CODE_MINAVAIL + 4)
#define PULSE_CODE_LOG_READY     (_PULSE_CODE_MINAVAIL + 5)

/* =========================================================
 * Watchdog process IDs
 * ========================================================= */
typedef enum {
    WD_ID_SENSOR    = 0,
    WD_ID_COMPUTE   = 1,
    WD_ID_SAFETY    = 2,
    WD_ID_LOGGER    = 3,
    WD_ID_COUNT     = 4
} wd_process_id_t;

/* =========================================================
 * Timing Constants
 * ========================================================= */
#define SENSOR_PERIOD_NS        20000000LL   /*  20 ms — sensor loop         */
#define COMPUTE_PERIOD_NS       50000000LL   /*  50 ms — used for logging    */
#define LOGGER_PERIOD_NS        1000000000LL /* 1000 ms — log interval       */
#define WD_TIMEOUT_NS           200000000LL  /* 200 ms — missed feed limit   */
#define WD_CHECK_PERIOD_NS      100000000LL  /* 100 ms — watchdog poll rate  */
#define WD_MAX_MISSED_FEEDS     3

/* =========================================================
 * Inline helpers
 * ========================================================= */
#include <unistd.h>
#include <time.h>

static inline void timespec_add_ns(struct timespec *ts, long long ns)
{
    ts->tv_nsec += ns;
    while (ts->tv_nsec >= 1000000000LL) {
        ts->tv_nsec -= 1000000000LL;
        ts->tv_sec++;
    }
}

static inline long long timespec_diff_ns(const struct timespec *a,
                                          const struct timespec *b)
{
    return (long long)(a->tv_sec  - b->tv_sec)  * 1000000000LL
         + (long long)(a->tv_nsec - b->tv_nsec);
}

static inline uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline int name_open_retry(const char *name, int max_tries)
{
    int coid;
    int tries = 0;
    struct timespec wait = { 0, 100000000L }; /* 100 ms */
    while ((coid = name_open(name, 0)) == -1 && tries < max_tries) {
        nanosleep(&wait, NULL);
        tries++;
    }
    return coid;
}

#endif /* IPC_COMMON_H */
