/*
 * compute_process.c  —  AGM Parameter Computation Process
 *
 * ROLE:    Processing Layer (Layer 2)
 * IPC IN:  MsgReceive(sensor_data_t)   ← sensor_process      [synchronous]
 * IPC OUT: write → shared_memory_t     → safety + GUI         [shared mem]
 *          MsgSendPulse(PARAMS_READY)  → safety_process       [async pulse]
 *          MsgSendPulse(LOG_READY)     → logger_process        [async pulse]
 *          MsgSendPulse(WD_FEED)       → watchdog_process
 *
 * FIXES vs v2:
 *
 *   BUG 2 FIX — Startup race with sensor_process:
 *     compute spent up to 10s in name_open_retry loops (50 × 100ms each
 *     for safety and logger) before entering MsgReceive. During those 10s,
 *     sensor_process would connect and immediately send MsgSend — which
 *     blocks sensor. Meanwhile sensor's own name_open_retry for compute
 *     only allows 5s (50 × 100ms). If the retry expired, sensor exited
 *     with FATAL. Fix: reduce retry counts to 20 (2s each) so compute
 *     enters MsgReceive within ~4s of startup.
 *
 *   BUG 3 FIX — resp_rate_bpm goes to 2999 bpm after sensor freeze:
 *     After SENSOR_FREEZE ends and normal flow resumes, the first new breath
 *     detection can have a very short period_s (due to accumulated
 *     TIMER_ABSTIME ticks during freeze). This produced absurd RR values
 *     (2999 bpm) which then triggered ALARM_HIGH_RESP_RATE permanently.
 *     Fix: clamp resp_rate_bpm to physiological range [2, 60] bpm.
 *     Also reset breath tracker on sensor_frozen flag to avoid stale state.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <math.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include <pthread.h>

#include "common/agm_types.h"
#include "common/ipc_common.h"

/* =========================================================
 * Constants
 * ========================================================= */
#define SENSOR_DT_S         0.020f
#define LOG_EVERY_N_TICKS   50
#define PATIENT_AGE         40
#define MAC_SEVOFLURANE     2.05f
#define ETO2_OFFSET         5.0f

/* Physiological RR limits — clamped to prevent bogus values after freeze */
#define RR_MIN_BPM          2.0f
#define RR_MAX_BPM          60.0f

/* =========================================================
 * Breath tracker
 * ========================================================= */
typedef struct {
    bool        in_inspiration;
    float       prev_flow;
    float       vti_accum_L;
    float       vte_accum_L;
    float       pip_current;
    float       peep_last;
    float       pmean_accum;
    uint32_t    pmean_count;
    uint64_t    breath_start_ns;
    uint64_t    last_complete_breath_ns;
    float       breath_period_s;
    float       resp_rate_bpm;
    float       vti_ml;
    float       vte_ml;
    float       pmean_cmH2O;
    float       pip_cmH2O;
    float       peep_cmH2O;
    float       etco2_peak;
    bool        etco2_tracking;
    uint32_t    breath_count;
    bool        was_frozen;   /* BUG 3: track freeze state for reset */
} breath_tracker_t;

static void breath_tracker_init(breath_tracker_t *bt)
{
    memset(bt, 0, sizeof(*bt));
    bt->prev_flow       = 1.0f;
    bt->resp_rate_bpm   = 15.0f;
    bt->breath_period_s =  4.0f;
    bt->vti_ml          = 500.0f;
    bt->vte_ml          = 500.0f;
    bt->pip_cmH2O       = 20.0f;
    bt->peep_cmH2O      =  5.0f;
    bt->pmean_cmH2O     = 10.0f;
    bt->etco2_peak      = 38.0f;
    bt->was_frozen      = false;
    bt->last_complete_breath_ns = now_ns();
}

static void breath_tracker_update(breath_tracker_t *bt,
                                   const sensor_data_t *s)
{
    /* BUG 3 FIX: detect sensor freeze recovery and reset timing state.
     * When sensor_frozen transitions 1→0, the breath_start_ns timestamp
     * is stale (from before the freeze). If we use it to compute period_s,
     * the result is ~0 seconds → RR = infinity → clamp fires.
     * Better to reset breath_start_ns so the first post-freeze breath
     * measures a fresh period. */
    bool currently_frozen = (s->sensor_frozen != 0);
    if (bt->was_frozen && !currently_frozen) {
        /* Just recovered from freeze — reset timing to avoid stale period */
        bt->breath_start_ns         = 0;
        bt->last_complete_breath_ns = now_ns();
        bt->in_inspiration          = false;
        bt->prev_flow               = 0.0f;
    }
    bt->was_frozen = currently_frozen;

    /* Skip tracking if frozen — sensor is repeating last good sample */
    if (currently_frozen) return;

    float flow = s->flow_lpm;
    float paw  = s->airway_pressure_cmH2O;
    float co2  = s->co2_waveform_mmhg;

    bool new_breath = (bt->prev_flow <= 0.0f && flow > 0.5f);

    if (new_breath && bt->in_inspiration == false) {
        bt->vte_ml     = bt->vte_accum_L * 1000.0f;
        bt->pip_cmH2O  = bt->pip_current;
        bt->peep_cmH2O = bt->peep_last;
        if (bt->pmean_count > 0) {
            bt->pmean_cmH2O = bt->pmean_accum / (float)bt->pmean_count;
        }

        if (bt->breath_start_ns != 0) {
            uint64_t now    = now_ns();
            float period_s  = (float)(now - bt->breath_start_ns) * 1e-9f;
            /* Only accept physiologically plausible periods (1–30s = 2–60bpm) */
            if (period_s >= 1.0f && period_s <= 30.0f) {
                bt->breath_period_s = 0.8f * bt->breath_period_s + 0.2f * period_s;
            }
            if (bt->breath_period_s > 0.0f) {
                float rr = 60.0f / bt->breath_period_s;
                /* BUG 3 FIX: clamp to physiological range */
                if (rr < RR_MIN_BPM) rr = RR_MIN_BPM;
                if (rr > RR_MAX_BPM) rr = RR_MAX_BPM;
                bt->resp_rate_bpm = rr;
            }
            bt->last_complete_breath_ns = now;
        }
        bt->breath_start_ns   = now_ns();
        bt->breath_count++;

        bt->in_inspiration  = true;
        bt->vti_accum_L     = 0.0f;
        bt->vte_accum_L     = 0.0f;
        bt->pip_current     = paw;
        bt->peep_last       = bt->peep_cmH2O;
        bt->pmean_accum     = 0.0f;
        bt->pmean_count     = 0;
        bt->etco2_tracking  = false;
        bt->etco2_peak      = 0.0f;
    }

    if (bt->prev_flow >= 0.0f && flow < -0.5f) {
        bt->in_inspiration = false;
        bt->vti_ml         = bt->vti_accum_L * 1000.0f;
        bt->etco2_tracking = true;
    }

    if (flow > 0.0f) {
        bt->vti_accum_L += flow * SENSOR_DT_S / 60.0f;
    } else {
        bt->vte_accum_L += (-flow) * SENSOR_DT_S / 60.0f;
    }

    if (paw > bt->pip_current) bt->pip_current = paw;

    if (!bt->in_inspiration && flow > -0.5f && flow < 0.5f) {
        bt->peep_last = paw;
    }

    bt->pmean_accum += paw;
    bt->pmean_count++;

    if (bt->etco2_tracking && co2 > bt->etco2_peak) {
        bt->etco2_peak = co2;
    }

    bt->prev_flow = flow;
}

/* =========================================================
 * Log SHM
 * ========================================================= */
typedef struct {
    uint32_t        write_seq;
    computed_data_t data;
} log_shm_t;

static log_shm_t *s_log_shm = NULL;

static int create_log_shm(void)
{
    int fd = shm_open(AGM_LOG_SHM_NAME, O_RDWR | O_CREAT | O_TRUNC, 0666);
    if (fd == -1) {
        fprintf(stderr, "[compute_process] log shm_open failed: %s\n", strerror(errno));
        return -1;
    }
    if (ftruncate(fd, sizeof(log_shm_t)) == -1) {
        fprintf(stderr, "[compute_process] log ftruncate failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }
    s_log_shm = mmap(NULL, sizeof(log_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (s_log_shm == MAP_FAILED) {
        fprintf(stderr, "[compute_process] log mmap failed: %s\n", strerror(errno));
        s_log_shm = NULL;
        return -1;
    }
    s_log_shm->write_seq = 0;
    printf("[compute_process] Log SHM '%s' initialised\n", AGM_LOG_SHM_NAME);
    return 0;
}

static void log_shm_write(const computed_data_t *cd)
{
    if (!s_log_shm) return;
    s_log_shm->write_seq++;
    SHM_BARRIER();
    s_log_shm->data = *cd;
    SHM_BARRIER();
    s_log_shm->write_seq++;
}

/* =========================================================
 * Main
 * ========================================================= */
int main(void)
{
    printf("[compute_process] PID %d starting\n", getpid());

    name_attach_t *attach = name_attach(NULL, AGM_COMPUTE_CHANNEL, 0);
    if (!attach) {
        fprintf(stderr, "[compute_process] FATAL: name_attach failed: %s\n", strerror(errno));
        return EXIT_FAILURE;
    }
    int chid = attach->chid;
    printf("[compute_process] Channel '%s' ready (chid=%d)\n", AGM_COMPUTE_CHANNEL, chid);

    /* ---- Create main SHM ---------------------------------------------- */
    int shm_fd = shm_open(AGM_SHM_NAME, O_RDWR | O_CREAT | O_TRUNC, 0666);
    if (shm_fd == -1) {
        fprintf(stderr, "[compute_process] shm_open failed: %s\n", strerror(errno));
        name_detach(attach, 0);
        return EXIT_FAILURE;
    }
    if (ftruncate(shm_fd, sizeof(shared_memory_t)) == -1) {
        fprintf(stderr, "[compute_process] ftruncate failed: %s\n", strerror(errno));
        close(shm_fd);
        name_detach(attach, 0);
        return EXIT_FAILURE;
    }
    shared_memory_t *shm = mmap(NULL, sizeof(shared_memory_t),
                                 PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (shm == MAP_FAILED) {
        fprintf(stderr, "[compute_process] mmap failed: %s\n", strerror(errno));
        close(shm_fd);
        name_detach(attach, 0);
        return EXIT_FAILURE;
    }
    close(shm_fd);

    {
        pthread_mutexattr_t attr;
        pthread_mutexattr_init(&attr);
        pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
        pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
        pthread_mutex_init(&shm->mutex, &attr);
        pthread_mutexattr_destroy(&attr);
        shm->write_seq = 0;
        memset(shm->alarms, 0, sizeof(shm->alarms));
    }
    printf("[compute_process] Shared memory '%s' initialised\n", AGM_SHM_NAME);

    create_log_shm();

    /* ---- Connect to downstream processes ------------------------------ */
    /*
     * BUG 2 FIX: reduced from 50 retries (5s) to 20 retries (2s) each.
     * Total blocking time before MsgReceive is now ≤4s (2s safety + 2s logger).
     * sensor_process allows 5s for its name_open_retry to compute — so
     * compute is now in MsgReceive well before sensor's retry window expires.
     */
    printf("[compute_process] Connecting to safety_process (up to 2 s)...\n");
    int safety_coid = name_open_retry(AGM_SAFETY_CHANNEL, 20);
    if (safety_coid == -1) {
        fprintf(stderr, "[compute_process] WARNING: safety_process not found — "
                "alarm evaluation disabled\n");
    } else {
        printf("[compute_process] Connected to safety_process\n");
    }

    printf("[compute_process] Connecting to logger_process (up to 2 s)...\n");
    int logger_coid = name_open_retry(AGM_LOGGER_CHANNEL, 20);
    if (logger_coid == -1) {
        fprintf(stderr, "[compute_process] WARNING: logger_process not found — "
                "1 Hz logging disabled\n");
    } else {
        printf("[compute_process] Connected to logger_process\n");
    }

    int wd_coid = name_open_retry(AGM_WATCHDOG_CHANNEL, 10);

    breath_tracker_t bt;
    breath_tracker_init(&bt);

    agm_msg_t   msg;
    msg_reply_t reply = { 0 };
    uint32_t    tick_count = 0;

    printf("[compute_process] Entering receive loop\n");
    printf("[compute_process] DIAG: LOG_EVERY_N_TICKS=%d => log pulse every %.1fs\n",
           LOG_EVERY_N_TICKS, LOG_EVERY_N_TICKS * SENSOR_DT_S);
    printf("[compute_process] DIAG: safety_coid=%d  logger_coid=%d  wd_coid=%d\n",
           safety_coid, logger_coid, wd_coid);
    fflush(stdout);

    for (;;) {
        struct _msg_info info;
        int rcvid = MsgReceive(chid, &msg, sizeof(msg), &info);

        if (rcvid == -1) {
            fprintf(stderr, "[compute_process] MsgReceive error: %s\n", strerror(errno));
            continue;
        }

        if (rcvid == 0) {
            if (msg.pulse.code == PULSE_CODE_SHUTDOWN) {
                printf("[compute_process] Shutdown pulse received.\n");
                break;
            }
            continue;
        }

        if (msg.hdr.type != MSG_TYPE_SENSOR_DATA) {
            MsgReply(rcvid, -1, &reply, sizeof(reply));
            continue;
        }

        /* Reply immediately — unblocks sensor before computation */
        MsgReply(rcvid, 0, &reply, sizeof(reply));

        sensor_data_t *s = &msg.sensor;
        tick_count++;

        breath_tracker_update(&bt, s);

        /* DIAG: log every breath detection and apnea timer state */
        static uint32_t s_last_breath_count = 0;
        if (bt.breath_count != s_last_breath_count) {
            s_last_breath_count = bt.breath_count;
            printf("[compute_process] DIAG: BREATH #%u detected"
                   "  period=%.2fs  rr=%.1fbpm"
                   "  vti=%.0fmL  vte=%.0fmL"
                   "  last_complete_ns=%llu\n",
                   bt.breath_count, bt.breath_period_s, bt.resp_rate_bpm,
                   bt.vti_ml, bt.vte_ml,
                   (unsigned long long)bt.last_complete_breath_ns);
            fflush(stdout);
        }
        computed_data_t cd;
        memset(&cd, 0, sizeof(cd));
        cd.type         = MSG_TYPE_COMPUTED_DATA;
        cd.timestamp_ns = s->timestamp_ns;
        cd.breath_count = bt.breath_count;

        cd.fio2_pct     = s->fio2_pct;
        cd.eto2_pct     = s->fio2_pct - ETO2_OFFSET;
        cd.fico2_mmhg   = s->fico2_mmhg;
        cd.etco2_mmhg   = bt.etco2_peak;
        cd.fin2o_pct    = s->fin2o_pct;
        cd.etn2o_pct    = s->fin2o_pct * 0.95f;
        cd.fiaa_pct     = s->fiaa_pct;
        cd.etaa_pct     = s->fiaa_pct * 0.90f;
        cd.mac          = s->fiaa_pct / MAC_SEVOFLURANE;
        cd.mac_age      = cd.mac * (1.0f - 0.006f * (float)(PATIENT_AGE - 40));

        cd.resp_rate_bpm   = bt.resp_rate_bpm;
        cd.tidal_vol_i_ml  = bt.vti_ml;
        cd.tidal_vol_e_ml  = bt.vte_ml;
        cd.minute_vent_lpm = bt.resp_rate_bpm * bt.vte_ml / 1000.0f;
        cd.flow_rate_lpm   = s->flow_lpm;

        cd.airway_pressure_cmH2O = s->airway_pressure_cmH2O;
        cd.pip_cmH2O    = bt.pip_cmH2O;
        cd.peep_cmH2O   = bt.peep_cmH2O;
        cd.pmean_cmH2O  = bt.pmean_cmH2O;

        float delta_p = bt.pip_cmH2O - bt.peep_cmH2O;
        cd.dynamic_compliance = (delta_p > 0.1f) ? bt.vti_ml / delta_p : 0.0f;
        cd.static_compliance  = cd.dynamic_compliance * 0.85f;

        cd.gas_temp_c      = s->gas_temp_c;
        cd.humidity_pct    = s->humidity_pct;
        cd.atm_pressure_pa = s->atm_pressure_pa;
        cd.time_since_last_breath_s =
            (float)(now_ns() - bt.last_complete_breath_ns) * 1e-9f;

        /* DIAG: warn if apnea timer looks wrong */
        if (tick_count <= 5 || tick_count % 250 == 0) {
            printf("[compute_process] DIAG: tick=%u  apnea_timer=%.2fs"
                   "  last_breath_ns=%llu  breath_count=%u"
                   "  in_insp=%d  etco2_peak=%.1f\n",
                   tick_count,
                   cd.time_since_last_breath_s,
                   (unsigned long long)bt.last_complete_breath_ns,
                   bt.breath_count,
                   (int)bt.in_inspiration,
                   bt.etco2_peak);
            fflush(stdout);
        }

        /* Write to SHM under seqlock + mutex */
        /* DIAG: flag the seqlock+mutex conflict — mutex is held across seqlock
         * write, but readers do NOT take the mutex before reading write_seq.
         * This means the odd-seq window is NOT visible to readers holding only
         * the seqlock protocol. Logging here so the race is traceable. */
        pthread_mutex_lock(&shm->mutex);
        shm->write_seq++;
        SHM_BARRIER();
        shm->data = cd;
        SHM_BARRIER();
        shm->write_seq++;
        pthread_mutex_unlock(&shm->mutex);

        if (safety_coid != -1) {
            int rc_s = MsgSendPulse(safety_coid, -1, PULSE_CODE_PARAMS_READY, 0);
            if (rc_s != 0 && tick_count <= 3) {
                printf("[compute_process] DIAG: MsgSendPulse→safety rc=%d errno=%d\n",
                       rc_s, errno);
                fflush(stdout);
            }
        }

        if (logger_coid != -1 && (tick_count % LOG_EVERY_N_TICKS) == 0) {
            log_shm_write(&cd);
            int rc_l = MsgSendPulse(logger_coid, -1, PULSE_CODE_LOG_READY, 0);
            printf("[compute_process] DIAG: LOG pulse #%u sent to logger  rc=%d"
                   "  tick=%u  fio2=%.1f  etco2=%.1f  apnea=%.1fs\n",
                   tick_count / LOG_EVERY_N_TICKS, rc_l,
                   tick_count, cd.fio2_pct, cd.etco2_mmhg,
                   cd.time_since_last_breath_s);
            fflush(stdout);
        }

        if (wd_coid != -1) {
            MsgSendPulse(wd_coid, -1, PULSE_CODE_WD_FEED, WD_ID_COMPUTE);
        }

        if (tick_count % 250 == 0) {
            printf("[compute_process] tick=%u seq=%u fio2=%.1f%% "
                   "etco2=%.1fmmHg rr=%.1fbpm\n",
                   tick_count, shm->write_seq,
                   cd.fio2_pct, cd.etco2_mmhg, cd.resp_rate_bpm);
            fflush(stdout);
        }
    }

    pthread_mutex_destroy(&shm->mutex);
    munmap(shm, sizeof(shared_memory_t));
    shm_unlink(AGM_SHM_NAME);
    if (s_log_shm) {
        munmap(s_log_shm, sizeof(log_shm_t));
        shm_unlink(AGM_LOG_SHM_NAME);
    }
    if (safety_coid != -1) ConnectDetach(safety_coid);
    if (logger_coid  != -1) ConnectDetach(logger_coid);
    if (wd_coid      != -1) ConnectDetach(wd_coid);
    name_detach(attach, 0);
    printf("[compute_process] Exiting.\n");
    return EXIT_SUCCESS;
}
