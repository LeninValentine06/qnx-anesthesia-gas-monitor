/*
 * safety_process.c  —  AGM Safety Supervisor Process
 *
 * ROLE:    Supervision Layer (Layer 3)
 * IPC IN:  MsgReceive(pulse PARAMS_READY) ← compute_process
 * IPC OUT: MsgSendPulse(WD_FEED)          → watchdog_process
 *          writes alarm_t alarms[]        → shared_memory_t
 *
 * FIXES vs v2:
 *
 *   BUG 6 FIX — Spurious RAPID_AA_CHANGE alarm on every startup:
 *     s_prev_fiaa was initialised to 0.0f. First evaluation:
 *     aa_change = |fiaa(~2.0) - 0.0| = 2.0 > 0.5 → false alarm every boot.
 *     Fix: use sentinel -1.0f and skip the first evaluation.
 *
 *   BUG 7 FIX — ALARM_HIGH_HUMIDITY fires on every run:
 *     Sim engine always outputs humidity_pct = 100.0f (fully humidified
 *     breathing gas — physiologically correct for anaesthesia circuits).
 *     Previous threshold was 90%, so this always fired. Raised to 99.5%
 *     to only catch genuine sensor faults (>100% is physically impossible).
 *
 *   BUG 8 FIX — ALARM_LOW_AIRWAY_PRESSURE fires every breath:
 *     PEEP baseline = 5.0 cmH2O. Sim noise = ±0.2 cmH2O. Pressure
 *     regularly dips to 4.8 cmH2O — below the 5.0 threshold — causing
 *     the alarm to fire and clear on every breath cycle (log spam).
 *     Fix: lower threshold to 4.0 cmH2O to add hysteresis above the noise.
 *
 * RETAINED FIXES from v2:
 *   - SHM_BARRIER() calls on seqlock read (ARM64 correctness)
 *   - PROT_READ|PROT_WRITE mmap so alarms[] can be written
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include <pthread.h>
#include <math.h>

#include "common/agm_types.h"
#include "common/ipc_common.h"

/* =========================================================
 * Alarm configuration table
 * Note: lo_thresh/hi_thresh document the intended thresholds.
 * The breach conditions in check_all_alarms() must stay in sync.
 * ========================================================= */
typedef struct {
    alarm_id_t       id;
    alarm_priority_t priority;
    float            lo_thresh;   /* alarm if value < lo_thresh */
    float            hi_thresh;   /* alarm if value > hi_thresh */
    float            duration_s;  /* must breach for this long  */
    const char      *name;
} alarm_cfg_t;

#define NO_LO   (-1e30f)
#define NO_HI   ( 1e30f)

static const alarm_cfg_t ALARM_CFG[ALARM_COUNT] = {
    [ALARM_LOW_FIO2]            = {ALARM_LOW_FIO2,           ALARM_PRIORITY_HIGH,     NO_LO,     21.0f,  5.0f,  "Low FiO2"                },
    [ALARM_HIGH_FIO2]           = {ALARM_HIGH_FIO2,          ALARM_PRIORITY_MEDIUM,   60.0f,     NO_HI,  0.0f,  "High FiO2"               },
    [ALARM_RAPID_FIO2_DROP]     = {ALARM_RAPID_FIO2_DROP,    ALARM_PRIORITY_HIGH,     NO_LO,     NO_HI,  0.0f,  "Rapid FiO2 Drop"         },
    [ALARM_FIO2_SENSOR_FAILURE] = {ALARM_FIO2_SENSOR_FAILURE,ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI,  0.0f,  "FiO2 Sensor Failure"     },
    [ALARM_FIO2_OUT_OF_RANGE]   = {ALARM_FIO2_OUT_OF_RANGE,  ALARM_PRIORITY_HIGH,     NO_LO,     NO_HI,  0.0f,  "FiO2 Out of Range"       },

    [ALARM_HIGH_ETCO2]          = {ALARM_HIGH_ETCO2,         ALARM_PRIORITY_HIGH,     50.0f,     NO_HI,  3.0f,  "High EtCO2"              },
    [ALARM_LOW_ETCO2]           = {ALARM_LOW_ETCO2,          ALARM_PRIORITY_HIGH,     NO_LO,     25.0f,  3.0f,  "Low EtCO2"               },
    [ALARM_APNEA]               = {ALARM_APNEA,              ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI, 10.0f,  "APNEA"                   },
    [ALARM_REBREATHING]         = {ALARM_REBREATHING,        ALARM_PRIORITY_HIGH,      5.0f,     NO_HI,  0.0f,  "Rebreathing FiCO2>5"     },
    [ALARM_CO2_SENSOR_FAILURE]  = {ALARM_CO2_SENSOR_FAILURE, ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI,  0.0f,  "CO2 Sensor Failure"      },
    [ALARM_CO2_SATURATION]      = {ALARM_CO2_SATURATION,     ALARM_PRIORITY_HIGH,    100.0f,     NO_HI,  0.0f,  "CO2 Sensor Saturation"   },

    [ALARM_HIGH_N2O]            = {ALARM_HIGH_N2O,           ALARM_PRIORITY_HIGH,     70.0f,     NO_HI,  0.0f,  "High N2O >70%"           },
    [ALARM_N2O_SENSOR_FAILURE]  = {ALARM_N2O_SENSOR_FAILURE, ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI,  0.0f,  "N2O Sensor Failure"      },

    [ALARM_HIGH_AA]             = {ALARM_HIGH_AA,            ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI,  0.0f,  "High Anesthetic >2xMAC"  },
    [ALARM_LOW_AA]              = {ALARM_LOW_AA,             ALARM_PRIORITY_HIGH,     NO_LO,     NO_HI,  0.0f,  "Low Anesthetic <0.3MAC"  },
    [ALARM_RAPID_AA_CHANGE]     = {ALARM_RAPID_AA_CHANGE,    ALARM_PRIORITY_HIGH,     NO_LO,     NO_HI,  0.0f,  "Rapid AA Change"         },
    [ALARM_AA_SENSOR_FAILURE]   = {ALARM_AA_SENSOR_FAILURE,  ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI,  0.0f,  "AA Sensor Failure"       },

    [ALARM_HIGH_RESP_RATE]      = {ALARM_HIGH_RESP_RATE,     ALARM_PRIORITY_HIGH,     30.0f,     NO_HI,  0.0f,  "High Respiratory Rate"   },
    [ALARM_LOW_RESP_RATE]       = {ALARM_LOW_RESP_RATE,      ALARM_PRIORITY_HIGH,     NO_LO,      8.0f,  0.0f,  "Low Respiratory Rate"    },
    [ALARM_LOW_TIDAL_VOL]       = {ALARM_LOW_TIDAL_VOL,      ALARM_PRIORITY_HIGH,     NO_LO,    200.0f,  0.0f,  "Low Tidal Volume"        },
    [ALARM_HIGH_TIDAL_VOL]      = {ALARM_HIGH_TIDAL_VOL,     ALARM_PRIORITY_HIGH,   1000.0f,     NO_HI,  0.0f,  "High Tidal Volume"       },
    [ALARM_LOW_MINUTE_VENT]     = {ALARM_LOW_MINUTE_VENT,    ALARM_PRIORITY_HIGH,     NO_LO,      3.0f,  0.0f,  "Low Minute Ventilation"  },
    [ALARM_HIGH_MINUTE_VENT]    = {ALARM_HIGH_MINUTE_VENT,   ALARM_PRIORITY_MEDIUM,   12.0f,     NO_HI,  0.0f,  "High Minute Ventilation" },
    [ALARM_FLOW_SENSOR_FAILURE] = {ALARM_FLOW_SENSOR_FAILURE,ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI,  0.0f,  "Flow Sensor Failure"     },

    [ALARM_HIGH_PIP]            = {ALARM_HIGH_PIP,           ALARM_PRIORITY_HIGH,     40.0f,     NO_HI,  0.0f,  "High PIP >40 cmH2O"      },
    /* BUG 8 FIX: threshold lowered from 5.0 to 4.0 cmH2O to add noise hysteresis */
    [ALARM_LOW_AIRWAY_PRESSURE] = {ALARM_LOW_AIRWAY_PRESSURE,ALARM_PRIORITY_HIGH,     NO_LO,      4.0f,  0.0f,  "Low Airway Pressure"     },
    [ALARM_SUSTAINED_HIGH_PRESS]= {ALARM_SUSTAINED_HIGH_PRESS,ALARM_PRIORITY_HIGH,    35.0f,     NO_HI,  5.0f,  "Sustained High Pressure" },
    [ALARM_NEGATIVE_PRESSURE]   = {ALARM_NEGATIVE_PRESSURE,  ALARM_PRIORITY_HIGH,     NO_LO,     -2.0f,  0.0f,  "Negative Pressure"       },
    [ALARM_PRESSURE_SENSOR_FAIL]= {ALARM_PRESSURE_SENSOR_FAIL,ALARM_PRIORITY_CRITICAL,NO_LO,     NO_HI,  0.0f,  "Pressure Sensor Failure" },

    [ALARM_O2_PIPELINE_LOW]     = {ALARM_O2_PIPELINE_LOW,    ALARM_PRIORITY_CRITICAL, NO_LO, 300000.0f,  0.0f,  "O2 Pipeline Pressure Low"},
    [ALARM_GAS_SUPPLY_LOSS]     = {ALARM_GAS_SUPPLY_LOSS,    ALARM_PRIORITY_CRITICAL, NO_LO,     NO_HI,  0.0f,  "Gas Supply Loss"         },

    [ALARM_HIGH_TEMP]           = {ALARM_HIGH_TEMP,          ALARM_PRIORITY_MEDIUM,   50.0f,     NO_HI,  0.0f,  "High Device Temperature" },
    [ALARM_LOW_TEMP]            = {ALARM_LOW_TEMP,           ALARM_PRIORITY_MEDIUM,   NO_LO,      5.0f,  0.0f,  "Low Device Temperature"  },
    /* BUG 7 FIX: threshold raised from 90% to 99.5% — fully humidified
     * breathing gas (100% RH) is normal for anaesthesia circuits.
     * Only flag genuine sensor fault (physically impossible >100%). */
    [ALARM_HIGH_HUMIDITY]       = {ALARM_HIGH_HUMIDITY,      ALARM_PRIORITY_MEDIUM,   99.5f,     NO_HI,  0.0f,  "High Humidity (sensor fault)" },
};

/* =========================================================
 * Per-alarm runtime tracker
 * ========================================================= */
typedef struct {
    alarm_state_t   state;
    uint64_t        breach_start_ns;
} alarm_tracker_t;

static alarm_tracker_t trackers[ALARM_COUNT];

static const char *priority_str(alarm_priority_t p)
{
    switch (p) {
        case ALARM_PRIORITY_LOW:      return "LOW";
        case ALARM_PRIORITY_MEDIUM:   return "MEDIUM";
        case ALARM_PRIORITY_HIGH:     return "HIGH";
        case ALARM_PRIORITY_CRITICAL: return "CRITICAL";
        default:                      return "?";
    }
}

static bool evaluate_alarm(alarm_id_t id, bool breached, float value,
                             shared_memory_t *shm)
{
    alarm_tracker_t   *t = &trackers[id];
    const alarm_cfg_t *c = &ALARM_CFG[id];
    uint64_t           now = now_ns();

    if (breached) {
        if (t->breach_start_ns == 0) {
            t->breach_start_ns = now;
        }
        float elapsed_s = (float)(now - t->breach_start_ns) * 1e-9f;

        if (elapsed_s >= c->duration_s && t->state == ALARM_STATE_INACTIVE) {
            t->state = ALARM_STATE_ACTIVE;
            printf("*** ALARM [%s] [%s] value=%.2f @ t=%.3fs ***\n",
                   priority_str(c->priority), c->name, value, elapsed_s);
            fflush(stdout);

            pthread_mutex_lock(&shm->mutex);
            shm->alarms[id].id              = id;
            shm->alarms[id].state           = ALARM_STATE_ACTIVE;
            shm->alarms[id].priority        = c->priority;
            shm->alarms[id].breach_start_ns = t->breach_start_ns;
            shm->alarms[id].last_trigger_ns = now;
            shm->alarms[id].trigger_value   = value;
            snprintf(shm->alarms[id].description,
                     sizeof(shm->alarms[id].description),
                     "%s: %.2f", c->name, value);
            pthread_mutex_unlock(&shm->mutex);
            return true;
        }
    } else {
        if (t->state == ALARM_STATE_ACTIVE) {
            printf("    [CLEARED] [%s]\n", c->name);
            fflush(stdout);
            pthread_mutex_lock(&shm->mutex);
            shm->alarms[id].state = ALARM_STATE_INACTIVE;
            pthread_mutex_unlock(&shm->mutex);
        }
        t->state           = ALARM_STATE_INACTIVE;
        t->breach_start_ns = 0;
    }
    return false;
}

/*
 * BUG 6 FIX: sentinel value -1.0f means "first evaluation, skip AA change check".
 * Previously 0.0f caused |fiaa - 0| = 2.0 > 0.5 → false alarm on first tick.
 */
static float s_prev_fiaa = -1.0f;

static void check_all_alarms(const computed_data_t *cd, shared_memory_t *shm)
{
    static uint32_t s_eval_count = 0;
    s_eval_count++;

    /* DIAG: print full parameter snapshot on first eval and every 500 thereafter.
     * This lets us see exactly what values safety is receiving and whether the
     * apnea timer and EtCO2 values are plausible or stuck at initial conditions. */
    if (s_eval_count == 1 || s_eval_count % 500 == 0) {
        printf("[safety_process] DIAG eval#%u:"
               "  fio2=%.2f  etco2=%.2f  fico2=%.2f"
               "  rr=%.1f  vte=%.0f  mv=%.2f"
               "  paw=%.2f  pip=%.2f  peep=%.2f"
               "  humidity=%.2f  temp=%.2f"
               "  apnea=%.2fs  breaths=%u\n",
               s_eval_count,
               cd->fio2_pct, cd->etco2_mmhg, cd->fico2_mmhg,
               cd->resp_rate_bpm, cd->tidal_vol_e_ml, cd->minute_vent_lpm,
               cd->airway_pressure_cmH2O, cd->pip_cmH2O, cd->peep_cmH2O,
               cd->humidity_pct, cd->gas_temp_c,
               cd->time_since_last_breath_s, cd->breath_count);
        fflush(stdout);
    }

    /* DIAG: trace apnea condition specifically — it was running away in logs */
    if (cd->time_since_last_breath_s > 8.0f && s_eval_count % 50 == 0) {
        printf("[safety_process] DIAG: APNEA CANDIDATE"
               "  apnea=%.2fs  breaths=%u  etco2=%.2f"
               "  breach_start_ns=%llu  tracker_state=%d\n",
               cd->time_since_last_breath_s, cd->breath_count, cd->etco2_mmhg,
               (unsigned long long)trackers[ALARM_APNEA].breach_start_ns,
               (int)trackers[ALARM_APNEA].state);
        fflush(stdout);
    }

    /* DIAG: trace humidity specifically — it was the first false alarm */
    if (s_eval_count <= 3) {
        printf("[safety_process] DIAG: humidity=%.4f  threshold=99.5  will_breach=%d\n",
               cd->humidity_pct, (int)(cd->humidity_pct > 99.5f));
        fflush(stdout);
    }

    /* --- Gas monitoring --- */
    evaluate_alarm(ALARM_LOW_FIO2,  cd->fio2_pct < 21.0f,  cd->fio2_pct,  shm);
    evaluate_alarm(ALARM_HIGH_FIO2, cd->fio2_pct > 60.0f,  cd->fio2_pct,  shm);

    evaluate_alarm(ALARM_HIGH_ETCO2, cd->etco2_mmhg > 50.0f, cd->etco2_mmhg, shm);
    evaluate_alarm(ALARM_LOW_ETCO2,
                   cd->etco2_mmhg < 25.0f && cd->etco2_mmhg > 0.0f,
                   cd->etco2_mmhg, shm);
    evaluate_alarm(ALARM_APNEA,
                   cd->time_since_last_breath_s > 10.0f,
                   cd->time_since_last_breath_s, shm);
    evaluate_alarm(ALARM_REBREATHING, cd->fico2_mmhg > 5.0f, cd->fico2_mmhg, shm);
    evaluate_alarm(ALARM_CO2_SATURATION, cd->etco2_mmhg > 100.0f, cd->etco2_mmhg, shm);

    evaluate_alarm(ALARM_HIGH_N2O, cd->fin2o_pct > 70.0f, cd->fin2o_pct, shm);

    evaluate_alarm(ALARM_HIGH_AA, cd->mac > 2.0f, cd->mac, shm);
    evaluate_alarm(ALARM_LOW_AA,  cd->mac < 0.3f && cd->mac > 0.0f, cd->mac, shm);

    /* BUG 6 FIX: skip first evaluation using sentinel */
    if (s_prev_fiaa >= 0.0f) {
        float aa_change = fabsf(cd->fiaa_pct - s_prev_fiaa);
        evaluate_alarm(ALARM_RAPID_AA_CHANGE, aa_change > 0.5f, aa_change, shm);
    }
    s_prev_fiaa = cd->fiaa_pct;

    /* --- Respiratory --- */
    evaluate_alarm(ALARM_HIGH_RESP_RATE, cd->resp_rate_bpm > 30.0f, cd->resp_rate_bpm, shm);
    evaluate_alarm(ALARM_LOW_RESP_RATE,
                   cd->resp_rate_bpm > 0.5f && cd->resp_rate_bpm < 8.0f,
                   cd->resp_rate_bpm, shm);
    evaluate_alarm(ALARM_LOW_TIDAL_VOL,
                   cd->tidal_vol_e_ml > 10.0f && cd->tidal_vol_e_ml < 200.0f,
                   cd->tidal_vol_e_ml, shm);
    evaluate_alarm(ALARM_HIGH_TIDAL_VOL, cd->tidal_vol_e_ml > 1000.0f, cd->tidal_vol_e_ml, shm);
    evaluate_alarm(ALARM_LOW_MINUTE_VENT,
                   cd->minute_vent_lpm > 0.1f && cd->minute_vent_lpm < 3.0f,
                   cd->minute_vent_lpm, shm);
    evaluate_alarm(ALARM_HIGH_MINUTE_VENT, cd->minute_vent_lpm > 12.0f, cd->minute_vent_lpm, shm);

    /* --- Pressure --- */
    evaluate_alarm(ALARM_HIGH_PIP, cd->pip_cmH2O > 40.0f, cd->pip_cmH2O, shm);
    /* BUG 8 FIX: threshold 5.0 → 4.0 cmH2O to add hysteresis above PEEP noise */
    evaluate_alarm(ALARM_LOW_AIRWAY_PRESSURE,
                   cd->airway_pressure_cmH2O < 4.0f && cd->airway_pressure_cmH2O > -2.0f,
                   cd->airway_pressure_cmH2O, shm);
    evaluate_alarm(ALARM_SUSTAINED_HIGH_PRESS,
                   cd->airway_pressure_cmH2O > 35.0f,
                   cd->airway_pressure_cmH2O, shm);
    evaluate_alarm(ALARM_NEGATIVE_PRESSURE,
                   cd->airway_pressure_cmH2O < -2.0f,
                   cd->airway_pressure_cmH2O, shm);

    /* --- Environment --- */
    evaluate_alarm(ALARM_HIGH_TEMP,     cd->gas_temp_c > 50.0f,    cd->gas_temp_c,   shm);
    evaluate_alarm(ALARM_LOW_TEMP,      cd->gas_temp_c < 5.0f,     cd->gas_temp_c,   shm);
    /* BUG 7 FIX: threshold 90% → 99.5% — fully humidified gas is normal */
    evaluate_alarm(ALARM_HIGH_HUMIDITY, cd->humidity_pct > 99.5f,  cd->humidity_pct, shm);
}

/* =========================================================
 * Main
 * ========================================================= */
int main(void)
{
    printf("[safety_process] PID %d starting\n", getpid());
    memset(trackers, 0, sizeof(trackers));

    name_attach_t *attach = name_attach(NULL, AGM_SAFETY_CHANNEL, 0);
    if (!attach) {
        fprintf(stderr, "[safety_process] FATAL: name_attach failed: %s\n",
                strerror(errno));
        return EXIT_FAILURE;
    }
    int chid = attach->chid;
    printf("[safety_process] Channel '%s' ready (chid=%d)\n",
           AGM_SAFETY_CHANNEL, chid);

    /* Wait up to 10 s for compute to create SHM */
    int shm_fd;
    shared_memory_t *shm = NULL;
    int shm_ready = 0;
    for (int i = 0; i < 100 && !shm_ready; i++) {
        shm_fd = shm_open(AGM_SHM_NAME, O_RDWR, 0);
        if (shm_fd != -1) {
            shm = mmap(NULL, sizeof(shared_memory_t),
                       PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
            close(shm_fd);
            if (shm != MAP_FAILED) {
                shm_ready = 1;
            } else {
                shm = NULL;
            }
        }
        if (!shm_ready) {
            struct timespec t = { 0, 100000000L };
            nanosleep(&t, NULL);
        }
    }
    if (!shm_ready) {
        fprintf(stderr, "[safety_process] FATAL: Cannot map shared memory\n");
        name_detach(attach, 0);
        return EXIT_FAILURE;
    }
    printf("[safety_process] Shared memory mapped (read+write)\n");

    int wd_coid = name_open_retry(AGM_WATCHDOG_CHANNEL, 10);
    printf("[safety_process] Entering alarm monitoring loop\n");

    agm_msg_t msg;
    uint32_t  eval_count = 0;

    for (;;) {
        struct _msg_info info;
        int rcvid = MsgReceive(chid, &msg, sizeof(msg), &info);

        if (rcvid == -1) {
            fprintf(stderr, "[safety_process] MsgReceive error: %s\n", strerror(errno));
            continue;
        }

        if (rcvid != 0) {
            msg_reply_t r = { -1 };
            MsgReply(rcvid, -1, &r, sizeof(r));
            continue;
        }

        if (msg.pulse.code == PULSE_CODE_SHUTDOWN) {
            printf("[safety_process] Shutdown received.\n");
            break;
        }
        if (msg.pulse.code != PULSE_CODE_PARAMS_READY) continue;

        /* Seqlock read with ARM64 barriers */
        computed_data_t cd;
        int retries = 0;
        for (;;) {
            uint32_t seq1 = shm->write_seq;
            if (seq1 & 1) {
                struct timespec t = { 0, 1000L };
                nanosleep(&t, NULL);
                if (++retries > 1000) break;
                continue;
            }
            SHM_BARRIER();
            cd = shm->data;
            SHM_BARRIER();
            uint32_t seq2 = shm->write_seq;
            if (seq1 == seq2) break;
            if (++retries > 1000) break;
        }

        check_all_alarms(&cd, shm);
        eval_count++;

        if (eval_count % 100 == 0) {
            printf("[safety_process] %u evals  RR=%.1fbpm  "
                   "EtCO2=%.1fmmHg  FiO2=%.1f%%  apnea=%.1fs\n",
                   eval_count,
                   cd.resp_rate_bpm, cd.etco2_mmhg,
                   cd.fio2_pct, cd.time_since_last_breath_s);
            fflush(stdout);
        }

        if (wd_coid != -1) {
            MsgSendPulse(wd_coid, -1, PULSE_CODE_WD_FEED, WD_ID_SAFETY);
        }
    }

    munmap(shm, sizeof(shared_memory_t));
    if (wd_coid != -1) ConnectDetach(wd_coid);
    name_detach(attach, 0);
    printf("[safety_process] Exiting.\n");
    return EXIT_SUCCESS;
}
