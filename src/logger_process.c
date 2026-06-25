/*
 * logger_process.c  —  AGM Data Logger Process
 *
 * ROLE:    Application Layer (Layer 4) — background logging
 * PERIOD:  1 Hz (triggered by PULSE_CODE_LOG_READY pulse from compute)
 * IPC IN:  MsgReceive(pulse LOG_READY) ← compute_process
 * DATA IN: /agm_log shared memory      ← compute_process (seqlock)
 * IPC OUT: MsgSendPulse(WD_FEED)       → watchdog_process
 *          stdout (formatted parameter table)
 *
 * KEY FIX vs previous version:
 *   Was: MsgReceive(computed_data_t) — compute sent full struct via
 *        blocking MsgSend, which stalled the entire pipeline at 1 Hz.
 *
 *   Now: compute writes to /agm_log SHM and sends a non-blocking pulse.
 *        Logger wakes on the pulse, reads from SHM under seqlock, prints.
 *        Compute is never blocked by logger's I/O.
 *
 * PRIORITY:
 *   Lowest of all AGM processes. If the system is under load, the logger
 *   pulse may be queued and processed late — this is acceptable because
 *   logging is not safety-critical. A missed log tick means one missing
 *   row in the output, not a patient safety event.
 *
 * VIVA NOTE — why seqlock for log SHM?
 *   Logger only reads; compute only writes. A seqlock gives a zero-cost
 *   reader path: no mutex acquisition needed unless a write is in progress
 *   (which takes ~1 µs). This is ideal for a low-priority reader that
 *   must never block the writer.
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
#include <time.h>

#include "common/agm_types.h"
#include "common/ipc_common.h"

/* =========================================================
 * Log SHM layout — must match compute_process.c definition
 * ========================================================= */
typedef struct {
    uint32_t        write_seq;
    computed_data_t data;
} log_shm_t;

/* =========================================================
 * Formatted output helpers
 * ========================================================= */
static void print_separator(void)
{
    printf("+-%-20s-+-%-10s-+-%-10s-+\n",
           "--------------------", "----------", "----------");
}

static void print_param(const char *name, float val, const char *unit)
{
    printf("| %-20s | %10.3f | %-10s |\n", name, val, unit);
}

static void log_snapshot(const computed_data_t *cd, uint32_t log_seq)
{
    printf("\n");
    printf("╔══════════════════════════════════════════════╗\n");
    printf("║  AGM LOG #%05u  t=%.3fs\n",
           log_seq, (double)cd->timestamp_ns * 1e-9);
    printf("╚══════════════════════════════════════════════╝\n");

    print_separator();
    printf("| %-20s | %-10s | %-10s |\n", "PARAMETER", "VALUE", "UNIT");
    print_separator();

    printf("| %-20s |\n", "-- GAS MONITORING --");
    print_param("FiO2",          cd->fio2_pct,        "%");
    print_param("EtO2",          cd->eto2_pct,        "%");
    print_param("FiCO2",         cd->fico2_mmhg,      "mmHg");
    print_param("EtCO2",         cd->etco2_mmhg,      "mmHg");
    print_param("FiN2O",         cd->fin2o_pct,       "%");
    print_param("EtN2O",         cd->etn2o_pct,       "%");
    print_param("FiAA",          cd->fiaa_pct,        "%");
    print_param("EtAA",          cd->etaa_pct,        "%");
    print_param("MAC",           cd->mac,             "xMAC");
    print_param("MAC-Age",       cd->mac_age,         "xMAC");

    printf("| %-20s |\n", "-- RESPIRATORY --");
    print_param("Resp Rate",     cd->resp_rate_bpm,   "bpm");
    print_param("VTi",           cd->tidal_vol_i_ml,  "mL");
    print_param("VTe",           cd->tidal_vol_e_ml,  "mL");
    print_param("Min Vent",      cd->minute_vent_lpm, "L/min");
    print_param("Flow Rate",     cd->flow_rate_lpm,   "L/min");

    printf("| %-20s |\n", "-- PRESSURE --");
    print_param("Airway Press",  cd->airway_pressure_cmH2O, "cmH2O");
    print_param("PIP",           cd->pip_cmH2O,       "cmH2O");
    print_param("PEEP",          cd->peep_cmH2O,      "cmH2O");
    print_param("Pmean",         cd->pmean_cmH2O,     "cmH2O");

    printf("| %-20s |\n", "-- DERIVED --");
    print_param("Dyn Compliance", cd->dynamic_compliance, "mL/cmH2O");
    print_param("Stat Compliance",cd->static_compliance,  "mL/cmH2O");

    printf("| %-20s |\n", "-- ENVIRONMENT --");
    print_param("Gas Temp",      cd->gas_temp_c,      "C");
    print_param("Humidity",      cd->humidity_pct,    "% RH");
    print_param("Atm Pressure",  cd->atm_pressure_pa, "Pa");

    print_separator();

    if (cd->time_since_last_breath_s > 5.0f) {
        printf("| !! APNEA RISK: %.1fs since last breath\n",
               cd->time_since_last_breath_s);
    }
    printf("| Breath count: %u  Apnea timer: %.1fs\n",
           cd->breath_count, cd->time_since_last_breath_s);
    printf("\n");
    fflush(stdout);
}

/* =========================================================
 * Main
 * ========================================================= */
int main(void)
{
    printf("[logger_process] PID %d starting\n", getpid());

    /* ---- Attach own channel ------------------------------------------- */
    name_attach_t *attach = name_attach(NULL, AGM_LOGGER_CHANNEL, 0);
    if (!attach) {
        fprintf(stderr, "[logger_process] FATAL: name_attach failed: %s\n",
                strerror(errno));
        return EXIT_FAILURE;
    }
    int chid = attach->chid;
    printf("[logger_process] Channel '%s' ready (chid=%d)\n",
           AGM_LOGGER_CHANNEL, chid);

    /* ---- Map log shared memory (read-only) ---------------------------- */
    /*
     * Logger only reads from log_shm — never writes. PROT_READ is correct
     * and is the minimal permission. We retry for up to 10 s to allow
     * compute_process time to create it.
     */
    log_shm_t *log_shm = NULL;
    for (int i = 0; i < 100 && log_shm == NULL; i++) {
        int fd = shm_open(AGM_LOG_SHM_NAME, O_RDONLY, 0);
        if (fd != -1) {
            void *m = mmap(NULL, sizeof(log_shm_t), PROT_READ,
                           MAP_SHARED, fd, 0);
            close(fd);
            if (m != MAP_FAILED) {
                log_shm = (log_shm_t *)m;
            }
        }
        if (log_shm == NULL) {
            struct timespec t = { 0, 100000000L }; /* 100 ms */
            nanosleep(&t, NULL);
        }
    }
    if (log_shm == NULL) {
        fprintf(stderr, "[logger_process] WARNING: cannot map log SHM '%s' — "
                "will log zeros\n", AGM_LOG_SHM_NAME);
        /* Non-fatal: logger will still receive pulses but read nothing */
    } else {
        printf("[logger_process] Log SHM '%s' mapped (read-only)\n",
               AGM_LOG_SHM_NAME);
    }

    /* ---- Connect to watchdog ------------------------------------------ */
    int wd_coid = name_open_retry(AGM_WATCHDOG_CHANNEL, 10);
    printf("[logger_process] DIAG: wd_coid=%d  log_shm=%p\n",
           wd_coid, (void *)log_shm);
    fflush(stdout);

    agm_msg_t msg;
    uint32_t  log_seq = 0;

    printf("[logger_process] Ready — waiting for LOG_READY pulses\n");

    /* ================================================================
     * MAIN RECEIVE LOOP
     * Woken by PULSE_CODE_LOG_READY from compute_process at 1 Hz.
     * ================================================================ */
    for (;;) {
        struct _msg_info info;
        int rcvid = MsgReceive(chid, &msg, sizeof(msg), &info);

        if (rcvid == -1) {
            fprintf(stderr, "[logger_process] MsgReceive error: %s\n",
                    strerror(errno));
            continue;
        }

        /* We only handle pulses — no synchronous messages expected */
        if (rcvid != 0) {
            msg_reply_t r = { -1 };
            MsgReply(rcvid, -1, &r, sizeof(r));
            continue;
        }

        if (msg.pulse.code == PULSE_CODE_SHUTDOWN) {
            printf("[logger_process] Shutdown received.\n");
            break;
        }

        if (msg.pulse.code != PULSE_CODE_LOG_READY) {
            printf("[logger_process] DIAG: unexpected pulse code=%d (expected %d)\n",
                   (int)msg.pulse.code, (int)PULSE_CODE_LOG_READY);
            fflush(stdout);
            continue;
        }

        printf("[logger_process] DIAG: LOG_READY pulse #%u received"
               "  shm=%s  write_seq=%u\n",
               log_seq + 1,
               log_shm ? "OK" : "NULL",
               log_shm ? log_shm->write_seq : 0);
        fflush(stdout);

        /* ---- Read log snapshot from SHM under seqlock ----------------- */
        computed_data_t cd;
        memset(&cd, 0, sizeof(cd));

        if (log_shm != NULL) {
            int tries = 0;
            for (;;) {
                uint32_t seq1 = log_shm->write_seq;
                if (seq1 & 1) {
                    struct timespec t = { 0, 1000L };
                    nanosleep(&t, NULL);
                    if (++tries > 5000) {
                        printf("[logger_process] DIAG: seqlock spin timeout"
                               "  seq=%u  tries=%d\n", seq1, tries);
                        fflush(stdout);
                        break;
                    }
                    continue;
                }
                SHM_BARRIER();
                cd   = log_shm->data;
                SHM_BARRIER();
                uint32_t seq2 = log_shm->write_seq;
                if (seq1 == seq2) {
                    printf("[logger_process] DIAG: SHM read OK"
                           "  seq=%u  fio2=%.1f  etco2=%.1f  apnea=%.1fs\n",
                           seq1, cd.fio2_pct, cd.etco2_mmhg,
                           cd.time_since_last_breath_s);
                    fflush(stdout);
                    break;
                }
                if (++tries > 5000) {
                    printf("[logger_process] DIAG: seqlock torn timeout"
                           "  seq1=%u seq2=%u\n", seq1, seq2);
                    fflush(stdout);
                    break;
                }
            }
        }

        /* ---- Print snapshot ------------------------------------------- */
        log_snapshot(&cd, ++log_seq);

        /* ---- Heartbeat to watchdog ------------------------------------- */
        if (wd_coid != -1) {
            MsgSendPulse(wd_coid, -1, PULSE_CODE_WD_FEED, WD_ID_LOGGER);
        }
    }

    if (log_shm) munmap(log_shm, sizeof(log_shm_t));
    if (wd_coid != -1) ConnectDetach(wd_coid);
    name_detach(attach, 0);
    printf("[logger_process] Exiting.\n");
    return EXIT_SUCCESS;
}
