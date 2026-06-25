/*
 * gui_process.c  —  AGM Anaesthesia Gas Monitor GUI Process
 *
 * ROLE:    Application Layer (Layer 4) — real-time parameter display
 * DATA IN: POSIX shared memory /agm_params  (PROT_READ|PROT_WRITE, seqlock)
 *          shm->data    : computed_data_t   (written by compute_process)
 *          shm->alarms[]: alarm_t[]         (written by safety_process)
 * DISPLAY: LVGL 9.x on QNX Screen API — 1920x1080 dark medical theme
 *
 * CHANGES FROM v3 (GUI FREEZE FIX):
 *   ROOT CAUSE OF FROZEN GUI:
 *     lv_qnx_event_process() is a BLOCKING call — it waits for a Screen
 *     event (mouse/keyboard) before returning. Since the display runs
 *     unattended, no events arrive, so the call never returns. This meant
 *     lv_tick_get(), all data-update if-blocks, and lv_timer_handler()
 *     were never reached. The first frame rendered and then froze forever.
 *
 *   FIX — timer-driven architecture:
 *     Replaced the hand-rolled loop with the correct QNX LVGL pattern:
 *       1. Register data update logic as an lv_timer (20 ms period).
 *       2. Hand control to lv_qnx_event_loop(), which internally calls
 *          lv_timer_handler() on the correct schedule AND drains Screen
 *          events without blocking between events.
 *     The data_update_cb() timer fires every 20 ms regardless of whether
 *     Screen events arrive. Labels are marked dirty by lv_label_set_text()
 *     and LVGL redraws them on the next render pass — values now update.
 *
 *   Other changes:
 *   - lv_tick_set_cb(get_tick_ms) removed. lv_qnx_window_create() sets
 *     its own tick source internally; calling it again afterwards was a
 *     no-op at best and confusing at worst. Tick source is now implicit.
 *   - Blink counter incremented inside data_update_cb (every 20 ms call,
 *     use modulo 25 for a 500 ms period).
 *   - SHM reconnect and alarm refresh done inside data_update_cb with
 *     internal tick counters — no external timing loop needed.
 *   - Diagnostic print every 5 s via a separate lv_timer (250 calls
 *     at 20 ms each = 5000 ms).
 *
 * LAYOUT (1920 x 1080):
 * +------------------------------------------------------------------+
 * | HEADER  70px: title | breath count | apnea timer | status | clock|
 * +----------------+----------------+----------------+---------------+
 * | GAS     (left) | RESP  (centre) | PRESSURE       | ENV (right)  |
 * | 10 params      | 5 params       | 6 params       | 3 + derived  |
 * +----------------+----------------+----------------+---------------+
 * | ALARM BAR 110px: up to 5 active alarms as colour tiles           |
 * +------------------------------------------------------------------+
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <pthread.h>
#include <time.h>
#include <math.h>

#include "lvgl/lvgl.h"
#include "common/agm_types.h"
#include "common/ipc_common.h"

/* =========================================================
 * Layout constants — tuned for 1920x1080, 10-inch display
 * ========================================================= */
#define SCR_W        1920
#define SCR_H        1080
#define HEADER_H       70
#define ALARM_H       110
#define PANEL_Y       (HEADER_H + 2)
#define PANEL_H       (SCR_H - HEADER_H - ALARM_H - 6)
#define PANEL_W       (SCR_W / 4)

/* =========================================================
 * Medical monitor colour palette
 * ========================================================= */
#define C_BG         0x080810
#define C_PANEL      0x0e0e1c
#define C_HEADER     0x0a0a18
#define C_BORDER     0x222240
#define C_SEP        0x2a2a50

#define C_O2         0x00d4ff
#define C_CO2        0xffdd00
#define C_AGENT      0xcc80ff
#define C_N2O        0xdd80ff
#define C_RESP       0x00e8a0
#define C_PRESS      0x40ff60
#define C_ENV        0xff9020

#define C_LABEL      0x9090b0
#define C_VALUE      0xffffff
#define C_UNIT       0x606080
#define C_TITLE      0x7090ff
#define C_DIM        0x404060

#define C_ALM_CRIT   0xff1010
#define C_ALM_CRIT2  0x7a0000
#define C_ALM_HIGH   0xff6600
#define C_ALM_MED    0xddcc00
#define C_ALM_TXT    0xffffff
#define C_OK         0x10cc10
#define C_WARN       0xff9900

/* =========================================================
 * Fonts
 * NOTE: F_BIG uses montserrat_28, NOT 36.
 *   montserrat_36 is NOT compiled in the default lv_conf.h.
 *   If you add LV_FONT_MONTSERRAT_36 1 to lv_conf.h, change
 *   F_BIG back to &lv_font_montserrat_36 for larger numerics.
 * ========================================================= */
#define F_HUGE    &lv_font_montserrat_48
#define F_BIG     &lv_font_montserrat_28
#define F_MED     &lv_font_montserrat_28
#define F_SMALL   &lv_font_montserrat_20
#define F_TINY    &lv_font_montserrat_16
#define F_MICRO   &lv_font_montserrat_14

/* =========================================================
 * Parameter tile
 * ========================================================= */
typedef struct {
    lv_obj_t *row;
    lv_obj_t *lbl_name;
    lv_obj_t *lbl_val;
    lv_obj_t *lbl_unit;
    uint32_t  normal_col;
    float     lo;
    float     hi;
    int       decimals;
} tile_t;

/* =========================================================
 * GUI widget handles
 * ========================================================= */
static lv_obj_t *w_clock;
static lv_obj_t *w_status;
static lv_obj_t *w_breaths;
static lv_obj_t *w_apnea_hdr;

#define ALARM_SLOTS 5
static lv_obj_t *w_alarm_slot[ALARM_SLOTS];
static lv_obj_t *w_alarm_pri[ALARM_SLOTS];
static lv_obj_t *w_alarm_name[ALARM_SLOTS];
static lv_obj_t *w_alarm_val[ALARM_SLOTS];

enum TileIdx {
    TI_FIO2, TI_ETO2, TI_FICO2, TI_ETCO2,
    TI_FIN2O, TI_ETN2O, TI_FIAA, TI_ETAA,
    TI_MAC, TI_MACAGE,
    TI_RR, TI_VTI, TI_VTE, TI_MV, TI_FLOW,
    TI_PAW, TI_PIP, TI_PEEP, TI_PMEAN, TI_CDYN, TI_CSTAT,
    TI_TEMP, TI_HUMID, TI_ATM,
    TI_COUNT
};

static tile_t tiles[TI_COUNT];

/* =========================================================
 * Shared memory
 * ========================================================= */
static shared_memory_t *s_shm    = NULL;
static bool             s_shm_ok = false;
static computed_data_t  s_cd;
static alarm_t          s_alarms[ALARM_COUNT];

static int s_consecutive_read_fails = 0;
#define MAX_CONSECUTIVE_FAILS  100

/* =========================================================
 * Blink state and demo tick counter
 * ========================================================= */
static uint32_t s_blink     = 0;   /* incremented every 20 ms call;
                                       use (s_blink % 25 == 0) for 500 ms */
static uint64_t s_demo_tick = 0;

/* =========================================================
 * Internal tick counters for sub-rate tasks inside the 20 ms timer
 * ========================================================= */
static uint32_t s_alarm_tick = 0;   /* alarm refresh every 250 ms = 12 calls  */
static uint32_t s_shm_tick   = 0;   /* SHM reconnect every 2 s   = 100 calls  */
static uint32_t s_diag_tick  = 0;   /* diagnostic print every 5 s = 250 calls */
static uint32_t s_live_count = 0;
static uint32_t s_demo_count = 0;

/* =========================================================
 * SHM connection
 * ========================================================= */
static void try_connect_shm(void)
{
    if (s_shm_ok) return;

    int shm_fd = shm_open(AGM_SHM_NAME, O_RDWR, 0);
    if (shm_fd == -1) return;   /* not yet created — normal at startup */

    shared_memory_t *m = mmap(NULL, sizeof(shared_memory_t),
                               PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    close(shm_fd);

    if (m == MAP_FAILED) {
        fprintf(stderr, "[gui_process] mmap failed: %s\n", strerror(errno));
        return;
    }

    s_shm    = m;
    s_shm_ok = true;
    s_consecutive_read_fails = 0;
    printf("[gui_process] Shared memory connected — switching to LIVE mode\n");
    fflush(stdout);
}

static void disconnect_shm(void)
{
    if (!s_shm_ok) return;
    munmap(s_shm, sizeof(shared_memory_t));
    s_shm    = NULL;
    s_shm_ok = false;
    s_consecutive_read_fails = 0;
    printf("[gui_process] Shared memory disconnected — reverting to DEMO mode\n");
    fflush(stdout);
}

/* =========================================================
 * SHM data read (seqlock)
 * ========================================================= */
static bool shm_read_data(computed_data_t *out)
{
    if (!s_shm_ok) return false;

    int tries = 0;
    for (;;) {
        uint32_t seq1 = s_shm->write_seq;

        if (seq1 & 1) {
            struct timespec t = { 0, 1000L };
            nanosleep(&t, NULL);
            if (++tries > 5000) {
                fprintf(stderr, "[gui_process] WARNING: seqlock spin timeout "
                        "(seq=%u)\n", seq1);
                return false;
            }
            continue;
        }

        SHM_BARRIER();
        *out = s_shm->data;
        SHM_BARRIER();
        uint32_t seq2 = s_shm->write_seq;

        if (seq1 == seq2) return true;

        if (++tries > 5000) {
            fprintf(stderr, "[gui_process] WARNING: seqlock torn-copy timeout "
                    "(seq1=%u seq2=%u)\n", seq1, seq2);
            return false;
        }
    }
}

static void shm_read_alarms(alarm_t *out)
{
    if (!s_shm_ok) return;
    if (pthread_mutex_trylock(&s_shm->mutex) == 0) {
        memcpy(out, s_shm->alarms, sizeof(s_shm->alarms));
        pthread_mutex_unlock(&s_shm->mutex);
    }
}

/* =========================================================
 * Demo mode — animated physiological data
 * ========================================================= */
static void update_demo_data(void)
{
    s_demo_tick++;
    double t  = (double)s_demo_tick * 0.02;
    double pi = 3.14159265358979;

    double breath_phase = fmod(t, 4.0) / 4.0;
    s_cd.fio2_pct              = 40.0f + (float)(2.0 * sin(2*pi*t/60.0));
    s_cd.eto2_pct              = s_cd.fio2_pct - 5.0f;
    s_cd.fico2_mmhg            = 1.5f  + (float)(0.05 * sin(2*pi*t/7.3));
    s_cd.etco2_mmhg            = 38.0f + (float)(1.5  * sin(2*pi*t/4.0 + pi));
    s_cd.fin2o_pct             = 50.0f + (float)(0.2  * sin(2*pi*t/13.0));
    s_cd.etn2o_pct             = s_cd.fin2o_pct * 0.95f;
    s_cd.fiaa_pct              = 2.0f  + (float)(0.001 * (s_demo_tick % 500));
    if (s_cd.fiaa_pct > 4.0f) s_cd.fiaa_pct = 2.0f;
    s_cd.etaa_pct              = s_cd.fiaa_pct * 0.90f;
    s_cd.mac                   = s_cd.fiaa_pct / 2.05f;
    s_cd.mac_age               = s_cd.mac;

    s_cd.flow_rate_lpm         = (float)(30.0 * sin(2*pi * (t/4.0)));
    s_cd.resp_rate_bpm         = 15.0f;
    s_cd.tidal_vol_i_ml        = 500.0f + (float)(10.0 * sin(2*pi*t/60.0));
    s_cd.tidal_vol_e_ml        = s_cd.tidal_vol_i_ml - 10.0f;
    s_cd.minute_vent_lpm       = s_cd.resp_rate_bpm * s_cd.tidal_vol_e_ml / 1000.0f;

    double paw_phase = (breath_phase < 0.4)
        ? 0.5*(1.0 - cos(pi * breath_phase / 0.4))
        : exp(-4.0 * (breath_phase - 0.4) / 0.6);
    s_cd.airway_pressure_cmH2O = (float)(5.0 + 15.0 * paw_phase);
    s_cd.pip_cmH2O             = 20.0f;
    s_cd.peep_cmH2O            = 5.0f;
    s_cd.pmean_cmH2O           = 10.0f;
    s_cd.dynamic_compliance    = 33.3f;
    s_cd.static_compliance     = 28.3f;

    s_cd.gas_temp_c            = 37.0f + (float)(0.05 * sin(2*pi*t/17.0));
    s_cd.humidity_pct          = 100.0f;
    s_cd.atm_pressure_pa       = 101325.0f;
    s_cd.breath_count          = (uint32_t)(t / 4.0);
    s_cd.time_since_last_breath_s = (float)fmod(t, 4.0);
}

/* =========================================================
 * Style helpers
 * ========================================================= */
static void set_bg(lv_obj_t *o, uint32_t col, int radius)
{
    lv_obj_set_style_bg_color(o,  lv_color_hex(col), 0);
    lv_obj_set_style_bg_opa(o,    LV_OPA_COVER,       0);
    lv_obj_set_style_radius(o,    radius,              0);
    lv_obj_set_style_border_width(o, 1,                0);
    lv_obj_set_style_border_color(o, lv_color_hex(C_BORDER), 0);
    lv_obj_set_style_pad_all(o,   0,                   0);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
}

static lv_obj_t *mklabel(lv_obj_t *parent,
                           const char *text,
                           const lv_font_t *font,
                           uint32_t col)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l,  font,              0);
    lv_obj_set_style_text_color(l, lv_color_hex(col), 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
    return l;
}

/* =========================================================
 * Tile creation and update
 * ========================================================= */
static void tile_create(tile_t *t, lv_obj_t *parent,
                         const char *name, const char *unit,
                         uint32_t col, float lo, float hi, int dec)
{
    t->normal_col = col;
    t->lo         = lo;
    t->hi         = hi;
    t->decimals   = dec;

    t->row = lv_obj_create(parent);
    lv_obj_set_size(t->row, LV_PCT(100), LV_SIZE_CONTENT);
    set_bg(t->row, C_PANEL, 4);
    lv_obj_set_style_pad_ver(t->row, 7, 0);
    lv_obj_set_style_pad_hor(t->row, 10, 0);
    lv_obj_set_flex_flow(t->row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(t->row,
        LV_FLEX_ALIGN_SPACE_BETWEEN,
        LV_FLEX_ALIGN_CENTER,
        LV_FLEX_ALIGN_CENTER);

    t->lbl_name = mklabel(t->row, name, F_SMALL, C_LABEL);
    lv_obj_set_flex_grow(t->lbl_name, 1);

    t->lbl_val = mklabel(t->row, "--.-", F_BIG, col);
    lv_obj_set_style_min_width(t->lbl_val, 130, 0);
    lv_obj_set_style_text_align(t->lbl_val, LV_TEXT_ALIGN_RIGHT, 0);

    t->lbl_unit = mklabel(t->row, unit, F_TINY, C_UNIT);
    lv_obj_set_style_min_width(t->lbl_unit, 70, 0);
    lv_obj_set_style_pad_left(t->lbl_unit, 6, 0);
}

static void tile_set(tile_t *t, float val)
{
    char buf[24];
    switch (t->decimals) {
        case 0:  snprintf(buf, sizeof(buf), "%.0f", val); break;
        case 1:  snprintf(buf, sizeof(buf), "%.1f", val); break;
        case 2:  snprintf(buf, sizeof(buf), "%.2f", val); break;
        default: snprintf(buf, sizeof(buf), "%.3f", val); break;
    }
    lv_label_set_text(t->lbl_val, buf);

    bool lo_breach = (t->lo > -1e29f && val < t->lo);
    bool hi_breach = (t->hi <  1e29f && val > t->hi);
    uint32_t col = t->normal_col;
    if (lo_breach || hi_breach) {
        col = (s_blink % 25 < 12) ? C_ALM_CRIT : C_ALM_HIGH;
    }
    lv_obj_set_style_text_color(t->lbl_val, lv_color_hex(col), 0);
}

/* =========================================================
 * Panel helper
 * ========================================================= */
static lv_obj_t *make_panel(lv_obj_t *parent,
                              const char *title, uint32_t title_col,
                              int x, int y, int w, int h)
{
    lv_obj_t *p = lv_obj_create(parent);
    lv_obj_set_pos(p, x, y);
    lv_obj_set_size(p, w - 2, h);
    set_bg(p, C_PANEL, 6);
    lv_obj_set_style_pad_all(p, 8, 0);
    lv_obj_set_flex_flow(p, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(p, 5, 0);

    lv_obj_t *ttl = mklabel(p, title, F_TINY, title_col);
    lv_obj_set_style_pad_bottom(ttl, 3, 0);

    lv_obj_t *sep = lv_obj_create(p);
    lv_obj_set_size(sep, LV_PCT(100), 2);
    lv_obj_set_style_bg_color(sep, lv_color_hex(title_col), 0);
    lv_obj_set_style_bg_opa(sep, LV_OPA_50, 0);
    lv_obj_set_style_border_width(sep, 0, 0);
    lv_obj_set_style_pad_all(sep, 0, 0);

    return p;
}

/* =========================================================
 * GUI build
 * ========================================================= */
static void gui_build(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    /* Header */
    lv_obj_t *hdr = lv_obj_create(scr);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_size(hdr, SCR_W, HEADER_H);
    set_bg(hdr, C_HEADER, 0);
    lv_obj_set_style_border_width(hdr, 2, 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);
    lv_obj_set_style_border_color(hdr, lv_color_hex(C_SEP), 0);

    lv_obj_t *ttl = mklabel(hdr, "AGM  Anaesthesia Gas Monitor", F_MED, C_TITLE);
    lv_obj_align(ttl, LV_ALIGN_LEFT_MID, 14, 0);

    w_breaths = mklabel(hdr, "Breaths: ---", F_SMALL, C_RESP);
    lv_obj_align(w_breaths, LV_ALIGN_CENTER, -220, 0);

    w_apnea_hdr = mklabel(hdr, "Apnea: 0.0s", F_SMALL, C_CO2);
    lv_obj_align(w_apnea_hdr, LV_ALIGN_CENTER, 0, 0);

    w_status = mklabel(hdr, "WAIT", F_SMALL, C_WARN);
    lv_obj_align(w_status, LV_ALIGN_RIGHT_MID, -140, 0);

    w_clock = mklabel(hdr, "00:00:00", F_SMALL, C_LABEL);
    lv_obj_align(w_clock, LV_ALIGN_RIGHT_MID, -14, 0);

    /* Gas panel */
    lv_obj_t *gas = make_panel(scr, "GAS MONITORING", C_O2,
                                0, PANEL_Y, PANEL_W, PANEL_H);
    tile_create(&tiles[TI_FIO2],   gas, "FiO2",    "%",      C_O2,    21.0f,  60.0f, 1);
    tile_create(&tiles[TI_ETO2],   gas, "EtO2",    "%",      C_O2,    16.0f,  50.0f, 1);
    tile_create(&tiles[TI_FICO2],  gas, "FiCO2",   "mmHg",   C_CO2,  -1e30f,   5.0f, 1);
    tile_create(&tiles[TI_ETCO2],  gas, "EtCO2",   "mmHg",   C_CO2,   25.0f,  50.0f, 1);
    tile_create(&tiles[TI_FIN2O],  gas, "FiN2O",   "%",      C_N2O,  -1e30f,  70.0f, 1);
    tile_create(&tiles[TI_ETN2O],  gas, "EtN2O",   "%",      C_N2O,  -1e30f,  70.0f, 1);
    tile_create(&tiles[TI_FIAA],   gas, "FiAA",    "%",      C_AGENT, -1e30f,  4.0f, 2);
    tile_create(&tiles[TI_ETAA],   gas, "EtAA",    "%",      C_AGENT, -1e30f,  4.0f, 2);
    tile_create(&tiles[TI_MAC],    gas, "MAC",      "xMAC",   C_AGENT, -1e30f,  2.0f, 2);
    tile_create(&tiles[TI_MACAGE], gas, "MAC-Age",  "xMAC",   C_AGENT, -1e30f,  2.0f, 2);

    /* Respiratory panel */
    lv_obj_t *resp = make_panel(scr, "RESPIRATORY", C_RESP,
                                 PANEL_W, PANEL_Y, PANEL_W, PANEL_H);
    tile_create(&tiles[TI_RR],   resp, "Resp Rate", "bpm",   C_RESP,   8.0f, 30.0f, 1);
    tile_create(&tiles[TI_VTI],  resp, "VTi",       "mL",    C_RESP, 200.0f,1000.0f, 0);
    tile_create(&tiles[TI_VTE],  resp, "VTe",       "mL",    C_RESP, 200.0f,1000.0f, 0);
    tile_create(&tiles[TI_MV],   resp, "Min Vent",  "L/min", C_RESP,   3.0f, 12.0f, 1);
    tile_create(&tiles[TI_FLOW], resp, "Flow",      "L/min", C_RESP, -1e30f, 1e30f, 1);

    /* Pressure panel */
    lv_obj_t *pres = make_panel(scr, "PRESSURE", C_PRESS,
                                 PANEL_W*2, PANEL_Y, PANEL_W, PANEL_H);
    tile_create(&tiles[TI_PAW],   pres, "Airway",   "cmH2O", C_PRESS, -1e30f, 40.0f, 1);
    tile_create(&tiles[TI_PIP],   pres, "PIP",      "cmH2O", C_PRESS, -1e30f, 40.0f, 1);
    tile_create(&tiles[TI_PEEP],  pres, "PEEP",     "cmH2O", C_PRESS, -1e30f, 20.0f, 1);
    tile_create(&tiles[TI_PMEAN], pres, "Pmean",    "cmH2O", C_PRESS, -1e30f, 30.0f, 1);
    tile_create(&tiles[TI_CDYN],  pres, "Cdyn",   "mL/cmH2O",C_PRESS, -1e30f,1e30f, 1);
    tile_create(&tiles[TI_CSTAT], pres, "Cstat",  "mL/cmH2O",C_PRESS, -1e30f,1e30f, 1);

    /* Environment panel */
    lv_obj_t *env = make_panel(scr, "ENVIRONMENT", C_ENV,
                                PANEL_W*3, PANEL_Y, PANEL_W, PANEL_H);
    tile_create(&tiles[TI_TEMP],  env, "Gas Temp",  "C",     C_ENV,    5.0f, 50.0f, 1);
    tile_create(&tiles[TI_HUMID], env, "Humidity",  "% RH",  C_ENV,  -1e30f, 90.0f, 1);
    tile_create(&tiles[TI_ATM],   env, "Atm Press", "Pa",    C_ENV,  -1e30f,1e30f,  0);

    /* Alarm bar */
    lv_obj_t *alarm_bar = lv_obj_create(scr);
    lv_obj_set_pos(alarm_bar, 0, SCR_H - ALARM_H);
    lv_obj_set_size(alarm_bar, SCR_W, ALARM_H);
    set_bg(alarm_bar, C_PANEL, 0);
    lv_obj_set_flex_flow(alarm_bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(alarm_bar,
        LV_FLEX_ALIGN_SPACE_EVENLY,
        LV_FLEX_ALIGN_CENTER,
        LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(alarm_bar, 8, 0);
    lv_obj_set_style_pad_row(alarm_bar, 0, 0);
    lv_obj_set_style_pad_column(alarm_bar, 6, 0);

    int slot_w = (SCR_W - 20) / ALARM_SLOTS - 6;
    for (int i = 0; i < ALARM_SLOTS; i++) {
        lv_obj_t *slot = lv_obj_create(alarm_bar);
        lv_obj_set_size(slot, slot_w, ALARM_H - 16);
        set_bg(slot, C_PANEL, 6);
        lv_obj_set_flex_flow(slot, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(slot,
            LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_all(slot, 4, 0);

        w_alarm_slot[i] = slot;
        w_alarm_pri[i]  = mklabel(slot, "",        F_MICRO, C_OK);
        w_alarm_name[i] = mklabel(slot, "-- OK --", F_TINY,  C_OK);
        w_alarm_val[i]  = mklabel(slot, "",        F_SMALL, C_OK);
    }
}

/* =========================================================
 * Update functions
 * ========================================================= */
static void update_tiles(const computed_data_t *cd)
{
    tile_set(&tiles[TI_FIO2],   cd->fio2_pct);
    tile_set(&tiles[TI_ETO2],   cd->eto2_pct);
    tile_set(&tiles[TI_FICO2],  cd->fico2_mmhg);
    tile_set(&tiles[TI_ETCO2],  cd->etco2_mmhg);
    tile_set(&tiles[TI_FIN2O],  cd->fin2o_pct);
    tile_set(&tiles[TI_ETN2O],  cd->etn2o_pct);
    tile_set(&tiles[TI_FIAA],   cd->fiaa_pct);
    tile_set(&tiles[TI_ETAA],   cd->etaa_pct);
    tile_set(&tiles[TI_MAC],    cd->mac);
    tile_set(&tiles[TI_MACAGE], cd->mac_age);
    tile_set(&tiles[TI_RR],     cd->resp_rate_bpm);
    tile_set(&tiles[TI_VTI],    cd->tidal_vol_i_ml);
    tile_set(&tiles[TI_VTE],    cd->tidal_vol_e_ml);
    tile_set(&tiles[TI_MV],     cd->minute_vent_lpm);
    tile_set(&tiles[TI_FLOW],   cd->flow_rate_lpm);
    tile_set(&tiles[TI_PAW],    cd->airway_pressure_cmH2O);
    tile_set(&tiles[TI_PIP],    cd->pip_cmH2O);
    tile_set(&tiles[TI_PEEP],   cd->peep_cmH2O);
    tile_set(&tiles[TI_PMEAN],  cd->pmean_cmH2O);
    tile_set(&tiles[TI_CDYN],   cd->dynamic_compliance);
    tile_set(&tiles[TI_CSTAT],  cd->static_compliance);
    tile_set(&tiles[TI_TEMP],   cd->gas_temp_c);
    tile_set(&tiles[TI_HUMID],  cd->humidity_pct);
    tile_set(&tiles[TI_ATM],    cd->atm_pressure_pa);
}

static void update_header(const computed_data_t *cd, bool live)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm *tm_info = localtime(&ts.tv_sec);
    char clk[16];
    strftime(clk, sizeof(clk), "%H:%M:%S", tm_info);
    lv_label_set_text(w_clock, clk);

    if (live) {
        lv_label_set_text(w_status, "LIVE");
        lv_obj_set_style_text_color(w_status, lv_color_hex(C_OK), 0);
    } else {
        lv_label_set_text(w_status, "DEMO");
        lv_obj_set_style_text_color(w_status, lv_color_hex(C_WARN), 0);
    }

    char bb[32];
    snprintf(bb, sizeof(bb), "Breaths: %u", cd->breath_count);
    lv_label_set_text(w_breaths, bb);

    float apnea = cd->time_since_last_breath_s;
    char ab[32];
    snprintf(ab, sizeof(ab), "Apnea: %.1fs", apnea);
    /* Blink by checking whether s_blink is in the first half of a 500 ms window.
     * s_blink increments every 20 ms call; 25 calls = 500 ms. */
    bool blink_on = (s_blink % 25) < 12;
    uint32_t acol = (apnea > 8.0f) ? (blink_on ? C_ALM_CRIT : C_ALM_HIGH)
                  : (apnea > 5.0f) ? C_WARN
                  : C_CO2;
    lv_label_set_text(w_apnea_hdr, ab);
    lv_obj_set_style_text_color(w_apnea_hdr, lv_color_hex(acol), 0);
}

static void update_alarms(void)
{
    typedef struct { alarm_priority_t pri; int idx; } aref_t;
    aref_t active[ALARM_COUNT];
    int    n = 0;

    for (int i = 0; i < ALARM_COUNT; i++) {
        if (s_alarms[i].state == ALARM_STATE_ACTIVE) {
            active[n].pri = s_alarms[i].priority;
            active[n].idx = i;
            n++;
        }
    }

    /* Sort by priority descending (bubble sort — small N) */
    for (int i = 0; i < n - 1; i++) {
        for (int j = i + 1; j < n; j++) {
            if (active[j].pri > active[i].pri) {
                aref_t tmp = active[i]; active[i] = active[j]; active[j] = tmp;
            }
        }
    }

    bool blink_on = (s_blink % 25) < 12;

    for (int s = 0; s < ALARM_SLOTS; s++) {
        if (s >= n) {
            set_bg(w_alarm_slot[s], C_PANEL, 6);
            lv_label_set_text(w_alarm_pri[s],  "");
            lv_label_set_text(w_alarm_name[s], "-- OK --");
            lv_label_set_text(w_alarm_val[s],  "");
            lv_obj_set_style_text_color(w_alarm_name[s], lv_color_hex(C_OK), 0);
            lv_obj_set_style_text_color(w_alarm_val[s],  lv_color_hex(C_OK), 0);
            continue;
        }

        alarm_t *a = &s_alarms[active[s].idx];
        uint32_t bg;
        switch (a->priority) {
            case ALARM_PRIORITY_CRITICAL:
                bg = blink_on ? C_ALM_CRIT : C_ALM_CRIT2; break;
            case ALARM_PRIORITY_HIGH:
                bg = C_ALM_HIGH; break;
            default:
                bg = 0x706000; break;
        }
        set_bg(w_alarm_slot[s], bg, 6);

        const char *pri_str =
            (a->priority == ALARM_PRIORITY_CRITICAL) ? "!! CRITICAL" :
            (a->priority == ALARM_PRIORITY_HIGH)     ? "! HIGH"      :
            (a->priority == ALARM_PRIORITY_MEDIUM)   ? "MEDIUM"      : "LOW";
        lv_label_set_text(w_alarm_pri[s], pri_str);
        lv_obj_set_style_text_color(w_alarm_pri[s], lv_color_hex(C_ALM_TXT), 0);

        char name_buf[48];
        strncpy(name_buf, a->description, sizeof(name_buf) - 1);
        name_buf[sizeof(name_buf) - 1] = '\0';
        char *colon = strchr(name_buf, ':');
        if (colon) *colon = '\0';
        lv_label_set_text(w_alarm_name[s], name_buf);
        lv_obj_set_style_text_color(w_alarm_name[s], lv_color_hex(C_ALM_TXT), 0);

        char vbuf[24];
        snprintf(vbuf, sizeof(vbuf), "%.2f", a->trigger_value);
        lv_label_set_text(w_alarm_val[s], vbuf);
        lv_obj_set_style_text_color(w_alarm_val[s], lv_color_hex(C_ALM_TXT), 0);
    }
}

/* =========================================================
 * DATA UPDATE TIMER CALLBACK — fires every 20 ms via LVGL scheduler
 *
 * This is the core of the fix. Previously this logic lived in a
 * hand-rolled for(;;) loop gated by lv_tick_get() comparisons. That
 * loop was blocked permanently by lv_qnx_event_process() waiting for
 * Screen events that never arrived. By registering this as an LVGL
 * timer, lv_qnx_event_loop() fires it on schedule regardless of
 * whether any input events are pending. Values update, labels are
 * marked dirty, LVGL redraws them — GUI is live.
 * ========================================================= */
static void data_update_cb(lv_timer_t *timer)
{
    (void)timer;

    /* Blink counter — incremented every 20 ms call.
     * Period = 25 calls × 20 ms = 500 ms. */
    s_blink++;

    /* ---- SHM reconnect — every 100 calls (2 s) when not connected ---- */
    if (!s_shm_ok) {
        s_shm_tick++;
        if (s_shm_tick >= 100) {
            s_shm_tick = 0;
            printf("[gui_process] Attempting SHM connect...\n");
            fflush(stdout);
            try_connect_shm();
        }
    } else {
        s_shm_tick = 0;
    }

    /* ---- Read live data or fall back to demo -------------------------- */
    bool live = shm_read_data(&s_cd);

    if (live) {
        s_consecutive_read_fails = 0;
        s_live_count++;
    } else {
        s_consecutive_read_fails++;

        if (s_shm_ok && s_consecutive_read_fails >= MAX_CONSECUTIVE_FAILS) {
            printf("[gui_process] %d consecutive SHM read failures — "
                   "resetting mapping\n", s_consecutive_read_fails);
            disconnect_shm();
        }

        update_demo_data();
        s_demo_count++;
    }

    /* ---- Push data to LVGL widgets (marks them dirty for redraw) ------ */
    update_tiles(&s_cd);
    update_header(&s_cd, live);

    /* ---- Alarm refresh — every 12 calls (≈ 250 ms) ------------------- */
    s_alarm_tick++;
    if (s_alarm_tick >= 12) {
        s_alarm_tick = 0;
        shm_read_alarms(s_alarms);
        update_alarms();
    }

    /* ---- Diagnostic print — every 250 calls (5 s) --------------------- */
    s_diag_tick++;
    if (s_diag_tick >= 250) {
        s_diag_tick = 0;
        printf("[gui_process] live=%u demo=%u shm_ok=%d fails=%d "
               "fio2=%.1f%% etco2=%.1f\n",
               s_live_count, s_demo_count, s_shm_ok,
               s_consecutive_read_fails,
               s_cd.fio2_pct, s_cd.etco2_mmhg);
        fflush(stdout);
        s_live_count = 0;
        s_demo_count = 0;
    }
}

/* =========================================================
 * Main
 * ========================================================= */
int main(void)
{
    printf("[gui_process] PID %d starting\n", getpid());

    memset(&s_cd,    0, sizeof(s_cd));
    memset(s_alarms, 0, sizeof(s_alarms));

    /* Attempt early SHM connect — compute_process may already be running */
    try_connect_shm();
    if (!s_shm_ok) {
        printf("[gui_process] SHM not yet available — starting in DEMO mode\n");
        printf("[gui_process] Will retry every 2 s\n");
    }

    /* Populate initial demo data so the first frame has something to show */
    update_demo_data();

    /* ================================================================
     * LVGL init order — do not reorder:
     *   1. lv_init()
     *   2. lv_qnx_window_create()  — sets tick source internally
     *   3. lv_qnx_window_set_title()
     *   4. gui_build()
     *   5. lv_timer_create()       — register 20 ms data update
     *   6. First manual data push + lv_timer_handler() for frame 0
     *   7. lv_qnx_event_loop()     — hands control to LVGL; never returns
     *                                 unless the window is closed
     * ================================================================ */
    lv_init();

    /*
     * lv_qnx_window_create() registers LVGL's own tick source internally.
     * Do NOT call lv_tick_set_cb() after this — it would override the
     * QNX backend's callback with our own, which is harmless but redundant
     * and was previously causing the "unused function" compiler warning.
     */
    lv_display_t *disp = lv_qnx_window_create(SCR_W, SCR_H);
    lv_qnx_window_set_title(disp, "AGM Anaesthesia Gas Monitor");

    gui_build();
    printf("[gui_process] GUI built\n");

    /* Push initial data so frame 0 shows real values, not "--.-" */
    update_tiles(&s_cd);
    update_header(&s_cd, s_shm_ok);
    update_alarms();

    /*
     * Register the 20 ms data-update timer.
     * lv_qnx_event_loop() will call lv_timer_handler() internally,
     * which fires this callback every 20 ms regardless of input events.
     * This replaces the broken hand-rolled loop that was blocked by
     * lv_qnx_event_process().
     */
    lv_timer_create(data_update_cb, 20, NULL);

    printf("[gui_process] Entering event loop\n");
    fflush(stdout);

    /*
     * lv_qnx_event_loop() — the correct QNX LVGL entry point.
     * Internally it:
     *   - drains Screen events without blocking between them
     *   - calls lv_timer_handler() on LVGL's schedule
     *   - returns only when the window is closed (SCREEN_EVENT_CLOSE)
     */
    int rc = lv_qnx_event_loop(disp);

    disconnect_shm();
    printf("[gui_process] Exiting (rc=%d).\n", rc);
    return rc;
}
