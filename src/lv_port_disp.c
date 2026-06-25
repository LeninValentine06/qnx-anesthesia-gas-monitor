/**
 * lv_port_disp.c  —  QNX Screen API display driver for LVGL 9.x
 * Target: Raspberry Pi 4 / QNX SDP 8.0 (aarch64)
 *
 * ROOT CAUSE OF GUI FREEZE (final diagnosis):
 *   screen_post_window() was moved to lv_port_disp_handle_events() which
 *   runs BEFORE lv_timer_handler() on every loop. This posted faster than
 *   the 60Hz compositor (every 5ms vs 16ms), filling its queue and blocking
 *   forever. lv_timer_handler() never ran. Zero flushes. GUI frozen.
 *
 *   FIX: screen_post_window() back in flush_cb() only. LVGL calls flush_cb
 *   ~10 times per frame (1080/108 strips). lv_port_disp_handle_events()
 *   only drains Screen events — no posting.
 *
 *   SCREEN_WAIT_IDLE with single buffer + SCREEN_USAGE_NATIVE:
 *   Posts the dirty rect. Returns as soon as the post is queued.
 *   Does not block for full-frame compositing.
 */

#include "lv_port_disp.h"
#include <screen/screen.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>

#define DISP_HOR_RES    1920
#define DISP_VER_RES    1080
#define DRAW_BUF_ROWS   (DISP_VER_RES / 10)   /* 108 rows per strip */

static screen_context_t  s_ctx        = NULL;
static screen_window_t   s_window     = NULL;
static screen_buffer_t   s_screen_buf = NULL;
static void             *s_screen_ptr = NULL;
static int               s_stride     = 0;

static uint8_t s_lvgl_buf1[DISP_HOR_RES * DRAW_BUF_ROWS * (LV_COLOR_DEPTH / 8)];
static uint8_t s_lvgl_buf2[DISP_HOR_RES * DRAW_BUF_ROWS * (LV_COLOR_DEPTH / 8)];

static void die(const char *msg) { perror(msg); exit(EXIT_FAILURE); }

static int s_flush_count = 0;

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *color_p)
{
    s_flush_count++;

    if (s_screen_ptr == NULL) {
        lv_display_flush_ready(disp);
        return;
    }

    int32_t w   = area->x2 - area->x1 + 1;
    int32_t h   = area->y2 - area->y1 + 1;
    int     bpp = LV_COLOR_DEPTH / 8;

    for (int32_t row = 0; row < h; row++) {
        uint8_t *dst = (uint8_t *)s_screen_ptr
                       + (area->y1 + row) * s_stride
                       + area->x1 * bpp;
        uint8_t *src = color_p + row * w * bpp;
        memcpy(dst, src, (size_t)(w * bpp));
    }

    int rect[4] = { area->x1, area->y1, area->x2 + 1, area->y2 + 1 };
    int rc = screen_post_window(s_window, s_screen_buf, 1, rect, SCREEN_WAIT_IDLE);

    if (s_flush_count <= 5) {
        printf("[flush] #%d area=(%d,%d)-(%d,%d) rc=%d\n",
               s_flush_count, area->x1, area->y1, area->x2, area->y2, rc);
        fflush(stdout);
    }

    lv_display_flush_ready(disp);
}

void lv_port_disp_init(void)
{
    int rc;

    rc = screen_create_context(&s_ctx, SCREEN_APPLICATION_CONTEXT);
    if (rc != 0) die("screen_create_context");
    printf("[disp] screen_create_context OK\n"); fflush(stdout);

    rc = screen_create_window(&s_window, s_ctx);
    if (rc != 0) die("screen_create_window");
    printf("[disp] screen_create_window OK\n"); fflush(stdout);

    int format = SCREEN_FORMAT_RGBX8888;
    rc = screen_set_window_property_iv(s_window, SCREEN_PROPERTY_FORMAT, &format);
    if (rc != 0) die("SCREEN_PROPERTY_FORMAT");

    int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
    rc = screen_set_window_property_iv(s_window, SCREEN_PROPERTY_USAGE, &usage);
    if (rc != 0) die("SCREEN_PROPERTY_USAGE");

    int size[2] = { DISP_HOR_RES, DISP_VER_RES };
    rc = screen_set_window_property_iv(s_window, SCREEN_PROPERTY_SIZE, size);
    if (rc != 0) die("SCREEN_PROPERTY_SIZE");

    rc = screen_set_window_property_iv(s_window, SCREEN_PROPERTY_SOURCE_SIZE, size);
    if (rc != 0) die("SCREEN_PROPERTY_SOURCE_SIZE");

    int pos[2] = { 0, 0 };
    rc = screen_set_window_property_iv(s_window, SCREEN_PROPERTY_POSITION, pos);
    if (rc != 0) die("SCREEN_PROPERTY_POSITION");

    int zorder = 1;
    rc = screen_set_window_property_iv(s_window, SCREEN_PROPERTY_ZORDER, &zorder);
    if (rc != 0) die("SCREEN_PROPERTY_ZORDER");

    int transp = SCREEN_TRANSPARENCY_NONE;
    rc = screen_set_window_property_iv(s_window, SCREEN_PROPERTY_TRANSPARENCY, &transp);
    if (rc != 0) die("SCREEN_PROPERTY_TRANSPARENCY");

    rc = screen_create_window_buffers(s_window, 1);
    if (rc != 0) die("screen_create_window_buffers");
    printf("[disp] screen_create_window_buffers OK\n"); fflush(stdout);

    rc = screen_get_window_property_pv(s_window, SCREEN_PROPERTY_RENDER_BUFFERS,
                                        (void **)&s_screen_buf);
    if (rc != 0) die("SCREEN_PROPERTY_RENDER_BUFFERS");

    rc = screen_get_buffer_property_pv(s_screen_buf, SCREEN_PROPERTY_POINTER,
                                        &s_screen_ptr);
    if (rc != 0) die("SCREEN_PROPERTY_POINTER");

    rc = screen_get_buffer_property_iv(s_screen_buf, SCREEN_PROPERTY_STRIDE, &s_stride);
    if (rc != 0) die("SCREEN_PROPERTY_STRIDE");

    printf("[disp] Screen buffer: %dx%d stride=%d ptr=%p\n",
           DISP_HOR_RES, DISP_VER_RES, s_stride, s_screen_ptr);
    fflush(stdout);

    lv_display_t *disp = lv_display_create(DISP_HOR_RES, DISP_VER_RES);
    if (disp == NULL) { fprintf(stderr, "lv_display_create failed\n"); exit(1); }

    lv_display_set_flush_cb(disp, flush_cb);
    lv_display_set_buffers(disp, s_lvgl_buf1, s_lvgl_buf2,
                           sizeof(s_lvgl_buf1),
                           LV_DISPLAY_RENDER_MODE_PARTIAL);

    printf("[disp] LVGL display initialized %dx%d\n", DISP_HOR_RES, DISP_VER_RES);
    fflush(stdout);
}

void lv_port_disp_handle_events(void)
{
    /* Drain Screen events ONLY — no screen_post_window here.
     * Posting is done in flush_cb, driven by LVGL's render schedule. */
    screen_event_t event;
    if (screen_create_event(&event) != 0) return;

    while (screen_get_event(s_ctx, event, 0) == 0) {
        int type = 0;
        screen_get_event_property_iv(event, SCREEN_PROPERTY_TYPE, &type);
        if (type == SCREEN_EVENT_CLOSE) {
            printf("[disp] Window close — exiting\n");
            screen_destroy_event(event);
            exit(0);
        }
    }
    screen_destroy_event(event);
}
