/*
 * lv_port_disp.h  —  QNX Screen API display driver interface for LVGL 9.5
 */
#ifndef LV_PORT_DISP_H
#define LV_PORT_DISP_H

#include "lvgl/lvgl.h"

/* Initialise the QNX Screen window and register LVGL display driver.
 * Call once after lv_init() and lv_tick_set_cb(). */
void lv_port_disp_init(void);

/* Drain pending Screen events (window close, future input).
 * Call once per main loop iteration before lv_timer_handler(). */
void lv_port_disp_handle_events(void);

#endif /* LV_PORT_DISP_H */
