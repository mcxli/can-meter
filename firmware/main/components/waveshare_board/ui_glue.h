#pragma once

#include <stdint.h>

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 0xRRGGBB から lv_color_t を作る（lv_color_hex は static inline でバインディングに生成されないため） */
lv_color_t ui_color(uint32_t hex);

/*
 * 表示遅延の測定（段階3、要件 UI-04）。どれも LVGL のタスクから呼ぶ（排他はしない）。
 * 測定を始めたあと、最初に表示へ切り替わったフレームの時刻だけを記録する。
 */
/** 測定を始める。次に表示へ切り替わったフレームの時刻を記録する */
void ui_glue_latency_arm(void);
/** 記録した時刻 [us]（esp_timer_get_time）を返して消す。記録がなければ -1 */
int64_t ui_glue_latency_take_shown_us(void);
/** 表示するフレームバッファを切り替え、前のフレームの送り出しが終わった通知を受けたあとに、画面のポート（lvgl_port.c）から呼ぶ */
void ui_glue_note_frame_shown(void);

#ifdef __cplusplus
}
#endif
