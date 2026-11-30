#include "ui_glue.h"

#include <stdbool.h>

#include "esp_timer.h"

static bool s_latency_armed = false;
static int64_t s_latency_shown_us = -1;

lv_color_t ui_color(uint32_t hex)
{
    return lv_color_hex(hex);
}

void ui_glue_latency_arm(void)
{
    s_latency_armed = true;
    s_latency_shown_us = -1;
}

int64_t ui_glue_latency_take_shown_us(void)
{
    int64_t shown = s_latency_shown_us;
    s_latency_shown_us = -1;
    return shown;
}

void ui_glue_note_frame_shown(void)
{
    if (s_latency_armed) {
        s_latency_shown_us = esp_timer_get_time();
        s_latency_armed = false;
    }
}
