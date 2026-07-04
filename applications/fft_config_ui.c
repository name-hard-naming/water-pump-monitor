/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-07-03     34069        FFT config UI for PUMP-1
 * 2026-07-04     34069        dual-mode: real-time spectrum + config panel
 *
 * FFT 双模页面（240×320 覆盖层）：
 *   默认模式 → 实时频谱图（80柱，0~200Hz）+ 诊断信息
 *   配置模式 → RPM 搜索范围输入（点击 [配置] 按钮进入）
 */

#include "fft_config_ui.h"
#include "lvgl_user_port.h"
#include <rtthread.h>
#include <string.h>
#include <stdlib.h>

LV_FONT_DECLARE(my_font_chinese_16);

/* ==================== 频谱参数 ==================== */
#define SPECTRUM_BARS   80
#define CHART_W         195
#define CHART_H         145
#define CHART_X         45
#define CHART_Y         26

/* ==================== 静态变量 ==================== */

/* 根页面 */
static lv_obj_t *g_fft_page = NULL;
static lv_obj_t *g_spectrum_panel = NULL;
static lv_obj_t *g_config_panel = NULL;

/* 频谱模式 */
static lv_obj_t *g_spec_chart = NULL;
static lv_chart_series_t *g_spec_ser = NULL;
static lv_coord_t g_spec_data[SPECTRUM_BARS];
static lv_coord_t g_spec_y_max = 100;
static lv_obj_t *g_spec_rpm_prefix = NULL; /* "估算转速" */
static lv_obj_t *g_spec_rpm_colon  = NULL; /* ":" */
static lv_obj_t *g_spec_rpm_val    = NULL; /* "1234 RPM" */
static lv_obj_t *g_spec_diag_prefix = NULL; /* "诊断结果" */
static lv_obj_t *g_spec_diag_colon = NULL; /* ":" */
static lv_obj_t *g_spec_diag_val   = NULL; /* "正常" */
static lv_timer_t *g_spec_timer = NULL;

/* 配置模式 */
static lv_obj_t *g_fft_rpm_min_ta = NULL;
static lv_obj_t *g_fft_rpm_max_ta = NULL;
static lv_obj_t *g_fft_keyboard = NULL;
static lv_obj_t *g_fft_active_ta = NULL;
static lv_obj_t *g_fft_result_label = NULL;
static lv_obj_t *g_fft_btn_ok = NULL;
static lv_timer_t *g_fft_result_timer = NULL;

/* ==================== 前向声明 ==================== */
static void show_spectrum_mode(void);
static void show_config_mode(void);

/* ==================== 频谱刷新 ==================== */

static void spec_chart_draw_cb(lv_event_t *e)
{
    lv_obj_draw_part_dsc_t *dsc = lv_event_get_draw_part_dsc(e);
    if (!lv_obj_draw_part_check_type(dsc, &lv_chart_class, LV_CHART_DRAW_PART_TICK_LABEL))
        return;
    if (dsc->id == LV_CHART_AXIS_PRIMARY_X && dsc->text) {
        if (dsc->value % 20 == 0)
            lv_snprintf(dsc->text, dsc->text_length, "%d", (int)dsc->value * 2);
        else
            dsc->text[0] = '\0';
    }
}

static void spec_refresh_cb(lv_timer_t *t)
{
    if (!g_spec_chart) return;

    struct pump_display_data d;
    memset(&d, 0, sizeof(d));
    pump_display_get_current(&d);

    /* ponytail: 去掉 fft_spectrum_fresh 守卫 — 无条件更新。
     * Y 轴缩小阈值从 /4 加宽到 /10 防止泵停机时跳变。 */

    /* 下采样 120 → 80 bins */
    lv_coord_t max_val = 1;
    for (int i = 0; i < SPECTRUM_BARS; i++) {
        int src = i * FFT_DISPLAY_BINS / SPECTRUM_BARS;
        if (src >= FFT_DISPLAY_BINS) src = FFT_DISPLAY_BINS - 1;
        lv_coord_t v = (lv_coord_t)d.fft_spectrum[src];
        g_spec_data[i] = v;
        if (v > max_val) max_val = v;
    }

    /* Y 轴自适应：放大 80% 立即响应，缩小 10% 才响应（宽滞后防抖） */
    if (max_val > g_spec_y_max * 8 / 10 || max_val < g_spec_y_max / 10) {
        g_spec_y_max = max_val * 5 / 4;
        if (g_spec_y_max < 50) g_spec_y_max = 50;
        lv_chart_set_range(g_spec_chart, LV_CHART_AXIS_PRIMARY_Y, 0, g_spec_y_max);
    }
    lv_chart_refresh(g_spec_chart);

    /* 更新诊断信息 — 分别更新中/英文标签 */
    if (g_spec_rpm_val) {
        char buf[16];
        if (d.fft_last_rpm > 0.1f) {
            int rpm_int = (int)(d.fft_last_rpm + 0.5f);
            rt_snprintf(buf, sizeof(buf), "%d RPM", rpm_int);
        } else
            rt_snprintf(buf, sizeof(buf), "-- RPM");
        lv_label_set_text(g_spec_rpm_val, buf);
    }

    if (g_spec_diag_val) {
        const char *fault_names[] = {"正常", "不平衡", "不对中", "汽蚀", "", "轴承故障"};
        const char *name = (d.fft_last_fault <= 5) ? fault_names[d.fft_last_fault] : "未知";
        lv_label_set_text(g_spec_diag_val, name);
    }
}

/* ==================== 配置模式回调 ==================== */

static void fft_result_clear_cb(lv_timer_t *t)
{
    if (g_fft_result_label)
        lv_label_set_text(g_fft_result_label, "");
    g_fft_result_timer = NULL;
}

static void fft_show_result(const char *msg, lv_color_t color)
{
    if (!g_fft_result_label) return;
    lv_label_set_text(g_fft_result_label, msg);
    lv_obj_set_style_text_color(g_fft_result_label, color, 0);
    if (g_fft_btn_ok) lv_obj_clear_state(g_fft_btn_ok, LV_STATE_DISABLED);
    if (g_fft_result_timer) lv_timer_del(g_fft_result_timer);
    g_fft_result_timer = lv_timer_create(fft_result_clear_cb, 3000, NULL);
    lv_timer_set_repeat_count(g_fft_result_timer, 1);
}

static void fft_ta_focus_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *ta = lv_event_get_target(e);
    if (code == LV_EVENT_FOCUSED && g_fft_keyboard) {
        g_fft_active_ta = ta;
        lv_keyboard_set_textarea(g_fft_keyboard, ta);
    }
}

static void fft_do_submit(void)
{
    const char *min_str = lv_textarea_get_text(g_fft_rpm_min_ta);
    const char *max_str = lv_textarea_get_text(g_fft_rpm_max_ta);

    if (!min_str || strlen(min_str) == 0 ||
        !max_str || strlen(max_str) == 0) {
        fft_show_result("所有输入不能为空", lv_color_hex(0xFFA500));
        return;
    }

    char *end;
    float min_f = (float)strtod(min_str, &end);
    if (*end != '\0' || min_f < 1.0f || min_f > 500.0f) {
        fft_show_result("最低1~500Hz", lv_color_hex(0xFFA500));
        return;
    }

    float max_f = (float)strtod(max_str, &end);
    if (*end != '\0' || max_f < 1.0f || max_f > 500.0f) {
        fft_show_result("最高1~500Hz", lv_color_hex(0xFFA500));
        return;
    }

    if (min_f >= max_f) {
        fft_show_result("最低必须小于最高", lv_color_hex(0xFFA500));
        return;
    }

    uint16_t rpm_min = (uint16_t)(min_f * 10.0f + 0.5f);
    uint16_t rpm_max = (uint16_t)(max_f * 10.0f + 0.5f);

    rt_kprintf("[FFT-UI] Writing: rpm_min=%u.%u Hz, rpm_max=%u.%u Hz\n",
               rpm_min / 10, rpm_min % 10, rpm_max / 10, rpm_max % 10);
    lcd_set_fft_config(rpm_min, rpm_max);

    fft_show_result("修改成功", lv_color_hex(0x00FF00));
}

/* ==================== 模式切换 ==================== */

static void show_spectrum_mode(void)
{
    if (g_config_panel) lv_obj_add_flag(g_config_panel, LV_OBJ_FLAG_HIDDEN);
    if (g_spectrum_panel) lv_obj_clear_flag(g_spectrum_panel, LV_OBJ_FLAG_HIDDEN);

    if (g_fft_result_timer) {
        lv_timer_del(g_fft_result_timer);
        g_fft_result_timer = NULL;
    }

    if (!g_spec_timer)
        g_spec_timer = lv_timer_create(spec_refresh_cb, 500, NULL);
}

static void show_config_mode(void)
{
    if (g_spec_timer) {
        lv_timer_del(g_spec_timer);
        g_spec_timer = NULL;
    }

    if (g_spectrum_panel) lv_obj_add_flag(g_spectrum_panel, LV_OBJ_FLAG_HIDDEN);
    if (g_config_panel) {
        lv_obj_clear_flag(g_config_panel, LV_OBJ_FLAG_HIDDEN);

        struct pump_display_data cur;
        memset(&cur, 0, sizeof(cur));
        pump_display_get_current(&cur);

        char buf[16];
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_rpm_1x_min_hz / 10, cur.fft_rpm_1x_min_hz % 10);
        lv_textarea_set_text(g_fft_rpm_min_ta, buf);

        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_rpm_1x_max_hz / 10, cur.fft_rpm_1x_max_hz % 10);
        lv_textarea_set_text(g_fft_rpm_max_ta, buf);

        lv_label_set_text(g_fft_result_label, "");
        if (g_fft_btn_ok) lv_obj_clear_state(g_fft_btn_ok, LV_STATE_DISABLED);
        if (g_fft_keyboard)
            lv_keyboard_set_textarea(g_fft_keyboard, g_fft_rpm_min_ta);
        g_fft_active_ta = g_fft_rpm_min_ta;
    }
}

/* ==================== 按钮回调 ==================== */

static void btn_to_config_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    show_config_mode();
}

static void btn_back_to_spec_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    show_spectrum_mode();
}

static void btn_close_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    fft_config_ui_hide();
}

static void fft_btn_ok_event_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    fft_do_submit();
}

static void fft_kb_ready_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) fft_do_submit();
    if (code == LV_EVENT_CANCEL) show_spectrum_mode();
}

/* ==================== UI 创建 ==================== */

#define TA_H  26

void fft_config_ui_create(lv_obj_t *parent)
{
    /* ── 根页面 ── */
    g_fft_page = lv_obj_create(parent);
    lv_obj_set_size(g_fft_page, 240, 320);
    lv_obj_align(g_fft_page, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(g_fft_page, lv_color_hex(0x3A3A5C), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_fft_page, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_fft_page, 0, LV_PART_MAIN);
    lv_obj_add_flag(g_fft_page, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(g_fft_page, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_CLICK_FOCUSABLE | LV_OBJ_FLAG_SCROLLABLE);

    /* ══════════════════════════════════════════
     *  频谱面板
     * ══════════════════════════════════════════ */
    g_spectrum_panel = lv_obj_create(g_fft_page);
    lv_obj_set_size(g_spectrum_panel, 240, 320);
    lv_obj_set_pos(g_spectrum_panel, 0, 0);
    lv_obj_set_style_bg_color(g_spectrum_panel, lv_color_hex(0x3A3A5C), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_spectrum_panel, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_spectrum_panel, 0, LV_PART_MAIN);
    lv_obj_clear_flag(g_spectrum_panel, LV_OBJ_FLAG_SCROLLABLE);

    /* 标题 + 按钮 — FFT (英文字体) + 实时频谱 (中文字体) */
    {
        lv_obj_t *t1 = lv_label_create(g_spectrum_panel);
        lv_label_set_text(t1, "FFT ");
        lv_obj_set_style_text_font(t1, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(t1, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(t1, LV_ALIGN_TOP_MID, -30, 5);
        lv_obj_t *t2 = lv_label_create(g_spectrum_panel);
        lv_label_set_text(t2, "实时频谱");
        lv_obj_set_style_text_font(t2, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t2, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(t2, t1, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    }
    /* 配置按钮 */
    {
        lv_obj_t *btn = lv_btn_create(g_spectrum_panel);
        lv_obj_set_size(btn, 40, 22);
        lv_obj_align(btn, LV_ALIGN_TOP_RIGHT, -5, 3);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x006688), LV_PART_MAIN);
        lv_obj_add_event_cb(btn, btn_to_config_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, "配置");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }
    /* 关闭按钮 */
    {
        lv_obj_t *btn = lv_btn_create(g_spectrum_panel);
        lv_obj_set_size(btn, 26, 22);
        lv_obj_align(btn, LV_ALIGN_TOP_LEFT, 5, 3);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x660000), LV_PART_MAIN);
        lv_obj_add_event_cb(btn, btn_close_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, "X");
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    /* 频谱柱状图 */
    g_spec_chart = lv_chart_create(g_spectrum_panel);
    lv_obj_set_size(g_spec_chart, CHART_W, CHART_H);
    lv_obj_set_pos(g_spec_chart, CHART_X, CHART_Y);
    lv_chart_set_type(g_spec_chart, LV_CHART_TYPE_BAR);
    lv_chart_set_point_count(g_spec_chart, SPECTRUM_BARS);
    lv_chart_set_range(g_spec_chart, LV_CHART_AXIS_PRIMARY_Y, 0, g_spec_y_max);
    lv_chart_set_range(g_spec_chart, LV_CHART_AXIS_PRIMARY_X, 0, SPECTRUM_BARS);
    lv_chart_set_div_line_count(g_spec_chart, 3, 4);
    lv_chart_set_axis_tick(g_spec_chart, LV_CHART_AXIS_PRIMARY_Y, 4, 2, 5, 2, true, 50);
    lv_chart_set_axis_tick(g_spec_chart, LV_CHART_AXIS_PRIMARY_X, 0, 0, SPECTRUM_BARS, 10, true, 25);
    lv_obj_set_style_text_color(g_spec_chart, lv_color_hex(0xCCCCCC), LV_PART_TICKS);
    lv_obj_set_style_text_font(g_spec_chart, &lv_font_montserrat_14, LV_PART_TICKS);

    g_spec_ser = lv_chart_add_series(g_spec_chart, lv_color_hex(0x00CCFF), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(g_spec_chart, g_spec_ser, g_spec_data);
    memset(g_spec_data, 0, sizeof(g_spec_data));
    lv_obj_add_event_cb(g_spec_chart, spec_chart_draw_cb, LV_EVENT_DRAW_PART_BEGIN, NULL);

    /* 频率标尺由 spec_chart_draw_cb 在 chart tick 上绘制，无需手动 label */

    /* 诊断信息 — 同行布局，冒号单独用英文字体。靠近底部栏
     * 左边: 估算转速 : 1234 RPM    右边: 诊断结果 : 正常 */
    int info_y = CHART_Y + CHART_H + 78;

    /* ── 左侧组：左对齐 ── */
    g_spec_rpm_prefix = lv_label_create(g_spectrum_panel);
    lv_label_set_text(g_spec_rpm_prefix, "估算转速");
    lv_obj_set_style_text_font(g_spec_rpm_prefix, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(g_spec_rpm_prefix, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_pos(g_spec_rpm_prefix, 5, info_y);

    g_spec_rpm_colon = lv_label_create(g_spectrum_panel);
    lv_label_set_text(g_spec_rpm_colon, ":");
    lv_obj_set_style_text_font(g_spec_rpm_colon, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_spec_rpm_colon, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(g_spec_rpm_colon, g_spec_rpm_prefix, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    g_spec_rpm_val = lv_label_create(g_spectrum_panel);
    lv_label_set_text(g_spec_rpm_val, "-- RPM");
    lv_obj_set_style_text_font(g_spec_rpm_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_spec_rpm_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(g_spec_rpm_val, g_spec_rpm_colon, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    /* ── 右侧组：右对齐，从最右往左链 ── */
    g_spec_diag_val = lv_label_create(g_spectrum_panel);
    lv_label_set_text(g_spec_diag_val, "--");
    lv_obj_set_style_text_font(g_spec_diag_val, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(g_spec_diag_val, lv_color_hex(0xFFFF00), 0);
    lv_obj_align(g_spec_diag_val, LV_ALIGN_TOP_RIGHT, -5, info_y);

    g_spec_diag_colon = lv_label_create(g_spectrum_panel);
    lv_label_set_text(g_spec_diag_colon, ":");
    lv_obj_set_style_text_font(g_spec_diag_colon, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_spec_diag_colon, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(g_spec_diag_colon, g_spec_diag_val, LV_ALIGN_OUT_LEFT_MID, -4, 0);

    g_spec_diag_prefix = lv_label_create(g_spectrum_panel);
    lv_label_set_text(g_spec_diag_prefix, "诊断结果");
    lv_obj_set_style_text_font(g_spec_diag_prefix, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(g_spec_diag_prefix, lv_color_hex(0xFFFF00), 0);
    lv_obj_align_to(g_spec_diag_prefix, g_spec_diag_colon, LV_ALIGN_OUT_LEFT_MID, 0, 0);

    /* ══════════════════════════════════════════
     *  配置面板（初始隐藏）
     * ══════════════════════════════════════════ */
    g_config_panel = lv_obj_create(g_fft_page);
    lv_obj_set_size(g_config_panel, 240, 320);
    lv_obj_set_pos(g_config_panel, 0, 0);
    lv_obj_set_style_bg_color(g_config_panel, lv_color_hex(0x3A3A5C), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_config_panel, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_config_panel, 0, LV_PART_MAIN);
    lv_obj_clear_flag(g_config_panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(g_config_panel, LV_OBJ_FLAG_HIDDEN);

    /* 标题 — "修改" + "FFT" + "配置" 分用中英文字体 */
    {
        lv_obj_t *t1 = lv_label_create(g_config_panel);
        lv_label_set_text(t1, "修改");
        lv_obj_set_style_text_font(t1, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t1, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(t1, LV_ALIGN_TOP_MID, -38, 5);
        lv_obj_t *t2 = lv_label_create(g_config_panel);
        lv_label_set_text(t2, "FFT");
        lv_obj_set_style_text_font(t2, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(t2, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(t2, t1, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
        lv_obj_t *t3 = lv_label_create(g_config_panel);
        lv_label_set_text(t3, "配置");
        lv_obj_set_style_text_font(t3, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t3, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(t3, t2, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    }
    /* 返回按钮 */
    {
        lv_obj_t *btn = lv_btn_create(g_config_panel);
        lv_obj_set_size(btn, 40, 22);
        lv_obj_align(btn, LV_ALIGN_TOP_LEFT, 5, 3);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x006688), LV_PART_MAIN);
        lv_obj_add_event_cb(btn, btn_back_to_spec_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, "返回");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }
    /* 说明 */
    {
        lv_obj_t *h = lv_label_create(g_config_panel);
        lv_label_set_text(h, "输入转速搜索范围即可生效");
        lv_obj_set_style_text_font(h, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(h, lv_color_hex(0xAAAAAA), 0);
        lv_obj_align(h, LV_ALIGN_TOP_MID, 0, 28);
    }

    /* 确定 + 取消 */
    g_fft_btn_ok = lv_btn_create(g_config_panel);
    lv_obj_set_size(g_fft_btn_ok, 50, 28);
    lv_obj_align(g_fft_btn_ok, LV_ALIGN_TOP_LEFT, 12, 50);
    lv_obj_set_style_bg_color(g_fft_btn_ok, lv_color_hex(0x006600), LV_PART_MAIN);
    lv_obj_add_event_cb(g_fft_btn_ok, fft_btn_ok_event_cb, LV_EVENT_CLICKED, NULL);
    {
        lv_obj_t *l = lv_label_create(g_fft_btn_ok);
        lv_label_set_text(l, "确定");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }
    {
        lv_obj_t *btn = lv_btn_create(g_config_panel);
        lv_obj_set_size(btn, 50, 28);
        lv_obj_align(btn, LV_ALIGN_TOP_LEFT, 72, 50);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x660000), LV_PART_MAIN);
        lv_obj_add_event_cb(btn, btn_back_to_spec_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, "取消");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    /* 结果提示 */
    g_fft_result_label = lv_label_create(g_config_panel);
    lv_label_set_text(g_fft_result_label, "");
    lv_obj_set_style_text_font(g_fft_result_label, &my_font_chinese_16, 0);
    lv_obj_align(g_fft_result_label, LV_ALIGN_TOP_MID, 0, 86);

    /* 最低转速 */
    {
        lv_obj_t *cn = lv_label_create(g_config_panel);
        lv_label_set_text(cn, "最低转速");
        lv_obj_set_style_text_font(cn, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(cn, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(cn, LV_ALIGN_TOP_LEFT, 5, 110);
        lv_obj_t *unit = lv_label_create(g_config_panel);
        lv_label_set_text(unit, "(Hz):");
        lv_obj_set_style_text_font(unit, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(unit, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(unit, cn, LV_ALIGN_OUT_RIGHT_MID, 2, 0);
    }
    g_fft_rpm_min_ta = lv_textarea_create(g_config_panel);
    lv_textarea_set_one_line(g_fft_rpm_min_ta, true);
    lv_textarea_set_max_length(g_fft_rpm_min_ta, 8);
    lv_textarea_set_placeholder_text(g_fft_rpm_min_ta, "e.g. 8.0");
    lv_obj_set_width(g_fft_rpm_min_ta, 230);
    lv_obj_set_height(g_fft_rpm_min_ta, TA_H);
    lv_obj_align(g_fft_rpm_min_ta, LV_ALIGN_TOP_MID, 0, 126);
    lv_obj_set_style_text_font(g_fft_rpm_min_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_fft_rpm_min_ta, lv_color_hex(0x1A1A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_fft_rpm_min_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_fft_rpm_min_ta, fft_ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* 最高转速 */
    {
        lv_obj_t *cn = lv_label_create(g_config_panel);
        lv_label_set_text(cn, "最高转速");
        lv_obj_set_style_text_font(cn, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(cn, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(cn, LV_ALIGN_TOP_LEFT, 5, 158);
        lv_obj_t *unit = lv_label_create(g_config_panel);
        lv_label_set_text(unit, "(Hz):");
        lv_obj_set_style_text_font(unit, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(unit, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(unit, cn, LV_ALIGN_OUT_RIGHT_MID, 2, 0);
    }
    g_fft_rpm_max_ta = lv_textarea_create(g_config_panel);
    lv_textarea_set_one_line(g_fft_rpm_max_ta, true);
    lv_textarea_set_max_length(g_fft_rpm_max_ta, 8);
    lv_textarea_set_placeholder_text(g_fft_rpm_max_ta, "e.g. 120.0");
    lv_obj_set_width(g_fft_rpm_max_ta, 230);
    lv_obj_set_height(g_fft_rpm_max_ta, TA_H);
    lv_obj_align(g_fft_rpm_max_ta, LV_ALIGN_TOP_MID, 0, 174);
    lv_obj_set_style_text_font(g_fft_rpm_max_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_fft_rpm_max_ta, lv_color_hex(0x1A1A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_fft_rpm_max_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_fft_rpm_max_ta, fft_ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* 数字键盘 */
    g_fft_keyboard = lv_keyboard_create(g_config_panel);
    lv_obj_set_size(g_fft_keyboard, 240, 65);
    lv_obj_align(g_fft_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_mode(g_fft_keyboard, LV_KEYBOARD_MODE_NUMBER);
    lv_keyboard_set_textarea(g_fft_keyboard, g_fft_rpm_min_ta);
    g_fft_active_ta = g_fft_rpm_min_ta;
    lv_obj_add_event_cb(g_fft_keyboard, fft_kb_ready_cb, LV_EVENT_ALL, NULL);
    {
        lv_obj_t *kb_ta = lv_obj_get_child(g_fft_keyboard, 0);
        if (kb_ta) lv_obj_add_flag(kb_ta, LV_OBJ_FLAG_HIDDEN);
    }
}

/* ==================== 公开接口 ==================== */

void fft_config_ui_show(void)
{
    if (!g_fft_page) return;
    show_spectrum_mode();
    lv_obj_clear_flag(g_fft_page, LV_OBJ_FLAG_HIDDEN);
    rt_kprintf("[FFT-UI] Page shown (spectrum mode)\n");
}

void fft_config_ui_hide(void)
{
    if (!g_fft_page) return;
    if (g_spec_timer)      { lv_timer_del(g_spec_timer);      g_spec_timer = NULL; }
    if (g_fft_result_timer) { lv_timer_del(g_fft_result_timer); g_fft_result_timer = NULL; }
    lv_obj_add_flag(g_fft_page, LV_OBJ_FLAG_HIDDEN);
    rt_kprintf("[FFT-UI] Page hidden\n");
}
