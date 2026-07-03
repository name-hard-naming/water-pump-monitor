/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-07-03     34069        FFT config UI for PUMP-1
 */

#include "fft_config_ui.h"
#include "lvgl_user_port.h"
#include <rtthread.h>
#include <string.h>
#include <stdlib.h>

LV_FONT_DECLARE(my_font_chinese_16);

/* ==================== 静态变量 ==================== */
static lv_obj_t *g_fft_page = NULL;
static lv_obj_t *g_fft_rpm_min_ta = NULL;
static lv_obj_t *g_fft_rpm_max_ta = NULL;
static lv_obj_t *g_fft_keyboard = NULL;
static lv_obj_t *g_fft_active_ta = NULL;
static lv_obj_t *g_fft_result_label = NULL;
static lv_obj_t *g_fft_btn_ok = NULL;
static lv_timer_t *g_fft_result_timer = NULL;

/* 定时器回调：清除结果消息 */
static void fft_result_clear_cb(lv_timer_t *t)
{
    lv_label_set_text(g_fft_result_label, "");
    g_fft_result_timer = NULL;
}

/* 辅助：设置结果消息 + 3秒后自动清除 + 恢复按钮 */
static void fft_show_result(const char *msg, lv_color_t color)
{
    lv_label_set_text(g_fft_result_label, msg);
    lv_obj_set_style_text_color(g_fft_result_label, color, 0);
    if (g_fft_btn_ok) lv_obj_clear_state(g_fft_btn_ok, LV_STATE_DISABLED);
    if (g_fft_result_timer) lv_timer_del(g_fft_result_timer);
    g_fft_result_timer = lv_timer_create(fft_result_clear_cb, 3000, NULL);
    lv_timer_set_repeat_count(g_fft_result_timer, 1);
}

/* ==================== 文本框焦点回调 ==================== */

static void fft_ta_focus_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *ta = lv_event_get_target(e);
    if (code == LV_EVENT_FOCUSED) {
        g_fft_active_ta = ta;
        lv_keyboard_set_textarea(g_fft_keyboard, ta);
    }
}

/* ==================== 提交 FFT 配置 ==================== */

static void fft_do_submit(void)
{
    const char *min_str = lv_textarea_get_text(g_fft_rpm_min_ta);
    const char *max_str = lv_textarea_get_text(g_fft_rpm_max_ta);

    /* 空值检查 */
    if (!min_str || strlen(min_str) == 0 ||
        !max_str || strlen(max_str) == 0) {
        fft_show_result("所有输入不能为空", lv_color_hex(0xFFA500));
        return;
    }

    /* 解析最低转速 (浮点 Hz → ×10 Hz) */
    char *end;
    float min_f = (float)strtod(min_str, &end);
    if (*end != '\0' || min_f < 1.0f || min_f > 500.0f) {
        fft_show_result("最低1~500Hz", lv_color_hex(0xFFA500));
        return;
    }

    /* 解析最高转速 (浮点 Hz → ×10 Hz) */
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

    /* 写入共享数据体 */
    rt_kprintf("[FFT-UI] Writing: rpm_min=%u.%u Hz, rpm_max=%u.%u Hz\n",
               rpm_min / 10, rpm_min % 10, rpm_max / 10, rpm_max % 10);
    lcd_set_fft_config(rpm_min, rpm_max);

    fft_show_result("修改成功", lv_color_hex(0x00FF00));
}

/* ==================== 按钮回调 ==================== */

static void fft_btn_ok_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED) return;
    fft_do_submit();
}

static void fft_btn_cancel_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED) return;
    fft_config_ui_hide();
}

/* ==================== 键盘回调 ==================== */

static void fft_kb_ready_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) {
        fft_do_submit();
    }
    if (code == LV_EVENT_CANCEL) {
        fft_config_ui_hide();
    }
}

/* ==================== 公开接口 ==================== */

void fft_config_ui_show(void)
{
    if (!g_fft_page) return;

    struct pump_display_data cur;
    memset(&cur, 0, sizeof(cur));
    pump_display_get_current(&cur);

    char buf[16];

    /* 最低转速 — 浮点 Hz */
    rt_snprintf(buf, sizeof(buf), "%u.%u",
                cur.fft_rpm_1x_min_hz / 10, cur.fft_rpm_1x_min_hz % 10);
    lv_textarea_set_text(g_fft_rpm_min_ta, buf);

    /* 最高转速 — 浮点 Hz */
    rt_snprintf(buf, sizeof(buf), "%u.%u",
                cur.fft_rpm_1x_max_hz / 10, cur.fft_rpm_1x_max_hz % 10);
    lv_textarea_set_text(g_fft_rpm_max_ta, buf);

    lv_label_set_text(g_fft_result_label, "");
    if (g_fft_btn_ok) lv_obj_clear_state(g_fft_btn_ok, LV_STATE_DISABLED);
    lv_keyboard_set_textarea(g_fft_keyboard, g_fft_rpm_min_ta);
    g_fft_active_ta = g_fft_rpm_min_ta;

    /* 清除旧定时器 */
    if (g_fft_result_timer) { lv_timer_del(g_fft_result_timer); g_fft_result_timer = NULL; }
    lv_obj_clear_flag(g_fft_page, LV_OBJ_FLAG_HIDDEN);
    rt_kprintf("[FFT-UI] Page shown (current: min=%u.%u Hz, max=%u.%u Hz)\n",
               cur.fft_rpm_1x_min_hz / 10, cur.fft_rpm_1x_min_hz % 10,
               cur.fft_rpm_1x_max_hz / 10, cur.fft_rpm_1x_max_hz % 10);
}

void fft_config_ui_hide(void)
{
    if (g_fft_page) {
        if (g_fft_result_timer) { lv_timer_del(g_fft_result_timer); g_fft_result_timer = NULL; }
        lv_obj_add_flag(g_fft_page, LV_OBJ_FLAG_HIDDEN);
        rt_kprintf("[FFT-UI] Page hidden\n");
    }
}

#define TA_H 26

void fft_config_ui_create(lv_obj_t *parent)
{
    g_fft_page = lv_obj_create(parent);
    lv_obj_set_size(g_fft_page, 240, 320);
    lv_obj_align(g_fft_page, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(g_fft_page, lv_color_hex(0x3A3A5C), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_fft_page, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_fft_page, 0, LV_PART_MAIN);
    lv_obj_add_flag(g_fft_page, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(g_fft_page, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_CLICK_FOCUSABLE | LV_OBJ_FLAG_SCROLLABLE);

    /* ── 标题 ── */
    {
        lv_obj_t *t = lv_label_create(g_fft_page);
        lv_label_set_text(t, "修改FFT配置");
        lv_obj_set_style_text_font(t, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(t, LV_ALIGN_TOP_MID, 0, 5);
    }

    /* 右上角关闭按钮 */
    lv_obj_t *close_btn = lv_btn_create(g_fft_page);
    lv_obj_set_size(close_btn, 26, 26);
    lv_obj_align(close_btn, LV_ALIGN_TOP_RIGHT, -5, 3);
    lv_obj_set_style_bg_color(close_btn, lv_color_hex(0x660000), LV_PART_MAIN);
    lv_obj_add_event_cb(close_btn, fft_btn_cancel_event_cb, LV_EVENT_CLICKED, NULL);
    {
        lv_obj_t *l = lv_label_create(close_btn);
        lv_label_set_text(l, "X");
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    /* ── 格式说明 ── */
    {
        lv_obj_t *h = lv_label_create(g_fft_page);
        lv_label_set_text(h, "输入转速搜索范围即可生效");
        lv_obj_set_style_text_font(h, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(h, lv_color_hex(0xAAAAAA), 0);
        lv_obj_align(h, LV_ALIGN_TOP_MID, 0, 28);
    }

    /* ── 确定 + 取消按钮 ── */
    g_fft_btn_ok = lv_btn_create(g_fft_page);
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

    lv_obj_t *btn_cancel = lv_btn_create(g_fft_page);
    lv_obj_set_size(btn_cancel, 50, 28);
    lv_obj_align(btn_cancel, LV_ALIGN_TOP_LEFT, 72, 50);
    lv_obj_set_style_bg_color(btn_cancel, lv_color_hex(0x660000), LV_PART_MAIN);
    lv_obj_add_event_cb(btn_cancel, fft_btn_cancel_event_cb, LV_EVENT_CLICKED, NULL);
    {
        lv_obj_t *l = lv_label_create(btn_cancel);
        lv_label_set_text(l, "取消");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    /* ── 结果提示 ── */
    g_fft_result_label = lv_label_create(g_fft_page);
    lv_label_set_text(g_fft_result_label, "");
    lv_obj_set_style_text_font(g_fft_result_label, &my_font_chinese_16, 0);
    lv_obj_align(g_fft_result_label, LV_ALIGN_TOP_MID, 0, 86);

    /* ── 最低转速行 ── */
    {
        lv_obj_t *cn = lv_label_create(g_fft_page);
        lv_label_set_text(cn, "最低转速");
        lv_obj_set_style_text_font(cn, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(cn, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(cn, LV_ALIGN_TOP_LEFT, 5, 110);

        lv_obj_t *unit = lv_label_create(g_fft_page);
        lv_label_set_text(unit, "(Hz):");
        lv_obj_set_style_text_font(unit, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(unit, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(unit, cn, LV_ALIGN_OUT_RIGHT_MID, 2, 0);
    }

    g_fft_rpm_min_ta = lv_textarea_create(g_fft_page);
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

    /* ── 最高转速行 ── */
    {
        lv_obj_t *cn = lv_label_create(g_fft_page);
        lv_label_set_text(cn, "最高转速");
        lv_obj_set_style_text_font(cn, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(cn, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(cn, LV_ALIGN_TOP_LEFT, 5, 158);

        lv_obj_t *unit = lv_label_create(g_fft_page);
        lv_label_set_text(unit, "(Hz):");
        lv_obj_set_style_text_font(unit, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(unit, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(unit, cn, LV_ALIGN_OUT_RIGHT_MID, 2, 0);
    }

    g_fft_rpm_max_ta = lv_textarea_create(g_fft_page);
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

    /* ── 数字键盘 ── */
    g_fft_keyboard = lv_keyboard_create(g_fft_page);
    lv_obj_set_size(g_fft_keyboard, 240, 65);
    lv_obj_align(g_fft_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_mode(g_fft_keyboard, LV_KEYBOARD_MODE_NUMBER);
    lv_keyboard_set_textarea(g_fft_keyboard, g_fft_rpm_min_ta);
    g_fft_active_ta = g_fft_rpm_min_ta;
    lv_obj_add_event_cb(g_fft_keyboard, fft_kb_ready_cb, LV_EVENT_ALL, NULL);

    {
        lv_obj_t *kb_internal_ta = lv_obj_get_child(g_fft_keyboard, 0);
        if (kb_internal_ta) {
            lv_obj_add_flag(kb_internal_ta, LV_OBJ_FLAG_HIDDEN);
        }
    }

    lv_obj_move_foreground(g_fft_btn_ok);
    lv_obj_move_foreground(btn_cancel);
    lv_obj_move_foreground(close_btn);
    lv_obj_move_foreground(g_fft_rpm_min_ta);
    lv_obj_move_foreground(g_fft_rpm_max_ta);

    rt_kprintf("[FFT-UI] Created (hidden)\n");
}
