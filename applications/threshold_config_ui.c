/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-06-12     34069        Threshold config UI for PUMP-1
 */

#include "threshold_config_ui.h"
#include "lvgl_user_port.h"
#include <rtthread.h>
#include <string.h>
#include <stdlib.h>

LV_FONT_DECLARE(my_font_chinese_16);

/* ==================== 静态变量 ==================== */
static lv_obj_t *g_page = NULL;
static lv_obj_t *g_vib_ta = NULL;         /* 振动阈值文本框 */
static lv_obj_t *g_cur_ta = NULL;         /* 电流阈值文本框 */
static lv_obj_t *g_tmp_ta = NULL;         /* 温度阈值文本框 */
static lv_obj_t *g_keyboard = NULL;
static lv_obj_t *g_active_ta = NULL;
static lv_obj_t *g_result_label = NULL;
static lv_obj_t *g_btn_ok = NULL;

/* ==================== 文本框焦点回调 ==================== */

static void ta_focus_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *ta = lv_event_get_target(e);
    if (code == LV_EVENT_FOCUSED) {
        g_active_ta = ta;
        lv_keyboard_set_textarea(g_keyboard, ta);
    }
}

/* ==================== 提交阈值 ==================== */

static void do_submit(void)
{
    const char *vib_str = lv_textarea_get_text(g_vib_ta);
    const char *cur_str = lv_textarea_get_text(g_cur_ta);
    const char *tmp_str = lv_textarea_get_text(g_tmp_ta);

    rt_kprintf("[THR-UI] do_submit: vib='%s' cur='%s' tmp='%s'\n",
               vib_str, cur_str, tmp_str);

    /* ── 空值检查 ── */
    if (!vib_str || strlen(vib_str) == 0 ||
        !cur_str || strlen(cur_str) == 0 ||
        !tmp_str || strlen(tmp_str) == 0) {
        rt_kprintf("[THR-UI] ABORT: empty field\n");
        lv_label_set_text(g_result_label, "所有输入不能为空");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    /* ── 解析振动阈值（整数，无单位） ── */
    char *end;
    long vib_raw = strtol(vib_str, &end, 10);
    if (*end != '\0' || vib_raw < 100000 || vib_raw > 100000000) {
        rt_kprintf("[THR-UI] Invalid vib: '%s' -> %ld\n", vib_str, vib_raw);
        lv_label_set_text(g_result_label, "振动阈值无效(100000~100000000)");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    /* ── 解析电流阈值（浮点，单位 A → 转为 mA 整数） ── */
    float cur_f = (float)strtod(cur_str, &end);
    if (*end != '\0') {
        rt_kprintf("[THR-UI] Invalid cur: '%s'\n", cur_str);
        lv_label_set_text(g_result_label, "电流阈值格式无效");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }
    int16_t cur_ma = (int16_t)(cur_f * 1000.0f + 0.5f);
    if (cur_ma < 1 || cur_ma > 10000) {
        rt_kprintf("[THR-UI] cur out of range: %f -> %d mA\n",
                   (double)cur_f, (int)cur_ma);
        lv_label_set_text(g_result_label, "电流阈值范围0.001~10.000A");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    /* ── 解析温度阈值（浮点，单位 °C → 转为 0.1°C 整数） ── */
    float tmp_f = (float)strtod(tmp_str, &end);
    if (*end != '\0') {
        rt_kprintf("[THR-UI] Invalid tmp: '%s'\n", tmp_str);
        lv_label_set_text(g_result_label, "温度阈值格式无效");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }
    int32_t tmp_dc = (int32_t)(tmp_f * 10.0f + (tmp_f >= 0 ? 0.5f : -0.5f));
    if (tmp_dc < 0 || tmp_dc > 1250) {
        rt_kprintf("[THR-UI] tmp out of range: %f -> %ld\n",
                   (double)tmp_f, (long)tmp_dc);
        lv_label_set_text(g_result_label, "温度阈值范围0.0~125.0C");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    /* ── 写入共享数据体 ── */
    rt_kprintf("[THR-UI] Writing: vib=%lu cur=%d mA tmp=%ld (0.1C)\n",
               (unsigned long)vib_raw, (int)cur_ma, (long)tmp_dc);
    lcd_set_thresholds((uint32_t)vib_raw, cur_ma, tmp_dc);

    /* 成功 */
    lv_label_set_text(g_result_label, "阈值修改成功!");
    lv_obj_set_style_text_color(g_result_label, lv_color_hex(0x00FF00), 0);
    if (g_btn_ok) lv_obj_add_state(g_btn_ok, LV_STATE_DISABLED);
}

/* ==================== 按钮回调 ==================== */

static void btn_ok_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED) return;
    do_submit();
}

static void btn_cancel_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED) return;
    threshold_config_ui_hide();
}

/* ==================== 键盘回调 ==================== */

static void kb_ready_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) {
        do_submit();
    }
    if (code == LV_EVENT_CANCEL) {
        threshold_config_ui_hide();
    }
}

/* ==================== 公开接口 ==================== */

void threshold_config_ui_show(void)
{
    if (!g_page) return;

    /* 读取当前阈值（来自共享数据体的最新值） */
    struct pump_display_data cur;
    memset(&cur, 0, sizeof(cur));
    pump_display_get_current(&cur);

    char buf[32];

    /* 振动阈值 — 整数 */
    rt_snprintf(buf, sizeof(buf), "%lu", (unsigned long)cur.vib_threshold);
    lv_textarea_set_text(g_vib_ta, buf);

    /* 电流阈值 — 浮点 A */
    {
        int a = cur.cur_threshold / 1000;
        int ma = cur.cur_threshold % 1000;
        rt_snprintf(buf, sizeof(buf), "%d.%03d", a, ma);
        lv_textarea_set_text(g_cur_ta, buf);
    }

    /* 温度阈值 — 浮点 °C */
    {
        int32_t d = cur.temp_threshold;
        int sign = (d < 0) ? -1 : 1;
        int32_t abs_d = d * sign;
        rt_snprintf(buf, sizeof(buf), "%s%ld.%ld",
                    sign < 0 ? "-" : "",
                    (long)(abs_d / 10), (long)(abs_d % 10));
        lv_textarea_set_text(g_tmp_ta, buf);
    }

    /* 重置 UI 状态 */
    lv_label_set_text(g_result_label, "");
    if (g_btn_ok) lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
    lv_keyboard_set_textarea(g_keyboard, g_vib_ta);
    g_active_ta = g_vib_ta;

    lv_obj_clear_flag(g_page, LV_OBJ_FLAG_HIDDEN);
    rt_kprintf("[THR-UI] Page shown (current: vib=%lu cur=%d mA tmp=%ld)\n",
               (unsigned long)cur.vib_threshold,
               (int)cur.cur_threshold, (long)cur.temp_threshold);
}

void threshold_config_ui_hide(void)
{
    if (g_page) {
        lv_obj_add_flag(g_page, LV_OBJ_FLAG_HIDDEN);
        rt_kprintf("[THR-UI] Page hidden\n");
    }
}

void threshold_config_ui_create(lv_obj_t *parent)
{
    /* ── 创建全屏页面容器（初始隐藏） ── */
    g_page = lv_obj_create(parent);
    lv_obj_set_size(g_page, 240, 320);
    lv_obj_align(g_page, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(g_page, lv_color_hex(0x1A1A2E), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_page, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_page, 0, LV_PART_MAIN);
    lv_obj_add_flag(g_page, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(g_page, LV_OBJ_FLAG_SCROLLABLE);

    /* ── 标题栏 ── */
    lv_obj_t *title = lv_label_create(g_page);
    lv_label_set_text(title, "修改报警阈值");
    lv_obj_set_style_text_font(title, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 5);

    /* 右上角关闭按钮 */
    lv_obj_t *close_btn = lv_btn_create(g_page);
    lv_obj_set_size(close_btn, 26, 26);
    lv_obj_align(close_btn, LV_ALIGN_TOP_RIGHT, -5, 3);
    lv_obj_set_style_bg_color(close_btn, lv_color_hex(0x660000), LV_PART_MAIN);
    lv_obj_add_event_cb(close_btn, btn_cancel_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *close_label = lv_label_create(close_btn);
    lv_label_set_text(close_label, "X");
    lv_obj_set_style_text_font(close_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(close_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(close_label);

    /* ── 格式说明 ── */
    lv_obj_t *hint = lv_label_create(g_page);
    lv_label_set_text(hint, "输入后点击确定即可生效");
    lv_obj_set_style_text_font(hint, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(hint, lv_color_hex(0xAAAAAA), 0);
    lv_obj_align(hint, LV_ALIGN_TOP_MID, 0, 28);

    /* ── 确定 + 取消按钮 ── */
    g_btn_ok = lv_btn_create(g_page);
    lv_obj_set_size(g_btn_ok, 50, 28);
    lv_obj_align(g_btn_ok, LV_ALIGN_TOP_LEFT, 12, 50);
    lv_obj_set_style_bg_color(g_btn_ok, lv_color_hex(0x006600), LV_PART_MAIN);
    lv_obj_add_event_cb(g_btn_ok, btn_ok_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *ok_label = lv_label_create(g_btn_ok);
    lv_label_set_text(ok_label, "确定");
    lv_obj_set_style_text_font(ok_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(ok_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(ok_label);

    lv_obj_t *btn_cancel = lv_btn_create(g_page);
    lv_obj_set_size(btn_cancel, 50, 28);
    lv_obj_align(btn_cancel, LV_ALIGN_TOP_LEFT, 72, 50);
    lv_obj_set_style_bg_color(btn_cancel, lv_color_hex(0x660000), LV_PART_MAIN);
    lv_obj_add_event_cb(btn_cancel, btn_cancel_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *cancel_label = lv_label_create(btn_cancel);
    lv_label_set_text(cancel_label, "取消");
    lv_obj_set_style_text_font(cancel_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(cancel_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(cancel_label);

    /* ── 结果提示标签 ── */
    g_result_label = lv_label_create(g_page);
    lv_label_set_text(g_result_label, "");
    lv_obj_set_style_text_font(g_result_label, &my_font_chinese_16, 0);
    lv_obj_align(g_result_label, LV_ALIGN_TOP_MID, 0, 86);

    /*
     * 三行输入紧凑布局：label/ta 成对，每行 6px 间距
     * 振动: label y=100, ta y=116, h=26 → bottom 142
     * 电流: label y=148, ta y=164, h=26 → bottom 190
     * 温度: label y=196, ta y=212, h=26 → bottom 238
     * 键盘: bottom, h=65 → top=255, gap 238→255 = 17px
     */
    #define TA_H   26
    #define ROW_GAP 6

    /* ── 振动阈值行 ── */
    lv_obj_t *vib_label = lv_label_create(g_page);
    lv_label_set_text(vib_label, "振动阈值:");
    lv_obj_set_style_text_font(vib_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(vib_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(vib_label, LV_ALIGN_TOP_LEFT, 5, 100);

    g_vib_ta = lv_textarea_create(g_page);
    lv_textarea_set_one_line(g_vib_ta, true);
    lv_textarea_set_max_length(g_vib_ta, 12);
    lv_textarea_set_placeholder_text(g_vib_ta, "e.g. 1200000");
    lv_obj_set_width(g_vib_ta, 230);
    lv_obj_set_height(g_vib_ta, TA_H);
    lv_obj_align(g_vib_ta, LV_ALIGN_TOP_MID, 0, 116);
    lv_obj_set_style_text_font(g_vib_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_vib_ta, lv_color_hex(0x2A2A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_vib_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_vib_ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* ── 电流阈值行 ── */
    lv_obj_t *cur_label = lv_label_create(g_page);
    lv_label_set_text(cur_label, "电流阈值(A):");
    lv_obj_set_style_text_font(cur_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(cur_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(cur_label, LV_ALIGN_TOP_LEFT, 5, 148);

    g_cur_ta = lv_textarea_create(g_page);
    lv_textarea_set_one_line(g_cur_ta, true);
    lv_textarea_set_max_length(g_cur_ta, 10);
    lv_textarea_set_placeholder_text(g_cur_ta, "e.g. 0.200");
    lv_obj_set_width(g_cur_ta, 230);
    lv_obj_set_height(g_cur_ta, TA_H);
    lv_obj_align(g_cur_ta, LV_ALIGN_TOP_MID, 0, 164);
    lv_obj_set_style_text_font(g_cur_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_cur_ta, lv_color_hex(0x2A2A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_cur_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_cur_ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* ── 温度阈值行 ── */
    lv_obj_t *tmp_label = lv_label_create(g_page);
    lv_label_set_text(tmp_label, "温度阈值(C):");
    lv_obj_set_style_text_font(tmp_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(tmp_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(tmp_label, LV_ALIGN_TOP_LEFT, 5, 196);

    g_tmp_ta = lv_textarea_create(g_page);
    lv_textarea_set_one_line(g_tmp_ta, true);
    lv_textarea_set_max_length(g_tmp_ta, 8);
    lv_textarea_set_placeholder_text(g_tmp_ta, "e.g. 27.0");
    lv_obj_set_width(g_tmp_ta, 230);
    lv_obj_set_height(g_tmp_ta, TA_H);
    lv_obj_align(g_tmp_ta, LV_ALIGN_TOP_MID, 0, 212);
    lv_obj_set_style_text_font(g_tmp_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_tmp_ta, lv_color_hex(0x2A2A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_tmp_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_tmp_ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    #undef TA_H
    #undef ROW_GAP

    /* ── LVGL 数字键盘（仅数字 + '.' + '-' + 退格，紧凑 3 行） ── */
    g_keyboard = lv_keyboard_create(g_page);
    lv_obj_set_size(g_keyboard, 240, 65);
    lv_obj_align(g_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_mode(g_keyboard, LV_KEYBOARD_MODE_NUMBER);
    lv_keyboard_set_textarea(g_keyboard, g_vib_ta);
    g_active_ta = g_vib_ta;

    lv_obj_add_event_cb(g_keyboard, kb_ready_cb, LV_EVENT_ALL, NULL);

    /* 隐藏键盘自带的内部文本区 */
    {
        lv_obj_t *kb_internal_ta = lv_obj_get_child(g_keyboard, 0);
        if (kb_internal_ta) {
            lv_obj_add_flag(kb_internal_ta, LV_OBJ_FLAG_HIDDEN);
        }
    }

    /* 提升触摸响应优先级 */
    lv_obj_move_foreground(g_btn_ok);
    lv_obj_move_foreground(btn_cancel);
    lv_obj_move_foreground(close_btn);
    lv_obj_move_foreground(g_vib_ta);
    lv_obj_move_foreground(g_cur_ta);
    lv_obj_move_foreground(g_tmp_ta);

    rt_kprintf("[THR-UI] Created (hidden)\n");
}
