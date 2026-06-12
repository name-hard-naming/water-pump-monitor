/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-06-12     34069        WiFi config UI for PUMP-1 (touch1 fixed v3)
 */

#include "wifi_config_ui.h"
#include "spi_sender.h"
#include <rtthread.h>
#include <string.h>

LV_FONT_DECLARE(my_font_chinese_16);

/* ==================== 静态变量 ==================== */
static lv_obj_t *g_page = NULL;
static lv_obj_t *g_ssid_ta = NULL;
static lv_obj_t *g_pwd_ta = NULL;
static lv_obj_t *g_keyboard = NULL;
static lv_obj_t *g_active_ta = NULL;
static lv_obj_t *g_result_label = NULL;
static lv_obj_t *g_btn_ok = NULL;

/* 异步结果通知 */
static volatile uint8_t g_pending_result = 0;
static struct rt_mutex g_result_mutex;
static volatile int g_waiting = 0;
static volatile int g_timeout_cnt = 0;
#define WIFI_CONFIG_TIMEOUT_CNT  70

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

/* ==================== 提交 WiFi 配置 ==================== */

static void do_submit(void)
{
    const char *ssid = lv_textarea_get_text(g_ssid_ta);
    const char *pwd  = lv_textarea_get_text(g_pwd_ta);

    rt_kprintf("\n[WiFi-UI] ===== do_submit() called =====\n");
    rt_kprintf("[WiFi-UI] SSID='%s' (len=%d)\n",
               ssid ? ssid : "(null)", ssid ? (int)strlen(ssid) : -1);
    rt_kprintf("[WiFi-UI] PWD ='%s' (len=%d)\n",
               pwd ? pwd : "(null)", pwd ? (int)strlen(pwd) : -1);

    if (!ssid || strlen(ssid) == 0) {
        rt_kprintf("[WiFi-UI] ABORT: SSID is empty\n");
        lv_label_set_text(g_result_label, "请输入名称");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }
    if (strlen(ssid) > 32) {
        rt_kprintf("[WiFi-UI] ABORT: SSID too long (%d)\n", (int)strlen(ssid));
        lv_label_set_text(g_result_label, "名称过长");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }
    if (pwd && strlen(pwd) > 32) {
        rt_kprintf("[WiFi-UI] ABORT: password too long (%d)\n", (int)strlen(pwd));
        lv_label_set_text(g_result_label, "密码过长");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    rt_kprintf("[WiFi-UI] calling spi_sender_send_wifi_config('%s', '%s')...\n", ssid, pwd ? pwd : "");
    int ret = spi_sender_send_wifi_config(ssid, pwd ? pwd : "");
    rt_kprintf("[WiFi-UI] spi_sender_send_wifi_config returned %d\n", ret);

    if (ret == -RT_EINVAL) {
        lv_label_set_text(g_result_label, "输入格式错误");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    if (ret == WIFI_RESULT_OK) {
        rt_kprintf("[WiFi-UI] Direct result: SUCCESS\n");
        lv_label_set_text(g_result_label, "修改成功");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0x00FF00), 0);
        return;
    }
    if (ret == WIFI_RESULT_AUTH_FAIL) {
        rt_kprintf("[WiFi-UI] Direct result: AUTH FAIL\n");
        lv_label_set_text(g_result_label, "名称或密码错误请重试");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFF0000), 0);
        return;
    }
    if (ret == WIFI_RESULT_BAD_FORMAT) {
        rt_kprintf("[WiFi-UI] Direct result: BAD FORMAT\n");
        lv_label_set_text(g_result_label, "输入格式错误");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    if (ret != RT_EOK) {
        lv_label_set_text(g_result_label, "发送失败请重试");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFF0000), 0);
        return;
    }

    lv_label_set_text(g_result_label, "正在配置请等待");
    lv_obj_set_style_text_color(g_result_label, lv_color_hex(0x00AAFF), 0);

    if (g_btn_ok) lv_obj_add_state(g_btn_ok, LV_STATE_DISABLED);

    g_waiting = 1;
    g_timeout_cnt = WIFI_CONFIG_TIMEOUT_CNT;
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
    wifi_config_ui_hide();
}

/* ==================== 键盘回调 ==================== */

static void kb_ready_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) {
        do_submit();
    }
    if (code == LV_EVENT_CANCEL) {
        wifi_config_ui_hide();
    }
}

/* ==================== 结果轮询 ==================== */

void wifi_config_ui_poll_result(void)
{
    uint8_t result = 0;

    rt_mutex_take(&g_result_mutex, RT_WAITING_FOREVER);
    if (g_pending_result != 0) {
        result = g_pending_result;
        g_pending_result = 0;
        g_waiting = 0;
        g_timeout_cnt = 0;
    }
    rt_mutex_release(&g_result_mutex);

    if (result != 0) {
        if (g_btn_ok) {
            lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
        }

        switch (result) {
        case WIFI_RESULT_OK:
            rt_kprintf("[WiFi-UI] Result: SUCCESS\n");
            lv_label_set_text(g_result_label, "修改成功");
            lv_obj_set_style_text_color(g_result_label, lv_color_hex(0x00FF00), 0);
            break;
        case WIFI_RESULT_AUTH_FAIL:
            rt_kprintf("[WiFi-UI] Result: AUTH FAIL\n");
            lv_label_set_text(g_result_label, "名称或密码错误请重试");
            lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFF0000), 0);
            break;
        case WIFI_RESULT_BAD_FORMAT:
            rt_kprintf("[WiFi-UI] Result: BAD FORMAT\n");
            lv_label_set_text(g_result_label, "输入格式错误");
            lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
            break;
        default:
            break;
        }
        return;
    }

    if (g_waiting && g_timeout_cnt > 0) {
        g_timeout_cnt--;
        if (g_timeout_cnt == 0) {
            g_waiting = 0;
            rt_kprintf("[WiFi-UI] TIMEOUT after %d seconds!\n",
                       WIFI_CONFIG_TIMEOUT_CNT / 2);
            if (g_btn_ok) {
                lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
            }
            lv_label_set_text(g_result_label, "配置超时请检查联网端");
            lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFF0000), 0);
        }
    }
}

/* ==================== 公开接口 ==================== */

void wifi_config_ui_notify_result(uint8_t result)
{
    rt_mutex_take(&g_result_mutex, RT_WAITING_FOREVER);
    if (g_waiting) {
        g_pending_result = result;
        rt_kprintf("[WiFi-UI] notify_result: 0x%02X stored\n", result);
    } else {
        rt_kprintf("[WiFi-UI] notify_result: 0x%02X IGNORED (not waiting)\n", result);
    }
    rt_mutex_release(&g_result_mutex);
}

void wifi_config_ui_show(void)
{
    if (g_page) {
        lv_obj_clear_flag(g_page, LV_OBJ_FLAG_HIDDEN);
        g_waiting = 0;
        g_timeout_cnt = 0;
        lv_label_set_text(g_result_label, "");
        lv_textarea_set_text(g_ssid_ta, "");
        lv_textarea_set_text(g_pwd_ta, "");
        if (g_btn_ok) lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
        rt_mutex_take(&g_result_mutex, RT_WAITING_FOREVER);
        g_pending_result = 0;
        rt_mutex_release(&g_result_mutex);
        lv_keyboard_set_textarea(g_keyboard, g_ssid_ta);
        g_active_ta = g_ssid_ta;
        rt_kprintf("[WiFi-UI] Page shown\n");
    }
}

void wifi_config_ui_hide(void)
{
    if (g_page) {
        g_waiting = 0;
        g_timeout_cnt = 0;
        lv_obj_add_flag(g_page, LV_OBJ_FLAG_HIDDEN);
        rt_kprintf("[WiFi-UI] Page hidden\n");
    }
}

/*
 * 辅助宏: 创建中文标签
 */
#define LABEL_CN(parent, text, x, y) do { \
    lv_obj_t *l = lv_label_create(parent); \
    lv_label_set_text(l, text); \
    lv_obj_set_style_text_font(l, &my_font_chinese_16, 0); \
    lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0); \
    lv_obj_align(l, LV_ALIGN_TOP_LEFT, x, y); \
} while(0)

/*
 * 辅助宏: 创建英文标签，对齐到参考对象右侧
 */
#define LABEL_EN_AFTER(parent, text, ref) do { \
    lv_obj_t *l = lv_label_create(parent); \
    lv_label_set_text(l, text); \
    lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0); \
    lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0); \
    lv_obj_align_to(l, ref, LV_ALIGN_OUT_RIGHT_MID, 2, 0); \
} while(0)

void wifi_config_ui_create(lv_obj_t *parent)
{
    rt_mutex_init(&g_result_mutex, "wifi_res", RT_IPC_FLAG_FIFO);

    g_page = lv_obj_create(parent);
    lv_obj_set_size(g_page, 240, 320);
    lv_obj_align(g_page, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(g_page, lv_color_hex(0x3A3A5C), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_page, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_page, 0, LV_PART_MAIN);
    lv_obj_add_flag(g_page, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(g_page, LV_OBJ_FLAG_SCROLLABLE);

    /* ── 标题: "WiFi" (英文) + "设置" (中文), 居中 ── */
    {
        lv_obj_t *t_cn = lv_label_create(g_page);
        lv_label_set_text(t_cn, "设置");
        lv_obj_set_style_text_font(t_cn, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t_cn, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(t_cn, LV_ALIGN_TOP_MID, 18, 5);

        lv_obj_t *t_en = lv_label_create(g_page);
        lv_label_set_text(t_en, "WiFi");
        lv_obj_set_style_text_font(t_en, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(t_en, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(t_en, t_cn, LV_ALIGN_OUT_LEFT_MID, -2, 0);
    }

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

    /* ── 格式说明 (纯中文) ── */
    {
        lv_obj_t *hint = lv_label_create(g_page);
        lv_label_set_text(hint, "仅支持英文数字及常见符号");
        lv_obj_set_style_text_font(hint, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(hint, lv_color_hex(0xAAAAAA), 0);
        lv_obj_align(hint, LV_ALIGN_TOP_MID, 0, 28);
    }

    /* ── 确定 + 取消按钮 (纯中文) ── */
    g_btn_ok = lv_btn_create(g_page);
    lv_obj_set_size(g_btn_ok, 50, 28);
    lv_obj_align(g_btn_ok, LV_ALIGN_TOP_LEFT, 12, 50);
    lv_obj_set_style_bg_color(g_btn_ok, lv_color_hex(0x006600), LV_PART_MAIN);
    lv_obj_add_event_cb(g_btn_ok, btn_ok_event_cb, LV_EVENT_CLICKED, NULL);
    {
        lv_obj_t *l = lv_label_create(g_btn_ok);
        lv_label_set_text(l, "确定");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    lv_obj_t *btn_cancel = lv_btn_create(g_page);
    lv_obj_set_size(btn_cancel, 50, 28);
    lv_obj_align(btn_cancel, LV_ALIGN_TOP_LEFT, 72, 50);
    lv_obj_set_style_bg_color(btn_cancel, lv_color_hex(0x660000), LV_PART_MAIN);
    lv_obj_add_event_cb(btn_cancel, btn_cancel_event_cb, LV_EVENT_CLICKED, NULL);
    {
        lv_obj_t *l = lv_label_create(btn_cancel);
        lv_label_set_text(l, "取消");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    /* ── 结果提示标签 (纯中文) ── */
    g_result_label = lv_label_create(g_page);
    lv_label_set_text(g_result_label, "");
    lv_obj_set_style_text_font(g_result_label, &my_font_chinese_16, 0);
    lv_obj_align(g_result_label, LV_ALIGN_TOP_MID, 0, 86);

    /* ── WiFi名称 标签: "WiFi" + "名称" + ":" ── */
    {
        lv_obj_t *cn = lv_label_create(g_page);
        lv_label_set_text(cn, "名称");
        lv_obj_set_style_text_font(cn, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(cn, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(cn, LV_ALIGN_TOP_LEFT, 42, 108);

        lv_obj_t *en = lv_label_create(g_page);
        lv_label_set_text(en, "WiFi");
        lv_obj_set_style_text_font(en, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(en, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(en, cn, LV_ALIGN_OUT_LEFT_MID, -2, 0);

        lv_obj_t *col = lv_label_create(g_page);
        lv_label_set_text(col, ":");
        lv_obj_set_style_text_font(col, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(col, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(col, cn, LV_ALIGN_OUT_RIGHT_MID, 2, 0);
    }

    /* ── SSID 文本框 ── */
    g_ssid_ta = lv_textarea_create(g_page);
    lv_textarea_set_one_line(g_ssid_ta, true);
    lv_textarea_set_max_length(g_ssid_ta, 32);
    lv_textarea_set_placeholder_text(g_ssid_ta, "Enter SSID");
    lv_obj_set_width(g_ssid_ta, 230);
    lv_obj_set_height(g_ssid_ta, 34);
    lv_obj_align(g_ssid_ta, LV_ALIGN_TOP_MID, 0, 128);
    lv_obj_set_style_text_font(g_ssid_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_ssid_ta, lv_color_hex(0x1A1A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_ssid_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_ssid_ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* ── WiFi密码 标签: "WiFi" + "密码" + ":" ── */
    {
        lv_obj_t *cn = lv_label_create(g_page);
        lv_label_set_text(cn, "密码");
        lv_obj_set_style_text_font(cn, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(cn, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(cn, LV_ALIGN_TOP_LEFT, 42, 170);

        lv_obj_t *en = lv_label_create(g_page);
        lv_label_set_text(en, "WiFi");
        lv_obj_set_style_text_font(en, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(en, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(en, cn, LV_ALIGN_OUT_LEFT_MID, -2, 0);

        lv_obj_t *col = lv_label_create(g_page);
        lv_label_set_text(col, ":");
        lv_obj_set_style_text_font(col, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(col, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(col, cn, LV_ALIGN_OUT_RIGHT_MID, 2, 0);
    }

    /* ── 密码文本框 ── */
    g_pwd_ta = lv_textarea_create(g_page);
    lv_textarea_set_one_line(g_pwd_ta, true);
    lv_textarea_set_max_length(g_pwd_ta, 32);
    lv_textarea_set_placeholder_text(g_pwd_ta, "Enter Password");
    lv_obj_set_width(g_pwd_ta, 230);
    lv_obj_set_height(g_pwd_ta, 34);
    lv_obj_align(g_pwd_ta, LV_ALIGN_TOP_MID, 0, 190);
    lv_obj_set_style_text_font(g_pwd_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_pwd_ta, lv_color_hex(0x1A1A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_pwd_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_pwd_ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* ── LVGL 虚拟键盘 ── */
    g_keyboard = lv_keyboard_create(g_page);
    lv_obj_set_size(g_keyboard, 240, 90);
    lv_obj_align(g_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_textarea(g_keyboard, g_ssid_ta);
    g_active_ta = g_ssid_ta;
    lv_obj_add_event_cb(g_keyboard, kb_ready_cb, LV_EVENT_ALL, NULL);

    {
        lv_obj_t *kb_internal_ta = lv_obj_get_child(g_keyboard, 0);
        if (kb_internal_ta) {
            lv_obj_add_flag(kb_internal_ta, LV_OBJ_FLAG_HIDDEN);
        }
    }

    lv_obj_move_foreground(g_btn_ok);
    lv_obj_move_foreground(btn_cancel);
    lv_obj_move_foreground(close_btn);
    lv_obj_move_foreground(g_ssid_ta);
    lv_obj_move_foreground(g_pwd_ta);

    rt_kprintf("[WiFi-UI] Created (hidden)\n");
}
