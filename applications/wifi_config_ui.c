/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-06-12     34069        WiFi config UI for PUMP-1 (touch1 fixed v2)
 */

#include "wifi_config_ui.h"
#include "spi_sender.h"
#include <rtthread.h>
#include <string.h>

LV_FONT_DECLARE(my_font_chinese_16);

/* ==================== 静态变量 ==================== */
static lv_obj_t *g_page = NULL;           /* 页面容器 */
static lv_obj_t *g_ssid_ta = NULL;        /* SSID 文本框 */
static lv_obj_t *g_pwd_ta = NULL;         /* 密码文本框 */
static lv_obj_t *g_keyboard = NULL;       /* 键盘 */
static lv_obj_t *g_active_ta = NULL;      /* 当前获得焦点的文本框 */
static lv_obj_t *g_result_label = NULL;   /* 结果提示标签 */
static lv_obj_t *g_btn_ok = NULL;         /* 确定按钮 */

/* 异步结果通知 */
static volatile uint8_t g_pending_result = 0;  /* 0=无, 0x10/0x11/0x12=结果 */
static struct rt_mutex g_result_mutex;
static volatile int g_waiting = 0;             /* 1=等待结果中 */
static volatile int g_timeout_cnt = 0;         /* 超时倒计时 (500ms 单位) */
#define WIFI_CONFIG_TIMEOUT_CNT  70            /* 35 秒超时 (70 × 500ms) */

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

    /* ── 输入预校验：在 PUMP-1 端先做一遍基础检查 ── */
    if (!ssid || strlen(ssid) == 0) {
        rt_kprintf("[WiFi-UI] ABORT: SSID is empty\n");
        lv_label_set_text(g_result_label, "请输入WiFi名称");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }
    if (strlen(ssid) > 32) {
        rt_kprintf("[WiFi-UI] ABORT: SSID too long (%d)\n", (int)strlen(ssid));
        lv_label_set_text(g_result_label, "WiFi名称过长(最多32字符)");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }
    /* 密码允许为空（开放网络），但长度不能超过 32 */
    if (pwd && strlen(pwd) > 32) {
        rt_kprintf("[WiFi-UI] ABORT: password too long (%d)\n", (int)strlen(pwd));
        lv_label_set_text(g_result_label, "WiFi密码过长(最多32字符)");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    /* 通过 SPI 发送 WiFi 配置帧到联网端 */
    rt_kprintf("[WiFi-UI] calling spi_sender_send_wifi_config('%s', '%s')...\n", ssid, pwd ? pwd : "");
    int ret = spi_sender_send_wifi_config(ssid, pwd ? pwd : "");
    rt_kprintf("[WiFi-UI] spi_sender_send_wifi_config returned %d\n", ret);

    if (ret == -RT_EINVAL) {
        lv_label_set_text(g_result_label, "输入格式错误");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFFA500), 0);
        return;
    }

    /* 快速轮询可能直接返回结果码 (0x10/0x11/0x12) */
    if (ret == WIFI_RESULT_OK) {
        rt_kprintf("[WiFi-UI] Direct result: SUCCESS\n");
        lv_label_set_text(g_result_label, "WiFi修改成功!");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0x00FF00), 0);
        return;
    }
    if (ret == WIFI_RESULT_AUTH_FAIL) {
        rt_kprintf("[WiFi-UI] Direct result: AUTH FAIL\n");
        lv_label_set_text(g_result_label, "WiFi名或密码错误,请重试");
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
        lv_label_set_text(g_result_label, "SPI发送失败,请重试");
        lv_obj_set_style_text_color(g_result_label, lv_color_hex(0xFF0000), 0);
        return;
    }

    /* 帧发送成功（快速轮询未捕获即时结果）→ 等待异步结果 */
    lv_label_set_text(g_result_label, "正在配置WiFi,请等待...");
    lv_obj_set_style_text_color(g_result_label, lv_color_hex(0x00AAFF), 0);

    /* 禁用确定按钮防止重复发送 */
    if (g_btn_ok) lv_obj_add_state(g_btn_ok, LV_STATE_DISABLED);

    /* 启动超时计时 */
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

/* ==================== 结果轮询（由 display_refresh_cb 每 500ms 调用） ==================== */

void wifi_config_ui_poll_result(void)
{
    uint8_t result = 0;

    rt_mutex_take(&g_result_mutex, RT_WAITING_FOREVER);
    if (g_pending_result != 0) {
        result = g_pending_result;
        g_pending_result = 0;
        g_waiting = 0;  /* 收到结果，停止超时计时 */
        g_timeout_cnt = 0;
    }
    rt_mutex_release(&g_result_mutex);

    if (result != 0) {
        /* 重新启用确定按钮 */
        if (g_btn_ok) {
            lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
        }

        switch (result) {
        case WIFI_RESULT_OK:
            rt_kprintf("[WiFi-UI] Result: SUCCESS\n");
            lv_label_set_text(g_result_label, "WiFi修改成功!");
            lv_obj_set_style_text_color(g_result_label, lv_color_hex(0x00FF00), 0);
            break;
        case WIFI_RESULT_AUTH_FAIL:
            rt_kprintf("[WiFi-UI] Result: AUTH FAIL\n");
            lv_label_set_text(g_result_label, "WiFi名或密码错误,请重试");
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

    /* ── 超时检查 ── */
    if (g_waiting && g_timeout_cnt > 0) {
        g_timeout_cnt--;
        if (g_timeout_cnt == 0) {
            g_waiting = 0;
            rt_kprintf("[WiFi-UI] TIMEOUT after %d seconds!\n",
                       WIFI_CONFIG_TIMEOUT_CNT / 2);
            if (g_btn_ok) {
                lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
            }
            lv_label_set_text(g_result_label, "WiFi配置超时,请检查联网端");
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
        /* 重置状态 */
        g_waiting = 0;
        g_timeout_cnt = 0;
        lv_label_set_text(g_result_label, "");
        lv_textarea_set_text(g_ssid_ta, "");
        lv_textarea_set_text(g_pwd_ta, "");
        if (g_btn_ok) lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
        /* 清除待处理结果 */
        rt_mutex_take(&g_result_mutex, RT_WAITING_FOREVER);
        g_pending_result = 0;
        rt_mutex_release(&g_result_mutex);
        /* 默认聚焦 SSID */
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

void wifi_config_ui_create(lv_obj_t *parent)
{
    /* 初始化结果互斥锁 */
    rt_mutex_init(&g_result_mutex, "wifi_res", RT_IPC_FLAG_FIFO);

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
    lv_label_set_text(title, "WiFi设置");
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
    lv_label_set_text(hint, "仅支持英文数字及常见符号");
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

    /* ── WiFi 名称标签 ── */
    lv_obj_t *ssid_label = lv_label_create(g_page);
    lv_label_set_text(ssid_label, "WiFi名称:");
    lv_obj_set_style_text_font(ssid_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(ssid_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(ssid_label, LV_ALIGN_TOP_LEFT, 5, 108);

    /* ── SSID 文本框 ── */
    g_ssid_ta = lv_textarea_create(g_page);
    lv_textarea_set_one_line(g_ssid_ta, true);
    lv_textarea_set_max_length(g_ssid_ta, 32);
    lv_textarea_set_placeholder_text(g_ssid_ta, "Enter SSID");
    lv_obj_set_width(g_ssid_ta, 230);
    lv_obj_set_height(g_ssid_ta, 34);
    lv_obj_align(g_ssid_ta, LV_ALIGN_TOP_MID, 0, 128);
    lv_obj_set_style_text_font(g_ssid_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_ssid_ta, lv_color_hex(0x2A2A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_ssid_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_ssid_ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* ── WiFi 密码标签 ── */
    lv_obj_t *pwd_label = lv_label_create(g_page);
    lv_label_set_text(pwd_label, "WiFi密码:");
    lv_obj_set_style_text_font(pwd_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(pwd_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(pwd_label, LV_ALIGN_TOP_LEFT, 5, 170);

    /* ── 密码文本框 ── */
    g_pwd_ta = lv_textarea_create(g_page);
    lv_textarea_set_one_line(g_pwd_ta, true);
    lv_textarea_set_max_length(g_pwd_ta, 32);
    lv_textarea_set_placeholder_text(g_pwd_ta, "Enter Password");
    lv_obj_set_width(g_pwd_ta, 230);
    lv_obj_set_height(g_pwd_ta, 34);
    lv_obj_align(g_pwd_ta, LV_ALIGN_TOP_MID, 0, 190);
    lv_obj_set_style_text_font(g_pwd_ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(g_pwd_ta, lv_color_hex(0x2A2A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(g_pwd_ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(g_pwd_ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    /* ── LVGL 虚拟键盘（下半屏） ── */
    g_keyboard = lv_keyboard_create(g_page);
    lv_obj_set_size(g_keyboard, 240, 90);
    lv_obj_align(g_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_textarea(g_keyboard, g_ssid_ta);
    g_active_ta = g_ssid_ta;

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
    lv_obj_move_foreground(g_ssid_ta);
    lv_obj_move_foreground(g_pwd_ta);

    rt_kprintf("[WiFi-UI] Created (hidden)\n");
}
