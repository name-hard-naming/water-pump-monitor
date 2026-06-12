/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-06-12     34069        WiFi config UI for PUMP-1 (touch1 fixed version)
 *
 * WiFi 修改页面（240×320 屏幕）：
 *
 *   ┌────────────────────────┐
 *   │  WiFi设置            ✕ │  ← 标题栏 + 关闭按钮
 *   │  仅支持英文数字常见符号  │  ← 格式说明
 *   │                        │
 *   │  WiFi名称:              │
 *   │ ┌────────────────────┐ │
 *   │ │ MyWiFi_123         │ │  ← SSID 输入框
 *   │ └────────────────────┘ │
 *   │  WiFi密码:              │
 *   │ ┌────────────────────┐ │
 *   │ │ MyPassword123      │ │  ← 密码输入框
 *   │ └────────────────────┘ │
 *   │                        │
 *   │   [确定]    [取消]      │  ← 操作按钮
 *   │   [状态提示文字]        │
 *   ├────────────────────────┤
 *   │  LVGL 虚拟键盘          │
 *   └────────────────────────┘
 */

#ifndef APPLICATIONS_WIFI_CONFIG_UI_H_
#define APPLICATIONS_WIFI_CONFIG_UI_H_

#include "lvgl.h"
#include <stdint.h>

/**
 * @brief Create WiFi config UI page (hidden by default)
 *
 * Call once during initialization. The page is shown/hidden via
 * wifi_config_ui_show() / wifi_config_ui_hide().
 *
 * @param parent  Parent object (typically lv_scr_act())
 */
void wifi_config_ui_create(lv_obj_t *parent);

/**
 * @brief Show the WiFi config page
 */
void wifi_config_ui_show(void);

/**
 * @brief Hide the WiFi config page
 */
void wifi_config_ui_hide(void);

/**
 * @brief Notify the WiFi config UI of a result from the ESP32S3
 *
 * Called from spi_communicate() context (sensor threads) when the
 * slave response cmd byte contains a WiFi result (0x10/0x11/0x12).
 * The UI will update on its next timer tick.
 *
 * @param result  WIFI_RESULT_OK (0x10), WIFI_RESULT_AUTH_FAIL (0x11),
 *                or WIFI_RESULT_BAD_FORMAT (0x12)
 */
void wifi_config_ui_notify_result(uint8_t result);

/**
 * @brief Poll for pending WiFi config results and update UI
 *
 * Called from the main display refresh callback every 500ms.
 * Checks asynchronous result, handles timeout, and updates labels.
 */
void wifi_config_ui_poll_result(void);

#endif /* APPLICATIONS_WIFI_CONFIG_UI_H_ */
