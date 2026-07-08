/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-06-12     34069        Threshold config UI for PUMP-1
 *
 * 阈值修改页面（240×320 屏幕）：
 *
 *   ┌────────────────────────┐
 *   │  修改报警阈值         ✕ │  ← 标题栏 + 关闭按钮
 *   │  输入后点击确定即可生效  │  ← 格式说明
 *   │                        │
 *   │  振动阈值:              │
 *   │ ┌────────────────────┐ │
 *   │ │ 1200000            │ │  ← 振动阈值输入(整数, 无单位)
 *   │ └────────────────────┘ │
 *   │  电流阈值(A):           │
 *   │ ┌────────────────────┐ │
 *   │ │ 0.200              │ │  ← 电流阈值输入(浮点, 单位A)
 *   │ └────────────────────┘ │
 *   │  温度阈值(C):           │
 *   │ ┌────────────────────┐ │
 *   │ │ 27.0               │ │  ← 温度阈值输入(浮点, 单位°C)
 *   │ └────────────────────┘ │
 *   │                        │
 *   │   [确定]    [取消]      │
 *   │   [状态提示文字]        │
 *   ├────────────────────────┤
 *   │  LVGL 虚拟键盘          │
 *   └────────────────────────┘
 */

#ifndef APPLICATIONS_THRESHOLD_CONFIG_UI_H_
#define APPLICATIONS_THRESHOLD_CONFIG_UI_H_

#include "lvgl.h"

/**
 * @brief Create threshold config UI page (hidden by default)
 * @param parent  Parent object (typically lv_scr_act())
 */
void threshold_config_ui_create(lv_obj_t *parent);

/**
 * @brief Show the threshold config page with current values loaded
 */
void threshold_config_ui_show(void);

/**
 * @brief Hide the threshold config page
 */
void threshold_config_ui_hide(void);

#endif /* APPLICATIONS_THRESHOLD_CONFIG_UI_H_ */
