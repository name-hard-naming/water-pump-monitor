/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-07-03     34069        FFT config UI for PUMP-1
 *
 * FFT 配置页面（240×320 屏幕）：
 *
 *   ┌────────────────────────┐
 *   │  修改FFT配置          ✕ │  ← 标题栏 + 关闭按钮
 *   │  输入转速搜索范围即可生效│  ← 格式说明
 *   │                        │
 *   │  最低转速(Hz):          │
 *   │ ┌────────────────────┐ │
 *   │ │ 8.0                │ │  ← rpm_min (浮点, Hz)
 *   │ └────────────────────┘ │
 *   │  最高转速(Hz):          │
 *   │ ┌────────────────────┐ │
 *   │ │ 120.0              │ │  ← rpm_max (浮点, Hz)
 *   │ └────────────────────┘ │
 *   │                        │
 *   │   [确定]    [取消]      │
 *   │   [状态提示文字]        │
 *   ├────────────────────────┤
 *   │  LVGL 虚拟键盘          │
 *   └────────────────────────┘
 */

#ifndef APPLICATIONS_FFT_CONFIG_UI_H_
#define APPLICATIONS_FFT_CONFIG_UI_H_

#include "lvgl.h"

/**
 * @brief Create FFT config UI page (hidden by default)
 * @param parent  Parent object (typically lv_scr_act())
 */
void fft_config_ui_create(lv_obj_t *parent);

/**
 * @brief Show the FFT config page with current values loaded
 */
void fft_config_ui_show(void);

/**
 * @brief Hide the FFT config page
 */
void fft_config_ui_hide(void);

#endif /* APPLICATIONS_FFT_CONFIG_UI_H_ */
