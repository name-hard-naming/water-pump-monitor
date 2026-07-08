/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-07-03     34069        FFT config UI for PUMP-1
 * 2026-07-07     34069        expand to 4-page diag config editor
 *
 * 诊断配置页面（240×320 屏幕，4 页翻页）：
 *   页1/4: 基频搜索范围 (最低/最高转速 Hz)
 *   页2/4: 故障判断阈值 (汽蚀/不对中/不平衡/底噪)
 *   页3/4: 轴承检测参数 (轴承倍数/幅比/谐波容差/峰值显著性)
 *   页4/4: 高级参数 (2X搜索半宽/下限)
 *   底部: 数字键盘 + [上一页][确定][下一页]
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
