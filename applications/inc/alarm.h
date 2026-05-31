/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-29     34069       the first version
 */
#ifndef APPLICATIONS_ALARM_H_
#define APPLICATIONS_ALARM_H_

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

/* ---------- 报警引脚定义 (根据实际电路修改) ---------- */
#define ALARM_LED_PIN       GET_PIN(C, 0)   // 灯光报警引脚，低电平点亮
#define ALARM_RELAY_PIN     GET_PIN(C, 1)   // 继电器控制引脚，高电平断开

/* ---------- 蜂鸣器 PWM 引脚定义 ---------- */
#define BUZZER_PWM_DEVICE   "pwm2"          // 使用的 PWM 设备名称（如 pwm3 对应 TIM3）
#define BUZZER_PWM_CHANNEL  1              // PWM 通道号
#define BUZZER_PWM_FREQ     3000           // 蜂鸣器频率 3kHz


static int buzzer_pwm_init(void);
static void buzzer_start(void);
static void buzzer_stop(void);
static void alarm_gpio_init(void);



#endif /* APPLICATIONS_ALARM_H_ */
