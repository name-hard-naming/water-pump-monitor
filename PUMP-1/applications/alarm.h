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
#define ALARM_LED_PIN       GET_PIN(C, 1)   // 灯光报警引脚，低电平点亮
#define ALARM_RELAY_PIN     GET_PIN(F, 3)   // 继电器控制引脚

/* 继电器接常闭(NC)端：低电平吸合=泵通电，高电平断开=泵断电。
 * 若改接常开(NO)端，只需对调这两个值。 */
#define RELAY_PUMP_ON       PIN_LOW
#define RELAY_PUMP_OFF      PIN_HIGH

/* ---------- 蜂鸣器 PWM 引脚定义 ---------- */
#define BUZZER_PWM_DEVICE   "pwm2"          // 使用的 PWM 设备名称（pwm2 对应 TIM2 通道1）
#define BUZZER_PWM_CHANNEL  1              // PWM 通道号
#define BUZZER_PWM_FREQ     3000           // 蜂鸣器频率 3kHz


 int buzzer_pwm_init(void);
 void buzzer_start(void);
 void buzzer_stop(void);
 void alarm_init(void);
 void alarm_start(void);
 void alarm_stop(void);


#endif /* APPLICATIONS_ALARM_H_ */
