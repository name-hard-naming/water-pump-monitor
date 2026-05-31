/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-29     34069       the first version
 */

#include "alarm.h"
#define DBG_TAG "alarm"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>
/* PWM 设备句柄（全局或静态） */
static struct rt_device_pwm *buzzer_pwm_dev = RT_NULL;

/* ---------- PWM 蜂鸣器初始化 ---------- */
 int buzzer_pwm_init(void)
{
    rt_device_t tmp_dev = rt_device_find(BUZZER_PWM_DEVICE);
    if (tmp_dev == RT_NULL) {
        LOG_E("Device %s not found.", BUZZER_PWM_DEVICE);
        return -RT_ERROR;
    }
    buzzer_pwm_dev = (struct rt_device_pwm *)tmp_dev;
    // 可选：检查设备类型（如果担心转换错误）
    if (buzzer_pwm_dev->parent.type != RT_Device_Class_PWM) {
        LOG_E("Device %s is not a PWM device!", BUZZER_PWM_DEVICE);
        return -RT_ERROR;
    }

    rt_err_t ret;
    rt_uint32_t period = 1000000000 / BUZZER_PWM_FREQ;  // 333333 ns
    // 设置周期，初始占空比为0
    ret = rt_pwm_set(buzzer_pwm_dev, BUZZER_PWM_CHANNEL, period, 0);
    if (ret != RT_EOK) {
        LOG_E("rt_pwm_set failed (period: %d, pulse: 0), err=%d", period, ret);
        return -RT_ERROR;
    }

    ret = rt_pwm_enable(buzzer_pwm_dev, BUZZER_PWM_CHANNEL);
    if (ret != RT_EOK) {
        LOG_E("rt_pwm_enable failed, err=%d", ret);
        return -RT_ERROR;
    }

    LOG_I("PWM initialized: device=%s, channel=%d, period=%d ns", BUZZER_PWM_DEVICE, BUZZER_PWM_CHANNEL, period);
    return RT_EOK;
}

/* 启动蜂鸣器（输出 50% 占空比） */
 void buzzer_start(void)
{
    if (buzzer_pwm_dev == RT_NULL) return;
    rt_uint32_t period = 1000000000 / BUZZER_PWM_FREQ;
    rt_err_t ret = rt_pwm_set(buzzer_pwm_dev, BUZZER_PWM_CHANNEL, period, period / 2);
    if (ret != RT_EOK) {
        LOG_E("buzzer_start: rt_pwm_set failed, err=%d", ret);
    }
}

/* 停止蜂鸣器 */
 void buzzer_stop(void)
{
    rt_uint32_t period = 1000000000 / BUZZER_PWM_FREQ;
    if (buzzer_pwm_dev)
    {
        rt_pwm_set(buzzer_pwm_dev, BUZZER_PWM_CHANNEL, period, 0); // 脉冲为0，不输出

    }
}

/* ---------- 报警 GPIO 初始化 ---------- */
 void alarm_init(void)
{
    buzzer_pwm_init();

    /* 初始化报警灯引脚（推挽输出，默认熄灭，高电平） */
    rt_pin_mode(ALARM_LED_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(ALARM_LED_PIN, PIN_HIGH);   // 初始熄灭（高电平）

    /* 初始化继电器引脚（推挽输出，默认低电平，继电器吸合，设备通电） */
    rt_pin_mode(ALARM_RELAY_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(ALARM_RELAY_PIN, PIN_HIGH);  // 初始正常通电
}


 void alarm_start(void)
{
    buzzer_start();

    /* 初始化报警灯引脚（推挽输出，默认熄灭，高电平） */

    rt_pin_write(ALARM_LED_PIN, PIN_LOW);   // 初始熄灭（高电平）

    /* 初始化继电器引脚（推挽输出，默认低电平，继电器吸合，设备通电） */

    rt_pin_write(ALARM_RELAY_PIN, PIN_LOW);  // 初始正常通电
}

 void alarm_stop(void)
{
    buzzer_stop();

    /* 初始化报警灯引脚（推挽输出，默认熄灭，高电平） */

    rt_pin_write(ALARM_LED_PIN, PIN_HIGH);   // 初始熄灭（高电平）

    /* 初始化继电器引脚（推挽输出，默认低电平，继电器吸合，设备通电） */

    rt_pin_write(ALARM_RELAY_PIN, PIN_HIGH);  // 初始正常通电
}



