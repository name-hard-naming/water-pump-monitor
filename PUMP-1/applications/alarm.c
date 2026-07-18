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

    /* 初始化继电器引脚（推挽输出，常闭端：低电平吸合，设备通电） */
    rt_pin_mode(ALARM_RELAY_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(ALARM_RELAY_PIN, RELAY_PUMP_ON);  // 初始正常通电
}

/* ── 继电器消抖：最小切换间隔 200ms，防止振荡导致 EMI 复位 ──
 * 使用 rt_pin_read 读取实际引脚电平，而非软件跟踪状态。
 * 这样无论谁（alarm_start/alarm_stop/lcd_request_stop/远程控制）
 * 修改了引脚，消抖逻辑都能正确感知当前状态。
 *
 * 方向性消抖：断泵（RELAY_PUMP_OFF）是安全方向，永不拒绝。
 * 旧逻辑对两个方向都消抖，且拒绝后请求被静默丢弃——当
 * alarm_stop→alarm_start 在 200ms 内先后执行时（解警竞态/毛刺
 * 重触发），断泵切换被拒绝且无重试，继电器留在吸合态，
 * 造成"报警指示全开但水泵在转"。合泵（RELAY_PUMP_ON）仍消抖，
 * 振荡切换率由合泵侧限制，防 EMI 复位的初衷保留。 */
#define RELAY_DEBOUNCE_TICKS ((RT_TICK_PER_SECOND * 200) / 1000)

static rt_tick_t g_relay_last_tick = 0;

static int relay_can_switch(int new_pin_level)
{
    /* 读取实际引脚电平，若已在目标状态则无需切换 */
    if (rt_pin_read(ALARM_RELAY_PIN) == new_pin_level)
        return 0;

    /* 仅合泵方向消抖；断泵直通 */
    if (new_pin_level == RELAY_PUMP_ON) {
        rt_tick_t now = rt_tick_get();
        if (now - g_relay_last_tick < RELAY_DEBOUNCE_TICKS) {
            LOG_D("Relay debounce: skip close, %d ticks since last",
                  (int)(now - g_relay_last_tick));
            return 0;  /* 消抖期内，拒绝合泵 */
        }
    }

    g_relay_last_tick = rt_tick_get();
    return 1;
}


 void alarm_start(void)
{
    /* 蜂鸣器和 LED 立即响应（无消抖），确保报警实时性 */
    buzzer_start();

    /* 报警灯引脚 — 低电平点亮 */
    rt_pin_write(ALARM_LED_PIN, PIN_LOW);

    /* 继电器仅消抖通过后才切换，防止振荡 */
    if (relay_can_switch(RELAY_PUMP_OFF)) {
        rt_pin_write(ALARM_RELAY_PIN, RELAY_PUMP_OFF);  /* 断开泵电源 */
    }
}

 void alarm_stop(void)
{
    /* 蜂鸣器和 LED 立即响应（无消抖），确保恢复实时性 */
    buzzer_stop();

    /* 报警灯引脚 — 高电平熄灭 */
    rt_pin_write(ALARM_LED_PIN, PIN_HIGH);

    /* 继电器仅消抖通过后才切换，防止振荡 */
    if (relay_can_switch(RELAY_PUMP_ON)) {
        rt_pin_write(ALARM_RELAY_PIN, RELAY_PUMP_ON);  /* 接通泵电源 */
    }
}



