/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-29     RT-Thread    system initialization
 */

#include <rtthread.h>
#include <rtdevice.h>

/* 应用模块头文件 */
#include "alarm.h"
#include "mpu6050.h"
#include "ina219.h"
#include "ds18b20.h"
#include "spi_sender.h"
#include "lcd_ili9341.h"
#include "lvgl_user_port.h"
#include "watchdog_app.h"

#define DBG_TAG "main"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ==================== 报警阈值宏定义 ==================== */
#define VIB_ALARM_THRESHOLD     1200000    /* 振动加速度平方和 (x²+y²+z²)，超过触发 */
#define TEMP_ALARM_THRESHOLD    250         /* 温度 0.1°C (250=25.0°C)，超过触发 */
#define CUR_ALARM_THRESHOLD     200         /* 电流 mA (200=0.200A)，低于或等于触发 */

/* ==================== 全局设备句柄 ==================== */
static struct ina219_device ina219_dev;
static struct mpu6xxx_3axes accel_data;
static int alarm_active = 0;    /* 报警状态标志：0=正常，1=报警中 */


/* ==================== 系统初始化 ==================== */
static int system_hw_init(void)
{
    rt_err_t ret;

    /* 1. 报警系统初始化（蜂鸣器 PWM + LED + 继电器） */
    LOG_I("--- Init Alarm System ---");
    alarm_init();

    /* 2. MPU6050 加速度传感器初始化（内部循环重试直到成功） */
    LOG_I("--- Init MPU6050 ---");
    mpu6050_init();

    /* 3. INA219 电压/电流监测初始化 */
    LOG_I("--- Init INA219 ---");
    ret = ina219_init(&ina219_dev, INA219_I2C_BUS_NAME, INA219_ADDR);
    if (ret != RT_EOK) {
        LOG_E("INA219 init failed, ret=%d", ret);
    }

    /* 4. SPI 通信初始化（与从机控制器的全双工链路） */
    LOG_I("--- Init SPI Sender ---");
    if (spi_sender_init() != RT_EOK) {
        LOG_E("SPI sender init failed!");
    }

    /* 5. ILI9341 LCD 显示屏初始化（内含 150ms+ 延迟，提前喂狗） */
    feed_dog();
    LOG_I("--- Init LCD ---");
    if (spi_lcd_init(0) != RT_EOK) {
        LOG_E("LCD init failed!");
    } else {
        LCD_Clear(BLACK);
    }

    /*
     * LVGL 由 RT-Thread LVGL 移植层自动初始化：
     *   lv_rt_thread_port.c → INIT_ENV_EXPORT → lvgl_thread_init()
     *   创建专用 LVGL 线程，在线程内调用 lv_port_disp/indev/user_gui_init()
     *   不需要在 main 中重复初始化，否则会导致双重注册和线程冲突。
     */
    LOG_I("=== System HW Init Complete ===");
    return RT_EOK;
}

/* ==================== 传感器数据采集与报警判断 ==================== */
static void sensor_read_all(void)
{
    int vib_alarm = 0, temp_alarm = 0, cur_alarm = 0;

    /* ---- 1. MPU6050 振动加速度 ---- */
    if (mpu6050_read_data(&accel_data) == 0) {
        int32_t sq_sum = (int32_t)accel_data.x * accel_data.x
                       + (int32_t)accel_data.y * accel_data.y
                       + (int32_t)accel_data.z * accel_data.z;
        LOG_D("ACC: x=%d, y=%d, z=%d, sq_sum=%d",
              accel_data.x, accel_data.y, accel_data.z, sq_sum);

        if (sq_sum > VIB_ALARM_THRESHOLD) {
            vib_alarm = 1;
        }
    }

    /* ---- 2. INA219 电压/电流 ---- */
    float voltage = ina219_get_bus_voltage(&ina219_dev);
    float current = ina219_get_current(&ina219_dev);
    float power   = ina219_get_power(&ina219_dev);

    /* 打印电压/电流/功率（rt_kprintf 不支持 %f，手动拆分整数小数） */
    {
        float vals[3] = {voltage, current, power};
        int parts[3][3];
        for (int i = 0; i < 3; i++) {
            parts[i][0] = (vals[i] < 0) ? -1 : 1;
            float abs_v = vals[i] * parts[i][0];
            parts[i][1] = (int)abs_v;
            parts[i][2] = (int)((abs_v - parts[i][1]) * 1000 + 0.5f);
            if (parts[i][2] >= 1000) { parts[i][1]++; parts[i][2] = 0; }
        }
        rt_kprintf("Bus Voltage: %s%d.%03d V, Current: %s%d.%03d A, Power: %s%d.%03d W\n",
                   parts[0][0] < 0 ? "-" : "", parts[0][1], parts[0][2],
                   parts[1][0] < 0 ? "-" : "", parts[1][1], parts[1][2],
                   parts[2][0] < 0 ? "-" : "", parts[2][1], parts[2][2]);
    }

    /* 电流报警判断：取绝对值，低于或等于阈值即触发 */
    {
        int cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
        if (cur_ma <= CUR_ALARM_THRESHOLD) {
            cur_alarm = 1;
        }
    }

    /* ---- 3. DS18B20 温度（阻塞约 750ms，读前喂狗） ---- */
    feed_dog();
    int32_t temp_raw = ds18b20_read_temperature();
    {
        int sign = (temp_raw < 0) ? -1 : 1;
        int32_t abs_temp = temp_raw * sign;
        int int_part = abs_temp / 10;
        int dec_part = abs_temp % 10;
        rt_kprintf("DS18B20 Temp: %s%d.%d C\n",
                   sign < 0 ? "-" : "", int_part, dec_part);
    }
    feed_dog();

    /* 温度报警判断 */
    if (temp_raw >= TEMP_ALARM_THRESHOLD) {
        temp_alarm = 1;
    }

    /* ---- 报警逻辑 ----
     * 开启：任一传感器触发（振动/温度/电流）
     * 解除：仅判断振动和温度是否恢复。电流在报警期间为 0 是因为
     *       水泵被关停，并非独立故障，不阻止解除报警。          */
    if (vib_alarm || temp_alarm || cur_alarm) {
        /* 打印每条报警信息 */
        if (vib_alarm) {
            int32_t sq = (int32_t)accel_data.x * accel_data.x
                       + (int32_t)accel_data.y * accel_data.y
                       + (int32_t)accel_data.z * accel_data.z;
            rt_kprintf("[ALARM] Vibration: sq_sum=%d > threshold=%d\n",
                       sq, VIB_ALARM_THRESHOLD);
        }
        if (temp_alarm) {
            rt_kprintf("[ALARM] Temperature: %d.%d C >= threshold=%d.%d C\n",
                       temp_raw / 10, (temp_raw < 0 ? -temp_raw : temp_raw) % 10,
                       TEMP_ALARM_THRESHOLD / 10, TEMP_ALARM_THRESHOLD % 10);
        }
        if (cur_alarm) {
            int cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
            rt_kprintf("[ALARM] Current: %d mA <= threshold=%d mA\n",
                       cur_ma, CUR_ALARM_THRESHOLD);
        }

        /* 避免重复开启 */
        if (!alarm_active) {
            alarm_start();
            alarm_active = 1;
            rt_kprintf("[ALARM] >>> ALARM ON <<<\n");
        }
    }

    /* 解除报警：只看振动和温度，电流因水泵关停变为 0 不阻止解除 */
    if (alarm_active && !vib_alarm && !temp_alarm) {
        alarm_stop();
        alarm_active = 0;
        rt_kprintf("[ALARM] All sensors normal, alarm cleared\n");
    }

    /* ---- 更新 LCD 显示（通过互斥锁传给 LVGL 线程） ---- */
    {
        struct pump_display_data disp;
        disp.alarm_active = alarm_active;
        disp.vib_alarm    = vib_alarm;
        disp.temp_alarm   = temp_alarm;
        disp.cur_alarm    = cur_alarm;
        disp.vib_sq_sum   = (int32_t)accel_data.x * accel_data.x
                          + (int32_t)accel_data.y * accel_data.y
                          + (int32_t)accel_data.z * accel_data.z;
        disp.temp_raw     = temp_raw;
        disp.cur_ma       = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
        pump_display_update(&disp);
    }

    /* 采样间隔 1 秒，拆成 5×200ms 避免长时间不喂狗 */
//    for (int i = 0; i < 5; i++) {
//        rt_thread_mdelay(200);
//        feed_dog();
//    }
}

/* ==================== SPI 通信 ==================== */
static void spi_communicate(void)
{
    uint8_t recv_cmd;
    spi_sender_send_accel(accel_data.x,
                          accel_data.y,
                          accel_data.z,
                          0,      /* alarm 状态，后续业务逻辑确定 */
                          0,      /* pump_state，后续业务逻辑确定 */
                          &recv_cmd);

    if (recv_cmd == 0x01) {
        LOG_D("Slave cmd: START PUMP");
    } else if (recv_cmd == 0x00) {
        LOG_D("Slave cmd: STOP PUMP");
    }
}

/* ==================== 主入口 ==================== */
int main(void)
{
    LOG_I("PUMP-1 System Starting...");

    /* 硬件初始化（一次性） */
    system_hw_init();

    /* 主循环 */
    while (1)
    {
        /* 喂狗——防止硬件看门狗在正常运行时复位 */
        feed_dog();

        /* LVGL 由独立线程驱动（lv_rt_thread_port.c），不需在主循环重复调用 */

        /* 传感器数据采集 */
        sensor_read_all();

        /* SPI 通信——发送数据并接收从机指令 */
       // spi_communicate();

        /* 主循环周期约 500ms */
        rt_thread_mdelay(500);
    }

    return RT_EOK;
}
