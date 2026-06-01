/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-29     RT-Thread    system initialization
 * 2026-06-01     34069        multi-thread: split vib/temp/main, immediate alarm trigger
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
#define TEMP_ALARM_THRESHOLD    250        /* 温度 0.1°C (250=25.0°C)，超过触发 */
#define CUR_ALARM_THRESHOLD     200        /* 电流 mA (200=0.200A)，低于或等于触发 */

/* 温度传感器数据过滤（防止 OneWire 时序被抢占导致的毛刺） */
#define TEMP_MAX_DELTA          100        /* 两次采样间最大允许变化 10.0°C（0.1°C单位） */
#define TEMP_SUSPICIOUS_MAX     3          /* 连续N次"可疑"大跳变后接受为真实变化 */

/* ==================== 线程参数 ==================== */
#define VIB_THREAD_STACK_SIZE    2048
#define VIB_THREAD_PRIORITY      8        /* 最高优先级 — 50Hz 振动采样，确保抓取峰值 */
#define VIB_THREAD_TICK          20
#define VIB_SAMPLE_PERIOD_MS     20       /* 50Hz = 20ms */

#define TEMP_THREAD_STACK_SIZE   2048
#define TEMP_THREAD_PRIORITY     15       /* 低优先级 — 温度变化慢，DS18B20 忙等可被抢占 */
#define TEMP_THREAD_TICK         20
#define TEMP_SAMPLE_PERIOD_MS    1000     /* 1Hz，DS18B20 12-bit 转换最长 750ms，1s 足够 */

#define MAIN_LOOP_PERIOD_MS      500      /* 综合报警解除判定 + INA219 + LCD + SPI */
#define RESTART_DELAY_CYCLES     6        /* 解除条件满足后等待 N 个周期再重启水泵（6×500ms=3s） */
#define RESTART_GRACE_CYCLES     1        /* 重启后跳过 N 个周期再恢复空转检测（1×500ms=0.5s） */

/* ==================== 共享传感器数据（互斥锁保护） ==================== */
static struct rt_mutex g_sensor_mutex;
static struct
{
    /* ── 振动数据（振动线程写入，主线程读取） ── */
    struct mpu6xxx_3axes accel;
    int32_t  vib_sq_sum;
    int      vib_alarm;

    /* ── 温度数据（温度线程写入，主线程读取） ── */
    int32_t  temp_raw;           /* 单位 0.1°C */
    int      temp_alarm;

    /* ── 电流报警标志（主线程写入并读取） ── */
    int      cur_alarm;

    /* ── 报警控制状态（多线程读写，互斥锁保护） ── */
    int      alarm_active;
} g_sensor;

/* INA219 设备句柄（仅主线程访问，无需锁） */
static struct ina219_device g_ina219_dev;

/* 重启延迟计时：仅空转报警使用（振/温报警恢复后立即重启，不需延迟） */
static int g_restart_delay = 0;

/* 重启后冷却计时：水泵重新通电后，冷却期内暂不检测空转（给水泵建立电流） */
static int g_grace = 0;

/* ==================== 报警触发/解除辅助函数 ==================== */

/*
 * 各传感器线程检测到异常时立即调用此函数。
 * 内部用互斥锁保证 alarm_start() 只执行一次，防止重复触发。
 * 调用者负责在调用前打印具体的报警原因。
 */
static void trigger_alarm(void)
{
    int should_start = 0;

    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    if (!g_sensor.alarm_active) {
        g_sensor.alarm_active = 1;
        should_start = 1;
    }
    rt_mutex_release(&g_sensor_mutex);

    if (should_start) {
        rt_kprintf("[ALARM] >>> ALARM ON <<<\n");
        alarm_start();   /* 蜂鸣器 + LED + 继电器立即动作 */
    }
}

/*
 * 主线程周期性调用。重启判定逻辑：
 *   - 振/温报警：只要振+温都恢复，立即重启（响应及时）
 *   - 空转报警：振/温恢复后还需等 restart_delay 倒计时到 0 再重启
 *             （由 ina219 触发时设 restart_delay=RESTART_DELAY_CYCLES，
 *               实现"3s 停→0.5s 检→循环"）
 */
static void try_clear_alarm(void)
{
    int vib, temp, active;

    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    vib    = g_sensor.vib_alarm;
    temp   = g_sensor.temp_alarm;
    active = g_sensor.alarm_active;
    rt_mutex_release(&g_sensor_mutex);

    if (!active) {
        return;
    }

    /* 振/温任一报警：不能重启 */
    if (vib || temp) {
        return;
    }

    /* 振/温已恢复，检查重启延迟（仅空转报警时 > 0） */
    if (g_restart_delay > 0) {
        return;  /* 还在等空转的 3s 停泵倒计时 */
    }

    /* 条件满足，重启水泵 */
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    if (g_sensor.alarm_active && !g_sensor.vib_alarm && !g_sensor.temp_alarm) {
        g_sensor.alarm_active = 0;
        g_sensor.cur_alarm    = 0;
        rt_mutex_release(&g_sensor_mutex);
        rt_kprintf("[ALARM] Restarting pump...\n");
        alarm_stop();
        /* 启动冷却期：给水泵时间建立电流再恢复空转检测 */
        g_grace = RESTART_GRACE_CYCLES;
    } else {
        rt_mutex_release(&g_sensor_mutex);
    }
}

/* ==================== 振动监测线程 ==================== */
/*
 * 50Hz 独立采样 MPU6050。
 * 关键改进：检测到振动超阈值后，立即调用 trigger_alarm() 启动硬件报警，
 * 而不是等主循环轮询。报警响应延迟从 ~500ms 降低到 ~20ms。
 *
 * 串口日志每 25 次（约 500ms）打印一次，避免 50Hz 刷屏。
 */
static void vib_monitor_thread_entry(void *parameter)
{
    struct mpu6xxx_3axes accel;
    int fail_count = 0;
    int log_tick  = 0;

    while (1)
    {
        if (mpu6050_read_data(&accel) == 0)
        {
            fail_count = 0;
            int32_t sq = (int32_t)accel.x * accel.x
                       + (int32_t)accel.y * accel.y
                       + (int32_t)accel.z * accel.z;

            int over_threshold = (sq > VIB_ALARM_THRESHOLD);

            /* 更新共享数据 + 检测报警边沿（正常→异常） */
            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            g_sensor.accel      = accel;
            g_sensor.vib_sq_sum = sq;

            int was_normal = !g_sensor.vib_alarm && over_threshold;
            g_sensor.vib_alarm = over_threshold ? 1 : 0;
            rt_mutex_release(&g_sensor_mutex);

            /* 振动从正常变为异常 — 立即触发硬件报警 */
            if (was_normal) {
                rt_kprintf("[ALARM] Vibration: sq_sum=%d > threshold=%d\n",
                           sq, VIB_ALARM_THRESHOLD);
                trigger_alarm();
            }

            /* 降频日志：每 500ms 打印一次（50Hz × 25 = 0.5s） */
            if (++log_tick >= 25) {
                log_tick = 0;
                LOG_D("VIB: x=%6d y=%6d z=%6d sq=%10d alarm=%d",
                      accel.x, accel.y, accel.z, sq, over_threshold);
            }
        }
        else
        {
            /* 连续失败 50 次（1 秒）视为传感器故障，仅报一次 */
            if (++fail_count == 50)
            {
                LOG_E("MPU6050 read failed %d consecutive times!", fail_count);
                rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                g_sensor.vib_alarm = 0;
                rt_mutex_release(&g_sensor_mutex);
            }
        }

        rt_thread_mdelay(VIB_SAMPLE_PERIOD_MS);
    }
}

/* ==================== 温度监测线程 ==================== */
/*
 * DS18B20 OneWire 忙等隔离在低优先级独立线程。周期 1s。
 *
 * 数据校验（两级过滤）：
 *
 *   一级 — 物理量程检查：
 *     OneWire 位操作使用 rt_hw_us_delay() 忙等且不关中断，高优先级
 *     振动线程可能抢占导致时序错乱，读到极端垃圾数据（如 -1967°C）。
 *     DS18B20 物理量程 -55°C ~ +125°C（-550 ~ 1250，0.1°C 单位），
 *     超出此范围的读数视为无效，保留上一次有效值。
 *
 *   二级 — 变化率检查（解决 0°C 毛刺问题）：
 *     被抢占的 OneWire 时序也可能产生量程内的中间值（如 0°C）。
 *     但液体温度在 1s 内不可能突变超过 10°C。
 *     若新读数与上次有效值的差值超过 TEMP_MAX_DELTA，视为毛刺丢弃。
 *     连续 TEMP_SUSPICIOUS_MAX 次均"可疑"则接受（防止真实骤变时锁死）。
 */
static void temp_monitor_thread_entry(void *parameter)
{
    int32_t last_valid_temp = 250;  /* 初始默认 25.0°C */
    int32_t temp;
    int bad_count = 0;              /* 一级过滤：物理量程外坏读数计数 */
    int suspicious_count = 0;       /* 二级过滤：变化率异常连续计数 */

    while (1)
    {
        feed_dog();
        temp = ds18b20_read_temperature();
        feed_dog();

        /* ── 一级过滤：超出 DS18B20 物理量程 → 丢弃 ── */
        if (temp < -550 || temp > 1250) {
            bad_count++;
            if (bad_count == 1 || bad_count % 10 == 0) {
                LOG_W("DS18B20 bad reading ignored: %d.%d C (count=%d)",
                      temp / 10, (temp < 0 ? -temp : temp) % 10, bad_count);
            }
            temp = last_valid_temp;  /* 保持上一次有效值 */
        }
        /* ── 二级过滤：变化率异常（如 0°C 毛刺） → 丢弃 ── */
        else {
            if (bad_count > 0) {
                LOG_I("DS18B20 recovered after %d bad readings", bad_count);
                bad_count = 0;
            }

            int32_t delta = temp - last_valid_temp;
            if (delta < 0) delta = -delta;

            if (delta > TEMP_MAX_DELTA) {
                suspicious_count++;
                if (suspicious_count >= TEMP_SUSPICIOUS_MAX) {
                    /* 连续多次大幅变化 → 可能是真实温度骤变，接受 */
                    LOG_I("DS18B20 large change accepted after %d samples: "
                          "%d.%d -> %d.%d C",
                          suspicious_count,
                          last_valid_temp / 10,
                          (last_valid_temp < 0 ? -last_valid_temp : last_valid_temp) % 10,
                          temp / 10, (temp < 0 ? -temp : temp) % 10);
                    last_valid_temp = temp;
                    suspicious_count = 0;
                } else {
                    /* 单次毛刺 → 丢弃 */
                    if (suspicious_count == 1 || suspicious_count % 10 == 0) {
                        LOG_W("DS18B20 spike rejected (delta=%d.%d C, cnt=%d): "
                              "%d.%d -> %d.%d C",
                              delta / 10, delta % 10, suspicious_count,
                              last_valid_temp / 10,
                              (last_valid_temp < 0 ? -last_valid_temp : last_valid_temp) % 10,
                              temp / 10, (temp < 0 ? -temp : temp) % 10);
                    }
                    temp = last_valid_temp;  /* 保持上一次有效值 */
                }
            } else {
                /* 变化率正常，接受并重置可疑计数 */
                if (suspicious_count > 0) {
                    suspicious_count = 0;
                }
                last_valid_temp = temp;
            }
        }

        /* 串口打印温度（始终打印有效值） */
        {
            int sign = (temp < 0) ? -1 : 1;
            int32_t abs_temp = temp * sign;
            rt_kprintf("DS18B20 Temp: %s%d.%d C\n",
                       sign < 0 ? "-" : "", abs_temp / 10, abs_temp % 10);
        }

        /* 更新共享数据 + 报警边沿检测 */
        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
        g_sensor.temp_raw = temp;

        int was_normal = !g_sensor.temp_alarm && (temp >= TEMP_ALARM_THRESHOLD);
        g_sensor.temp_alarm = (temp >= TEMP_ALARM_THRESHOLD) ? 1 : 0;
        rt_mutex_release(&g_sensor_mutex);

        if (was_normal) {
            int sign = (temp < 0) ? -1 : 1;
            int32_t abs_t = temp * sign;
            rt_kprintf("[ALARM] Temperature: %s%d.%d C >= threshold=%d.%d C\n",
                       sign < 0 ? "-" : "", abs_t / 10, abs_t % 10,
                       TEMP_ALARM_THRESHOLD / 10, TEMP_ALARM_THRESHOLD % 10);
            trigger_alarm();
        }

        rt_thread_mdelay(TEMP_SAMPLE_PERIOD_MS);
    }
}

/* ==================== INA219 电参数读取与串口输出（主线程） ==================== */
/*
 * INA219 电流检测也在主循环里完成，检测到低电流同样立即触发报警。
 */
static void ina219_read_and_print(void)
{
    float voltage = ina219_get_bus_voltage(&g_ina219_dev);
    float current = ina219_get_current(&g_ina219_dev);
    float power   = ina219_get_power(&g_ina219_dev);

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

    /* 电流报警判断 + 边沿检测触发
     * - 报警期间：cur_alarm 只能被电流恢复清零，绝不置位（保持正确报警原因）
     * - 未报警 + 冷却结束：电流 < 阈值 且无振/温 → 触发空转（边沿检测）
     * - 冷却期（g_grace > 0）：水泵刚重启，暂不判空转 */
    {
        int cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);

        int triggered = 0;
        char reason_buf[64];

        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
        int current_low = (cur_ma <= CUR_ALARM_THRESHOLD);
        int other_alarm = g_sensor.vib_alarm || g_sensor.temp_alarm;

        if (g_sensor.alarm_active) {
            /* 报警期间：cur_alarm 只允许电流恢复时清零，绝不允许置位 */
            if (!current_low) {
                g_sensor.cur_alarm = 0;
            }
        } else {
            /* 未报警：正常边沿检测（冷却期内暂不判空转） */
            int can_trigger = !other_alarm && (g_grace == 0);
            if (!g_sensor.cur_alarm && current_low && can_trigger) {
                g_sensor.cur_alarm = 1;
                rt_snprintf(reason_buf, sizeof(reason_buf),
                            "[ALARM] Current: %d mA <= threshold=%d mA\n",
                            cur_ma, CUR_ALARM_THRESHOLD);
                triggered = 1;
            } else if (!current_low || !can_trigger) {
                g_sensor.cur_alarm = 0;
            }
        }
        rt_mutex_release(&g_sensor_mutex);

        if (triggered) {
            rt_kprintf("%s", reason_buf);
            g_restart_delay = RESTART_DELAY_CYCLES;  /* 空转报警需停泵 3 秒再重试 */
            trigger_alarm();
        }
    }
}

/* ==================== LCD 显示更新（主线程调用） ==================== */
static void lcd_display_update(void)
{
    struct pump_display_data disp;

    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    disp.alarm_active = g_sensor.alarm_active;
    disp.vib_alarm    = g_sensor.vib_alarm;
    disp.temp_alarm   = g_sensor.temp_alarm;
    disp.cur_alarm    = g_sensor.cur_alarm;
    disp.vib_sq_sum   = g_sensor.vib_sq_sum;
    disp.temp_raw     = g_sensor.temp_raw;
    rt_mutex_release(&g_sensor_mutex);

    /* cur_ma 从 INA219 读数计算（仅在主线程访问 g_ina219_dev，无需锁） */
    {
        float current = ina219_get_current(&g_ina219_dev);
        disp.cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
    }

    pump_display_update(&disp);
}

/* ==================== SPI 通信（主线程调用） ==================== */
static void spi_communicate(void)
{
    struct mpu6xxx_3axes accel;
    uint8_t recv_cmd;

    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    accel = g_sensor.accel;
    rt_mutex_release(&g_sensor_mutex);

    spi_sender_send_accel(accel.x,
                          accel.y,
                          accel.z,
                          0,      /* alarm 状态 */
                          0,      /* pump_state */
                          &recv_cmd);

    if (recv_cmd == 0x01) {
        LOG_D("Slave cmd: START PUMP");
    } else if (recv_cmd == 0x00) {
        LOG_D("Slave cmd: STOP PUMP");
    }
}

/* ==================== 系统硬件初始化 ==================== */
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
    ret = ina219_init(&g_ina219_dev, INA219_I2C_BUS_NAME, INA219_ADDR);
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

    /* 6. 传感器共享数据互斥锁初始化 */
    if (rt_mutex_init(&g_sensor_mutex, "sensor_mtx", RT_IPC_FLAG_FIFO) != RT_EOK) {
        LOG_E("Sensor mutex init failed!");
        return -RT_ERROR;
    }

    LOG_I("=== System HW Init Complete ===");
    return RT_EOK;
}

/* ==================== 创建子线程 ==================== */
static void create_threads(void)
{
    rt_thread_t tid;

    /* 振动监测线程 — 高优先级 50Hz，振动超标立即触发报警 */
    tid = rt_thread_create("vib_mon",
                           vib_monitor_thread_entry, RT_NULL,
                           VIB_THREAD_STACK_SIZE,
                           VIB_THREAD_PRIORITY, VIB_THREAD_TICK);
    if (tid)
    {
        rt_thread_startup(tid);
        LOG_I("Vibration monitor thread started (priority=%d, period=%dms)",
              VIB_THREAD_PRIORITY, VIB_SAMPLE_PERIOD_MS);
    }
    else
    {
        LOG_E("Failed to create vib_mon thread!");
    }

    /* 温度监测线程 — 低优先级 0.5Hz，温度超标立即触发报警 */
    tid = rt_thread_create("temp_mon",
                           temp_monitor_thread_entry, RT_NULL,
                           TEMP_THREAD_STACK_SIZE,
                           TEMP_THREAD_PRIORITY, TEMP_THREAD_TICK);
    if (tid)
    {
        rt_thread_startup(tid);
        LOG_I("Temperature monitor thread started (priority=%d, period=%dms)",
              TEMP_THREAD_PRIORITY, TEMP_SAMPLE_PERIOD_MS);
    }
    else
    {
        LOG_E("Failed to create temp_mon thread!");
    }
}

/* ==================== 主入口 ==================== */
/*
 * 线程架构（3 线程 + 事件驱动报警）：
 *
 *   vib_mon  (pri 8,  20ms)   — MPU6050 @ 50Hz，超标 → 立即 trigger_alarm()
 *   main     (pri 10, 500ms)  — INA219 + 报警解除 + LCD + SPI
 *   temp_mon (pri 15, 2000ms) — DS18B20 @ 0.5Hz，超标 → 立即 trigger_alarm()
 *   LVGL     (pri 20)         — 独立 GUI 刷新
 *
 * 关键改进：
 *   - 报警触发从主循环轮询（~500ms 延迟）改为事件驱动（~20ms 延迟）
 *   - 各传感器线程检测到异常后直接调用 trigger_alarm()，硬件立即响应
 *   - 报警解除仍在主循环中完成（温度/振动恢复慢，不需毫秒级响应）
 */
int main(void)
{
    LOG_I("PUMP-1 System Starting (multi-thread, event-driven alarm)...");

    /* 硬件初始化（一次性） */
    system_hw_init();

    /* 启动传感器子线程 */
    create_threads();

    /* 主循环：INA219 采集 + 报警解除判定 + LCD 更新 + SPI 通信 */
    while (1)
    {
        /* 喂狗——防止硬件看门狗在正常运行时复位 */
        feed_dog();

        /* 1. INA219 电压/电流/功率读取并打印（电流超标立即触发报警） */
        ina219_read_and_print();

        /* 2. 报警解除判定（各传感器均恢复时解除，每 500ms 检查一次即可） */
        try_clear_alarm();

        /* 3. 更新 LCD 显示数据 */
        lcd_display_update();

        /* 4. SPI 通信——发送数据并接收从机指令（按需启用） */
        // spi_communicate();

        /* 统一递减计时器（放末尾：alarm_stop 设的冷却期有完整一轮缓冲） */
        if (g_restart_delay > 0) g_restart_delay--;
        if (g_grace > 0)         g_grace--;

        /* 报警触发已由各传感器线程事件驱动，主循环保持 500ms 足够 */
        rt_thread_mdelay(MAIN_LOOP_PERIOD_MS);
    }

    return RT_EOK;
}
