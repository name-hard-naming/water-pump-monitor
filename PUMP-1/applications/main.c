/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-29     RT-Thread    system initialization
 * 2026-06-01     34069        multi-thread: split vib/temp/main, immediate alarm trigger
 * 2026-06-02     34069        refactor: INA219 thread, unified sensor struct,
 *                             decentralized alarm/SPI/LCD, dry-run retry loop
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <arm_math.h>
/* 应用模块头文件 */
#include "alarm.h"
#include "mpu6050.h"
#include "ina219.h"
#include "ds18b20.h"
#include "spi_sender.h"
#include "lcd_ili9341.h"
#include "lvgl_user_port.h"
#include "watchdog_app.h"
#include "fft_analysis.h"
#include "fft_timer.h"
#include "wifi_config_ui.h"
#include "threshold_config_ui.h"

#define DBG_TAG "main"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ==================== 报警阈值宏定义 ==================== */
#define VIB_ALARM_THRESHOLD     50000000  /* 振动加速度平方和 (x²+y²+z²)，超过触发 */
#define TEMP_ALARM_THRESHOLD    260        /* 温度 0.1°C (默认 38.0°C)，超过触发 */
#define CUR_ALARM_THRESHOLD     800       /* 电流 mA (默认 800mA=0.8A)，低于或等于触发 */

/* 温度传感器数据过滤（防止 OneWire 时序被抢占导致的毛刺） */
#define TEMP_MAX_DELTA          100        /* 两次采样间最大允许变化 10.0°C（0.1°C单位） */
#define TEMP_SUSPICIOUS_MAX     3          /* 连续N次"可疑"大跳变后接受为真实变化 */
#define TEMP_FAIL_CONFIRM       5          /* 连续N次读取失败才判定传感器真故障 */

/* ── SPI 阈值帧范围校验（链路无 CRC，坏帧可能携带垃圾阈值） ──
 * 越界则整帧丢弃：曾出现 temp_threshold 被坏帧写小 → 凭空温度报警 */
#define THR_VIB_MIN     1000UL             /* 振动平方和下限 */
#define THR_VIB_MAX     2000000000UL       /* 振动平方和上限 */
#define THR_CUR_MIN     1                  /* 电流阈值下限 (mA) */
#define THR_CUR_MAX     10000              /* 电流阈值上限 (mA) */
#define THR_TEMP_MIN    100                /* 温度阈值下限 10.0°C */
#define THR_TEMP_MAX    1250               /* 温度阈值上限 125.0°C (DS18B20 量程) */

/* ==================== 线程参数 ==================== */
#define WDT_THREAD_STACK_SIZE    512
#define WDT_THREAD_PRIORITY      5        /* 最高优先级 — 独立喂狗，可抢占所有卡死的传感器线程 */
#define WDT_THREAD_TICK          20
#define WDT_FEED_PERIOD_MS       500      /* 每 500ms 喂狗一次（看门狗超时 3s） */

#define VIB_THREAD_STACK_SIZE    8192   /* 1024点FFT需额外栈空间 */
#define VIB_THREAD_PRIORITY      8        /* 高优先级 — 双模：50Hz正常监测 + 800Hz FFT突发采集 */
#define VIB_THREAD_TICK          5         /* 5ms 时间片，匹配 FFT 模式 2ms 快速周期 */
#define VIB_SAMPLE_PERIOD_MS     20       /* 50Hz = 20ms */
#define FFT_COOL_DOWN_MS         1000     /* FFT 轮间冷却期：释放 CPU 给温度/LCD 线程 */

#define INA_THREAD_STACK_SIZE    2048
#define INA_THREAD_PRIORITY      9        /* 中高优先级 — 电参数+空转重试循环 */
#define INA_THREAD_TICK          20
#define INA_SAMPLE_PERIOD_MS     500      /* 2Hz */

#define TEMP_THREAD_STACK_SIZE   2048
#define TEMP_THREAD_PRIORITY     12       /* 中优先级 — 高于 LVGL(15)，低于 vib_mon(8)/ina_mon(9) */
#define TEMP_THREAD_TICK         20
/* ds18b20_read_temperature() 内部已阻塞等待 ~750ms 转换，额外 sleep 200ms 即可达到 ~1Hz */
#define TEMP_SAMPLE_PERIOD_MS    200

/* 空转重试循环参数 */
#define RESTART_DELAY_CYCLES     6        /* 停泵等待 3s（6 × 500ms） */
#define RESTART_GRACE_CYCLES     6        /* 冷却期 3s（6 × 500ms），结束后判定空转 */
#define VIB_SPI_LCD_INTERVAL     10       /* 振动线程每 10 次采样做一次 SPI+LCD（200ms） */
#define ALARM_MIN_HOLD_TICKS     (RT_TICK_PER_SECOND * 3)       /* 报警强制持续 3s，防停泵后振动未完全衰减就解警 → 重启 → 再报警振荡 */
#define POST_CLEAR_GRACE_TICKS   (RT_TICK_PER_SECOND * 3)       /* 解警后 3s 内不触发空转，等电流爬升并稳定 */
#define POST_CLEAR_VIB_GRACE_TICKS (RT_TICK_PER_SECOND * 2)     /* 解警后 2s 内跳过振动检测，防启动浪涌误触发 */

/* ==================== 统一共享传感器数据（互斥锁保护） ==================== */
static struct rt_mutex g_sensor_mutex;
static struct
{
    /* ── 振动数据（vib_mon 写入） ── */
    struct mpu6xxx_3axes accel;
    int32_t  vib_sq_sum;
    int      vib_alarm;

    /* ── 温度数据（temp_mon 写入） ── */
    int32_t  temp_raw;           /* 单位 0.1°C */
    int      temp_alarm;

    /* ── INA219 电参数（ina219_mon 写入） ── */
    float    bus_voltage;         /* 单位 V */
    float    current;             /* 单位 A */
    float    power;               /* 单位 W */

    /* ── 电流报警标志（ina219_mon 写入） ── */
    int      cur_alarm;

    /* ── 全局报警状态（各传感器线程读写） ── */
    int      alarm_active;
    uint8_t  alarm_reason;       /* 位标志: ALARM_REASON_VIB|TEMP|CUR */
    uint8_t  sensor_fault;       /* 位标志: SENSOR_FAULT_MPU6050|DS18B20|INA219 */
    rt_tick_t alarm_trigger_tick;/* 报警触发时刻（至少持续 ALARM_MIN_HOLD_TICKS 才可解警） */
    rt_tick_t post_clear_tick;   /* 解警时刻（POST_CLEAR_GRACE_TICKS 内不触发空转） */

    /* ── 空转重试循环控制（ina219_mon 写入） ── */
    int      restart_delay;       /* 停泵倒计时（单位：INA219 采样周期） */
    int      grace;               /* 重启后冷却计时（单位：INA219 采样周期） */

    /* ── 远程命令控制（SPI 通信后更新） ── */
    uint8_t  last_recv_cmd;       /* 上一帧 cmd 字节（含 REMOTE_CMD_IDLE，边沿检测基准） */
    int      user_stop_request;   /* 1=用户主动停止（禁止自动重启） */
    /* ── FFT 频谱诊断结果（vib_mon 写入，LCD/SPI 只读） ── */
    uint8_t  fault_type;          /* 故障类型 (pump_fault_type_t) */
    float    fft_rpm;             /* FFT 估算转速 (RPM) */

    /* ── FFT 故障发生次数统计（vib_mon 写入，LCD 只读） ── */
    uint16_t fault_cnt_imbalance;     /* 不平衡 次数 */
    uint16_t fault_cnt_misalignment;  /* 不对中 次数 */
    uint16_t fault_cnt_cavitation;    /* 汽蚀 次数 */
    uint16_t fault_cnt_dryrun;        /* 空转次数（INA219线程写入） */
    uint16_t fault_cnt_bearing;       /* 轴承故障 次数 */

    /* ── FFT 连续故障跟踪（vib_mon 写入，LCD 只读，用于维修建议显示/隐藏） ── */
    uint8_t  suggestion_fault;       /* 当前激活的建议类型 (pump_fault_type_t, 0=无) */
    uint8_t  suggestion_clear_cnt;   /* 连续未检测到建议类型的次数 */
    uint8_t  fault_streak_type;      /* 当前连续检测的故障类型 */
    uint16_t fault_streak_count;     /* 当前类型的连续次数 */

    /* ── 传感器报警次数统计（各传感器线程写入） ── */
    uint16_t alarm_cnt_vib;           /* 异常振动报警 次数 */
    uint16_t alarm_cnt_temp;          /* 温度过高报警 次数 */

    /* ── 可修改的报警阈值（LCD 阈值页写入，传感器线程读取） ── */
    uint32_t vib_threshold;           /* 振动阈值 (加速度平方和) */
    int16_t  cur_threshold;           /* 电流阈值 (mA) */
    int32_t  temp_threshold;          /* 温度阈值 (0.1°C) */
    uint8_t  threshold_modified;      /* 1=阈值已被用户修改 */

    /* ── 可修改的 FFT 诊断配置（LCD/网页写入，vib_mon 读取） ── */
    uint16_t fft_rpm_1x_min_hz;       /* FFT 1X基频搜索下限 (×10, Hz) */
    uint16_t fft_rpm_1x_max_hz;       /* FFT 1X基频搜索上限 (×10, Hz) */
    uint8_t  fft_config_modified;     /* 1=FFT配置已被用户修改 */
    /* ── 扩展诊断参数（全部 pump_diag_config_t 可修改字段）── */
    uint16_t fft_cavitation_hf_ratio;        /* 汽蚀比值 (×1000) */
    uint16_t fft_misalignment_2x1x_ratio;    /* 不对中2X/1X (×100) */
    uint16_t fft_imbalance_2x1x_max;         /* 不平衡2X/1X上限 (×100) */
    uint16_t fft_bearing_freq_multiplier;    /* 轴承频率倍数 (×10) */
    uint16_t fft_bearing_amp_ratio;          /* 轴承幅度比 (×1000) */
    uint16_t fft_harmonic_tolerance_hz;      /* 谐波半宽 (×10 Hz) */
    uint16_t fft_peak_prominence_min;        /* 峰值显著性 (×10) */
    uint32_t fft_total_energy_threshold;     /* 总能量底噪 (raw float) */
    uint16_t fft_harmonic_search_half_width_hz; /* 2X搜索半宽 (×10 Hz) */
    uint16_t fft_harmonic_search_min_hz;         /* 2X搜索下限 (×10 Hz) */

    /* ── FFT 实时频谱（vib_mon 写入，LCD 只读，下采样 512→240 bins） ── */
    uint16_t fft_spectrum[FFT_DISPLAY_BINS];
    float    fft_last_rpm;
    uint8_t  fft_last_fault;
    uint8_t  fft_spectrum_fresh;      /* 1=有新的频谱数据 */
} g_sensor;

/* ── FFT 仿真测试模式 ──
 * 修改 FFT_TEST_MODE 为 1 → 注入 25Hz+50Hz 仿真正弦波，验证 FFT→显示全链路
 * 改为 0 → 恢复真实 MPU6050 传感器数据
 * 验证完成后改回 0 重新编译即可，无需保留死代码 */
#define FFT_TEST_MODE  0                /* 0=真实传感器, 1=仿真正弦波 */
static float g_fft_test_f1   = 25.0f;   /* 仿真频率1 Hz */
static float g_fft_test_f2   = 50.0f;   /* 仿真频率2 Hz */

/* INA219 设备句柄（仅 ina219_mon 线程访问，无需锁） */
static struct ina219_device g_ina219_dev;

/* SPI 通信互斥锁（多线程可能同时调用 spi_communicate） */
static struct rt_mutex g_spi_mutex;

/* ==================== 报警触发辅助函数 ==================== */

/*
 * 各传感器线程检测到异常时立即调用此函数。
 * 每次调用都会执行 alarm_start() 确保硬件状态一致（INA219 重试循环
 * 可能在 alarm_active=1 期间临时恢复正常硬件状态，新报警需重新断开继电器）。
 * 调用者负责在调用前打印具体的报警原因。
 */
static void trigger_alarm(void)
{
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    if (!g_sensor.alarm_active) {
        g_sensor.alarm_active       = 1;
        g_sensor.alarm_trigger_tick = rt_tick_get();
    }
    rt_mutex_release(&g_sensor_mutex);

    /* 每次传感器触发报警都调用 alarm_start()，确保硬件状态一致。
     * INA219 空转重试循环可能在 alarm_active=1 期间调用 alarm_stop()
     * 临时接通继电器，此时若温度/振动新触发报警，必须重新断开继电器。 */
    rt_kprintf("[ALARM] >>> ALARM ON <<<\n");
    alarm_start();   /* 蜂鸣器 + LED + 继电器立即动作 */
}

/*
 * [已废弃] 临时重启水泵以测试空转是否恢复。
 * 原用于空转重试循环：停泵 3s → 通电 → 冷却期内检测电流。
 * 现已被 INA219 重试循环中直接调用 alarm_stop() 替代。
 */
//static void restart_pump_for_test(void)
//{
//    buzzer_stop();
//    rt_pin_write(ALARM_LED_PIN, PIN_HIGH);   /* 灭灯 */
//    rt_pin_write(ALARM_RELAY_PIN, PIN_HIGH);  /* 接通水泵（继电器高电平=吸合=通电） */
//}

/*
 * 通用报警解除判定。
 *
 * 任何传感器线程在其自身报警恢复后调用此函数。
 * 检查所有传感器报警标志 + 用户停止标志：
 *   无用户停止 → 全部清除时解除全局报警（关蜂鸣器+灭灯+合继电器）。
 *   用户停止中 → 全部清除时只做部分解警：清传感器原因位+关蜂鸣器，
 *   泵是用户停的，alarm_active/LED/继电器断开保持不变，
 *   LOCAL/REMOTE 原因位保留供网页端显示停机原因。
 *
 * 采用"原子检查+清除"策略防止竞态：
 *   在互斥锁内一次性完成检查与清除，避免 TOCTOU 窗口。
 *   alarm_stop() 在锁外执行后，再入锁做二次确认：
 *   若 alarm_stop() 期间有新报警产生，立即重新触发。
 */
static void try_clear_alarm(void)
{
    int should_clear  = 0;
    int partial_clear = 0;   /* 用户停机期间传感器全部恢复：只清原因位+关蜂鸣器 */

    /* 原子检查 + 清除（互斥锁内一步完成，消除 TOCTOU 窗口） */
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    if (g_sensor.alarm_active &&
        !g_sensor.vib_alarm && !g_sensor.temp_alarm && !g_sensor.cur_alarm) {

        if (g_sensor.user_stop_request) {
            /* 用户主动停机期间传感器恢复：部分解警。
             * 不受 ALARM_MIN_HOLD_TICKS 限制——不动继电器，
             * 不存在"解警→重启→空转误判"振荡。守卫防止
             * 振动线程 200ms 周期重试路径重复打印/重复关蜂鸣器。 */
            uint8_t sensor_bits = ALARM_REASON_VIB | ALARM_REASON_TEMP | ALARM_REASON_CUR;
            if (g_sensor.alarm_reason & sensor_bits) {
                g_sensor.alarm_reason &= ~sensor_bits;
                partial_clear = 1;
            }
        }
        /* 强制报警区：触发后至少保持 ALARM_MIN_HOLD_TICKS（3s），
           防止"停泵→振动消失→立即解警→重启→空转误判"的恶性循环 */
        else if (rt_tick_get() - g_sensor.alarm_trigger_tick >= ALARM_MIN_HOLD_TICKS) {
            g_sensor.alarm_active     = 0;
            g_sensor.alarm_reason     = 0;
            g_sensor.sensor_fault     = 0;
            g_sensor.restart_delay    = 0;
            g_sensor.grace            = 0;
            g_sensor.post_clear_tick  = rt_tick_get();  /* 记录解警时刻 */
            should_clear = 1;
        }
    }
    rt_mutex_release(&g_sensor_mutex);

    if (partial_clear) {
        rt_kprintf("[ALARM] Sensors recovered during user stop — buzzer off, pump stays stopped\n");
        buzzer_stop();   /* 只关蜂鸣器；LED 亮、继电器断开保持（alarm_stop 会开泵，禁用） */
        return;
    }

    if (should_clear) {
        rt_kprintf("[ALARM] All sensors normal — clearing alarm\n");
        alarm_stop();

        /* 二次确认：alarm_stop() 期间可能有传感器产生了新报警，
         * 此时若 alarm_active 仍为 0 但传感器标志已置位，立即重新触发 */
        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
        int any_new = g_sensor.vib_alarm || g_sensor.temp_alarm || g_sensor.cur_alarm;
        if (any_new && !g_sensor.alarm_active) {
            g_sensor.alarm_active       = 1;
            g_sensor.alarm_trigger_tick = rt_tick_get();
            /* 恢复传感器报警原因位：alarm_reason 在上方已被清零，
             * 必须在此恢复，否则后续 STOP 回显检查会因原因位丢失而失效 */
            if (g_sensor.vib_alarm)  g_sensor.alarm_reason |= ALARM_REASON_VIB;
            if (g_sensor.temp_alarm) g_sensor.alarm_reason |= ALARM_REASON_TEMP;
            if (g_sensor.cur_alarm)  g_sensor.alarm_reason |= ALARM_REASON_CUR;
            rt_mutex_release(&g_sensor_mutex);
            rt_kprintf("[ALARM] New alarm during clear — re-triggering\n");
            alarm_start();
        } else {
            rt_mutex_release(&g_sensor_mutex);
        }
    }
}

/* ==================== LCD 按钮回调（LVGL 线程调用，操作 g_sensor） ==================== */

/*
 * LCD "开启" 按钮：解除报警，启动水泵。
 * 与远程启动 (SPI cmd=0x01) 逻辑一致。
 */
void lcd_request_start(void)
{
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    if (g_sensor.alarm_active) {
        g_sensor.alarm_active     = 0;
        g_sensor.alarm_reason     = 0;
        g_sensor.sensor_fault     = 0;
        g_sensor.vib_alarm        = 0;
        g_sensor.temp_alarm       = 0;
        g_sensor.cur_alarm        = 0;
        g_sensor.restart_delay    = 0;
        g_sensor.grace            = 0;
        g_sensor.user_stop_request = 0;
        g_sensor.post_clear_tick  = rt_tick_get();
    }
    rt_mutex_release(&g_sensor_mutex);
    alarm_stop();   /* 关蜂鸣器+LED，接通继电器 */
    rt_kprintf("[ALARM] LCD button: START pump\n");
}

/*
 * LCD "关闭" 按钮：停止水泵，报警原因设为本地按钮停止。
 * 设置 user_stop_request 防止自动重试（如空转重试循环）。
 * 若当前已有报警则不重复触发硬件，但确保 user_stop_request=1。
 */
void lcd_request_stop(void)
{
    int should_start = 0;
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    g_sensor.user_stop_request = 1;
    /* 中止空转重试循环（若正在运行），防止用户停止后泵又被重试重启 */
    g_sensor.restart_delay = 0;
    g_sensor.grace         = 0;
    if (!g_sensor.alarm_active) {
        g_sensor.alarm_active       = 1;
        g_sensor.alarm_trigger_tick = rt_tick_get();
        should_start = 1;
    }
    g_sensor.alarm_reason |= ALARM_REASON_LOCAL;
    rt_mutex_release(&g_sensor_mutex);
    if (should_start) {
        /* 用户主动停止：只开灯+断继电器，不响蜂鸣器 */
        rt_pin_write(ALARM_LED_PIN, PIN_LOW);    /* 低电平点亮 */
        rt_pin_write(ALARM_RELAY_PIN, RELAY_PUMP_OFF); /* 断开泵电源 */
    }
    rt_kprintf("[ALARM] LCD button: STOP pump (local)\n");
}

/*
 * LCD 阈值修改：将用户输入的阈值写入共享数据体。
 * 由 threshold_config_ui 的确定按钮回调调用（LVGL 上下文）。
 * 输入已由 UI 层校验（范围合法、非空）。
 *
 * 单位约定（与 UI 层一致）：
 *   vib_threshold  — 加速度平方和（uint32_t 原始值，无缩放）
 *   cur_threshold   — mA（int16_t）
 *   temp_threshold  — 0.1°C（int32_t）
 */
void lcd_set_thresholds(uint32_t vib, int16_t cur, int32_t temp)
{
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    g_sensor.vib_threshold    = vib;
    g_sensor.cur_threshold    = cur;
    g_sensor.temp_threshold   = temp;
    g_sensor.threshold_modified = 1;
    rt_mutex_release(&g_sensor_mutex);

    rt_kprintf("[THRESHOLD] LCD set: vib=%lu, cur=%d mA, temp=%ld (0.1°C)\n",
               (unsigned long)vib, (int)cur, (long)temp);
}

/*
 * LCD FFT 配置页回调：更新 FFT 转速搜索范围。
 * rpm_min / rpm_max 单位为 ×10 Hz（如 80=8.0Hz, 1200=120.0Hz）。
 */
void lcd_set_fft_config(uint16_t rpm_min, uint16_t rpm_max)
{
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    g_sensor.fft_rpm_1x_min_hz   = rpm_min;
    g_sensor.fft_rpm_1x_max_hz   = rpm_max;
    g_sensor.fft_config_modified  = 1;
    rt_mutex_release(&g_sensor_mutex);

    /* 运行时更新 FFT 诊断模块的 RPM 搜索范围 */
    fft_analysis_update_rpm_range((float)rpm_min / 10.0f, (float)rpm_max / 10.0f);

    rt_kprintf("[FFT-CFG] LCD set: rpm_1x_min=%u.%u Hz, rpm_1x_max=%u.%u Hz\n",
               rpm_min / 10, rpm_min % 10, rpm_max / 10, rpm_max % 10);
}

/*
 * LCD 诊断配置页回调：更新全部 pump_diag_config_t 参数。
 * 参数通过 pump_display_data 结构体传入（由 fft_config_ui 写入后调用）。
 */
void lcd_set_diag_config(const struct pump_display_data *diag)
{
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);

    g_sensor.fft_rpm_1x_min_hz               = diag->fft_rpm_1x_min_hz;
    g_sensor.fft_rpm_1x_max_hz               = diag->fft_rpm_1x_max_hz;
    g_sensor.fft_cavitation_hf_ratio         = diag->fft_cavitation_hf_ratio;
    g_sensor.fft_misalignment_2x1x_ratio     = diag->fft_misalignment_2x1x_ratio;
    g_sensor.fft_imbalance_2x1x_max          = diag->fft_imbalance_2x1x_max;
    g_sensor.fft_bearing_freq_multiplier     = diag->fft_bearing_freq_multiplier;
    g_sensor.fft_bearing_amp_ratio           = diag->fft_bearing_amp_ratio;
    g_sensor.fft_harmonic_tolerance_hz       = diag->fft_harmonic_tolerance_hz;
    g_sensor.fft_peak_prominence_min         = diag->fft_peak_prominence_min;
    g_sensor.fft_total_energy_threshold      = diag->fft_total_energy_threshold;
    g_sensor.fft_harmonic_search_half_width_hz = diag->fft_harmonic_search_half_width_hz;
    g_sensor.fft_harmonic_search_min_hz       = diag->fft_harmonic_search_min_hz;
    g_sensor.fft_config_modified              = 1;

    rt_mutex_release(&g_sensor_mutex);

    /* 构建 pump_diag_config_t 并运行时更新 FFT 诊断模块 */
    pump_diag_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.fft_size   = FFT_SIZE;
    cfg.sample_rate_hz = SAMPLE_RATE_HZ;
    cfg.rpm_1x_min_hz  = (float)diag->fft_rpm_1x_min_hz / 10.0f;
    cfg.rpm_1x_max_hz  = (float)diag->fft_rpm_1x_max_hz / 10.0f;
    cfg.cavitation_hf_ratio      = (float)diag->fft_cavitation_hf_ratio / 1000.0f;
    cfg.misalignment_2x1x_ratio  = (float)diag->fft_misalignment_2x1x_ratio / 100.0f;
    cfg.imbalance_2x1x_max       = (float)diag->fft_imbalance_2x1x_max / 100.0f;
    cfg.bearing_freq_multiplier  = (float)diag->fft_bearing_freq_multiplier / 10.0f;
    cfg.bearing_amp_ratio        = (float)diag->fft_bearing_amp_ratio / 1000.0f;
    cfg.harmonic_tolerance_hz    = (float)diag->fft_harmonic_tolerance_hz / 10.0f;
    cfg.peak_prominence_min      = (float)diag->fft_peak_prominence_min / 10.0f;
    cfg.total_energy_threshold   = (float)diag->fft_total_energy_threshold;
    cfg.harmonic_search_half_width_hz = (float)diag->fft_harmonic_search_half_width_hz / 10.0f;
    cfg.harmonic_search_min_hz        = (float)diag->fft_harmonic_search_min_hz / 10.0f;
    fft_analysis_update_config(&cfg);

    rt_kprintf("[DIAG-CFG] LCD set: all 12 params updated\n");
}

/* ==================== SPI 通信（各传感器线程调用，SPI 互斥锁保护） ==================== */
static void spi_communicate(void)
{
    struct mpu6xxx_3axes accel;
    int16_t  temp_val;
    uint8_t  alarm_reason;
    uint8_t  sensor_fault;
    uint8_t  pump_state;
    uint8_t  fault_type;
    int16_t  cur_ma_val;
    uint16_t volt_mv_val;
    uint16_t pow_mw_val;
    uint16_t fc_imbalance, fc_misalign, fc_cavitation, fc_bearing;
    uint16_t ac_vib, ac_temp;
    uint32_t vib_thr;
    int16_t  cur_thr;
    int32_t  temp_thr;
    uint8_t  thr_modified;
    uint8_t  recv_cmd = 0xFF;
    uint8_t  recv_sub_cmd = 0;
    uint32_t recv_vib_thr = 0;
    int16_t  recv_cur_thr = 0;
    int32_t  recv_temp_thr = 0;
    uint16_t recv_rpm_min = 0;
    uint16_t recv_rpm_max = 0;
    diag_config_frame_t recv_diag;
    memset(&recv_diag, 0, sizeof(recv_diag));
    uint32_t sq;

    /* ── 从共享状态读取传感器数据 ── */
    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    accel        = g_sensor.accel;
    temp_val     = (int16_t)g_sensor.temp_raw;
    alarm_reason = g_sensor.alarm_reason;
    sensor_fault = g_sensor.sensor_fault;
    pump_state   = g_sensor.alarm_active ? 0 : 1;  /* 0=停止/报警, 1=正常运行 */
    fault_type   = g_sensor.fault_type;
    fc_imbalance    = g_sensor.fault_cnt_imbalance;
    fc_misalign     = g_sensor.fault_cnt_misalignment;
    fc_cavitation   = g_sensor.fault_cnt_cavitation;
    fc_bearing      = g_sensor.fault_cnt_bearing;
    ac_vib          = g_sensor.alarm_cnt_vib;
    ac_temp         = g_sensor.alarm_cnt_temp;
    /* 当前阈值 + FFT 配置（供网页端和LCD显示） */
    vib_thr      = g_sensor.vib_threshold;
    cur_thr      = g_sensor.cur_threshold;
    temp_thr     = g_sensor.temp_threshold;
    thr_modified = g_sensor.threshold_modified;
    uint16_t fft_rpm_min  = g_sensor.fft_rpm_1x_min_hz;
    uint16_t fft_rpm_max  = g_sensor.fft_rpm_1x_max_hz;
    uint8_t  fft_cfg_mod  = g_sensor.fft_config_modified;
    uint8_t  suggestion   = g_sensor.suggestion_fault;
    uint16_t fft_last_rpm = (uint16_t)(g_sensor.fft_last_rpm + 0.5f);

    /* 扩展诊断参数（用于构建 diag_config_frame_t 发送到网页端） */
    diag_config_frame_t diag_cfg;
    memset(&diag_cfg, 0, sizeof(diag_cfg));
    diag_cfg.rpm_1x_min_hz               = g_sensor.fft_rpm_1x_min_hz;
    diag_cfg.rpm_1x_max_hz               = g_sensor.fft_rpm_1x_max_hz;
    diag_cfg.cavitation_hf_ratio         = g_sensor.fft_cavitation_hf_ratio;
    diag_cfg.misalignment_2x1x_ratio     = g_sensor.fft_misalignment_2x1x_ratio;
    diag_cfg.imbalance_2x1x_max          = g_sensor.fft_imbalance_2x1x_max;
    diag_cfg.bearing_freq_multiplier     = g_sensor.fft_bearing_freq_multiplier;
    diag_cfg.bearing_amp_ratio           = g_sensor.fft_bearing_amp_ratio;
    diag_cfg.harmonic_tolerance_hz       = g_sensor.fft_harmonic_tolerance_hz;
    diag_cfg.peak_prominence_min         = g_sensor.fft_peak_prominence_min;
    diag_cfg.total_energy_threshold      = g_sensor.fft_total_energy_threshold;
    diag_cfg.harmonic_search_half_width_hz = g_sensor.fft_harmonic_search_half_width_hz;
    diag_cfg.harmonic_search_min_hz       = g_sensor.fft_harmonic_search_min_hz;
    diag_cfg.diag_config_modified         = g_sensor.fft_config_modified;

    /* FFT 实时频谱（静态缓冲，分片序列起点快照一次，确保 ESP32 收到的
     * 4 个分片来自同一帧，避免混合不同 FFT 帧导致网页端频谱不对称） */
    static uint8_t  fft_chunk_seq = 0;
    static uint16_t fft_spec_buf[FFT_DISPLAY_BINS];
    if (fft_chunk_seq == 0)
        memcpy(fft_spec_buf, g_sensor.fft_spectrum, sizeof(fft_spec_buf));

    /* INA219 数据也来自 g_sensor */
    {
        float v = g_sensor.bus_voltage;
        float c = g_sensor.current;
        float p = g_sensor.power;
        volt_mv_val = (uint16_t)((v < 0 ? -v : v) * 1000 + 0.5f);
        cur_ma_val  = (int16_t)((c < 0 ? -c : c) * 1000 + 0.5f);
        pow_mw_val  = (uint16_t)((p < 0 ? -p : p) * 1000 + 0.5f);
    }
    rt_mutex_release(&g_sensor_mutex);

    /* 计算振动平方和（已在锁内读取 accel） */
    sq = (int32_t)accel.x * accel.x
       + (int32_t)accel.y * accel.y
       + (int32_t)accel.z * accel.z;

    /* ── 全双工 SPI 传输（互斥锁保护，防止多线程并发） ── */
    /*
     * 三路交替: 传感器帧 / FFT频谱分片 / 诊断配置帧
     * 周期 0..7 → sensor(0,2,4,6) spectrum(1,3,5) diag_cfg(7)
     * 诊断配置每 8 个 SPI 周期发送一次 (~0.8-1.6s 取决于调用频率)
     */
    static uint8_t spi_cycle     = 0;
    uint8_t cycle_mod = spi_cycle & 0x07;
    spi_cycle++;

    rt_mutex_take(&g_spi_mutex, RT_WAITING_FOREVER);
    if (cycle_mod == 7) {
        /* 诊断配置帧 (0xA55C) */
        spi_sender_send_diag_config(&diag_cfg,
                                     &recv_cmd, &recv_sub_cmd,
                                     &recv_vib_thr, &recv_cur_thr, &recv_temp_thr,
                                     &recv_rpm_min, &recv_rpm_max,
                                     &recv_diag);
    } else if (cycle_mod & 1) {
        /* 奇次周期: FFT 频谱分片 */
        spi_sender_send_fft_chunk(fft_chunk_seq, FFT_SPECTRUM_CHUNKS,
                                  fft_spec_buf, FFT_DISPLAY_BINS,
                                  &recv_cmd, &recv_sub_cmd,
                                  &recv_vib_thr, &recv_cur_thr, &recv_temp_thr,
                                  &recv_rpm_min, &recv_rpm_max,
                                  &recv_diag);
        fft_chunk_seq++;
        if (fft_chunk_seq >= FFT_SPECTRUM_CHUNKS) fft_chunk_seq = 0;
    } else {
        /* 偶次周期 (0,2,4,6): 传感器帧 */
        spi_sender_send_full(accel.x, accel.y, accel.z, sq,
                             temp_val, cur_ma_val, volt_mv_val, pow_mw_val,
                             alarm_reason, sensor_fault, pump_state, fault_type,
                             rt_tick_get() / RT_TICK_PER_SECOND,
                             fc_imbalance, fc_misalign, fc_cavitation,
                             0 /* fc_dryrun [废弃] */, fc_bearing,
                             ac_vib, ac_temp,
                             vib_thr, cur_thr, temp_thr, thr_modified,
                             fft_rpm_min, fft_rpm_max, fft_cfg_mod,
                             suggestion, fft_last_rpm,
                             &recv_cmd, &recv_sub_cmd,
                             &recv_vib_thr, &recv_cur_thr, &recv_temp_thr,
                             &recv_rpm_min, &recv_rpm_max,
                             &recv_diag);
    }
    rt_mutex_release(&g_spi_mutex);

    /* ── 处理从机网页端阈值更新 (sub_cmd=0x20) ── */
    if (recv_sub_cmd == CMD_THRESHOLD_UPDATE) {
        /* 范围校验：SPI 链路无 CRC，坏帧 sub_cmd 恰为 0x20 时会把
         * 帧内垃圾字节当阈值写入（曾致凭空温度报警）。越界整帧丢弃。 */
        if (recv_vib_thr  < THR_VIB_MIN  || recv_vib_thr  > THR_VIB_MAX  ||
            recv_cur_thr  < THR_CUR_MIN  || recv_cur_thr  > THR_CUR_MAX  ||
            recv_temp_thr < THR_TEMP_MIN || recv_temp_thr > THR_TEMP_MAX) {
            LOG_W("Threshold update REJECTED (out of range): vib=%lu, cur=%d mA, temp=%ld (0.1degC)",
                  (unsigned long)recv_vib_thr, (int)recv_cur_thr, (long)recv_temp_thr);
        } else {
            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            g_sensor.vib_threshold     = recv_vib_thr;
            g_sensor.cur_threshold     = recv_cur_thr;
            g_sensor.temp_threshold    = recv_temp_thr;
            g_sensor.threshold_modified = 1;
            rt_mutex_release(&g_sensor_mutex);
            rt_kprintf("[THRESHOLD] Web set: vib=%lu, cur=%d mA, temp=%ld (0.1°C)\n",
                       (unsigned long)recv_vib_thr, (int)recv_cur_thr, (long)recv_temp_thr);
        }
    }

    /* ── 处理从机网页端 FFT 配置更新 (sub_cmd=0x21) ── */
    if (recv_sub_cmd == CMD_FFT_CONFIG_UPDATE) {
        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
        g_sensor.fft_rpm_1x_min_hz   = recv_rpm_min;
        g_sensor.fft_rpm_1x_max_hz   = recv_rpm_max;
        g_sensor.fft_config_modified  = 1;
        rt_mutex_release(&g_sensor_mutex);

        /* 运行时更新 FFT 诊断模块的 RPM 搜索范围 */
        fft_analysis_update_rpm_range((float)recv_rpm_min / 10.0f,
                                      (float)recv_rpm_max / 10.0f);

        rt_kprintf("[FFT-CFG] Web set: rpm_1x_min=%u.%u Hz, rpm_1x_max=%u.%u Hz\n",
                   recv_rpm_min / 10, recv_rpm_min % 10,
                   recv_rpm_max / 10, recv_rpm_max % 10);
    }

    /* ── 处理从机网页端全部诊断配置更新 (sub_cmd=0x22) ── */
    if (recv_sub_cmd == CMD_DIAG_CONFIG_UPDATE && recv_diag.diag_config_modified) {
        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
        g_sensor.fft_rpm_1x_min_hz               = recv_diag.rpm_1x_min_hz;
        g_sensor.fft_rpm_1x_max_hz               = recv_diag.rpm_1x_max_hz;
        g_sensor.fft_cavitation_hf_ratio         = recv_diag.cavitation_hf_ratio;
        g_sensor.fft_misalignment_2x1x_ratio     = recv_diag.misalignment_2x1x_ratio;
        g_sensor.fft_imbalance_2x1x_max          = recv_diag.imbalance_2x1x_max;
        g_sensor.fft_bearing_freq_multiplier     = recv_diag.bearing_freq_multiplier;
        g_sensor.fft_bearing_amp_ratio           = recv_diag.bearing_amp_ratio;
        g_sensor.fft_harmonic_tolerance_hz       = recv_diag.harmonic_tolerance_hz;
        g_sensor.fft_peak_prominence_min         = recv_diag.peak_prominence_min;
        g_sensor.fft_total_energy_threshold      = recv_diag.total_energy_threshold;
        g_sensor.fft_harmonic_search_half_width_hz = recv_diag.harmonic_search_half_width_hz;
        g_sensor.fft_harmonic_search_min_hz       = recv_diag.harmonic_search_min_hz;
        g_sensor.fft_config_modified              = 1;
        rt_mutex_release(&g_sensor_mutex);

        /* 运行时更新 FFT 诊断模块 */
        pump_diag_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.fft_size   = FFT_SIZE;
        cfg.sample_rate_hz = SAMPLE_RATE_HZ;
        cfg.rpm_1x_min_hz  = (float)recv_diag.rpm_1x_min_hz / 10.0f;
        cfg.rpm_1x_max_hz  = (float)recv_diag.rpm_1x_max_hz / 10.0f;
        cfg.cavitation_hf_ratio      = (float)recv_diag.cavitation_hf_ratio / 1000.0f;
        cfg.misalignment_2x1x_ratio  = (float)recv_diag.misalignment_2x1x_ratio / 100.0f;
        cfg.imbalance_2x1x_max       = (float)recv_diag.imbalance_2x1x_max / 100.0f;
        cfg.bearing_freq_multiplier  = (float)recv_diag.bearing_freq_multiplier / 10.0f;
        cfg.bearing_amp_ratio        = (float)recv_diag.bearing_amp_ratio / 1000.0f;
        cfg.harmonic_tolerance_hz    = (float)recv_diag.harmonic_tolerance_hz / 10.0f;
        cfg.peak_prominence_min      = (float)recv_diag.peak_prominence_min / 10.0f;
        cfg.total_energy_threshold   = (float)recv_diag.total_energy_threshold;
        cfg.harmonic_search_half_width_hz = (float)recv_diag.harmonic_search_half_width_hz / 10.0f;
        cfg.harmonic_search_min_hz        = (float)recv_diag.harmonic_search_min_hz / 10.0f;
        fft_analysis_update_config(&cfg);

        rt_kprintf("[DIAG-CFG] Web set: all 12 params updated\n");
    }

    /* ── 处理从机远程控制命令（事件式脉冲 + 边沿检测） ──
     * ESP32 每条网页命令连发一段 0x00/0x01 脉冲，其余时间发 REMOTE_CMD_IDLE。
     * 命令前后必有 IDLE，边沿由构造保证；同一脉冲内重复帧无边沿，只执行一次。
     * 命令必来自网页端用户操作（联网端已无 pump_state 反向同步，不存在回显）。 */
    if (recv_cmd != 0xFF) {
        /* 检查是否为 WiFi 配置结果 (0x10/0x11/0x12) */
        uint8_t wifi_result = spi_sender_check_wifi_result(recv_cmd);
        if (wifi_result != WIFI_RESULT_NONE) {
            rt_kprintf("[SPI] WiFi config result received: 0x%02X\n", wifi_result);
            wifi_config_ui_notify_result(wifi_result);
        }
        /* 泵控制命令与空闲值 (0x00/0x01/REMOTE_CMD_IDLE) */
        else if (recv_cmd == 0x00 || recv_cmd == 0x01 || recv_cmd == REMOTE_CMD_IDLE) {
            uint8_t last;
            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            last = g_sensor.last_recv_cmd;
            g_sensor.last_recv_cmd = recv_cmd;  /* IDLE 也记录：脉冲结束后复位边沿基准 */
            rt_mutex_release(&g_sensor_mutex);

            if (recv_cmd != last && recv_cmd != REMOTE_CMD_IDLE) {
                if (recv_cmd == 0x01) {
                    LOG_D("Remote cmd: START PUMP (edge detected)");
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.user_stop_request = 0;
                    if (g_sensor.alarm_active) {
                        rt_mutex_release(&g_sensor_mutex);
                        rt_kprintf("[ALARM] Remote start — clearing alarm\n");
                        alarm_stop();
                        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                        g_sensor.alarm_active     = 0;
                        g_sensor.alarm_reason     = 0; /* 清除报警原因：远程启动意味着用户确认解除 */
                        g_sensor.sensor_fault     = 0;
                        g_sensor.vib_alarm        = 0;
                        g_sensor.temp_alarm       = 0;
                        g_sensor.cur_alarm        = 0;
                        g_sensor.restart_delay    = 0;
                        g_sensor.grace            = 0;
                        g_sensor.post_clear_tick  = rt_tick_get();  /* 解警后 3s 保护 */
                    }
                    rt_mutex_release(&g_sensor_mutex);
                } else {
                    /* 远程停止：无条件执行（命令必来自用户，无回显源，
                     * 原先区分回显的三个守卫分支随同步机制一并废除）。
                     * 置 user_stop_request 禁止自动重启；报警中追加 REMOTE 位
                     * 保留原始报警原因，未报警则以 REMOTE 原因进入报警停机。 */
                    LOG_D("Remote cmd: STOP PUMP (edge detected)");
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.user_stop_request = 1;
                    g_sensor.restart_delay     = 0;
                    g_sensor.grace             = 0;
                    if (!(g_sensor.alarm_reason & ALARM_REASON_LOCAL)) {
                        g_sensor.alarm_reason |= ALARM_REASON_REMOTE;
                    }
                    if (!g_sensor.alarm_active) {
                        g_sensor.alarm_active       = 1;
                        g_sensor.alarm_trigger_tick = rt_tick_get();
                    }
                    rt_mutex_release(&g_sensor_mutex);
                    rt_kprintf("[ALARM] >>> remote stop (reason=0x%02X) <<<\n",
                               g_sensor.alarm_reason);
                    /* 用户远程停止：只开灯+断继电器，不响蜂鸣器 */
                    rt_pin_write(ALARM_LED_PIN, PIN_LOW);    /* 低电平点亮 */
                    rt_pin_write(ALARM_RELAY_PIN, RELAY_PUMP_OFF); /* 断开泵电源 */
                }
            }
        }
    }
}

/* ==================== LCD 显示更新（各传感器线程调用） ==================== */
static void lcd_display_update(void)
{
    struct pump_display_data disp;

    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
    disp.alarm_active = g_sensor.alarm_active;
    disp.vib_alarm    = g_sensor.vib_alarm;
    disp.temp_alarm   = g_sensor.temp_alarm;
    disp.cur_alarm    = g_sensor.cur_alarm;
    disp.vib_sq_sum   = g_sensor.vib_sq_sum;
    disp.acc_x        = g_sensor.accel.x;
    disp.acc_y        = g_sensor.accel.y;
    disp.acc_z        = g_sensor.accel.z;
    disp.temp_raw     = g_sensor.temp_raw;
    disp.alarm_reason = g_sensor.alarm_reason;
    disp.sensor_fault = g_sensor.sensor_fault;
    disp.fault_type   = g_sensor.fault_type;

    /* FFT 故障次数统计 */
    disp.fault_cnt_imbalance    = g_sensor.fault_cnt_imbalance;
    disp.fault_cnt_misalignment = g_sensor.fault_cnt_misalignment;
    disp.fault_cnt_cavitation   = g_sensor.fault_cnt_cavitation;
    disp.fault_cnt_bearing      = g_sensor.fault_cnt_bearing;
    disp.suggestion_fault       = g_sensor.suggestion_fault;

    /* 传感器报警次数统计 */
    disp.alarm_cnt_vib  = g_sensor.alarm_cnt_vib;
    disp.alarm_cnt_temp = g_sensor.alarm_cnt_temp;


    /* INA219 电参数也来自 g_sensor */
    {
        float current = g_sensor.current;
        float voltage = g_sensor.bus_voltage;
        float power   = g_sensor.power;
        disp.cur_ma     = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
        disp.voltage_mv = (uint16_t)((voltage < 0 ? -voltage : voltage) * 1000 + 0.5f);
        disp.power_mw   = (uint16_t)((power < 0 ? -power : power) * 1000 + 0.5f);
    }

    /* 可修改阈值 */
    disp.vib_threshold     = g_sensor.vib_threshold;
    disp.cur_threshold     = g_sensor.cur_threshold;
    disp.temp_threshold    = g_sensor.temp_threshold;
    disp.threshold_modified = g_sensor.threshold_modified;

    /* FFT 可配置参数 */
    disp.fft_rpm_1x_min_hz  = g_sensor.fft_rpm_1x_min_hz;
    disp.fft_rpm_1x_max_hz  = g_sensor.fft_rpm_1x_max_hz;
    disp.fft_config_modified = g_sensor.fft_config_modified;
    /* 扩展诊断参数 */
    disp.fft_cavitation_hf_ratio          = g_sensor.fft_cavitation_hf_ratio;
    disp.fft_misalignment_2x1x_ratio      = g_sensor.fft_misalignment_2x1x_ratio;
    disp.fft_imbalance_2x1x_max           = g_sensor.fft_imbalance_2x1x_max;
    disp.fft_bearing_freq_multiplier      = g_sensor.fft_bearing_freq_multiplier;
    disp.fft_bearing_amp_ratio            = g_sensor.fft_bearing_amp_ratio;
    disp.fft_harmonic_tolerance_hz        = g_sensor.fft_harmonic_tolerance_hz;
    disp.fft_peak_prominence_min          = g_sensor.fft_peak_prominence_min;
    disp.fft_total_energy_threshold       = g_sensor.fft_total_energy_threshold;
    disp.fft_harmonic_search_half_width_hz = g_sensor.fft_harmonic_search_half_width_hz;
    disp.fft_harmonic_search_min_hz        = g_sensor.fft_harmonic_search_min_hz;

    /* FFT 实时频谱 */
    disp.fft_last_fault = g_sensor.fft_last_fault;
    disp.fft_last_rpm   = g_sensor.fft_last_rpm;
    /* ponytail: 无条件复制频谱数据。之前用 fft_spectrum_fresh 标志
     * 做条件复制，但 lcd_display_update() 被多个线程调用，非 vib_mon
     * 线程走 else 分支设 fresh=0 会覆盖刚写入的 fresh=1，导致图表卡住。 */
    for (int i = 0; i < FFT_DISPLAY_BINS; i++)
        disp.fft_spectrum[i] = g_sensor.fft_spectrum[i];
    disp.fft_spectrum_fresh = 1;
    rt_mutex_release(&g_sensor_mutex);

    /* 运行时间：tick 数转秒（依赖 RT_TICK_PER_SECOND，默认 1000） */
    disp.runtime_seconds = rt_tick_get() / RT_TICK_PER_SECOND;

    pump_display_update(&disp);
}

/* ==================== 振动监测线程（含 FFT 连续频谱分析） ==================== */
/*
 * 连续运行模式：
 *   正常模式 — 50Hz 采样，阈值比较 + 实时报警，每 200ms SPI+LCD
 *   FFT 采集模式 — 800Hz 采样 1024 点 (1.28s)，完成后立即重启下一轮
 *                 （不再有 10s 间隔，频谱实时更新到 LCD）
 *
 * 看门狗保护：
 *   - 每次循环开始喂狗，FFT 分析前后额外喂狗
 *   - FFT 采集期间暂停 SPI+LCD，避免 800Hz 下的 SPI 风暴和互斥锁争用
 *   - I2C 连续失败时加退避延时，防止死循环饿死其他线程
 *
 * 故障类型通过 g_sensor.fault_type 共享给 LCD/SPI，
 * 振动报警时 LCD 显示具体故障类型（不平衡/不对中/汽蚀/轴承故障）。
 */
//static void vib_monitor_thread_entry(void *parameter)
//{
//    struct mpu6xxx_3axes accel;
//    int fail_count = 0;
//
//    static float32_t fft_buf_x[FFT_SIZE];
//    static float32_t fft_buf_y[FFT_SIZE];
//    static float32_t fft_buf_z[FFT_SIZE];
//    int fft_collecting = 0;
//    int fft_idx = 0;
//
//    fft_analysis_init(NULL);
//    if (fft_timer_init() != 0)
//        LOG_E("FFT sample timer init failed");
//
//    /* 直接进入连续 FFT 采集模式 */
//    fft_collecting = 1;
//    fft_timer_start();
//
//    while (1)
//    {
//        feed_dog();
//
//        if (fft_collecting)
//            fft_timer_wait(RT_WAITING_FOREVER);
//
//        if (mpu6050_read_data(&accel) == 0)
//        {
//            fail_count = 0;
//
//            /* 清除传感器故障标志 */
//            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
//            g_sensor.sensor_fault &= ~SENSOR_FAULT_MPU6050;
//            rt_mutex_release(&g_sensor_mutex);
//
//            int32_t sq = (int32_t)accel.x * accel.x
//                       + (int32_t)accel.y * accel.y
//                       + (int32_t)accel.z * accel.z;
//
//            /* ---- 振动报警边沿检测 ---- */
//            int new_vib_alarm = 0;
//            int vib_recovered = 0;
//            uint32_t vib_thr;
//
//            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
//            vib_thr = g_sensor.vib_threshold;
//            g_sensor.accel = accel;
//            g_sensor.vib_sq_sum = sq;
//
//            int over = (sq > (int32_t)vib_thr);
//            /* 解警后冷却期：跳过振动检测 */
//            if (!g_sensor.alarm_active &&
//                rt_tick_get() - g_sensor.post_clear_tick < POST_CLEAR_VIB_GRACE_TICKS)
//                over = 0;
//
//            if (over && !g_sensor.vib_alarm) {
//                g_sensor.vib_alarm = 1;
//                g_sensor.alarm_reason |= ALARM_REASON_VIB;
//                g_sensor.alarm_cnt_vib++;
//                if (!g_sensor.alarm_active) {
//                    g_sensor.alarm_active = 1;
//                    g_sensor.alarm_trigger_tick = rt_tick_get();
//                }
//                new_vib_alarm = 1;
//            } else if (!over && g_sensor.vib_alarm) {
//                g_sensor.vib_alarm = 0;
//                if (!g_sensor.alarm_active ||
//                    g_sensor.temp_alarm || g_sensor.cur_alarm)
//                    g_sensor.alarm_reason &= ~ALARM_REASON_VIB;
//                vib_recovered = 1;
//            } else {
//                g_sensor.vib_alarm = over ? 1 : 0;
//            }
//            rt_mutex_release(&g_sensor_mutex);
//
//            if (new_vib_alarm) {
//                rt_kprintf("[ALARM] Vibration: sq_sum=%ld > threshold=%lu\n",
//                           (long)sq, (unsigned long)vib_thr);
//                trigger_alarm();
//            }
//            if (vib_recovered) {
//                LOG_D("Vibration recovered");
//                try_clear_alarm();
//            }
//
//            /* ---- FFT 数据采集 ---- */
//            if (fft_collecting) {
//                fft_buf_x[fft_idx] = (float32_t)accel.x;
//                fft_buf_y[fft_idx] = (float32_t)accel.y;
//                fft_buf_z[fft_idx] = (float32_t)accel.z;
//                fft_idx++;
//
//                /* 每 80 次采样（约 200ms）推送一次实时振动数据 */
//                if ((fft_idx % 80) == 0) {
//                    spi_communicate();
//                    lcd_display_update();
//                }
//
//                if (fft_idx >= FFT_SIZE) {
//                    fft_collecting = 0;
//                    fft_idx = 0;
//                    fft_timer_stop();
//                    feed_dog();
//
//                   // remove_dc_offset(fft_buf_x, FFT_SIZE);
//                    //remove_dc_offset(fft_buf_y, FFT_SIZE);
//                    //remove_dc_offset(fft_buf_z, FFT_SIZE);
//
//                    float rpm = 0.0f;
//                    pump_fault_type_t fault = fft_analyze(fft_buf_x, fft_buf_y, fft_buf_z,
//                                                          FFT_SIZE, &rpm);
//                    feed_dog();
//
//                    /* 下采样频谱 */
//                    const float32_t *src = fft_get_spectrum();
//                    uint32_t src_bins = fft_get_spectrum_bins();
//                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
//                    for (int i = 0; i < FFT_DISPLAY_BINS; i++) {
//                        float idx_f = (float)i * src_bins / FFT_DISPLAY_BINS;
//                        int idx0 = (int)idx_f;
//                        int idx1 = idx0 + 1;
//                        if (idx1 >= (int)src_bins) idx1 = src_bins - 1;
//                        float val = src[idx0] + (src[idx1] - src[idx0]) * (idx_f - idx0);
//                        if (val > 65535.0f) val = 65535.0f;
//                        g_sensor.fft_spectrum[i] = (uint16_t)val;
//                    }
//                    g_sensor.fft_last_rpm = rpm;
//                    g_sensor.fft_last_fault = (uint8_t)fault;
//                    g_sensor.fft_spectrum_fresh = 1;
//                    rt_mutex_release(&g_sensor_mutex);
//
//                    /* 故障统计与维修建议 */
//                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
//                    g_sensor.fault_type = (uint8_t)fault;
//                    g_sensor.fft_rpm = rpm;
//                    switch (fault) {
//                        case PUMP_FAULT_IMBALANCE:    g_sensor.fault_cnt_imbalance++;    break;
//                        case PUMP_FAULT_MISALIGNMENT: g_sensor.fault_cnt_misalignment++; break;
//                        case PUMP_FAULT_CAVITATION:   g_sensor.fault_cnt_cavitation++;   break;
//                        case PUMP_FAULT_BEARING:      g_sensor.fault_cnt_bearing++;      break;
//                        default: break;
//                    }
//
//                    #define FAULT_STREAK_THRESHOLD  10
//                    #define SUGGESTION_CLEAR_CNT    3
//                    if ((uint8_t)fault == g_sensor.fault_streak_type)
//                        g_sensor.fault_streak_count++;
//                    else {
//                        g_sensor.fault_streak_type = (uint8_t)fault;
//                        g_sensor.fault_streak_count = 1;
//                    }
//                    if (fault != PUMP_FAULT_NONE &&
//                        g_sensor.fault_streak_count >= FAULT_STREAK_THRESHOLD) {
//                        g_sensor.suggestion_fault = (uint8_t)fault;
//                        g_sensor.suggestion_clear_cnt = 0;
//                    }
//                    if (g_sensor.suggestion_fault != PUMP_FAULT_NONE) {
//                        if ((uint8_t)fault != g_sensor.suggestion_fault) {
//                            g_sensor.suggestion_clear_cnt++;
//                            if (g_sensor.suggestion_clear_cnt >= SUGGESTION_CLEAR_CNT) {
//                                g_sensor.suggestion_fault = PUMP_FAULT_NONE;
//                                g_sensor.suggestion_clear_cnt = 0;
//                            }
//                        } else {
//                            g_sensor.suggestion_clear_cnt = 0;
//                        }
//                    }
//                    rt_mutex_release(&g_sensor_mutex);
//
//                    rt_kprintf("[FFT] %s (RPM≈%.0f)\n", fft_fault_name(fault), (double)rpm);
//                    if (fault != PUMP_FAULT_NONE && !g_sensor.vib_alarm)
//                        LOG_I("[FFT] Fault detected below threshold");
//
//                    spi_communicate();
//                    lcd_display_update();
//
//                    /* 无缝重启下一轮采集 */
//                    fft_collecting = 1;
//                    fft_idx = 0;
//                    fft_timer_start();
//                }
//            }
//        }
//        else  /* 读取失败 */
//        {
//            fail_count++;
//            LOG_E("MPU6050 read failed (cnt=%d)", fail_count);
//
//            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
//            g_sensor.sensor_fault |= SENSOR_FAULT_MPU6050;
//            g_sensor.accel.x = g_sensor.accel.y = g_sensor.accel.z = 0;
//            g_sensor.vib_sq_sum = 0;
//            g_sensor.vib_alarm = 0;
//            g_sensor.alarm_reason &= ~ALARM_REASON_VIB;
//            rt_mutex_release(&g_sensor_mutex);
//
//            mpu6050_reinit();
//            try_clear_alarm();
//
//            if (fft_collecting) {
//                fft_collecting = 0;
//                fft_idx = 0;
//                fft_timer_stop();
//                LOG_W("[FFT] Collection aborted due to sensor failure");
//                feed_dog();
//            }
//
//            rt_thread_mdelay(1000);
//        }
//    }
//}

static void vib_monitor_thread_entry(void *parameter)
{
    struct mpu6xxx_3axes accel;
    int fail_count = 0;
    int log_tick  = 0;
    int spi_tick  = 0;        /* SPI+LCD 周期计数器 */
    int alarm_retry_tick = 0;  /* 报警恢复重试计数器（独立于 FFT 状态） */

    /* ── FFT 数据采集缓冲区（静态分配，~12KB，位于 CCM） ── */
    static float32_t fft_buf_x[FFT_SIZE] __attribute__((section(".ccmram")));
    static float32_t fft_buf_y[FFT_SIZE] __attribute__((section(".ccmram")));
    static float32_t fft_buf_z[FFT_SIZE] __attribute__((section(".ccmram")));
    int fft_collecting = 0;   /* 0=正常模式, 1=FFT采集中 */
    int fft_idx = 0;          /* 当前采集索引 */
    int fft_cool_down = 0;    /* FFT 轮间冷却剩余 ms，释放 CPU 给温度/LCD 线程 */



    /* 初始化 CMSIS-DSP FFT 引擎 */
    fft_analysis_init(NULL);   /* NULL → 使用 PUMP_DIAG_CONFIG_DEFAULT */

    /* 初始化 800Hz 硬件采样定时器（替代 mdelay 不精确延时） */
    if (fft_timer_init() != 0) {
        LOG_E("FFT sample timer init failed — spectrum stability degraded");
    }

    while (1)
    {
        /* ═══ 每次循环开始必喂狗，确保看门狗不超时 ═══ */
        feed_dog();

        /* FFT 采集模式：阻塞等待 800Hz 硬件定时器节拍（精确 1.25ms），
         * 替代 rt_thread_mdelay(2) 的不精确延时，消除采样时序抖动 */
        if (fft_collecting) {
            fft_timer_wait(RT_WAITING_FOREVER);
        }

        if (mpu6050_read_data(&accel) == 0)//读取数据成功
        {
            fail_count = 0;//清零失败标志

            /* 读取成功 → 清除 MPU6050 故障标志 */
            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            g_sensor.sensor_fault &= ~SENSOR_FAULT_MPU6050;
            rt_mutex_release(&g_sensor_mutex);

            //计算振动加速度平方和
            int32_t sq = (int32_t)accel.x * accel.x
                       + (int32_t)accel.y * accel.y
                       + (int32_t)accel.z * accel.z;

            int was_alarm_before, was_normal, vib_recovered;
            int should_trigger = 0;
            int in_vib_grace = 0;  /* 解警后振动冷却期内跳过检测 */

            /* 更新共享数据 + 检测报警边沿
             * 同时读取当前阈值（可能已被 LCD 修改） */
            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            uint32_t vib_thr = g_sensor.vib_threshold;
            g_sensor.accel      = accel;
            g_sensor.vib_sq_sum = sq;

            int over_threshold = (sq > (int32_t)vib_thr);

            /* 解警后冷却期：跳过振动报警检测，防止泵重启时的启动浪涌误触发 */
            if (!g_sensor.alarm_active) {
                in_vib_grace = (rt_tick_get() - g_sensor.post_clear_tick
                                < POST_CLEAR_VIB_GRACE_TICKS);
            }

            was_alarm_before = g_sensor.vib_alarm;//读取之前的振动报警位
            was_normal = !g_sensor.vib_alarm && over_threshold && !in_vib_grace;//之前振动没报警并且现在超过阈值（且不在冷却期）
            g_sensor.vib_alarm = over_threshold ? 1 : 0;//置报警位
            vib_recovered = was_alarm_before && !over_threshold;//之前振动报警并且现在没有超过阈值



            //如果是之前没振动报警并且现在超过阈值
            if (was_normal) {
                g_sensor.alarm_reason |= ALARM_REASON_VIB;
                g_sensor.alarm_cnt_vib++;    /* 异常振动报警次数+1 */
                //如果之前没有系统没有处于报警中，就置位全局报警位
                if (!g_sensor.alarm_active) {
                    g_sensor.alarm_active       = 1;
                    g_sensor.alarm_trigger_tick = rt_tick_get();//获取报警时候的时间
                }
                /* 即使 alarm_active 已置位（如 INA219 重试循环已将硬件恢复
                   正常），也必须调用 alarm_start() 确保继电器/蜂鸣器正确反映
                   本次新产生的振动报警 */
                should_trigger = 1;
            }


            //如果之前振动报警并且现在没有超过阈值
            if (vib_recovered) {
                //如果系统不处于报警中或者有其他传感器报警，就清除振动原因的标志位
                if (!g_sensor.alarm_active
                    || g_sensor.temp_alarm || g_sensor.cur_alarm)
                    g_sensor.alarm_reason &= ~ALARM_REASON_VIB;
            }
            rt_mutex_release(&g_sensor_mutex);





            /* 振动报警通过统一的 trigger_alarm() 入口，
               确保继电器/蜂鸣器状态与其他传感器报警一致 */
            if (should_trigger) {
                should_trigger = 0;
                rt_kprintf("[ALARM] Vibration: sq_sum=%ld > threshold=%lu\n",
                           (long)sq, (unsigned long)vib_thr);
                trigger_alarm();
            }


            //如果之前振动报警并且现在没有超过阈值
            if (vib_recovered) {
                LOG_D("Vibration recovered — checking if alarm can be cleared");
                try_clear_alarm();
            }





            /* ── FFT 数据采集（800Hz 突发模式） ── */
            if (fft_collecting) {
#if FFT_TEST_MODE
                /* ★ 仿真测试：注入 25Hz+50Hz 正弦波（幅度已缩至 uint16 安全范围）。
                 * 频谱应显示两个清晰峰值 @ 25Hz 和 50Hz，无截断。
                 * 验证完成后将上面 #define FFT_TEST_MODE 改回 0 重新编译。 */
                {
                    float t = (float)fft_idx / SAMPLE_RATE_HZ;
                    float sig = 80.0f * arm_sin_f32(2.0f * PI * g_fft_test_f1 * t)
                              + 60.0f * arm_sin_f32(2.0f * PI * g_fft_test_f2 * t);
                    fft_buf_x[fft_idx] = sig;
                    fft_buf_y[fft_idx] = sig * 0.8f;
                    fft_buf_z[fft_idx] = sig * 0.5f;
                }
#else
                fft_buf_x[fft_idx] = (float32_t)accel.x;
                fft_buf_y[fft_idx] = (float32_t)accel.y;
                fft_buf_z[fft_idx] = (float32_t)accel.z;
#endif
                fft_idx++;

                if (fft_idx >= FFT_SIZE) {
                    /* 采集完成 → 停止定时器，喂狗后执行 FFT 分析 */
                    fft_collecting = 0;
                    fft_idx = 0;
                    fft_timer_stop();  /* 暂停定时器，FFT 计算期间不产生多余中断 */

                    feed_dog();  /* FFT 计算前喂狗 */

                    /* 去重力直流偏置，防止频谱泄露（防御性调用；
                     * axis_fft() 内部也会去直流，此处显式调用确保 buf 数据本身正确） */
                    remove_dc_offset(fft_buf_x, FFT_SIZE);
                    remove_dc_offset(fft_buf_y, FFT_SIZE);
                    remove_dc_offset(fft_buf_z, FFT_SIZE);

                    float rpm = 0.0f;
                    pump_fault_type_t fault = fft_analyze(
                        fft_buf_x, fft_buf_y, fft_buf_z, FFT_SIZE, &rpm);

                    feed_dog();  /* FFT 计算后喂狗 */

                    /* ── 下采样频谱 → g_sensor（240 bins，适配 LCD 240px 宽度） ── */
                    {
                        const float32_t *src = fft_get_spectrum();
                        uint32_t src_bins = fft_get_spectrum_bins();  /* 512 */

                        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                        for (int i = 0; i < FFT_DISPLAY_BINS; i++) {
                            /* 纯整数左闭右开 [i0, i1)，零重叠零遗漏 */
                            int i0 = (i * (int)src_bins) / FFT_DISPLAY_BINS;
                            int i1 = ((i + 1) * (int)src_bins) / FFT_DISPLAY_BINS;

                            float val = 0.0f;
                            for (int j = i0; j < i1; j++) {
                                if (src[j] > val) val = src[j];
                            }
                            /* 缩放因子 256：将 float32 幅度映射到 uint16 范围，
                             * 避免硬截断导致频谱峰值削顶。
                             * 网页端/LCD 显示时需乘以 256 还原真实幅度。 */
                            val /= 256.0f;
                            if (val > 65535.0f) val = 65535.0f;

                            g_sensor.fft_spectrum[i] = (uint16_t)val;
                        }
                        g_sensor.fft_last_rpm   = rpm;
                        g_sensor.fft_last_fault = (uint8_t)fault;
                        g_sensor.fft_spectrum_fresh = 1;
                        rt_mutex_release(&g_sensor_mutex);
                    }

                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.fault_type = (uint8_t)fault;
                    g_sensor.fft_rpm    = rpm;
                    /* 累加故障发生次数（LCD 右侧显示，正常状态不计） */
                    switch (fault) {
                        case PUMP_FAULT_IMBALANCE:    g_sensor.fault_cnt_imbalance++;    break;
                        case PUMP_FAULT_MISALIGNMENT: g_sensor.fault_cnt_misalignment++; break;
                        case PUMP_FAULT_CAVITATION:   g_sensor.fault_cnt_cavitation++;   break;
                        case PUMP_FAULT_BEARING:      g_sensor.fault_cnt_bearing++;      break;
                        default: break;
                    }
                    /* ── 连续故障跟踪（维修建议的显示/隐藏） ── */
                    #define FAULT_STREAK_THRESHOLD  10    /* 连续 N 次触发建议 */
                    #define SUGGESTION_CLEAR_CNT    3     /* 连续 N 次非该类型清除建议 */

                    /* 更新连续故障 streak */
                    if ((uint8_t)fault == g_sensor.fault_streak_type) {
                        g_sensor.fault_streak_count++;
                    } else {
                        g_sensor.fault_streak_type  = (uint8_t)fault;
                        g_sensor.fault_streak_count = 1;
                    }

                    /* 连续 >= 10 次 → 激活/更新建议 */
                    if (fault != PUMP_FAULT_NONE && fault != PUMP_FAULT_UNAVAILABLE
                        && g_sensor.fault_streak_count >= FAULT_STREAK_THRESHOLD) {
                        g_sensor.suggestion_fault     = (uint8_t)fault;
                        g_sensor.suggestion_clear_cnt = 0;
                    }

                    /* 建议已激活时，检查是否连续 3 次未检测到该类型 → 清除 */
                    if (g_sensor.suggestion_fault != PUMP_FAULT_NONE) {
                        if ((uint8_t)fault != g_sensor.suggestion_fault) {
                            g_sensor.suggestion_clear_cnt++;
                            if (g_sensor.suggestion_clear_cnt >= SUGGESTION_CLEAR_CNT) {
                                g_sensor.suggestion_fault     = PUMP_FAULT_NONE;
                                g_sensor.suggestion_clear_cnt = 0;
                            }
                        } else {
                            g_sensor.suggestion_clear_cnt = 0;  /* 再次检测到，重置清除计数 */
                        }
                    }
                    rt_mutex_release(&g_sensor_mutex);

                    rt_kprintf("[FFT] Analysis complete: %s (RPM≈%.0f)\n",
                               fft_fault_name(fault), (double)rpm);

                    /* 若诊断出故障且未触发振动报警，记录但不强制触发
                       （故障诊断是预警性质，不影响现有阈值报警逻辑） */
                    if (fault != PUMP_FAULT_NONE && !g_sensor.vib_alarm) {
                        LOG_I("[FFT] Fault detected but below alarm threshold — "
                              "pre-warning only");
                    }

                    /* FFT 完成后立即做一次 SPI+LCD 更新，让外界看到最新诊断结果 */
                    spi_communicate();
                    lcd_display_update();
                    spi_tick = 0;  /* 重置计数器 */

                    /* 进入冷却期：停止 800Hz 定时器，释放 CPU 给温度/LCD/SPI 线程。
                     * DS18B20 OneWire 时序对抢占敏感，800Hz ISR 会破坏读数；
                     * LVGL 显示线程需要稳定刷新周期。冷却期内 vib_mon 回退到
                     * 50Hz mdelay(20) 慢速模式，无 TIM3 ISR 干扰。 */
                    fft_collecting = 0;
                    fft_cool_down  = FFT_COOL_DOWN_MS;
                }
            }

            /* 降频日志：每 500ms 打印一次 */
            if (++log_tick >= 25) {
                log_tick = 0;
                LOG_D("VIB: x=%6d y=%6d z=%6d sq=%10d alarm=%d%s",
                      accel.x, accel.y, accel.z, sq, over_threshold,
                      fft_collecting ? " [FFT]" : "");
            }

            /* 每 ~200ms 做一次 SPI 通信 + LCD 更新。
             * 关键修复：FFT 采集期间跳过 SPI+LCD，避免 800Hz 采样率下
             * SPI 风暴和互斥锁争用。但报警恢复重试继续运行。 */
            if (!fft_collecting) {
                if (++spi_tick >= VIB_SPI_LCD_INTERVAL) {
                    spi_tick = 0;
                    spi_communicate();
                    lcd_display_update();
                }
            }

            /* 报警恢复电平重试：独立于 FFT 采集状态，持续运行。
             * vib_recovered 是边沿触发（仅一次），若 ALARM_MIN_HOLD_TICKS
             * 未到导致 try_clear_alarm 失败，此路径确保后续重试不会因
             * 连续 FFT 模式（fft_collecting 始终为 1）而被跳过。
             * 条件：振动不超标 + 报警活跃 + vib_alarm 已被清除 */
            if (++alarm_retry_tick >= VIB_SPI_LCD_INTERVAL) {
                alarm_retry_tick = 0;
                if (!over_threshold) {
                    int active, vib_ok;
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    active = g_sensor.alarm_active;
                    vib_ok = !g_sensor.vib_alarm;
                    rt_mutex_release(&g_sensor_mutex);
                    if (active && vib_ok) {
                        try_clear_alarm();
                    }
                }
            }

            /* ── FFT 采集：冷却期结束后自动启动下一轮 ── */
            if (!fft_collecting) {
                if (fft_cool_down > 0) {
                    /* 冷却中不做任何事，由底部 mdelay(20) 消耗冷却时间 */
                } else {
                    fft_collecting = 1;
                    fft_idx = 0;
                    fft_timer_start();  /* 启动 800Hz 精确采样定时器 */
                    LOG_I("[FFT] Starting %dHz burst collection (%d samples, %.2fs)...",
                          (int)SAMPLE_RATE_HZ, FFT_SIZE, (double)FFT_COLLECT_MS / 1000.0);
                }
            }
        }
        else
        {
            /* 读失败计数 + 退避 */
            fail_count++;
            LOG_E("MPU6050 read failed (cnt=%d) — reinitializing", fail_count);



                  /* 只设故障标志，不清 vib_alarm、不调 try_clear_alarm()：
                   * 报警活跃期间的偶发读错曾走"清标志→解警→下轮重触发"
                   * 路径，造成继电器/LED/蜂鸣器同步瞬断（同温度线程故障
                   * 路径的修复）。故障期间报警保持是安全方向，解警只走
                   * 振动确认恢复或用户按"开启"。 */
                  rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                            g_sensor.sensor_fault |= SENSOR_FAULT_MPU6050;
                            g_sensor.accel.x      = 0;
                            g_sensor.accel.y      = 0;
                            g_sensor.accel.z      = 0;
                            g_sensor.vib_sq_sum   = 0;
                  rt_mutex_release(&g_sensor_mutex);

                  mpu6050_reinit();

            /* 传感器故障时中止 FFT 采集、停止定时器并喂狗 */
            if (fft_collecting) {
                fft_collecting = 0;
                fft_idx = 0;
                fft_timer_stop();
                LOG_W("[FFT] Collection aborted due to sensor failure");
                feed_dog();
            }
        }

        /* ── 延时：FFT 采集时由硬件定时器控制节拍（循环顶部 fft_timer_wait），
         *      此处仅非采集模式使用 mdelay ── */
        if (!fft_collecting) {
            /* FFT 轮间冷却倒计时：每 20ms 递减，3s 内释放 CPU 给温度/LCD 线程 */
            if (fft_cool_down > 0) {
                fft_cool_down -= VIB_SAMPLE_PERIOD_MS;
                if (fft_cool_down < 0) fft_cool_down = 0;
            }
            if (fail_count > 0) {
                rt_thread_mdelay(1000);  /* 退避：1000ms 间隔，降低 CPU 占用 */
            } else {
                rt_thread_mdelay(VIB_SAMPLE_PERIOD_MS);
            }
        }
    }
}


/* ==================== INA219 电参数监测线程（新） ==================== */
/*
 * 独立线程，周期 500ms。职责：
 *   1. 读取 INA219 电压/电流/功率 → 存 g_sensor + 串口打印
 *   2. 空转检测与重试循环状态机
 *   3. SPI 通信 + LCD 更新
 *
 * 空转重试循环：
 *   - 正常运行：电流 ≤ 阈值 → 触发报警，设 restart_delay
 *   - 报警中等待：递减 restart_delay（停泵 3s）
 *   - 重启测试：restart_delay==0 → 检查无其他传感器报警后，临时重启水泵，设 grace 冷却期
 *   - 冷却检测：grace 内电流仍低 → 重新报警并重置倒计时
 *              grace 结束且电流正常 → 清除 cur_alarm，try_clear_alarm()
 *   - 若振动/温度报警激活中 → 跳过本次重启测试，重置倒计时等待
 */
static void ina219_monitor_thread_entry(void *parameter)
{
    int ina219_was_fault = 0;   /* 记录上一周期是否 I2C 故障，用于掉电后重新校准 */
    static int phys_imp_count  = 0;    /* 物理不可能性连续计数（电路闭合但电流≈0） */
    static int ina219_healthy  = 0;    /* INA219 芯片健康标志：CAL有效 + I2C正常 + 非物理不可能 */
    while (1)
    {
        feed_dog();
        ina219_healthy = 0;  /* 每周期复位，仅在全部检查通过后才置 1 */

        /* ── 1. 读取 INA219 ── */
        float voltage = ina219_get_bus_voltage(&g_ina219_dev);
        float current = ina219_get_current(&g_ina219_dev);
        float power   = ina219_get_power(&g_ina219_dev);

        /* ── 1.5 读取分流电压 — 电流的硬件真实值（不依赖 CAL） ──
         * INA219 CURRENT 寄存器 = ShuntVoltage × CAL / 4096，当 CAL 被继电器
         * 瞬态归零或 I2C 数据污染使 CURRENT 读到 0 时，分流电压寄存器 (0x01)
         * 不受影响——它是 ADC 直读值，永远可信。
         * 交叉验证逻辑见下方，这是根治"周期性归零"的核心。 */
        float shunt_voltage = ina219_get_shunt_voltage(&g_ina219_dev);
        int shunt_ok = (shunt_voltage > -0.5f);  /* -1.0f = I2C 读失败 */
        float shunt_current_val = shunt_ok ? (shunt_voltage / 0.1f) : -1.0f;
        int shunt_ma = shunt_ok
            ? (int)((shunt_voltage < 0 ? -shunt_voltage : shunt_voltage) / 0.1f * 1000 + 0.5f)
            : 0;

        int cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);

        /* 交叉验证：分流显示有电流(>50mA) 但 CURRENT 寄存器≈0(≤10mA)
         * → INA219 计算链路断开（CAL=0 或 I2C 读污染），CURRENT 不可信 */
        int xcheck_fail = shunt_ok && (shunt_ma > 50) && (cur_ma <= 10);

        /* 检测 I2C 通信是否全部失败（全部返回 -1.0f 表示 I2C 传输错误） */
        int i2c_all_fail = (voltage < -0.5f || current < -0.5f || power < -0.5f);

        if (i2c_all_fail) {
            /* ── I2C 故障：立即重新初始化，不更新脏数据，跳过状态机 ── */
            ina219_was_fault = 1;
            LOG_E("INA219 I2C failure — reinitializing");
            ina219_init(&g_ina219_dev, INA219_I2C_BUS_NAME, INA219_ADDR);

            /* 只设故障标志，不清 cur_alarm、不调 try_clear_alarm()：
             * 故障期间报警保持（同温度/振动线程故障路径的修复），
             * 解警只走电流确认恢复或用户按"开启"。 */
            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            g_sensor.sensor_fault |= SENSOR_FAULT_INA219;
            rt_mutex_release(&g_sensor_mutex);

            /* 故障时仍做 SPI+LCD 更新（让网页/LCD 显示 INA219 异常） */
            spi_communicate();
            lcd_display_update();
            rt_thread_mdelay(INA_SAMPLE_PERIOD_MS);
            continue;
        }

        /* ── 交叉验证恢复（代替原来的 CAL 寄存器检查） ──
         * 若分流电压显示有电流 (>50mA) 但 CURRENT 寄存器 ≈ 0 (≤10mA)，
         * 说明 INA219 计算链路断开——可能是 CAL 归零、I2C 读污染、或
         * TI E2E 确认的高速 I2C 时序问题。强制重新初始化并回读验证。 */
        if (xcheck_fail) {
            rt_kprintf("[INA219] CROSS-CHECK FAIL: shunt=%dmA CURRENT=%dmA"
                       " -> force reinit\n", shunt_ma, cur_ma);
            ina219_init(&g_ina219_dev, INA219_I2C_BUS_NAME, INA219_ADDR);
            rt_thread_mdelay(100);  /* 等 ADC 完成首个转换周期（128样本平均=68ms，取100ms留余量） */

            /* 重读全部寄存器（含分流电压） */
            voltage       = ina219_get_bus_voltage(&g_ina219_dev);
            current       = ina219_get_current(&g_ina219_dev);
            power         = ina219_get_power(&g_ina219_dev);
            shunt_voltage = ina219_get_shunt_voltage(&g_ina219_dev);

            shunt_ok = (shunt_voltage > -0.5f);
            shunt_current_val = shunt_ok ? (shunt_voltage / 0.1f) : -1.0f;
            shunt_ma = shunt_ok
                ? (int)((shunt_voltage < 0 ? -shunt_voltage : shunt_voltage) / 0.1f * 1000 + 0.5f)
                : 0;
            cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
            xcheck_fail = shunt_ok && (shunt_ma > 50) && (cur_ma <= 10);

            if (xcheck_fail) {
                /* reinit 后交叉验证仍失败 — 分流≈0 且 CURRENT≈0 是一致的，
                 * 泵可能真的被继电器断开了（报警中），分流≈0 是真实测量。
                 * 不跳过本周期，让下游报警状态机用可信电流正常决策。 */
                rt_kprintf("[INA219] xcheck still failing after reinit"
                           " (shunt=%dmA CURRENT=%dmA)"
                           " - pump may genuinely be off\n", shunt_ma, cur_ma);
            }
        }

        /* ── 确定可信电流 ──
         * 优先级：若两者一致（都正常或都低），用 CURRENT 寄存器
         *   （有内部硬件平均，噪声更低，适合显示）；
         * 若交叉验证失败（分流有电流但 CURRENT≈0），用分流电压计算值；
         * 若分流电压读取失败，退回 CURRENT 寄存器。 */
        float trusted_current;
        int   trusted_ma;
        if (xcheck_fail && shunt_ok) {
            trusted_current = shunt_current_val;
            trusted_ma      = shunt_ma;
        } else {
            trusted_current = current;
            trusted_ma      = cur_ma;
        }

        /* ── 物理不可能性检测（二次防线） ──
         * 电路闭合（继电器吸合、泵应通电）时，分流电压 + CURRENT 都 ≈ 0
         * 是物理上不可能的——泵至少消耗几十 mA。连续 2 次确认后强制重初始化。
         *
         * 注意：若交叉验证已失败（CURRENT=0 但 shunt>0），不进入此分支——
         * 上方 xcheck_fail 恢复已处理，trusted_ma 会用 shunt 值正确反映电流。 */
        {
            int circuit_closed = 0;
            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            circuit_closed = !g_sensor.alarm_active
                             || (g_sensor.cur_alarm && g_sensor.grace > 0);
            rt_mutex_release(&g_sensor_mutex);

            if (circuit_closed && !xcheck_fail && trusted_ma <= 10) {
                if (++phys_imp_count >= 2) {
                    phys_imp_count = 0;
                    rt_kprintf("[INA219] PHYSICS: both shunt & CURRENT ~0mA"
                               " while circuit closed. Force reinit.\n");
                    ina219_init(&g_ina219_dev, INA219_I2C_BUS_NAME, INA219_ADDR);
                    rt_thread_mdelay(100);  /* 等 ADC 完成首个转换（128样本平均=68ms→100ms留余量） */

                    /* 重读全部寄存器（含分流电压） */
                    voltage       = ina219_get_bus_voltage(&g_ina219_dev);
                    current       = ina219_get_current(&g_ina219_dev);
                    power         = ina219_get_power(&g_ina219_dev);
                    shunt_voltage = ina219_get_shunt_voltage(&g_ina219_dev);

                    shunt_ok = (shunt_voltage > -0.5f);
                    shunt_current_val = shunt_ok ? (shunt_voltage / 0.1f) : -1.0f;
                    shunt_ma = shunt_ok
                        ? (int)((shunt_voltage < 0 ? -shunt_voltage : shunt_voltage) / 0.1f * 1000 + 0.5f)
                        : 0;
                    cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
                    xcheck_fail = shunt_ok && (shunt_ma > 50) && (cur_ma <= 10);

                    /* 更新可信电流 */
                    if (xcheck_fail && shunt_ok) {
                        trusted_current = shunt_current_val;
                        trusted_ma      = shunt_ma;
                    } else {
                        trusted_current = current;
                        trusted_ma      = cur_ma;
                    }
                }
            } else {
                phys_imp_count = 0;
            }
        }

        /* ── I2C 恢复后重新校准：芯片可能掉过电，CAL 寄存器已丢失 ── */
        if (ina219_was_fault) {
            rt_kprintf("INA219: I2C recovered — reprogramming calibration\n");
            if (ina219_init(&g_ina219_dev, INA219_I2C_BUS_NAME, INA219_ADDR) == RT_EOK) {
                ina219_was_fault = 0;
                rt_thread_mdelay(100);  /* 等 ADC 完成首个转换（128样本平均=68ms→100ms留余量） */

                /* 重读全部寄存器（含分流电压） */
                voltage       = ina219_get_bus_voltage(&g_ina219_dev);
                current       = ina219_get_current(&g_ina219_dev);
                power         = ina219_get_power(&g_ina219_dev);
                shunt_voltage = ina219_get_shunt_voltage(&g_ina219_dev);

                if (voltage < -0.5f || current < -0.5f || power < -0.5f) {
                    LOG_E("INA219 read failed after I2C recovery reinit");
                    /* 只设故障标志，报警保持（同其他故障路径的修复） */
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.sensor_fault |= SENSOR_FAULT_INA219;
                    rt_mutex_release(&g_sensor_mutex);
                    spi_communicate();
                    lcd_display_update();
                    rt_thread_mdelay(INA_SAMPLE_PERIOD_MS);
                    continue;
                }

                shunt_ok = (shunt_voltage > -0.5f);
                shunt_current_val = shunt_ok ? (shunt_voltage / 0.1f) : -1.0f;
                shunt_ma = shunt_ok
                    ? (int)((shunt_voltage < 0 ? -shunt_voltage : shunt_voltage) / 0.1f * 1000 + 0.5f)
                    : 0;
                cur_ma = (int)((current < 0 ? -current : current) * 1000 + 0.5f);
                xcheck_fail = shunt_ok && (shunt_ma > 50) && (cur_ma <= 10);

                if (xcheck_fail && shunt_ok) {
                    trusted_current = shunt_current_val;
                    trusted_ma      = shunt_ma;
                } else {
                    trusted_current = current;
                    trusted_ma      = cur_ma;
                }
            } else {
                LOG_E("INA219 reinit failed after I2C recovery");
                /* 只设故障标志，报警保持（同其他故障路径的修复） */
                rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                g_sensor.sensor_fault |= SENSOR_FAULT_INA219;
                rt_mutex_release(&g_sensor_mutex);
                spi_communicate();
                lcd_display_update();
                rt_thread_mdelay(INA_SAMPLE_PERIOD_MS);
                continue;
            }
        }

        /* ── 读取成功 → 清除 INA219 故障标志，写入可信电流 ── */
        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
        g_sensor.sensor_fault &= ~SENSOR_FAULT_INA219;
        g_sensor.bus_voltage = voltage;
        g_sensor.current     = trusted_current;  /* 用可信电流（分流验证后） */
        g_sensor.power       = power;
        rt_mutex_release(&g_sensor_mutex);

        /* 交叉验证通过（或已用分流值修正）→ 电流读数可信，可用于空转检测 */
        ina219_healthy = 1;

        /* ── 2. 串口打印电参数 ── */
        {
            float vals[3] = {voltage, trusted_current, power};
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

        /* ── 3. 空转检测与重试循环状态机 ──
         * trusted_ma 由上方的分流电压交叉验证计算，是报警决策的可信电流值。 */
        {
            int alarm_active, cur_alarm, vib, temp;
            int restart_delay, grace, user_stop;
            int16_t cur_thr;
            rt_tick_t post_clear_tick;

            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            alarm_active    = g_sensor.alarm_active;
            cur_alarm       = g_sensor.cur_alarm;
            vib             = g_sensor.vib_alarm;
            temp            = g_sensor.temp_alarm;
            restart_delay   = g_sensor.restart_delay;
            grace           = g_sensor.grace;
            cur_thr         = g_sensor.cur_threshold;
            user_stop       = g_sensor.user_stop_request;
            post_clear_tick = g_sensor.post_clear_tick;
            rt_mutex_release(&g_sensor_mutex);

            /* 解警后保护期：水泵刚重启，电流需时间爬升到正常水平。
               保护期内跳过空转检测，给泵充分的电流爬升时间 */
            int in_post_clear_grace =
                (rt_tick_get() - post_clear_tick < POST_CLEAR_GRACE_TICKS);

            if (!alarm_active)
            {
                /* ═══ 状态 A：正常运行 — 边沿检测空转 ═══ */
                /* 仅当无振/温报警、无冷却、无用户停止、不在解警后保护期时才允许检测空转 */
                int can_trigger = !vib && !temp && (grace == 0) && !user_stop
                                  && !in_post_clear_grace
                                  && ina219_healthy;  /* INA219 已验证健康，电流读数可信 */

                if (!cur_alarm && (trusted_ma <= cur_thr) && can_trigger) {
                    /* 原子操作：在同一个锁内设置 alarm_reason、alarm_active、
                       alarm_trigger_tick，消除与 vib/temp 线程的竞态窗口 */
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    if (!g_sensor.alarm_active) {
                        g_sensor.cur_alarm          = 1;
                        g_sensor.alarm_reason      |= ALARM_REASON_CUR;
                        g_sensor.fault_cnt_dryrun++;   /* 空转次数（电流低报警） */
                        g_sensor.alarm_active       = 1;
                        g_sensor.alarm_trigger_tick = rt_tick_get();
                        g_sensor.restart_delay      = RESTART_DELAY_CYCLES;
                        rt_mutex_release(&g_sensor_mutex);

                        rt_kprintf("[ALARM] Current: %d mA <= threshold=%d mA (dry-run detected)\n",
                                   trusted_ma, (int)cur_thr);
                        rt_kprintf("[ALARM] >>> ALARM ON <<<\n");
                        alarm_start();
                    } else {
                        /* 其他传感器已抢先触发报警，放弃本次空转判定 */
                        rt_mutex_release(&g_sensor_mutex);
                        LOG_D("Dry-run check skipped: alarm already active (reason=0x%02X)",
                              g_sensor.alarm_reason);
                    }
                }
                /* 电流正常时确保 cur_alarm 清零 */
                if (!(trusted_ma <= cur_thr)) {
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.cur_alarm = 0;
                    if (!g_sensor.alarm_active
                        || g_sensor.vib_alarm || g_sensor.temp_alarm)
                        g_sensor.alarm_reason &= ~ALARM_REASON_CUR;
                    rt_mutex_release(&g_sensor_mutex);
                }
            }
            else if (cur_alarm)
            {
                /* ═══ 报警中 且 当前报警是我（空转）引起的 ═══
                 * 若用户已主动停止（LCD/网页），中止重试循环，
                 * 清除 cur_alarm 标志，让报警依赖 user_stop_request 保持。 */
                if (user_stop) {
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.cur_alarm      = 0;
                    g_sensor.restart_delay  = 0;
                    g_sensor.grace          = 0;
                    g_sensor.alarm_reason  &= ~ALARM_REASON_CUR;
                    rt_mutex_release(&g_sensor_mutex);
                    rt_kprintf("[ALARM] Dry-run retry aborted by user stop\n");
                }
                else if (restart_delay > 0)
                {
                    /* ── 状态 B：等待重试（停泵 3s 倒计时） ── */
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.restart_delay--;
                    rt_mutex_release(&g_sensor_mutex);
                }
                else if (grace > 0)
                {
                    /* ── 状态 D：冷却期检测 ──
                     * 冷却期内正常检测电流、更新 cur_alarm（供 LCD 显示），
                     * 但不触发空转报警。冷却期结束才做最终判定。 */
                    int grace_ended;
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.grace--;
                    grace_ended = (g_sensor.grace == 0);

                    /* 冷却期内更新 cur_alarm，LCD 可实时看到电流爬升 */
                    if (trusted_ma <= cur_thr) {
                        g_sensor.cur_alarm = 1;
                        g_sensor.alarm_reason |= ALARM_REASON_CUR;
                    } else {
                        g_sensor.cur_alarm = 0;
                        if (!g_sensor.alarm_active
                            || g_sensor.vib_alarm || g_sensor.temp_alarm)
                            g_sensor.alarm_reason &= ~ALARM_REASON_CUR;
                    }
                    rt_mutex_release(&g_sensor_mutex);

                    if (grace_ended) {
                        if (trusted_ma <= cur_thr) {
                            /* 冷却期结束电流仍低 → 真·空转，重新报警 */
                            rt_kprintf("[ALARM] Dry-run persists after grace"
                                       " (cur=%dmA thr=%dmA) — re-alarming\n",
                                       trusted_ma, (int)cur_thr);
                            alarm_start();
                            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                            g_sensor.restart_delay = RESTART_DELAY_CYCLES;
                            g_sensor.grace         = 0;
                            rt_mutex_release(&g_sensor_mutex);
                        } else {
                            /* 冷却期结束电流正常 → 空转恢复 */
                            rt_kprintf("[ALARM] Current recovered after grace: %d mA\n",
                                       trusted_ma);
                            /* cur_alarm 和 alarm_reason 已在上面更新过 */
                            try_clear_alarm();
                        }
                    }
                }
                else
                {
                    /* ── 状态 C：restart_delay==0 && grace==0 → 重启测试 ── */
                    int other_alarm;
                    int vib_flag, temp_flag, temp_unsafe;
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    vib_flag   = g_sensor.vib_alarm;
                    temp_flag  = g_sensor.temp_alarm;
                    /* 温度未通过消抖但已超阈值时也禁止重试，防止温度报警解除前误开泵 */
                    temp_unsafe = (g_sensor.temp_raw >= g_sensor.temp_threshold)
                                  && !(g_sensor.sensor_fault & SENSOR_FAULT_DS18B20);
                    other_alarm = vib_flag || temp_flag || temp_unsafe;
                    rt_mutex_release(&g_sensor_mutex);

                    if (other_alarm) {
                        rt_kprintf("[ALARM] Dry-run retry skipped: "
                                   "other alarm active (vib=%d, temp=%d, temp_unsafe=%d)\n",
                                   vib_flag, temp_flag, temp_unsafe);
                        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                        g_sensor.restart_delay = RESTART_DELAY_CYCLES;
                        rt_mutex_release(&g_sensor_mutex);
                    } else {
                        rt_kprintf("[ALARM] Restarting pump for dry-run test...\n");
                        alarm_stop();

                        rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                        g_sensor.grace = RESTART_GRACE_CYCLES;
                        rt_mutex_release(&g_sensor_mutex);
                    }
                }
            }
            else
            {
                /* ═══ 报警中 但不是我引起的（振动或温度报警） ═══ */
                /* 电流恢复时清除 cur_alarm 标志 */
                if (!(trusted_ma <= cur_thr)) {
                    rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                    g_sensor.cur_alarm = 0;
                    if (!g_sensor.alarm_active
                        || g_sensor.vib_alarm || g_sensor.temp_alarm)
                        g_sensor.alarm_reason &= ~ALARM_REASON_CUR;
                    rt_mutex_release(&g_sensor_mutex);
                }
            }
        }

        /* ── 4. SPI 通信 + LCD 更新（每次循环都执行） ── */
        spi_communicate();
        lcd_display_update();

        rt_thread_mdelay(INA_SAMPLE_PERIOD_MS);
    }
}

/* ==================== 温度监测线程 ==================== */
/*
 * DS18B20 OneWire 忙等隔离在低优先级独立线程。周期 1s。
 *
 * 数据校验（两级过滤）：
 *   一级 — 物理量程检查（-55°C ~ +125°C）
 *   二级 — 变化率检查（1s 内不超过 10°C）
 *
 * 报警逻辑：
 *   - 温度超标 ≥2 次连续 → 触发报警（消抖）
 *   - 温度正常 ≥3 次连续 → 清除 temp_alarm + try_clear_alarm()
 *   - 每次循环末尾做 SPI 通信 + LCD 更新
 */
static void temp_monitor_thread_entry(void *parameter)
{
    int32_t last_valid_temp = 250;  /* 初始默认 25.0°C */
    int32_t temp;
    int suspicious_count = 0;       /* 二级过滤：变化率异常连续计数 */
    int temp_fail_count = 0;        /* 连续读取失败计数（≥TEMP_FAIL_CONFIRM 才判真故障） */

    /* 三级消抖：防止毛刺触发/过早解除报警 */
    int temp_high_count = 0;        /* 连续超标计数（≥2 才触发） */
    int temp_ok_count   = 0;        /* 连续正常计数（≥2 才解除，DS18B20 实时读取后无需过长迟滞） */

    while (1)
    {
        feed_dog();
        temp = ds18b20_read_temperature();
        feed_dog();

        /* ── 一级过滤：超出 DS18B20 物理量程或上电默认值 85°C → 读取失败 ──
         * DS18B20 上电默认值为 85.0°C (0x0550)，在转换未完成或
         * OneWire 时序被破坏时可能返回此值，必须过滤。 */
        if (temp < -550 || temp > 1250 || temp == 850) {
            temp_fail_count++;
            LOG_W("DS18B20 bad reading: %d.%d C (fail %d/%d) — reinitializing",
                  temp / 10, (temp < 0 ? -temp : temp) % 10,
                  temp_fail_count, TEMP_FAIL_CONFIRM);

            /* 每次失败立即重新初始化（OneWire 自带总线复位） */
            ds18b20_reinit();

            /* 连续失败 ≥ TEMP_FAIL_CONFIRM 才判真故障（偶发读错不报故障） */
            if (temp_fail_count >= TEMP_FAIL_CONFIRM) {
                /* 只设故障标志，不清 temp_alarm、不调 try_clear_alarm()：
                 * 温度报警活跃期间的偶发读错（OneWire 被高优先级线程抢占）
                 * 曾走"清标志→解警→下轮重触发"路径，造成继电器/LED/蜂鸣器
                 * 同步瞬断（≤1s 咔哒）。故障期间报警保持是安全方向，
                 * 解警只走温度确认恢复（≥2 次正常）或用户按"开启"。 */
                rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
                g_sensor.sensor_fault |= SENSOR_FAULT_DS18B20;
                g_sensor.temp_raw   = 0;
                rt_mutex_release(&g_sensor_mutex);
            }

            temp = last_valid_temp;  /* 保持上一次有效值用于后续判断 */
        }
        /* ── 读成功 → 清除故障标志，二级过滤 ── */
        else {
            temp_fail_count = 0;

            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);
            g_sensor.sensor_fault &= ~SENSOR_FAULT_DS18B20;
            rt_mutex_release(&g_sensor_mutex);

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

        /* 串口打印温度 */
        {
            int sign = (temp < 0) ? -1 : 1;
            int32_t abs_temp = temp * sign;
            rt_kprintf("DS18B20 Temp: %s%d.%d C\n",
                       sign < 0 ? "-" : "", abs_temp / 10, abs_temp % 10);
        }

        /* ── 三级消抖 + 报警边沿检测 + 恢复解除 ── */
        {
            int was_normal = 0;  /* 本次是否从正常→报警的边沿 */
            int temp_recovered = 0;

            rt_mutex_take(&g_sensor_mutex, RT_WAITING_FOREVER);

            /* 传感器故障时跳过报警评估：防止故障期间 temp_raw=0
             * 经消抖后错误地清除温度报警。报警保持，仅用户主动启泵解警。 */
            int32_t temp_thr = g_sensor.temp_threshold;
            if (!(g_sensor.sensor_fault & SENSOR_FAULT_DS18B20)) {
                g_sensor.temp_raw = temp;

                if (temp >= temp_thr) {
                    /* 温度超标：连续计数消抖（≥2 次才触发） */
                    temp_ok_count = 0;
                    temp_high_count++;
                    if (temp_high_count >= 2 && !g_sensor.temp_alarm) {
                        g_sensor.temp_alarm = 1;
                        g_sensor.alarm_reason |= ALARM_REASON_TEMP;
                        g_sensor.alarm_cnt_temp++;   /* 温度过高报警次数+1 */
                        was_normal = 1;
                        LOG_D("Temp debounce: %d consecutive high samples -> ALARM", temp_high_count);
                    }
                } else {
                    /* 温度正常：连续计数迟滞（≥2 次才解除） */
                    temp_high_count = 0;
                    temp_ok_count++;
                    if (temp_ok_count >= 2) {
                        if (g_sensor.temp_alarm) {
                            g_sensor.temp_alarm = 0;
                            /* 仅当报警未活跃或仍有其他传感器报警时才清除 TEMP 位，
                               防止最后一个恢复的传感器在报警保持窗口内清零
                               alarm_reason，导致联网端停机原因显示丢失 */
                            if (!g_sensor.alarm_active
                                || g_sensor.vib_alarm || g_sensor.cur_alarm)
                                g_sensor.alarm_reason &= ~ALARM_REASON_TEMP;
                            temp_recovered = 1;
                            LOG_D("Temp hysteresis: %d consecutive ok samples -> clear", temp_ok_count);
                        }
                    }
                }
            }
            /* else: 传感器故障，保持 temp_raw=0（已在故障处理中设置），
             *       was_normal/temp_recovered 均为 0，不触发也不解除报警 */

            rt_mutex_release(&g_sensor_mutex);

            if (was_normal) {
                int sign = (temp < 0) ? -1 : 1;
                int32_t abs_t = temp * sign;
                int32_t abs_thr = (temp_thr < 0) ? -temp_thr : temp_thr;
                rt_kprintf("[ALARM] Temperature: %s%d.%d C >= threshold=%ld.%ld C\n",
                           sign < 0 ? "-" : "", (int)(abs_t / 10), (int)(abs_t % 10),
                           (long)(abs_thr / 10), (long)(abs_thr % 10));
                trigger_alarm();
            }

            if (temp_recovered) {
                LOG_D("Temperature recovered — checking if alarm can be cleared");
                try_clear_alarm();
            }
        }

        /* ── SPI 通信 + LCD 更新（每次循环都执行） ── */
        spi_communicate();
        lcd_display_update();

        rt_thread_mdelay(TEMP_SAMPLE_PERIOD_MS);
    }
}

/* ==================== 系统硬件初始化 ==================== */
static int system_hw_init(void)
{
    rt_err_t ret;

    /* 喂狗：覆盖 RT-Thread 组件初始化（LVGL/传感器框架等）消耗的时间 */
    feed_dog();

    /* 1. 报警系统初始化（蜂鸣器 PWM + LED + 继电器） */
    LOG_I("--- Init Alarm System ---");
    alarm_init();
    feed_dog();  /* 蜂鸣器 PWM 初始化可能耗时 */

    /* 2. MPU6050 加速度传感器初始化（内部循环重试直到成功） */
    LOG_I("--- Init MPU6050 ---");
    mpu6050_init();
    feed_dog();  /* I2C 总线扫描可能耗时 */

    /* 3. INA219 电压/电流监测初始化 */
    LOG_I("--- Init INA219 ---");
    ret = ina219_init(&g_ina219_dev, INA219_I2C_BUS_NAME, INA219_ADDR);
    if (ret != RT_EOK) {
        LOG_E("INA219 init failed, ret=%d", ret);
        g_sensor.sensor_fault |= SENSOR_FAULT_INA219;
    }
    feed_dog();  /* I2C 通信可能耗时 */

    /* 4. SPI 通信初始化（与从机控制器的全双工链路） */
    LOG_I("--- Init SPI Sender ---");
    if (spi_sender_init() != RT_EOK) {
        LOG_E("SPI sender init failed!");
    }
    feed_dog();  /* SPI 外设初始化可能耗时 */

    /* 5. ILI9341 LCD 显示屏初始化（内含 150ms+ 延迟，提前喂狗） */
    feed_dog();
    LOG_I("--- Init LCD ---");
    if (spi_lcd_init(0) != RT_EOK) {
        LOG_E("LCD init failed!");
    } else {
        LCD_Clear(BLUE);
    }

    /* 6. 传感器共享数据互斥锁初始化 */
    if (rt_mutex_init(&g_sensor_mutex, "sensor_mtx", RT_IPC_FLAG_FIFO) != RT_EOK) {
        LOG_E("Sensor mutex init failed!");
        return -RT_ERROR;
    }

    /* 7. SPI 通信互斥锁初始化 */
    if (rt_mutex_init(&g_spi_mutex, "spi_mtx", RT_IPC_FLAG_FIFO) != RT_EOK) {
        LOG_E("SPI mutex init failed!");
        return -RT_ERROR;
    }

    /* 8. 初始化阈值默认值（来自宏定义） */
    g_sensor.vib_threshold  = VIB_ALARM_THRESHOLD;
    g_sensor.cur_threshold  = CUR_ALARM_THRESHOLD;
    g_sensor.temp_threshold = TEMP_ALARM_THRESHOLD;
    g_sensor.threshold_modified = 0;
    /* 远程命令边沿基准初始为空闲值，防止零初始化(0x00)吞掉上电后的首条停止脉冲 */
    g_sensor.last_recv_cmd  = REMOTE_CMD_IDLE;
    LOG_I("Threshold defaults: vib=%lu, cur=%d mA, temp=%ld (0.1°C)",
          (unsigned long)g_sensor.vib_threshold,
          (int)g_sensor.cur_threshold,
          (long)g_sensor.temp_threshold);

    /* 9. 初始化 FFT 配置默认值 — 直接从 PUMP_DIAG_CONFIG_DEFAULT 派生（单一数据源），
     * 编码倍率见 spi_sender.h。以后调整默认诊断参数只需改 fft_analysis.h 一处。 */
    {
        const pump_diag_config_t d = PUMP_DIAG_CONFIG_DEFAULT;
        g_sensor.fft_rpm_1x_min_hz               = (uint16_t)(d.rpm_1x_min_hz * 10.0f + 0.5f);
        g_sensor.fft_rpm_1x_max_hz               = (uint16_t)(d.rpm_1x_max_hz * 10.0f + 0.5f);
        g_sensor.fft_config_modified             = 0;
        g_sensor.fft_cavitation_hf_ratio         = (uint16_t)(d.cavitation_hf_ratio * 1000.0f + 0.5f);
        g_sensor.fft_misalignment_2x1x_ratio     = (uint16_t)(d.misalignment_2x1x_ratio * 100.0f + 0.5f);
        g_sensor.fft_imbalance_2x1x_max          = (uint16_t)(d.imbalance_2x1x_max * 100.0f + 0.5f);
        g_sensor.fft_bearing_freq_multiplier     = (uint16_t)(d.bearing_freq_multiplier * 10.0f + 0.5f);
        g_sensor.fft_bearing_amp_ratio           = (uint16_t)(d.bearing_amp_ratio * 1000.0f + 0.5f);
        g_sensor.fft_harmonic_tolerance_hz       = (uint16_t)(d.harmonic_tolerance_hz * 10.0f + 0.5f);
        g_sensor.fft_peak_prominence_min         = (uint16_t)(d.peak_prominence_min * 10.0f + 0.5f);
        g_sensor.fft_total_energy_threshold      = (uint32_t)(d.total_energy_threshold + 0.5f);
        g_sensor.fft_harmonic_search_half_width_hz = (uint16_t)(d.harmonic_search_half_width_hz * 10.0f + 0.5f);
        g_sensor.fft_harmonic_search_min_hz        = (uint16_t)(d.harmonic_search_min_hz * 10.0f + 0.5f);
    }
    LOG_I("FFT config defaults: rpm_1x_min=%u.%u Hz, rpm_1x_max=%u.%u Hz",
          g_sensor.fft_rpm_1x_min_hz / 10, g_sensor.fft_rpm_1x_min_hz % 10,
          g_sensor.fft_rpm_1x_max_hz / 10, g_sensor.fft_rpm_1x_max_hz % 10);
    LOG_I("Diag config defaults: cav=0.%u mis=0.%u imb=0.%u brg_mul=%u.%u brg_amp=0.%u",
          g_sensor.fft_cavitation_hf_ratio,
          g_sensor.fft_misalignment_2x1x_ratio,
          g_sensor.fft_imbalance_2x1x_max,
          g_sensor.fft_bearing_freq_multiplier / 10,
          g_sensor.fft_bearing_freq_multiplier % 10,
          g_sensor.fft_bearing_amp_ratio);

    LOG_I("=== System HW Init Complete ===");
    return RT_EOK;
}

/* ==================== 独立看门狗喂狗线程 ==================== */
/*
 * 最高优先级 (pri 5)，不访问任何 I2C/SPI/互斥锁，仅调用 feed_dog()。
 *
 * 设计意图：所有传感器线程都可能因 I2C 总线卡死而陷入软 I2C 忙等循环。
 * 忙等中的线程不会被低优先级线程抢占，如果所有喂狗线程（ina_mon、
 * temp_mon、main）优先级都低于卡死的线程，看门狗必然超时复位。
 *
 * 本线程以 pri 5 运行（高于 vib_mon 的 pri 8），即使所有传感器线程
 * 同时卡死，也能每 500ms 喂狗一次，保证系统在 3s 超时前复位。
 */
static void watchdog_feeder_thread_entry(void *parameter)
{
    while (1) {
        feed_dog();
        rt_thread_mdelay(WDT_FEED_PERIOD_MS);
    }
}

/* ==================== 创建子线程 ==================== */
static void create_threads(void)
{
    rt_thread_t tid;

    /* 看门狗喂狗线程 — 最高优先级，确保任何情况下都能喂狗 */
    tid = rt_thread_create("wdt_feed",
                           watchdog_feeder_thread_entry, RT_NULL,
                           WDT_THREAD_STACK_SIZE,
                           WDT_THREAD_PRIORITY, WDT_THREAD_TICK);
    if (tid) {
        rt_thread_startup(tid);
        LOG_I("Watchdog feeder thread started (pri=%d, period=%dms)",
              WDT_THREAD_PRIORITY, WDT_FEED_PERIOD_MS);
    } else {
        LOG_E("Failed to create wdt_feed thread!");
    }

    /* 振动监测线程 — 高优先级 50Hz，振动超标立即触发报警 */
    tid = rt_thread_create("vib_mon",
                           vib_monitor_thread_entry, RT_NULL,
                           VIB_THREAD_STACK_SIZE,
                           VIB_THREAD_PRIORITY, VIB_THREAD_TICK);
    if (tid) {
        rt_thread_startup(tid);
        LOG_I("Vibration monitor thread started (pri=%d, period=%dms)",
              VIB_THREAD_PRIORITY, VIB_SAMPLE_PERIOD_MS);
    } else {
        LOG_E("Failed to create vib_mon thread!");
    }

    /* INA219 电参数监测线程 — 中高优先级，空转检测+重试循环 */
    tid = rt_thread_create("ina_mon",
                           ina219_monitor_thread_entry, RT_NULL,
                           INA_THREAD_STACK_SIZE,
                           INA_THREAD_PRIORITY, INA_THREAD_TICK);
    if (tid) {
        rt_thread_startup(tid);
        LOG_I("INA219 monitor thread started (pri=%d, period=%dms)",
              INA_THREAD_PRIORITY, INA_SAMPLE_PERIOD_MS);
    } else {
        LOG_E("Failed to create ina_mon thread!");
    }

    /* 温度监测线程 — 低优先级 1Hz，温度超标立即触发报警 */
    tid = rt_thread_create("temp_mon",
                           temp_monitor_thread_entry, RT_NULL,
                           TEMP_THREAD_STACK_SIZE,
                           TEMP_THREAD_PRIORITY, TEMP_THREAD_TICK);
    if (tid) {
        rt_thread_startup(tid);
        LOG_I("Temperature monitor thread started (pri=%d, period=%dms)",
              TEMP_THREAD_PRIORITY, TEMP_SAMPLE_PERIOD_MS);
    } else {
        LOG_E("Failed to create temp_mon thread!");
    }
}

/* RT_ASSERT 断言失败时复位系统而非永久挂起。
 * LVGL 断言经由 lv_rt_thread_conf.h → RT_ASSERT(0) 也走此路径。
 * 嵌入式设备上重启远比永远卡死在蓝屏/黑屏好。 */
static void pump_assert_hook(const char *ex, const char *func, rt_size_t line)
{
    rt_kprintf("RT_ASSERT FAILED: (%s) at %s:%d, resetting...\n", ex, func, line);
    rt_hw_cpu_reset();
}

/* 在 INIT_PREV_EXPORT 阶段提前注册断言钩子。
 * 必须在 LVGL 线程启动（INIT_ENV_EXPORT）之前完成，
 * 否则差电源环境下 LVGL 早期内存分配/指针校验失败时
 * rt_assert_hook 仍为 NULL → while(dummy==0) → 永久蓝屏/黑屏。
 * main() 中的 rt_assert_set_hook 保留作为双重保险。 */
static int pump_early_assert_init(void)
{
    rt_assert_set_hook(pump_assert_hook);
    return 0;
}
INIT_BOARD_EXPORT(pump_early_assert_init);

/* ==================== 主入口 ==================== */
/*
 * 线程架构（5 线程 + 事件驱动报警）：
 *
 *   wdt_feed (pri 5,  500ms) — 独立喂狗，不访问任何外设，可抢占全部传感器线程
 *   vib_mon  (pri 8,  20ms)  — MPU6050 @ 50Hz + FFT 800Hz 突发采集
 *   ina_mon  (pri 9,  500ms) — INA219 电参数 + 空转重试循环 + SPI + LCD
 *   main     (pri 10)        — 初始化：start_watchdog() → system_hw_init() → create_threads()
 *                               之后空循环（sleep 1s）
 *   temp_mon (pri 15, 1000ms)— DS18B20 @ 1Hz，超标 → trigger_alarm()
 *   LVGL     (pri 20)        — 独立 GUI 刷新
 *
 * 看门狗启动时机：
 *   在 main() 入口处、system_hw_init() 之前启动。
 *   原因：system_hw_init() 包含 I2C/SPI/LCD 等外设初始化，差电源下
 *   可能因电压跌落/EMI 导致外设通信异常而卡死。看门狗提前启动确保
 *   任何初始化阶段的 hang 都会在 3s 后被硬件自动复位。
 *
 * 看门狗保护策略（纵深防御）：
 *   - wdt_feed 线程：最高优先级独立喂狗，即使所有传感器线程因 I2C 卡死
 *     而陷入忙等循环，本线程仍可抢占并喂狗（喂狗间隔 500ms < 超时 3s）。
 *   - vib_mon 线程：每轮循环喂狗 + FFT 分析前后喂狗。
 *   - ina_mon / temp_mon / main：各自在循环中喂狗。
 *   - I2C 连续失败退避：超过 10 次后切换 100ms 间隔，防止死循环。
 *   - FFT 采集期间暂停 SPI+LCD：避免 800Hz 下的 SPI 风暴和互斥锁争用。
 */
/* LVGL 线程完成首次渲染后置 1，main 线程等待此标志 */
volatile int g_lvgl_ready = 0;

int main(void)
{
    /* 在任何 RT_ASSERT 触发时复位系统，而非永久挂起 */
    rt_assert_set_hook(pump_assert_hook);

    /* 硬件看门狗最先启动（3s 超时），后续 system_hw_init() 中的所有
     * 外设初始化（I2C/SPI/LCD 等）均受保护。若初始化因电源噪声等卡死，
     * 3 秒后硬件自动复位重试，而非永久蓝屏/黑屏。 */
    if (start_watchdog() != RT_EOK) {
        LOG_E("Watchdog init failed, system will not auto-reset on hang!");
    }
    feed_dog();  /* 启动后立即喂一次，覆盖后续 init 消耗的时间 */

    LOG_I("PUMP-1 System Starting (multi-thread, decentralized alarm)...");

    /* 硬件初始化（一次性），受看门狗保护 */
    system_hw_init();

    /* 启动传感器子线程（wdt_feed 在最前，优先创建，接管喂狗） */
    create_threads();

    /* 等待 LVGL 线程完成首次渲染。若 LVGL 在触摸初始化（ft6336g_init
     * 的 I2C 操作）或 UI 创建中永久阻塞，10 秒后主动复位而非永远蓝屏。 */
    for (int i = 0; i < 10 && !g_lvgl_ready; i++) {
        feed_dog();
        rt_thread_mdelay(1000);
    }
    if (!g_lvgl_ready) {
        rt_hw_cpu_reset();
    }

    /* 主循环：仅喂狗 + 阻塞（所有业务逻辑在各传感器线程中） */
    while (1)
    {
        feed_dog();
        rt_thread_mdelay(1000);
    }

    return RT_EOK;
}


