/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-25     34069        the first version
 * 2026-05-31     34069        add pump display data struct for main<->LVGL IPC
 */
#ifndef APPLICATIONS_LVGL_USER_PORT_H_
#define APPLICATIONS_LVGL_USER_PORT_H_

#include <rtthread.h>
#include <stdint.h>

/* 泵状态数据（主线程写入，LVGL 线程读取，内部互斥锁保护） */
struct pump_display_data {
    int      alarm_active;    /* 0=正常运行, 1=报警中 */
    int      vib_alarm;       /* 振动报警标志 */
    int      temp_alarm;      /* 温度报警标志 */
    int      cur_alarm;       /* 电流报警标志 */
    int32_t  vib_sq_sum;      /* 振动加速度平方和 */
    int16_t  acc_x;          /* MPU6050 X轴加速度 mg */
    int16_t  acc_y;          /* MPU6050 Y轴加速度 mg */
    int16_t  acc_z;          /* MPU6050 Z轴加速度 mg */
    int32_t  temp_raw;        /* 温度 0.1°C */
    int      cur_ma;          /* 电流 mA */
    uint8_t  alarm_reason;    /* 报警原因位标志 (ALARM_REASON_VIB|TEMP|CUR) */
    uint8_t  sensor_fault;    /* 传感器故障位标志 (SENSOR_FAULT_MPU6050|DS18B20|INA219) */
    uint16_t voltage_mv;      /* 电压 mV */
    uint16_t power_mw;        /* 功率 mW */
    uint8_t  fault_type;      /* FFT 故障类型 (0=正常, 1=不平衡, 2=不对中, 3=汽蚀, 4=[废弃], 5=轴承) */
    uint32_t runtime_seconds; /* 设备运行时间 (秒) */

    /* ── FFT 故障发生次数统计（vib_mon 写入） ── */
    uint16_t fault_cnt_imbalance;     /* 不平衡 次数 */
    uint16_t fault_cnt_misalignment;  /* 不对中 次数 */
    uint16_t fault_cnt_cavitation;    /* 汽蚀 次数 */
    uint16_t fault_cnt_dryrun;        /* [废弃] 空转（INA219线程负责） */
    uint16_t fault_cnt_bearing;       /* 轴承故障 次数 */
    uint8_t  suggestion_fault;       /* 当前激活的建议类型 (0=无) */

    /* ── 传感器报警次数统计 ── */
    uint16_t alarm_cnt_vib;           /* 异常振动报警 次数 */
    uint16_t alarm_cnt_temp;          /* 温度过高报警 次数 */

    /* ── 可修改的报警阈值（LCD 修改后由 main 线程写入，LVGL 线程只读） ── */
    uint32_t vib_threshold;           /* 振动阈值 (加速度平方和) */
    int16_t  cur_threshold;           /* 电流阈值 (mA) */
    int32_t  temp_threshold;          /* 温度阈值 (0.1°C) */
    uint8_t  threshold_modified;      /* 1=阈值已被用户修改 */

    /* ── 可修改的 FFT 诊断配置（LCD/网页修改后写入，LVGL 线程只读） ── */
    uint16_t fft_rpm_1x_min_hz;       /* FFT 1X基频搜索下限 (×10, Hz) */
    uint16_t fft_rpm_1x_max_hz;       /* FFT 1X基频搜索上限 (×10, Hz) */
    uint8_t  fft_config_modified;     /* 1=FFT配置已被用户修改 */
    /* ── 扩展诊断参数 ── */
    uint16_t fft_cavitation_hf_ratio;        /* 汽蚀比值 (×1000) */
    uint16_t fft_misalignment_2x1x_ratio;    /* 不对中2X/1X (×100) */
    uint16_t fft_imbalance_2x1x_max;         /* 不平衡2X/1X上限 (×100) */
    uint16_t fft_bearing_freq_multiplier;    /* 轴承频率倍数 (×10) */
    uint16_t fft_bearing_amp_ratio;          /* 轴承幅度比 (×1000) */
    uint16_t fft_harmonic_tolerance_hz;      /* 谐波容差 (×10 Hz) */
    uint16_t fft_peak_prominence_min;        /* 峰值显著性 (×10) */
    uint32_t fft_total_energy_threshold;     /* 总能量底噪 (raw float) */
    uint16_t fft_harmonic_search_half_width_hz; /* 2X搜索半宽 (×10 Hz) */
    uint16_t fft_harmonic_search_min_hz;         /* 2X搜索下限 (×10 Hz) */

    /* ── FFT 实时频谱数据（vib_mon 写入，LVGL 线程只读，~120 bins 下采样） ── */
#define FFT_DISPLAY_BINS  120
    uint16_t fft_spectrum[FFT_DISPLAY_BINS];  /* 下采样幅度，分辨率 ~1.67 Hz/bin */
    float    fft_last_rpm;           /* 最近一次 FFT 估算转速 */
    uint8_t  fft_last_fault;         /* 最近一次 FFT 故障类型 */
    uint8_t  fft_spectrum_fresh;     /* 1=有新频谱数据待显示 */
};

void lv_port_disp_init(void);
void lv_port_indev_init(void);
void lv_user_gui_init(void);

/* 主线程调用：更新泵状态数据（线程安全） */
void pump_display_update(struct pump_display_data *data);

/* 读取当前显示数据（线程安全，用于 UI 获取默认值） */
void pump_display_get_current(struct pump_display_data *out);

/* LCD 按钮回调：由 LVGL 按钮事件触发，主线程实现（main.c），操作 g_sensor */
void lcd_request_start(void);
void lcd_request_stop(void);
void lcd_set_thresholds(uint32_t vib, int16_t cur, int32_t temp);
void lcd_set_fft_config(uint16_t rpm_min, uint16_t rpm_max);
void lcd_set_diag_config(const struct pump_display_data *diag);

#endif /* APPLICATIONS_LVGL_USER_PORT_H_ */
