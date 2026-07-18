/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-16     34069       the first version
 * 2026-06-01     34069       v2: 26B frame with temp/cur/volt/power/alarm_reason/sensor_fault
 */
#ifndef __SPI_SENDER_H__
#define __SPI_SENDER_H__

#include <rtthread.h>

/* ==================== 报警原因位标志 ==================== */
#define ALARM_REASON_VIB    0x01   /* 振动超标 */
#define ALARM_REASON_TEMP   0x02   /* 温度过高 */
#define ALARM_REASON_CUR    0x04   /* 电流过低(空转) */
#define ALARM_REASON_LOCAL  0x08   /* 本地 LCD 按钮停止 */
#define ALARM_REASON_REMOTE 0x10   /* 远程控制停止 */

/* 从机 cmd 字节的空闲值：联网端无待执行命令时持续发送。
 * 命令以"脉冲"形式出现（一段 0x00/0x01 后回到 IDLE），
 * 主控端靠边沿检测执行，命令前后必有 IDLE，边沿由构造保证。 */
#define REMOTE_CMD_IDLE     0x02

/* ==================== 传感器故障位标志 ==================== */
#define SENSOR_FAULT_MPU6050  0x01  /* MPU6050 加速度传感器故障 */
#define SENSOR_FAULT_DS18B20  0x02  /* DS18B20 温度传感器故障 */
#define SENSOR_FAULT_INA219   0x04  /* INA219 电流传感器故障 */

/* ==================== 水泵状态标志 ==================== */
#define PUMP_STATE_RESET_NOTIFY  0x80  /* bit7: 主控复位通知 */

/* ==================== 主控→从机 数据帧 (64 字节, packed) ==================== */
typedef struct __attribute__((packed))
{
    uint16_t head;          /* 0xAA55                      — 偏移 0 */
    int16_t  acc_x;         /* X 轴加速度                   — 偏移 2 */
    int16_t  acc_y;         /* Y 轴加速度                   — 偏移 4 */
    int16_t  acc_z;         /* Z 轴加速度                   — 偏移 6 */
    uint32_t sq_sum;        /* 加速度平方和 (振动幅值)        — 偏移 8 */
    int16_t  temp;          /* 温度, 单位 0.1°C             — 偏移 12 */
    int16_t  current_ma;    /* 电流, 单位 mA                — 偏移 14 */
    uint16_t voltage_mv;    /* 电压, 单位 mV                — 偏移 16 */
    uint16_t power_mw;      /* 功率, 单位 mW                — 偏移 18 */
    uint8_t  alarm_reason;  /* 报警原因位标志                — 偏移 20 */
    uint8_t  sensor_fault;  /* 传感器故障位标志              — 偏移 21 */
    uint8_t  pump_state;    /* 水泵状态 (bit7=复位通知)      — 偏移 22 */
    uint8_t  fault_type;    /* FFT诊断故障类型 (0=正常)      — 偏移 23 */
    uint32_t runtime_seconds; /* 设备运行时间 (秒)            — 偏移 24 */
    uint16_t fault_cnt_imbalance;    /* 不平衡次数          — 偏移 28 */
    uint16_t fault_cnt_misalignment; /* 不对中次数          — 偏移 30 */
    uint16_t fault_cnt_cavitation;   /* 汽蚀次数            — 偏移 32 */
    uint16_t fault_cnt_dryrun;       /* [废弃] 空转（INA219线程负责）— 偏移 34 */
    uint16_t fault_cnt_bearing;      /* 轴承故障次数         — 偏移 36 */
    uint16_t alarm_cnt_vib;          /* 异常振动报警次数      — 偏移 38 */
    uint16_t alarm_cnt_temp;         /* 温度过高报警次数      — 偏移 40 */
    uint32_t vib_threshold;          /* 振动阈值 (加速度平方和) — 偏移 42 */
    int16_t  cur_threshold;          /* 电流阈值 (mA)         — 偏移 46 */
    int32_t  temp_threshold;         /* 温度阈值 (0.1°C)      — 偏移 48 */
    uint8_t  threshold_modified;     /* 1=阈值已被用户修改     — 偏移 52 */
    uint16_t rpm_1x_min_hz;          /* FFT 1X基频搜索下限 (×10, Hz) — 偏移 53 */
    uint16_t rpm_1x_max_hz;          /* FFT 1X基频搜索上限 (×10, Hz) — 偏移 55 */
    uint8_t  fft_config_modified;    /* 1=FFT配置已被用户修改  — 偏移 57 */
    uint8_t  suggestion_fault;       /* FFT持续诊断建议类型(0=无) — 偏移 58 */
    uint16_t fft_last_rpm;          /* 最近一次 FFT 估算转速(RPM) — 偏移 59 */
    uint8_t  spare[1];               /* 预留                   — 偏移 61 */
    uint16_t tail;          /* 0x55AA                      — 偏移 62 */
} pump_frame_t;             /* 总计 64 字节 */

/* ==================== FFT 频谱分片帧 (64 字节, packed) ==================== */
/*
 * 主控端通过 SPI 8 周期轮转发送三种帧:
 *   传感器帧 (0xAA55) 占 4/8, FFT 频谱帧 (0xA55B) 占 3/8, 诊断配置帧 (0xA55C) 占 1/8。
 * 每帧携带 30 个 uint16_t bin，4 帧完成 120 bin 全频谱传输。
 */
#define FRAME_HEAD_FFT_SPECTRUM  0xA55B
#define FFT_SPECTRUM_CHUNK_BINS  30
#define FFT_SPECTRUM_CHUNKS      4

typedef struct __attribute__((packed))
{
    uint16_t head;           /* 0xA55B                      — 偏移 0 */
    uint8_t  chunk_id;       /* 0-3: 当前分片编号            — 偏移 2 */
    uint8_t  total_chunks;   /* 4: 总分片数                  — 偏移 3 */
    uint16_t bins[FFT_SPECTRUM_CHUNK_BINS]; /* 30 个频谱 bin — 偏移 4 */
} fft_spectrum_frame_t;      /* 总计 64 字节 (2+1+1+60=64) */

/* ==================== 从机→主控 控制帧 (64 字节, packed) ==================== */
typedef struct __attribute__((packed))
{
    uint16_t head;          /* 0x55AA（从机→主控）          — 偏移 0 */
    uint8_t  cmd;           /* 0x01=启动, 0x00=停止, 0x02=空闲, 0x10-12=WiFi结果 — 偏移 2 */
    uint8_t  sub_cmd;       /* 0x00=无, 0x20=阈值更新, 0x21=FFT配置更新, 0x22=全部诊断配置更新 — 偏移 3 */
    uint32_t vib_threshold; /* 网页端设定的振动阈值            — 偏移 4 */
    int16_t  cur_threshold; /* 网页端设定的电流阈值 (mA)       — 偏移 8 */
    int32_t  temp_threshold;/* 网页端设定的温度阈值 (0.1°C)    — 偏移 10 */
    uint16_t rpm_1x_min_hz;  /* 网页端设定的FFT 1X下限 (×10 Hz) — 偏移 14 */
    uint16_t rpm_1x_max_hz;  /* 网页端设定的FFT 1X上限 (×10 Hz) — 偏移 16 */
    uint8_t  reserve[35];   /* 填充                          — 偏移 18 */
    uint8_t  spare[9];      /* 扩展至 64 字节                 — 偏移 53 */
    uint16_t tail;          /* 0xAA55（从机→主控）          — 偏移 62 */
} slave_ctrl_frame_t;       /* 总计 64 字节 */

/* ==================== WiFi 配置帧 (64 字节, packed) ==================== */
/*
 * 主控端通过 SPI 发送 WiFi 配置到联网端。
 * 帧头使用 0xA55A 与传感器数据帧 (0xAA55) 区分。
 * 载荷格式：SSID\0Password，存储在 payload[0..48] 中。
 */
typedef struct __attribute__((packed))
{
    uint16_t head;          /* 0xA55A                      — 偏移 0 */
    uint8_t  total_len;     /* SSID + '\0' + Password 总长  — 偏移 2 */
    uint8_t  seq;           /* 0xFF=单帧, 0x00..0xFE=分包序号 — 偏移 3 */
    uint8_t  payload[49];   /* SSID\0Password               — 偏移 4 */
    uint8_t  spare[9];      /* 扩展至 64 字节                 — 偏移 53 */
    uint16_t tail;          /* 0x5AA5                      — 偏移 62 */
} wifi_config_frame_t;      /* 总计 64 字节 */

/* ==================== 诊断配置帧 (64 字节, packed) ==================== */
/*
 * 主控端通过 SPI 发送全部诊断配置到联网端（供网页显示当前值）。
 * 帧头 0xA55C 与传感器帧 (0xAA55)、频谱帧 (0xA55B) 区分。
 * 所有 float 参数编码为 uint16_t/uint32_t 以节省 SPI 带宽。
 * 约每 2s 发送一次（1/8 交替比例）。
 */
#define FRAME_HEAD_DIAG_CONFIG  0xA55C

typedef struct __attribute__((packed))
{
    uint16_t head;                      /* 0xA55C                  — 偏移 0 */
    uint16_t rpm_1x_min_hz;             /* 1X基频下限 (×10 Hz)      — 偏移 2 */
    uint16_t rpm_1x_max_hz;             /* 1X基频上限 (×10 Hz)      — 偏移 4 */
    uint16_t cavitation_hf_ratio;       /* 汽蚀比值 (×1000)         — 偏移 6 */
    uint16_t misalignment_2x1x_ratio;   /* 不对中比值 (×100)        — 偏移 8 */
    uint16_t imbalance_2x1x_max;        /* 不平衡上限 (×100)        — 偏移 10 */
    uint16_t bearing_freq_multiplier;   /* 轴承频率倍数 (×10)       — 偏移 12 */
    uint16_t bearing_amp_ratio;         /* 轴承幅度比 (×1000)       — 偏移 14 */
    uint16_t harmonic_tolerance_hz;     /* 谐波半宽 (×10 Hz)        — 偏移 16 */
    uint16_t peak_prominence_min;       /* 峰值显著性 (×10)         — 偏移 18 */
    uint32_t total_energy_threshold;    /* 总能量底噪 (raw float)   — 偏移 20 */
    uint16_t harmonic_search_half_width_hz; /* 2X搜索半宽 (×10 Hz) — 偏移 24 */
    uint16_t harmonic_search_min_hz;         /* 2X搜索下限 (×10 Hz) — 偏移 26 */
    uint8_t  diag_config_modified;      /* 1=配置已被用户修改       — 偏移 28 */
    uint8_t  spare[31];                 /* 预留                     — 偏移 29 */
    uint16_t tail;                      /* 0x55AA                  — 偏移 60 */
} diag_config_frame_t;                  /* 总计 62 字节 (2+22+4+1+31+2=62), send_frame 发 64 字节（spare 填充至 64） */

/* 在 slave_ctrl_frame_t 中复用 offset 4-29 传输全部诊断配置
 * (sub_cmd=0x22 时): 字段顺序与 diag_config_frame_t offset 2-27 一致
 *   offset 4-5:   rpm_1x_min_hz (uint16 ×10)
 *   offset 6-7:   rpm_1x_max_hz (uint16 ×10)
 *   offset 8-9:   cavitation_hf_ratio (uint16 ×1000)
 *   offset 10-11: misalignment_2x1x_ratio (uint16 ×100)
 *   offset 12-13: imbalance_2x1x_max (uint16 ×100)
 *   offset 14-15: bearing_freq_multiplier (uint16 ×10)
 *   offset 16-17: bearing_amp_ratio (uint16 ×1000)
 *   offset 18-19: harmonic_tolerance_hz (uint16 ×10)
 *   offset 20-21: peak_prominence_min (uint16 ×10)
 *   offset 22-25: total_energy_threshold (uint32)
 *   offset 26-27: harmonic_search_half_width_hz (uint16 ×10)
 *   offset 28-29: harmonic_search_min_hz (uint16 ×10)
 * = 26 字节, 与 diag_config_frame_t 字段布局一致, 可直接 memcpy
 */

/* ==================== 从机→主控 子命令码 ==================== */
#define CMD_THRESHOLD_UPDATE     0x20   /* 网页端阈值更新 */
#define CMD_FFT_CONFIG_UPDATE    0x21   /* 网页端 FFT 配置更新 */
#define CMD_DIAG_CONFIG_UPDATE   0x22   /* 网页端 全部诊断配置更新 */

/* ==================== WiFi 配置结果码 ==================== */
#define WIFI_RESULT_OK         0x10   /* WiFi 连接成功 */
#define WIFI_RESULT_AUTH_FAIL  0x11   /* WiFi 名或密码错误 / 连接超时 */
#define WIFI_RESULT_BAD_FORMAT 0x12   /* 输入格式错误 */
#define WIFI_RESULT_NONE       0x00   /* 无待处理的 WiFi 结果 */

/* ==================== API 函数 ==================== */
int spi_sender_init(void);

/**
 * @brief  通过 SPI 全双工发送完整传感器数据，并接收从机控制命令
 * @param  ax, ay, az  三轴加速度原始值
 * @param  sq_sum      加速度平方和
 * @param  temp        温度 (0.1°C 单位)
 * @param  current_ma  电流 (mA 单位)
 * @param  voltage_mv  电压 (mV 单位)
 * @param  power_mw    功率 (mW 单位)
 * @param  alarm_reason 报警原因位标志 (ALARM_REASON_VIB|TEMP|CUR)
 * @param  sensor_fault 传感器故障位标志 (SENSOR_FAULT_MPU6050|DS18B20|INA219)
 * @param  pump_state    水泵状态 (bit7=复位通知)
 * @param  fault_type    FFT 故障类型
 * @param  runtime_seconds 设备运行时间 (秒)
 * @param  fc_imbalance, fc_misalign, fc_cavitation, fc_dryrun, fc_bearing  FFT 故障次数
 * @param  ac_vib, ac_temp  异常振动/温度过高 报警次数
 * @param  vib_thr, cur_thr, temp_thr  当前报警阈值 (写入SPI帧，供网页/LCD显示)
 * @param  thr_modified  阈值是否已被用户修改
 * @param  rpm_min, rpm_max  FFT 1X基频搜索范围 (×10 Hz, 写入SPI帧供网页显示)
 * @param  fft_cfg_modified  FFT配置是否已被用户修改
 * @param  suggestion_fault  FFT持续诊断建议类型 (0=无,1=不平衡,2=不对中,3=汽蚀,5=轴承)
 * @param  fft_last_rpm      最近一次 FFT 估算转速 (RPM 整数)
 * @param  recv_cmd         输出: 从机返回的命令 (0x01=启动, 0x00=停止, 0xFF=无效)
 * @param  recv_sub_cmd     输出: 从机返回的子命令 (0x20=阈值更新, 0x21=FFT配置更新)
 * @param  recv_vib_thr     输出: 网页端设定的振动阈值 (sub_cmd=0x20时有效)
 * @param  recv_cur_thr     输出: 网页端设定的电流阈值 (sub_cmd=0x20时有效)
 * @param  recv_temp_thr    输出: 网页端设定的温度阈值 (sub_cmd=0x20时有效)
 * @param  recv_rpm_min     输出: 网页端设定的FFT 1X下限 (sub_cmd=0x21时有效)
 * @param  recv_rpm_max     输出: 网页端设定的FFT 1X上限 (sub_cmd=0x21时有效)
 * @param  recv_diag        输出: 网页端全部诊断配置 (sub_cmd=0x22时有效)
 */
void spi_sender_send_full(int16_t ax, int16_t ay, int16_t az,
                          uint32_t sq_sum,
                          int16_t temp, int16_t current_ma,
                          uint16_t voltage_mv, uint16_t power_mw,
                          uint8_t alarm_reason, uint8_t sensor_fault,
                          uint8_t pump_state, uint8_t fault_type,
                          uint32_t runtime_seconds,
                          uint16_t fc_imbalance, uint16_t fc_misalign,
                          uint16_t fc_cavitation, uint16_t fc_dryrun,
                          uint16_t fc_bearing,
                          uint16_t ac_vib, uint16_t ac_temp,
                          uint32_t vib_thr, int16_t cur_thr,
                          int32_t temp_thr, uint8_t thr_modified,
                          uint16_t rpm_min, uint16_t rpm_max,
                          uint8_t fft_cfg_modified,
                          uint8_t suggestion_fault, uint16_t fft_last_rpm,
                          uint8_t *recv_cmd, uint8_t *recv_sub_cmd,
                          uint32_t *recv_vib_thr, int16_t *recv_cur_thr,
                          int32_t *recv_temp_thr,
                          uint16_t *recv_rpm_min, uint16_t *recv_rpm_max,
                          diag_config_frame_t *recv_diag);

/**
 * @brief  通过 SPI 发送 FFT 频谱分片帧，并接收从机控制命令
 *
 * 与 spi_sender_send_full() 交替调用，实现传感器数据与频谱数据的时分复用。
 * 从机响应处理与传感器帧完全一致（全双工：从机始终回复 slave_ctrl_frame_t）。
 *
 * @param  chunk_id      当前分片编号 (0-3)
 * @param  total_chunks  总分片数 (4)
 * @param  bins          频谱数据源数组 (uint16_t, FFT_DISPLAY_BINS 个元素)
 * @param  bin_count     源数组元素个数 (120)
 * @param  recv_cmd      输出: 从机返回的命令
 * @param  recv_sub_cmd  输出: 从机返回的子命令
 * @param  recv_vib_thr  输出: 网页端设定的振动阈值 (sub_cmd=0x20时有效)
 * @param  recv_cur_thr  输出: 网页端设定的电流阈值 (sub_cmd=0x20时有效)
 * @param  recv_temp_thr 输出: 网页端设定的温度阈值 (sub_cmd=0x20时有效)
 * @param  recv_rpm_min  输出: 网页端设定的FFT 1X下限 (sub_cmd=0x21时有效)
 * @param  recv_rpm_max  输出: 网页端设定的FFT 1X上限 (sub_cmd=0x21时有效)
 * @param  recv_diag     输出: 网页端全部诊断配置 (sub_cmd=0x22时有效)
 */
void spi_sender_send_fft_chunk(uint8_t chunk_id, uint8_t total_chunks,
                                const uint16_t *bins, uint16_t bin_count,
                                uint8_t *recv_cmd, uint8_t *recv_sub_cmd,
                                uint32_t *recv_vib_thr, int16_t *recv_cur_thr,
                                int32_t *recv_temp_thr,
                                uint16_t *recv_rpm_min, uint16_t *recv_rpm_max,
                                diag_config_frame_t *recv_diag);

/**
 * @brief  通过 SPI 发送 WiFi 配置帧到联网端，并接收即时响应
 *
 * WiFi 配置帧使用 head=0xA55A 与传感器帧 (0xAA55) 区分。
 * 联网端收到后会在当前 SPI 响应中返回确认（但实际 WiFi 连接结果
 * 会在后续 SPI 通信的 cmd 字节中返回 0x10/0x11/0x12）。
 *
 * @param  ssid      WiFi 名称 (null-terminated, 最长 32 字符)
 * @param  password  WiFi 密码 (null-terminated, 最长 32 字符)
 * @return RT_EOK=帧已发送(无即时结果), WIFI_RESULT_OK(0x10)=连接成功,
 *         WIFI_RESULT_AUTH_FAIL(0x11)=认证失败, WIFI_RESULT_BAD_FORMAT(0x12)=格式错误,
 *         -RT_EINVAL=参数错误, -RT_ERROR=SPI传输失败
 */
int spi_sender_send_wifi_config(const char *ssid, const char *password);

/**
 * @brief 检查 SPI 响应中的 cmd 是否为 WiFi 配置结果
 * @param  cmd  SPI 从机响应的 cmd 字节
 * @return WIFI_RESULT_OK/WIFI_RESULT_AUTH_FAIL/WIFI_RESULT_BAD_FORMAT,
 *         或 WIFI_RESULT_NONE(0x00) 表示不是 WiFi 结果
 */
static inline uint8_t spi_sender_check_wifi_result(uint8_t cmd)
{
    if (cmd >= 0x10 && cmd <= 0x12) return cmd;
    return WIFI_RESULT_NONE;
}

/**
 * @brief  通过 SPI 发送诊断配置帧，并接收从机控制命令
 *
 * 与传感器帧/频谱帧交替调用，传输全部 pump_diag_config_t 参数到联网端
 * 供网页仪表盘显示。所有 float 参数编码为 uint16_t/uint32_t。
 * 从机始终回复 slave_ctrl_frame_t（全双工），控制命令接收路径不受影响。
 *
 * @param  cfg            指向当前全部诊断配置参数的编码后结构体
 * @param  recv_cmd       输出: 从机返回的命令
 * @param  recv_sub_cmd   输出: 从机返回的子命令
 * @param  recv_vib_thr   输出: 网页端设定的振动阈值
 * @param  recv_cur_thr   输出: 网页端设定的电流阈值
 * @param  recv_temp_thr  输出: 网页端设定的温度阈值
 * @param  recv_rpm_min   输出: 网页端FFT 1X下限
 * @param  recv_rpm_max   输出: 网页端FFT 1X上限
 * @param  recv_diag      输出: 网页端全部诊断配置 (sub_cmd=0x22时有效)
 */
void spi_sender_send_diag_config(const diag_config_frame_t *cfg,
                                  uint8_t *recv_cmd, uint8_t *recv_sub_cmd,
                                  uint32_t *recv_vib_thr, int16_t *recv_cur_thr,
                                  int32_t *recv_temp_thr,
                                  uint16_t *recv_rpm_min, uint16_t *recv_rpm_max,
                                  diag_config_frame_t *recv_diag);

#endif /* __SPI_SENDER_H__ */
