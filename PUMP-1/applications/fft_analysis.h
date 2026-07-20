/*
 * FFT 振动频谱分析与水泵故障诊断模块 — 头文件
 */

#ifndef APPLICATIONS_FFT_ANALYSIS_H_
#define APPLICATIONS_FFT_ANALYSIS_H_

#include <rtthread.h>
#include <arm_math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== FFT 参数（编译期常量） ==================== */
#define FFT_SIZE        1024
#define SAMPLE_RATE_HZ  800.0f
#define FFT_COLLECT_MS  1280   /* 1024 samples × (1000/800)ms = 1280ms */

/* ==================== 故障类型枚举 ==================== */
typedef enum {
    PUMP_FAULT_NONE         = 0,   /* 正常 */
    PUMP_FAULT_IMBALANCE    = 1,   /* 转子不平衡 */
    PUMP_FAULT_MISALIGNMENT = 2,   /* 轴不对中 */
    PUMP_FAULT_CAVITATION   = 3,   /* 汽蚀 */
    PUMP_FAULT_DRY_RUN      = 4,   /* [已废弃] 空转检测已由INA219电流线程独立完成 */
    PUMP_FAULT_BEARING      = 5,   /* 轴承故障 */
    PUMP_FAULT_UNAVAILABLE  = 6,   /* 无法判断（信号质量不足以诊断） */
} pump_fault_type_t;

/* ==================== 水泵诊断配置 ==================== */
typedef struct {
    uint16_t fft_size;           /* FFT 点数（与 FFT_SIZE 宏保持一致） */
    float    sample_rate_hz;     /* 采样率 Hz（与 SAMPLE_RATE_HZ 宏保持一致） */

    float    rpm_1x_min_hz;      /* 1X 基频搜索下限 Hz */
    float    rpm_1x_max_hz;      /* 1X 基频搜索上限 Hz */

    float    cavitation_hf_ratio;    /* 汽蚀：非谐波能量占比 > 此值（默认 0.25） */
    float    misalignment_2x1x_ratio; /* 不对中：2X/1X > 此值（默认 1.80，M型频谱） */
    float    imbalance_2x1x_max;      /* 不平衡：2X/1X < 此值（默认 0.40，M型频谱） */

    float    bearing_freq_multiplier; /* 轴承搜索起始 = 1X × N（默认 4.0） */
    float    bearing_amp_ratio;       /* 轴承峰 > 1X峰 × 此比例（默认 0.2） */

    float    harmonic_tolerance_hz;   /* 谐波半宽 Hz（1X/2X频带半宽 + 3X搜索） */

    float    peak_prominence_min;     /* 1X 峰必须 > 频谱均值 × N */

    /* ── 可配置阈值（原硬编码，现开放配置）── */
    float    total_energy_threshold;         /* 总能量底噪阈值，低于此值视为静止/噪声 */
    float    harmonic_search_half_width_hz;  /* 2X 谐波搜索半宽 Hz */
    float    harmonic_search_min_hz;         /* 2X 搜索下限保护 Hz */
} pump_diag_config_t;

#define PUMP_DIAG_CONFIG_DEFAULT { \
    .fft_size = FFT_SIZE, \
    .sample_rate_hz = SAMPLE_RATE_HZ, \
    .rpm_1x_min_hz = 20.0f,              /* 1X 基频搜索下限 */ \
    .rpm_1x_max_hz = 200.0f,             /* 放宽上限以覆盖高速微型泵 (≤12000 RPM) */ \
    .cavitation_hf_ratio = 0.30f,         /* 汽蚀宽频噪声占比阈值 */ \
    .misalignment_2x1x_ratio = 1.20f,     /* 不对中: 2X/1X > 此值 */ \
    .imbalance_2x1x_max = 0.4f,          /* 不平衡: 2X/1X < 此值 */ \
    .bearing_freq_multiplier = 5.0f,      /* 轴承特征频率倍数 */ \
    .bearing_amp_ratio = 0.15f,           /* 轴承峰阈值 */ \
    .harmonic_tolerance_hz = 3.0f,        /* 谐波频带半宽 */ \
    .peak_prominence_min = 2.5f,          /* 放宽峰均比 (速度域 + 微型泵大底噪) */ \
    .total_energy_threshold = 500.0f,     /* 速度域总能量底噪 (加速度域原值 / ~10^5) */ \
    .harmonic_search_half_width_hz = 20.0f, /* 2X 搜索半宽 */ \
    .harmonic_search_min_hz = 40.0f,       /* 2X 搜索下限 */ \
}

/* ==================== API 函数 ==================== */
int fft_analysis_init(const pump_diag_config_t *config);
pump_fault_type_t fft_analyze(const float32_t *samples_x,
                              const float32_t *samples_y,
                              const float32_t *samples_z,
                              uint32_t sample_count,
                              float *rpm_estimated);
const char *fft_fault_name(pump_fault_type_t fault);
void fft_analysis_update_rpm_range(float rpm_1x_min_hz, float rpm_1x_max_hz);

/**
 * @brief 运行时更新全部诊断配置参数（适配不同水泵类型）
 * @param config 新的诊断配置，传入 NULL 则恢复默认值
 */
void fft_analysis_update_config(const pump_diag_config_t *config);

const float32_t *fft_get_spectrum(void);
float fft_get_last_rpm(void);
pump_fault_type_t fft_get_last_fault(void);
uint32_t fft_get_spectrum_bins(void);

void remove_dc_offset(float32_t *data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATIONS_FFT_ANALYSIS_H_ */
