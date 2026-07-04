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
#define FFT_SIZE        512
#define SAMPLE_RATE_HZ  400.0f
#define FFT_COLLECT_MS  1280   /* 512 samples × (1000/400)ms = 1280ms */

/* ==================== 故障类型枚举 ==================== */
typedef enum {
    PUMP_FAULT_NONE         = 0,   /* 正常 */
    PUMP_FAULT_IMBALANCE    = 1,   /* 转子不平衡 */
    PUMP_FAULT_MISALIGNMENT = 2,   /* 轴不对中 */
    PUMP_FAULT_CAVITATION   = 3,   /* 汽蚀 */
    PUMP_FAULT_DRY_RUN      = 4,   /* [已废弃] 空转检测已由INA219电流线程独立完成 */
    PUMP_FAULT_BEARING      = 5,   /* 轴承故障 */
} pump_fault_type_t;

/* ==================== 水泵诊断配置 ==================== */
/*
 * 所有水泵相关的物理参数集中于此结构体，适配不同泵型只需修改配置值。
 *
 * 注意：fft_size 和 sample_rate_hz 的改变需要重新编译，因为
 *       静态缓冲区大小和 CMSIS-DSP RFFT 实例依赖编译期 FFT_SIZE 宏。
 *       若需运行时切换，需同时修改 FFT_SIZE/SAMPLE_RATE_HZ 宏并重新编译。
 */
typedef struct {
    /* ── FFT 采样参数 ── */
    uint16_t fft_size;           /* FFT 点数（与 FFT_SIZE 宏保持一致） */
    float    sample_rate_hz;     /* 采样率 Hz（与 SAMPLE_RATE_HZ 宏保持一致） */

    /* ── 转速搜索范围 ── */
    float    rpm_1x_min_hz;      /* 1X 基频搜索下限 Hz（如 600 RPM → 10 Hz） */
    float    rpm_1x_max_hz;      /* 1X 基频搜索上限 Hz（如 3600 RPM → 60 Hz） */

    /* ── 故障判定阈值 ── */
    float    cavitation_hf_ratio;    /* 汽蚀：高频能量占比 > 此值 */
    float    misalignment_2x1x_ratio; /* 不对中：2X/1X > 此值 */
    float    imbalance_2x1x_max;      /* 不平衡：2X/1X < 此值 */

    /* ── 轴承故障检测 ── */
    float    bearing_freq_multiplier; /* 轴承搜索起始 = 1X × N（默认 4.0） */
    float    bearing_amp_ratio;       /* 轴承峰 > 1X峰 × 此比例（默认 0.2） */

    /* ── 谐波搜索容差 ── */
    float    harmonic_tolerance_hz;   /* 谐波匹配容差 Hz（默认 2.0） */

    /* ── 信号质量 ── */
    float    peak_prominence_min;     /* 1X 峰必须 > 频谱均值 × N，否则视为噪声
                                         桌面无振动时噪声峰不显著，防汽蚀误判 */
} pump_diag_config_t;

/* 默认配置 — 适配 480~7200 RPM 通用旋转机械
 *
 * 适配你的泵只需修改 rpm_1x_min_hz / rpm_1x_max_hz：
 *   泵转速 4000 RPM → 1X ≈ 67 Hz → 范围建议 50-90 Hz
 *
 * 注意：SAMPLE_RATE_HZ 必须 ≥ 1X_max × 3（覆盖 3X 谐波），
 *       当前 400Hz 奈奎斯特 200Hz，可支持最高 ~8000 RPM 的泵可靠检测 2X。
 *       若泵转速 > 8000 RPM，需同步增大 FFT_SIZE/SAMPLE_RATE_HZ 宏并重新编译。
 */
#define PUMP_DIAG_CONFIG_DEFAULT { \
    .fft_size = FFT_SIZE, \
    .sample_rate_hz = SAMPLE_RATE_HZ, \
    .rpm_1x_min_hz = 8.0f, \
    .rpm_1x_max_hz = 120.0f, \
    .cavitation_hf_ratio = 0.40f, \
    .misalignment_2x1x_ratio = 0.50f, \
    .imbalance_2x1x_max = 0.30f, \
    .bearing_freq_multiplier = 4.0f, \
    .bearing_amp_ratio = 0.20f, \
    .harmonic_tolerance_hz = 2.0f, \
    .peak_prominence_min = 3.0f, \
}

/* ==================== API 函数 ==================== */

/**
 * @brief 初始化 FFT 分析引擎（注册配置 + 初始化 CMSIS-DSP RFFT 实例）
 *
 * @param config  水泵诊断配置指针（可为 NULL，将使用 PUMP_DIAG_CONFIG_DEFAULT）
 *                config 内容被拷贝到内部静态存储，调用后可释放。
 * @return 0 成功，-1 失败
 *
 * 示例 — 5V 微型水泵（~8000 RPM）：
 *   pump_diag_config_t cfg = PUMP_DIAG_CONFIG_DEFAULT;
 *   cfg.rpm_1x_min_hz = 80.0f;
 *   cfg.rpm_1x_max_hz = 250.0f;
 *   fft_analysis_init(&cfg);
 */
int fft_analysis_init(const pump_diag_config_t *config);

/**
 * @brief 对三轴振动数据执行 FFT 并判定故障类型
 *
 * @param samples_x/y/z  各轴 FFT_SIZE 个 float32 样本
 * @param sample_count   样本数（必须为 FFT_SIZE=512）
 * @param rpm_estimated  输出：估算转速（RPM），可传 NULL
 * @return 故障类型
 *
 * 注意：函数使用静态缓冲区，非线程安全——仅从 vib_mon 线程调用。
 */
pump_fault_type_t fft_analyze(const float32_t *samples_x,
                              const float32_t *samples_y,
                              const float32_t *samples_z,
                              uint32_t sample_count,
                              float *rpm_estimated);

/**
 * @brief 获取故障类型中文名称
 * @return 静态字符串指针（无需 free）
 */
const char *fft_fault_name(pump_fault_type_t fault);

/**
 * @brief 运行时更新 FFT 诊断配置（仅更新 rpm 搜索范围等软参数，
 *        不重新初始化 CMSIS-DSP RFFT 实例）
 * @param rpm_1x_min_hz  1X 基频搜索下限 (Hz)
 * @param rpm_1x_max_hz  1X 基频搜索上限 (Hz)
 */
void fft_analysis_update_rpm_range(float rpm_1x_min_hz, float rpm_1x_max_hz);

/* ── 频谱数据读取（LCD/SPI 线程安全读取最近一次 FFT 结果） ── */

/** @brief 获取最近一次 FFT 合成频谱（只读，256 bins，0~200Hz @ 0.78Hz/bin） */
const float32_t *fft_get_spectrum(void);

/** @brief 获取最近一次估算转速 RPM */
float fft_get_last_rpm(void);

/** @brief 获取最近一次故障诊断结果 */
pump_fault_type_t fft_get_last_fault(void);

/** @brief 获取频谱 bin 总数 (= FFT_SIZE/2) */
uint32_t fft_get_spectrum_bins(void);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATIONS_FFT_ANALYSIS_H_ */
