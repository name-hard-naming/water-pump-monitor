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

/* ==================== FFT 参数 ==================== */
#define FFT_SIZE        256
#define SAMPLE_RATE_HZ  200.0f
#define FFT_COLLECT_MS  1280   /* 256 samples × 5ms */

/* ==================== 故障类型枚举 ==================== */
typedef enum {
    PUMP_FAULT_NONE         = 0,   /* 正常 */
    PUMP_FAULT_IMBALANCE    = 1,   /* 转子不平衡 */
    PUMP_FAULT_MISALIGNMENT = 2,   /* 轴不对中 */
    PUMP_FAULT_CAVITATION   = 3,   /* 汽蚀 */
    PUMP_FAULT_DRY_RUN      = 4,   /* 空转 */
    PUMP_FAULT_BEARING      = 5,   /* 轴承故障 */
} pump_fault_type_t;

/* ==================== API 函数 ==================== */

/**
 * @brief 初始化 FFT 分析引擎（初始化 CMSIS-DSP RFFT 实例）
 * @return 0 成功，-1 失败
 */
int fft_analysis_init(void);

/**
 * @brief 对三轴振动数据执行 FFT 并判定故障类型
 *
 * @param samples_x/y/z  各轴 FFT_SIZE 个 float32 样本
 * @param sample_count   样本数（必须为 FFT_SIZE=256）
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

#ifdef __cplusplus
}
#endif

#endif /* APPLICATIONS_FFT_ANALYSIS_H_ */
