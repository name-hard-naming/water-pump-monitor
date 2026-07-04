/*
 * FFT 振动频谱分析与水泵故障诊断模块
 *
 * 功能：
 *   1. 收集振动加速度样本（三轴，每个轴 256 点）
 *   2. 对每轴执行 RFFT（CMSIS-DSP arm_rfft_fast_f32）
 *   3. 合成三轴频谱并分析
 *   4. 根据频谱特征判断故障类型（不平衡/不对中/汽蚀/轴承故障）
 *
 * 故障特征频率（基于 ISO 10816 / 泵振动分析文献）：
 *   - 不平衡(Imbalance):   主导 1X 峰，2X/1X 比 < 0.3
 *   - 不对中(Misalignment): 强 2X 峰，2X/1X 比 > 0.5，轴向升高
 *   - 汽蚀(Cavitation):    宽频高频噪声，频谱上半区能量占比 > 40%
 *   - 轴承(Bearing):       高频离散峰
 *
 * 采样参数：
 *   - 采样率: 400Hz (T=2.5ms)，Nyquist=200Hz
 *   - FFT 点数: 256，频率分辨率 200/256=0.78Hz
 *   - 收集时间: 256×5ms=1.28s
 */

#include <rtthread.h>
#include <board.h>
#include <arm_math.h>
#include <string.h>
#include "fft_analysis.h"

#define DBG_TAG "fft"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ==================== 运行时配置（由 fft_analysis_init 设置） ==================== */
static pump_diag_config_t g_diag_config;

/* 辅助宏：从配置读取，代码可读性优于处处 g_diag_config.xxx */
#define FREQ_RESOLUTION (g_diag_config.sample_rate_hz / g_diag_config.fft_size)

/* ponytail: 保持静态缓冲区大小用编译期 FFT_SIZE 宏，CMSIS-DSP RFFT
   实例大小编译期固定，运行时动态切换需重新调 init 且需动态分配缓冲区。 */
#define FFT_BUF_SIZE (FFT_SIZE * 2)
#define MAG_BUF_SIZE (FFT_SIZE / 2)

/* ==================== 全局 FFT 缓冲区（静态分配，节省栈空间） ==================== */
static float32_t g_fft_input[FFT_BUF_SIZE];         /* RFFT 输入: real+imag 交替 */
static float32_t g_fft_output[FFT_SIZE];             /* RFFT 输出: 频域复数对 */
static float32_t g_magnitude[MAG_BUF_SIZE];          /* 幅度谱（仅正频率） */
static arm_rfft_fast_instance_f32 g_fft_instance;

static int g_fft_initialized = 0;

/* 最近一次 FFT 结果缓存（fft_analyze 写入，getter 只读） */
static float   g_last_rpm   = 0.0f;
static uint8_t g_last_fault = PUMP_FAULT_NONE;

/* ==================== 内部初始化 ==================== */
static int fft_ensure_init(void)
{
    if (g_fft_initialized)
        return 0;

    arm_status status = arm_rfft_fast_init_f32(&g_fft_instance, FFT_SIZE);
    if (status != ARM_MATH_SUCCESS) {
        LOG_E("CMSIS-DSP RFFT init failed: %d", status);
        return -1;
    }
    g_fft_initialized = 1;
    LOG_I("FFT engine ready: size=%d, fs=%.0fHz, res=%.2fHz, "
          "1X range=%.0f-%.0fHz",
          FFT_SIZE, (double)g_diag_config.sample_rate_hz,
          (double)FREQ_RESOLUTION,
          (double)g_diag_config.rpm_1x_min_hz,
          (double)g_diag_config.rpm_1x_max_hz);
    return 0;
}

/* ==================== 单轴 FFT + 幅度谱 ==================== */
/*
 * 对 len 个实数样本执行 RFFT，输出幅度谱到 mag_out (len/2 个点)。
 * 返回 0 成功，-1 失败。
 */
static int axis_fft(const float32_t *samples, uint32_t len, float32_t *mag_out)
{
    if (!g_fft_initialized) return -1;
    if (len != FFT_SIZE) return -1;

    /* 准备 RFFT 输入（实数→复数交替） */
    for (uint32_t i = 0; i < len; i++) {
        g_fft_input[2 * i]     = samples[i];
        g_fft_input[2 * i + 1] = 0.0f;
    }

    /* 执行 RFFT */
    arm_rfft_fast_f32(&g_fft_instance, g_fft_input, g_fft_output, 0);

    /* 计算幅度谱（仅前 len/2 个 bin，即正频率部分） */
    for (uint32_t i = 0; i < len / 2; i++) {
        float32_t real = g_fft_output[2 * i];
        float32_t imag = g_fft_output[2 * i + 1];
        float32_t mag_sq = real * real + imag * imag;
        arm_sqrt_f32(mag_sq, &mag_out[i]);
    }

    /* DC 分量清零（避免影响峰值检测） */
    mag_out[0] = 0.0f;

    return 0;
}

/* ==================== 合成三轴幅度谱 ==================== */
/*
 * 对三轴分别 FFT 后按 sqrt(x² + y² + z²) 合成。
 * 输入的 samples_x/y/z 各为 FFT_SIZE 个 float32。
 * 输出 mag_combined 为 FFT_SIZE/2 个 float32。
 */
static void combine_spectra(const float32_t *mag_x,
                            const float32_t *mag_y,
                            const float32_t *mag_z,
                            float32_t *mag_combined,
                            uint32_t bins)
{
    for (uint32_t i = 0; i < bins; i++) {
        float32_t sq = mag_x[i] * mag_x[i]
                     + mag_y[i] * mag_y[i]
                     + mag_z[i] * mag_z[i];
        arm_sqrt_f32(sq, &mag_combined[i]);
    }
}

/* ==================== 峰值检测 ==================== */
/*
 * 在 [freq_min, freq_max] 频率范围内找到最大峰值。
 * 返回峰值的 bin 索引，-1 表示未找到。
 */
static int find_peak_bin(const float32_t *mag, uint32_t bins,
                         float freq_min, float freq_max,
                         float32_t *peak_amplitude)
{
    float   res       = FREQ_RESOLUTION;
    int     bin_min   = (int)(freq_min / res);
    int     bin_max   = (int)(freq_max / res);
    if (bin_min < 1)         bin_min = 1;           /* 跳过 DC */
    if (bin_max >= (int)bins) bin_max = (int)bins - 1;
    if (bin_min >= bin_max)  return -1;

    float32_t max_val = 0.0f;
    int       max_bin = -1;

    for (int i = bin_min; i <= bin_max; i++) {
        if (mag[i] > max_val) {
            max_val = mag[i];
            max_bin = i;
        }
    }

    if (max_bin < 0 || max_val < 1.0f) return -1;

    *peak_amplitude = max_val;
    return max_bin;
}

/* ==================== 能量计算 ==================== */
/*
 * 计算指定频率范围内的总能量（幅度平方和）。
 */
static float32_t band_energy(const float32_t *mag, uint32_t bins,
                             float freq_low, float freq_high)
{
    float res      = FREQ_RESOLUTION;
    int   bin_low  = (int)(freq_low  / res);
    int   bin_high = (int)(freq_high / res);
    if (bin_low  < 0)        bin_low  = 0;
    if (bin_high >= (int)bins) bin_high = (int)bins - 1;
    if (bin_low >= bin_high) return 0.0f;

    float32_t energy = 0.0f;
    for (int i = bin_low; i <= bin_high; i++) {
        energy += mag[i] * mag[i];
    }
    return energy;
}

/* ==================== 故障分类主逻辑 ==================== */
/*
 * 综合分析合成幅度谱，判断水泵故障类型。
 * （空转检测已由 INA219 电流监测线程独立完成，FFT 不再重复判断）
 *
 * 步骤：
 *   1. 找 1X 基频峰
 *   2. 找 2X 和 3X 谐波
 *   3. 计算高频能量占比 → 汽蚀
 *   4. 计算 2X/1X 比值 → 不对中 vs 不平衡
 *   5. 高频峰检测 → 轴承故障
 *
 * 算法是启发式的，阈值来自振动分析工程实践。
 */
static pump_fault_type_t classify_fault(const float32_t *mag, uint32_t bins)
{
    float fs           = g_diag_config.sample_rate_hz;
    float nyquist      = fs / 2.0f;
    float hf_start     = fs / 4.0f;    /* 高频起始 = Fs/4 */

    /* ── 1. 找 1X 基频峰 ── */
    float32_t peak1_amp = 0.0f;
    float     rpm_min   = g_diag_config.rpm_1x_min_hz;
    float     rpm_max   = g_diag_config.rpm_1x_max_hz;
    int peak1_bin = find_peak_bin(mag, bins, rpm_min, rpm_max, &peak1_amp);
    if (peak1_bin < 0) {
        LOG_W("[FFT] No dominant peak found in %.0f-%.0f Hz range → NORMAL",
              (double)rpm_min, (double)rpm_max);
        return PUMP_FAULT_NONE;
    }

    float peak1_freq = peak1_bin * FREQ_RESOLUTION;
    float tol        = g_diag_config.harmonic_tolerance_hz;

    /* ── 信号质量检查：1X 峰必须显著高于噪声地板 ── */
    {
        float avg_mag = 0.0f;
        for (uint32_t i = 1; i < bins; i++) {
            avg_mag += mag[i];
        }
        avg_mag /= (float)(bins - 1);

        float prominence = peak1_amp / (avg_mag + 0.001f);
        float prom_min   = g_diag_config.peak_prominence_min;

        if (prominence < prom_min) {
            LOG_I("[FFT] 1X peak not prominent: %.1f / %.1f = %.1f < %.1f "
                  "→ noise floor → NORMAL",
                  (double)peak1_amp, (double)avg_mag,
                  (double)prominence, (double)prom_min);
            return PUMP_FAULT_NONE;
        }
    }

    /* ── 3. 找 2X 谐波 ── */
    float32_t peak2_amp = 0.0f;
    float target_2x = peak1_freq * 2.0f;
    int peak2_bin = find_peak_bin(mag, bins,
                                  target_2x - tol,
                                  target_2x + tol,
                                  &peak2_amp);

    /* ── 4. 找 3X 谐波 ── */
    float32_t peak3_amp = 0.0f;
    float target_3x = peak1_freq * 3.0f;
    int peak3_bin = find_peak_bin(mag, bins,
                                  target_3x - tol * 1.5f,
                                  target_3x + tol * 1.5f,
                                  &peak3_amp);

    /* ── 5. 高频能量分析 ── */
    float32_t total_energy = band_energy(mag, bins, FREQ_RESOLUTION, nyquist);
    float32_t hf_energy    = band_energy(mag, bins, hf_start, nyquist);
    float32_t hf_ratio     = (total_energy > 0.0f) ? (hf_energy / total_energy) : 0.0f;

    /* ── 6. 归一化谐波比 ── */
    float32_t ratio_2x_1x = (peak2_bin >= 0 && peak1_amp > 0.0f)
                            ? (peak2_amp / peak1_amp) : 0.0f;
    float32_t ratio_3x_1x = (peak3_bin >= 0 && peak1_amp > 0.0f)
                            ? (peak3_amp / peak1_amp) : 0.0f;

    LOG_I("[FFT] 1X=%.1fHz(%.1f) 2X=%.1fHz(%.1f,ratio=%.2f) "
          "3X=%.1fHz(%.1f,ratio=%.2f) HF_ratio=%.2f total=%.1f",
          (double)peak1_freq, (double)peak1_amp,
          (double)(peak2_bin >= 0 ? peak2_bin * FREQ_RESOLUTION : 0),
          (double)peak2_amp, (double)ratio_2x_1x,
          (double)(peak3_bin >= 0 ? peak3_bin * FREQ_RESOLUTION : 0),
          (double)peak3_amp, (double)ratio_3x_1x,
          (double)hf_ratio, (double)total_energy);

    /* ── 7. 分类判定（优先级从高到低） ── */

    /* 7a. 汽蚀：宽频高频噪声 */
    float cav_thr = g_diag_config.cavitation_hf_ratio;
    if (hf_ratio > cav_thr) {
        LOG_I("[FFT] HF ratio %.2f > %.2f → CAVITATION",
              (double)hf_ratio, (double)cav_thr);
        return PUMP_FAULT_CAVITATION;
    }

    /* 7b. 不对中：2X 峰显著 */
    float mis_thr = g_diag_config.misalignment_2x1x_ratio;
    if (ratio_2x_1x > mis_thr) {
        LOG_I("[FFT] 2X/1X ratio %.2f > %.2f → MISALIGNMENT",
              (double)ratio_2x_1x, (double)mis_thr);
        return PUMP_FAULT_MISALIGNMENT;
    }

    /* 7c. 不平衡：1X 主导，2X 很小 */
    float imb_max = g_diag_config.imbalance_2x1x_max;
    if (ratio_2x_1x < imb_max) {
        LOG_I("[FFT] 2X/1X ratio %.2f < %.2f → IMBALANCE (1X dominant)",
              (double)ratio_2x_1x, (double)imb_max);
        return PUMP_FAULT_IMBALANCE;
    }

    /* 7d. 轴承故障：高频离散峰 */
    {
        float     bearing_start = peak1_freq * g_diag_config.bearing_freq_multiplier;
        float     bearing_amp_thr = g_diag_config.bearing_amp_ratio;
        float32_t bearing_amp;
        int bearing_bin = find_peak_bin(mag, bins,
                                        bearing_start, nyquist,
                                        &bearing_amp);
        if (bearing_bin >= 0 && bearing_amp > peak1_amp * bearing_amp_thr) {
            LOG_I("[FFT] Bearing freq peak at %.1fHz (amp=%.1f) → BEARING",
                  (double)(bearing_bin * FREQ_RESOLUTION), (double)bearing_amp);
            return PUMP_FAULT_BEARING;
        }
    }

    /* 7e. 无故障 */
    LOG_I("[FFT] No fault signature detected → NORMAL");
    return PUMP_FAULT_NONE;
}

/* ==================== 公共 API ==================== */

/**
 * @brief  初始化 FFT 分析引擎并注册诊断配置
 * @param  config  诊断配置指针（NULL 则使用 PUMP_DIAG_CONFIG_DEFAULT）
 * @return 0 成功，-1 失败
 */
int fft_analysis_init(const pump_diag_config_t *config)
{
    if (config) {
        g_diag_config = *config;
    } else {
        pump_diag_config_t defaults = PUMP_DIAG_CONFIG_DEFAULT;
        g_diag_config = defaults;
    }
    return fft_ensure_init();
}

/**
 * @brief  运行时更新 FFT 诊断配置中的 RPM 搜索范围
 * @param  rpm_1x_min_hz  1X 基频搜索下限 (Hz)
 * @param  rpm_1x_max_hz  1X 基频搜索上限 (Hz)
 *
 * 仅更新 g_diag_config 中的 rpm_1x_min_hz / rpm_1x_max_hz，
 * 不重新分配 CMSIS-DSP RFFT 实例（采样率和 FFT 点数保持不变）。
 * 调用后下一次 fft_analyze() 即使用新范围。
 */
void fft_analysis_update_rpm_range(float rpm_1x_min_hz, float rpm_1x_max_hz)
{
    g_diag_config.rpm_1x_min_hz = rpm_1x_min_hz;
    g_diag_config.rpm_1x_max_hz = rpm_1x_max_hz;
    LOG_I("[FFT] RPM range updated: %.1f ~ %.1f Hz (%.0f ~ %.0f RPM)",
          (double)rpm_1x_min_hz, (double)rpm_1x_max_hz,
          (double)(rpm_1x_min_hz * 60.0f), (double)(rpm_1x_max_hz * 60.0f));
}

/**
 * @brief  对三轴振动数据执行 FFT 并判定故障类型
 *
 * @param  samples_x/y/z  各轴 512 个 float32 样本（单位：原始加速度 LSB）
 * @param  sample_count   每个轴的样本数（必须为 FFT_SIZE=512）
 * @param  rpm_estimated  输出：估算的水泵转速（RPM），可为 NULL
 * @return 故障类型枚举值
 *
 * 注意：
 *   - 输入样本应经过 400Hz 采样率采集
 *   - 函数内部使用静态缓冲区，非线程安全（仅从 vib_mon 线程调用）
 */
pump_fault_type_t fft_analyze(const float32_t *samples_x,
                              const float32_t *samples_y,
                              const float32_t *samples_z,
                              uint32_t sample_count,
                              float *rpm_estimated)
{
    if (fft_ensure_init() != 0)
        return PUMP_FAULT_NONE;

    if (sample_count != FFT_SIZE) {
        LOG_E("Sample count mismatch: got %lu, expected %d", sample_count, FFT_SIZE);
        return PUMP_FAULT_NONE;
    }

    if (!samples_x || !samples_y || !samples_z) {
        LOG_E("NULL sample pointer");
        return PUMP_FAULT_NONE;
    }

    /* ── 步骤 1: 三轴分别 FFT ──
     * 注意：使用 static 避免在 vib_mon 线程栈(仅 2048 字节)上分配
     * 1536 字节导致栈溢出，破坏堆中互斥锁控制块，引发全线程死锁。 */
    static float32_t mag_x[FFT_SIZE / 2];
    static float32_t mag_y[FFT_SIZE / 2];
    static float32_t mag_z[FFT_SIZE / 2];

    if (axis_fft(samples_x, FFT_SIZE, mag_x) != 0) return PUMP_FAULT_NONE;
    if (axis_fft(samples_y, FFT_SIZE, mag_y) != 0) return PUMP_FAULT_NONE;
    if (axis_fft(samples_z, FFT_SIZE, mag_z) != 0) return PUMP_FAULT_NONE;

    /* ── 步骤 2: 合成频谱 ── */
    combine_spectra(mag_x, mag_y, mag_z, g_magnitude, FFT_SIZE / 2);

    /* ── 步骤 3: 估算转速 ── */
    if (rpm_estimated) {
        float32_t peak_amp;
        int peak_bin = find_peak_bin(g_magnitude, FFT_SIZE / 2,
                                     g_diag_config.rpm_1x_min_hz,
                                     g_diag_config.rpm_1x_max_hz,
                                     &peak_amp);
        if (peak_bin > 0) {
            *rpm_estimated = peak_bin * FREQ_RESOLUTION * 60.0f;  /* Hz → RPM */
        } else {
            *rpm_estimated = 0.0f;
        }
    }

    /* ── 步骤 4: 故障分类 ── */
    pump_fault_type_t result = classify_fault(g_magnitude, FFT_SIZE / 2);

    /* 缓存结果供 getter 读取 */
    g_last_fault = (uint8_t)result;
    if (rpm_estimated) g_last_rpm = *rpm_estimated;

    return result;
}

/* ── 频谱 getter ── */
const float32_t *fft_get_spectrum(void) { return g_magnitude; }
float fft_get_last_rpm(void)             { return g_last_rpm; }
pump_fault_type_t fft_get_last_fault(void) { return (pump_fault_type_t)g_last_fault; }
uint32_t fft_get_spectrum_bins(void)     { return MAG_BUF_SIZE; }

/**
 * @brief 获取故障类型的中文名称
 */
const char *fft_fault_name(pump_fault_type_t fault)
{
    switch (fault) {
        case PUMP_FAULT_NONE:         return "正常";
        case PUMP_FAULT_IMBALANCE:    return "不平衡";
        case PUMP_FAULT_MISALIGNMENT: return "不对中";
        case PUMP_FAULT_CAVITATION:   return "汽蚀";
        case PUMP_FAULT_BEARING:      return "轴承故障";
        default:                      return "未知";
    }
}

#ifdef RT_USING_FINSH
#include <finsh.h>

/* 手动触发 FFT 测试命令 */
static int cmd_fft_test(int argc, char **argv)
{
    if (fft_analysis_init(NULL) != 0) {
        rt_kprintf("FFT init failed\n");
        return -1;
    }

    /* 生成模拟测试数据：50Hz 正弦波（模拟不平衡）+ 少量噪声
     * 注意：使用 static 避免在 tshell 线程栈(4096 字节)上分配 3072 字节 */
    static float32_t test_x[FFT_SIZE], test_y[FFT_SIZE], test_z[FFT_SIZE];
    for (int i = 0; i < FFT_SIZE; i++) {
        float t = (float)i / SAMPLE_RATE_HZ;
        /* X 轴：50Hz 主频 + 100Hz 谐波（模拟不对中） */
        test_x[i] = 1000.0f * arm_sin_f32(2.0f * PI * 25.0f * t)   /* 1X=25Hz(1500RPM) */
                  + 900.0f * arm_sin_f32(2.0f * PI * 50.0f * t)    /* 2X=50Hz */
                  + 200.0f * arm_sin_f32(2.0f * PI * 75.0f * t);   /* 3X=75Hz */
        /* Y 轴 */
        test_y[i] = 800.0f * arm_sin_f32(2.0f * PI * 25.0f * t)
                  + 700.0f * arm_sin_f32(2.0f * PI * 50.0f * t);
        /* Z 轴 */
        test_z[i] = 500.0f * arm_sin_f32(2.0f * PI * 25.0f * t)
                  + 400.0f * arm_sin_f32(2.0f * PI * 50.0f * t);
    }

    float rpm;
    pump_fault_type_t fault = fft_analyze(test_x, test_y, test_z, FFT_SIZE, &rpm);

    rt_kprintf("\n=== FFT Analysis Result ===\n");
    rt_kprintf("Estimated RPM: %.0f\n", (double)rpm);
    rt_kprintf("Fault Type:    %s\n", fft_fault_name(fault));
    rt_kprintf("===========================\n");

    return 0;
}
MSH_CMD_EXPORT(cmd_fft_test, FFT pump fault diagnosis test with simulated data);
#endif /* RT_USING_FINSH */
