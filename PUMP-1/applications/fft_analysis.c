/*
 * FFT 振动频谱分析与水泵故障诊断模块
 * 针对 MPU6050 及工业离心泵频谱特征的优化
 */

#include <rtthread.h>
#include <board.h>
#include <arm_math.h>
#include <string.h>
#include "fft_analysis.h"

#define DBG_TAG "fft"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ==================== 运行时配置 ==================== */
static pump_diag_config_t g_diag_config;
#define FREQ_RESOLUTION (g_diag_config.sample_rate_hz / g_diag_config.fft_size)

#define FFT_BUF_SIZE (FFT_SIZE * 2)
#define MAG_BUF_SIZE (FFT_SIZE / 2)

/* 指数移动平均平滑系数：0=完全不变（冻结），1=不平滑（瞬时响应）
 * 0.25 意味着新帧贡献 25%，历史 EMA 保留 75%，约 4 帧 (~5s) 达到稳态
 * ponytail: 若需更快响应可调到 0.4-0.5 */
#define FFT_EMA_ALPHA  0.7f

/* ==================== 全局 FFT 缓冲区（CCM RAM — 零等待，CPU专用，禁止DMA） ==================== */
static float32_t g_fft_input[FFT_BUF_SIZE]      __attribute__((section(".ccmram")));
static float32_t g_fft_output[FFT_SIZE]         __attribute__((section(".ccmram")));
static float32_t g_magnitude[MAG_BUF_SIZE]      __attribute__((section(".ccmram"))); /* 当前帧原始幅度谱 */
static float32_t g_magnitude_ema[MAG_BUF_SIZE]  __attribute__((section(".ccmram"))); /* EMA 平滑后的幅度谱（用于诊断分类） */
static float32_t g_mag_full[FFT_SIZE]           __attribute__((section(".ccmram"))); /* 全谱 1024-bin */
static float32_t g_hann_window[FFT_SIZE]        __attribute__((section(".ccmram"))); /* Hann 窗，抑制频谱泄露 */
static arm_rfft_fast_instance_f32 g_fft_instance;

static int g_fft_initialized = 0;
static int g_ema_initialized = 0;   /* EMA 缓冲区首次初始化标志 */

static float   g_last_rpm   = 0.0f;
static uint8_t g_last_fault = PUMP_FAULT_NONE;

/* ==================== 内部初始化 ==================== */
static int fft_ensure_init(void)
{
    if (g_fft_initialized) return 0;

    arm_status status = arm_rfft_fast_init_f32(&g_fft_instance, FFT_SIZE);
    if (status != ARM_MATH_SUCCESS) {
        LOG_E("CMSIS-DSP RFFT init failed: %d", status);
        return -1;
    }
    /* 生成 Hann 窗: w[i] = 0.5 * (1 - cos(2π·i / (N-1)))
     * 抑制矩形窗的 -13dB 旁瓣泄露至 -31dB */
    for (uint32_t i = 0; i < FFT_SIZE; i++) {
        g_hann_window[i] = 0.5f * (1.0f - arm_cos_f32(2.0f * PI * i / (FFT_SIZE - 1)));
    }

    g_fft_initialized = 1;
    LOG_I("FFT engine ready: size=%d, fs=%.0fHz, res=%.2fHz (Hann window)",
          FFT_SIZE, (double)g_diag_config.sample_rate_hz, (double)FREQ_RESOLUTION);
    return 0;
}

/* ==================== 单轴 FFT + 幅度谱 ==================== */
static int axis_fft(const float32_t *samples, uint32_t len, float32_t *mag_out)
{
    if (!g_fft_initialized || len != FFT_SIZE) return -1;

    /* ★ 内置去重力偏置（去直流） ★
     * 计算采集数据的均值，并在送入 FFT 前减去均值。
     * 此举会彻底消除 MPU6050 X轴 1020mg，Z轴 250mg 等重力偏置带来的频谱泄露。
     * 因此，主线程中无需再去调用 remove_dc_offset！ */
    float32_t sum = 0.0f;
    for (uint32_t i = 0; i < len; i++) {
        sum += samples[i];
    }
    float32_t mean = sum / (float32_t)len;

    /* arm_rfft_fast_f32 要求输入为 N 个实数平铺（非交错复数）。
     * 旧代码错误地填充为 [real,0,real,0,...] 格式（零值插入 = 2× 上采样），
     * 导致频率轴压缩一半 + 关于 Nyquist 镜像对称。 */
    for (uint32_t i = 0; i < len; i++) {
        g_fft_input[i] = (samples[i] - mean) * g_hann_window[i];
    }

    arm_rfft_fast_f32(&g_fft_instance, g_fft_input, g_fft_output, 0);

    /* CMSIS-DSP packed 输出格式：
     *   pOut[0] = F(0).real    (DC)
     *   pOut[1] = F(N/2).real  (Nyquist, 实信号虚部恒为0)
     *   pOut[2k]   = F(k).real, pOut[2k+1] = F(k).imag  (k=1..N/2-1)
     * 正确处理 bin 0 与 Nyquist，避免将 Nyquist 混入 DC */
    /* Bin 0: DC 分量（独立处理） */
    mag_out[0] = fabsf(g_fft_output[0]);
    /* Bins 1..N/2-1: 正频率 0.78..399.2 Hz */
    for (uint32_t i = 1; i < len / 2; i++) {
        float32_t real = g_fft_output[2 * i];
        float32_t imag = g_fft_output[2 * i + 1];
        float32_t mag_sq = real * real + imag * imag;
        arm_sqrt_f32(mag_sq, &mag_out[i]);
    }
    /* ── 频域积分：加速度谱 → 速度谱 ──
     * V(f) = A(f) / (2π·f)，补偿加速度与频率平方成正比的物理偏置。
     * 截止频率 = rpm_1x_min_hz：低于最低 1X 基频的内容强制归零，
     * 消除 1/f 噪声放大（频域积分的固有副作用）。 */
    mag_out[0] = 0.0f;
    for (uint32_t i = 1; i < len / 2; i++) {
        float freq = i * FREQ_RESOLUTION;
        if (freq < g_diag_config.rpm_1x_min_hz) {
            mag_out[i] = 0.0f;
        } else {
            mag_out[i] /= (2.0f * PI * freq);
        }
    }

    return 0;
}
/* ==================== 合成三轴幅度谱 ==================== */
static void combine_spectra(const float32_t *mag_x, const float32_t *mag_y, const float32_t *mag_z,
                            float32_t *mag_combined, uint32_t bins)
{
    for (uint32_t i = 0; i < bins; i++) {
        float32_t sq = mag_x[i] * mag_x[i] + mag_y[i] * mag_y[i] + mag_z[i] * mag_z[i];
        arm_sqrt_f32(sq, &mag_combined[i]);
    }
}

/* ==================== 峰值检测 ==================== */
static int find_peak_bin(const float32_t *mag, uint32_t bins,
                         float freq_min, float freq_max,
                         float32_t *peak_amplitude)
{
    float res = FREQ_RESOLUTION;
    int bin_min = (int)(freq_min / res);
    int bin_max = (int)(freq_max / res);
    if (bin_min < 1) bin_min = 1;
    if (bin_max >= (int)bins) bin_max = (int)bins - 1;
    if (bin_min >= bin_max) return -1;

    float32_t max_val = 0.0f;
    int max_bin = -1;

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
static float32_t band_energy(const float32_t *mag, uint32_t bins,
                             float freq_low, float freq_high)
{
    float res = FREQ_RESOLUTION;
    int bin_low = (int)(freq_low / res);
    int bin_high = (int)(freq_high / res);
    if (bin_low < 0) bin_low = 0;
    if (bin_high >= (int)bins) bin_high = (int)bins - 1;
    if (bin_low >= bin_high) return 0.0f;

    float32_t energy = 0.0f;
    for (int i = bin_low; i <= bin_high; i++) {
        energy += mag[i] * mag[i];
    }
    return energy;
}

/* ==================== 故障分类主逻辑 ==================== */
static pump_fault_type_t classify_fault(const float32_t *mag, uint32_t bins)
{
    float fs = g_diag_config.sample_rate_hz;
    float nyquist = fs / 2.0f;

    /* ── 1. 找 1X 基频峰 ── */
    float32_t peak1_amp = 0.0f;
    float rpm_min = g_diag_config.rpm_1x_min_hz;
    float rpm_max = g_diag_config.rpm_1x_max_hz;
    int peak1_bin = find_peak_bin(mag, bins, rpm_min, rpm_max, &peak1_amp);
    if (peak1_bin < 0) return PUMP_FAULT_UNAVAILABLE;

    float peak1_freq = peak1_bin * FREQ_RESOLUTION;
    float half_w = g_diag_config.harmonic_search_half_width_hz;

    /* ── 2. 信号质量检查 ── */
    {
        float avg_mag = 0.0f;
        for (uint32_t i = 1; i < bins; i++) avg_mag += mag[i];
        avg_mag /= (float)(bins - 1);

        float prominence = peak1_amp / (avg_mag + 0.001f);
        if (prominence < g_diag_config.peak_prominence_min) {
            return PUMP_FAULT_UNAVAILABLE;
        }
    }

    /* ── 3. 找 2X 谐波（配置化搜索半宽 + 下限保护）── */
    float32_t peak2_amp = 0.0f;
    float target_2x = peak1_freq * 2.0f;
    float search_2x_low  = target_2x - half_w;
    float search_2x_high = target_2x + half_w;
    if (search_2x_low < g_diag_config.harmonic_search_min_hz)
        search_2x_low = g_diag_config.harmonic_search_min_hz;
    int peak2_bin = find_peak_bin(mag, bins,
                                  search_2x_low, search_2x_high,
                                  &peak2_amp);
    float peak2_freq = peak2_bin * FREQ_RESOLUTION;

    /* ── 4. 找 3X 谐波（统一使用谐波搜索半宽） ── */
    float32_t peak3_amp = 0.0f;
    float target_3x = peak1_freq * 3.0f;
    float search_3x_low  = target_3x - half_w;
    float search_3x_high = target_3x + half_w;
    if (search_3x_high > nyquist) search_3x_high = nyquist;
    int peak3_bin = find_peak_bin(mag, bins,
                                  search_3x_low, search_3x_high,
                                  &peak3_amp);

    /* ── 5. 谐波频带能量分析（并集，逐 bin 判断，消除重叠重复计数）── */
    float32_t total_energy = band_energy(mag, bins, FREQ_RESOLUTION, nyquist);

    float32_t harmonic_energy = 0.0f;
    {
        float res = FREQ_RESOLUTION;
        float band1_low  = peak1_freq - g_diag_config.harmonic_tolerance_hz;
        float band1_high = peak1_freq + g_diag_config.harmonic_tolerance_hz;
        float band2_low  = peak2_freq - g_diag_config.harmonic_tolerance_hz;
        float band2_high = peak2_freq + g_diag_config.harmonic_tolerance_hz;
        for (uint32_t i = 1; i < bins; i++) {
            float freq = i * res;
            if ((freq >= band1_low && freq <= band1_high) ||
                (freq >= band2_low && freq <= band2_high)) {
                harmonic_energy += mag[i] * mag[i];
            }
        }
    }
    float32_t non_harmonic   = (total_energy > harmonic_energy) ? (total_energy - harmonic_energy) : 0.0f;
    float32_t non_harm_ratio = non_harmonic / (total_energy + 0.001f);

    /* ── 6. 归一化谐波比 ── */
    float32_t ratio_2x_1x   = (peak2_bin >= 0 && peak1_amp > 0.0f) ? (peak2_amp / peak1_amp) : 0.0f;
    float32_t ratio_3x_1x   = (peak3_bin >= 0 && peak1_amp > 0.0f) ? (peak3_amp / peak1_amp) : 0.0f;

    LOG_I("[FFT] 1X=%.1fHz(%.1f) 2X=%.1fHz(%.1f,r=%.2f) 3X=%.1fHz(%.1f,r=%.2f) nonHarm=%.2f total=%.1f",
          (double)peak1_freq, (double)peak1_amp,
          (double)(peak2_bin >= 0 ? peak2_bin * FREQ_RESOLUTION : 0),
          (double)peak2_amp, (double)ratio_2x_1x,
          (double)(peak3_bin >= 0 ? peak3_bin * FREQ_RESOLUTION : 0),
          (double)peak3_amp, (double)ratio_3x_1x,
          (double)non_harm_ratio, (double)total_energy);

    /* =============================================================
     * ★ 判断逻辑（针对工业离心泵频谱特征优化）★
     * ============================================================= */

    /* 1. 静止/低能量底噪拒识 */
    if (total_energy < g_diag_config.total_energy_threshold) {
        LOG_I("[FFT] Total energy %.2f too low (Noise), treating as unavailable.", (double)total_energy);
        return PUMP_FAULT_UNAVAILABLE;
    }

    /* 2. 不对中：2X 显著高于 1X */
    if (ratio_2x_1x > g_diag_config.misalignment_2x1x_ratio) {
        LOG_I("[FFT] 2X/1X ratio %.2f > %.2f → MISALIGNMENT",
              (double)ratio_2x_1x, (double)g_diag_config.misalignment_2x1x_ratio);
        return PUMP_FAULT_MISALIGNMENT;
    }

    /* 3. 不平衡：2X 显著低于 1X */
    if (ratio_2x_1x < g_diag_config.imbalance_2x1x_max) {
        LOG_I("[FFT] 2X/1X ratio %.2f < %.2f → IMBALANCE",
              (double)ratio_2x_1x, (double)g_diag_config.imbalance_2x1x_max);
        return PUMP_FAULT_IMBALANCE;
    }

    /* 4. 轴承故障 */
    {
        float bearing_start = peak1_freq * g_diag_config.bearing_freq_multiplier;
        float bearing_amp_thr = g_diag_config.bearing_amp_ratio;
        float32_t bearing_amp;
        int bearing_bin = find_peak_bin(mag, bins, bearing_start, nyquist, &bearing_amp);
        if (bearing_bin >= 0 && bearing_amp > peak1_amp * bearing_amp_thr) {
            LOG_I("[FFT] Bearing freq peak at %.1fHz (amp=%.1f) → BEARING",
                  (double)(bearing_bin * FREQ_RESOLUTION), (double)bearing_amp);
            return PUMP_FAULT_BEARING;
        }
    }

    /* 5. 汽蚀：非谐波能量占比超标（宽频噪声特征） */
    if (non_harm_ratio > g_diag_config.cavitation_hf_ratio) {
        LOG_I("[FFT] Non-harm ratio %.2f > %.2f → CAVITATION",
              (double)non_harm_ratio, (double)g_diag_config.cavitation_hf_ratio);
        return PUMP_FAULT_CAVITATION;
    }

    LOG_I("[FFT] No fault signature detected → NORMAL");
    return PUMP_FAULT_NONE;
}

/* ==================== 公共 API ==================== */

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

void fft_analysis_update_rpm_range(float rpm_1x_min_hz, float rpm_1x_max_hz)
{
    g_diag_config.rpm_1x_min_hz = rpm_1x_min_hz;
    g_diag_config.rpm_1x_max_hz = rpm_1x_max_hz;
}

void fft_analysis_update_config(const pump_diag_config_t *config)
{
    if (config) {
        g_diag_config = *config;
    } else {
        pump_diag_config_t defaults = PUMP_DIAG_CONFIG_DEFAULT;
        g_diag_config = defaults;
    }
    LOG_I("[FFT] Diag config updated: rpm_1x=%.1f-%.1fHz, cav=%.3f, mis=%.2f, imb=%.2f,"
          " bearing_mul=%.1f, bearing_amp=%.3f, harm_tol=%.1fHz, peak_prom=%.1f,"
          " total_e=%.0f, harm_half=%.1fHz, harm_min=%.1fHz",
          (double)g_diag_config.rpm_1x_min_hz, (double)g_diag_config.rpm_1x_max_hz,
          (double)g_diag_config.cavitation_hf_ratio,
          (double)g_diag_config.misalignment_2x1x_ratio,
          (double)g_diag_config.imbalance_2x1x_max,
          (double)g_diag_config.bearing_freq_multiplier,
          (double)g_diag_config.bearing_amp_ratio,
          (double)g_diag_config.harmonic_tolerance_hz,
          (double)g_diag_config.peak_prominence_min,
          (double)g_diag_config.total_energy_threshold,
          (double)g_diag_config.harmonic_search_half_width_hz,
          (double)g_diag_config.harmonic_search_min_hz);
}

pump_fault_type_t fft_analyze(const float32_t *samples_x,
                              const float32_t *samples_y,
                              const float32_t *samples_z,
                              uint32_t sample_count,
                              float *rpm_estimated)
{
    if (fft_ensure_init() != 0 || sample_count != FFT_SIZE) return PUMP_FAULT_NONE;
    if (!samples_x || !samples_y || !samples_z) return PUMP_FAULT_NONE;

    static float32_t mag_x[FFT_SIZE / 2] __attribute__((section(".ccmram")));
    static float32_t mag_y[FFT_SIZE / 2] __attribute__((section(".ccmram")));
    static float32_t mag_z[FFT_SIZE / 2] __attribute__((section(".ccmram")));

    if (axis_fft(samples_x, FFT_SIZE, mag_x) != 0) return PUMP_FAULT_NONE;
    if (axis_fft(samples_y, FFT_SIZE, mag_y) != 0) return PUMP_FAULT_NONE;
    if (axis_fft(samples_z, FFT_SIZE, mag_z) != 0) return PUMP_FAULT_NONE;

    combine_spectra(mag_x, mag_y, mag_z, g_magnitude, FFT_SIZE / 2);

    /* ── EMA 频谱平滑：抑制单帧 FFT 的方差不稳定性 ──
     * 周期图 (periodogram) 的方差不会随 FFT_SIZE 增加而收敛，
     * 单帧 bin 幅度天然有 ±30-50% 波动。指数移动平均用极少内存
     * 换来大幅稳定性提升，且对突发故障的响应仅滞后 ~4 帧 (~5s)。 */
    if (!g_ema_initialized) {
        memcpy(g_magnitude_ema, g_magnitude, sizeof(g_magnitude));
        g_ema_initialized = 1;
    } else {
        for (uint32_t i = 0; i < FFT_SIZE / 2; i++) {
            g_magnitude_ema[i] = FFT_EMA_ALPHA * g_magnitude[i]
                               + (1.0f - FFT_EMA_ALPHA) * g_magnitude_ema[i];
        }
    }

    /* ── 展开为完整 1024-bin 对称频谱（0–800 Hz）──
     * 实信号的 DFT 满足 |F(k)| = |F(N−k)|：
     *   full[0]           = 0                     (DC = 0，均值已减)
     *   full[1..511]      = ema[1..511]            (正频率 0.78~399.2 Hz)
     *   full[512]         = 0                      (Nyquist 400Hz，折叠频率略去不用)
     *   full[513..1023]   = ema[511..1]            (镜像: 400.8~799.2 Hz)
     * 分类/诊断仍用 g_magnitude_ema (512-bin, 正频率半谱) */
    g_mag_full[0] = 0.0f;                          /* DC = 0 */
    for (uint32_t i = 1; i < FFT_SIZE / 2; i++) {
        g_mag_full[i] = g_magnitude_ema[i];
    }
    g_mag_full[FFT_SIZE / 2] = 0.0f;               /* Nyquist 400Hz — 折叠频率略去 */
    for (uint32_t i = 1; i < FFT_SIZE / 2; i++) {
        g_mag_full[FFT_SIZE - i] = g_magnitude_ema[i];
    }

    /* 后续 RPM 估计和故障分类均使用 EMA 平滑后的频谱 */
    if (rpm_estimated) {
        float32_t peak_amp;
        int peak_bin = find_peak_bin(g_magnitude_ema, FFT_SIZE / 2,
                                     g_diag_config.rpm_1x_min_hz,
                                     g_diag_config.rpm_1x_max_hz,
                                     &peak_amp);
        *rpm_estimated = (peak_bin > 0) ? (peak_bin * FREQ_RESOLUTION * 60.0f) : 0.0f;
    }

    pump_fault_type_t result = classify_fault(g_magnitude_ema, FFT_SIZE / 2);
    g_last_fault = (uint8_t)result;
    if (rpm_estimated) g_last_rpm = *rpm_estimated;

    return result;
}

const float32_t *fft_get_spectrum(void) { return g_magnitude_ema; }
float fft_get_last_rpm(void)             { return g_last_rpm; }
pump_fault_type_t fft_get_last_fault(void) { return (pump_fault_type_t)g_last_fault; }
uint32_t fft_get_spectrum_bins(void)     { return FFT_SIZE / 2; }  /* 仅正频率 0..Nyquist */

const char *fft_fault_name(pump_fault_type_t fault)
{
    switch (fault) {
        case PUMP_FAULT_NONE:         return "正常";
        case PUMP_FAULT_IMBALANCE:    return "不平衡";
        case PUMP_FAULT_MISALIGNMENT: return "不对中";
        case PUMP_FAULT_CAVITATION:   return "汽蚀";
        case PUMP_FAULT_BEARING:      return "轴承故障";
        case PUMP_FAULT_UNAVAILABLE: return "unavailable";
        default:                      return "未知";
    }
}

/* ==============================================================
 * 外部去重力偏置函数（保留是为了兼容外部调用，但 fft_analyze
 * 已经在内部 axis_fft 中做了去均值处理，主线程不需要再调用此函数）
 * ============================================================== */
void remove_dc_offset(float32_t *data, uint32_t len)
{
    float32_t sum = 0.0f;
    for (uint32_t i = 0; i < len; i++) sum += data[i];
    float32_t mean = sum / (float)len;
    for (uint32_t i = 0; i < len; i++) data[i] -= mean;
}

#ifdef RT_USING_FINSH
#include <finsh.h>
static int cmd_fft_test(int argc, char **argv)
{
    if (fft_analysis_init(NULL) != 0) return -1;
    static float32_t test_x[FFT_SIZE] __attribute__((section(".ccmram")));
    static float32_t test_y[FFT_SIZE] __attribute__((section(".ccmram")));
    static float32_t test_z[FFT_SIZE] __attribute__((section(".ccmram")));
    for (int i = 0; i < FFT_SIZE; i++) {
        float t = (float)i / SAMPLE_RATE_HZ;
        test_x[i] = 1000.0f * arm_sin_f32(2.0f * PI * 25.0f * t) + 900.0f * arm_sin_f32(2.0f * PI * 50.0f * t);
        test_y[i] = 800.0f * arm_sin_f32(2.0f * PI * 25.0f * t) + 700.0f * arm_sin_f32(2.0f * PI * 50.0f * t);
        test_z[i] = 500.0f * arm_sin_f32(2.0f * PI * 25.0f * t) + 400.0f * arm_sin_f32(2.0f * PI * 50.0f * t);
    }
    float rpm;
    pump_fault_type_t fault = fft_analyze(test_x, test_y, test_z, FFT_SIZE, &rpm);
    rt_kprintf("\n=== FFT Analysis Result ===\n");
    rt_kprintf("Estimated RPM: %.0f\n", (double)rpm);
    rt_kprintf("Fault Type:    %s\n", fft_fault_name(fault));
    return 0;
}
MSH_CMD_EXPORT(cmd_fft_test, FFT pump fault diagnosis test with simulated data);
#endif /* RT_USING_FINSH */
