/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-16     34069       the first version
 * 2026-06-01     34069       v2: 26B frame with full sensor data, dual-direction validation
 */

#include "spi_sender.h"
#include <rtthread.h>
#include <rtdevice.h>
#include <string.h>
#include <stdio.h>
#include <board.h>

#define DBG_TAG "spi_sender"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* SPI 设备配置 */
#define SPI_BUS_NAME        "spi1"              /* 总线名称 */
#define SPI_DEVICE_NAME     "spi10"             /* 挂载到 spi1 上的设备 0 */
#define SPI_CS_PIN          GET_PIN(A, 4)       /* 片选引脚 PA4 */

static struct rt_spi_device *spi_dev = RT_NULL;  /* 指向挂载好的 SPI 设备 */
static struct rt_mutex g_spi_mutex_internal;        /* SPI 内部互斥锁 */

/**
 * @brief 初始化 SPI 设备（主模式），并挂载到指定总线
 */
int spi_sender_init(void)
{
    /* 1. 动态分配 SPI 设备结构体 */
    spi_dev = (struct rt_spi_device *)rt_malloc(sizeof(struct rt_spi_device));
    if (spi_dev == RT_NULL) {
        LOG_E("Failed to malloc for SPI device");
        return -RT_ENOMEM;
    }

    if (rt_spi_bus_attach_device(
        spi_dev,
        SPI_DEVICE_NAME,
        SPI_BUS_NAME,
        RT_NULL) != RT_EOK) {
        LOG_E("Failed to attach SPI device %s to bus %s", SPI_DEVICE_NAME, SPI_BUS_NAME);
        rt_free(spi_dev);
        spi_dev = RT_NULL;
        return -RT_ERROR;
    }

    /* 2. 手动 CS GPIO 初始化 */
    rt_pin_mode(SPI_CS_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(SPI_CS_PIN, PIN_HIGH);

    /* 3. 配置 SPI 参数：主模式, mode=0, MSB, 8-bit, 5MHz */
    struct rt_spi_configuration cfg = {
        .mode       = RT_SPI_MASTER | RT_SPI_MODE_0 | RT_SPI_MSB,
        .data_width = 8,
        .max_hz     = 2 * 1000 * 1000,   /* 2MHz: 降频以提高抗干扰能力 */
    };
    if (rt_spi_configure(spi_dev, &cfg) != RT_EOK) {
        LOG_E("Failed to configure SPI device %s", SPI_DEVICE_NAME);
        rt_free(spi_dev);
        spi_dev = RT_NULL;
        return -RT_ERROR;
    }

    LOG_I("SPI sender ready: bus=%s, device=%s, CS=PA4, mode=0, 2MHz, frame=%uB (64B expected)",
          SPI_BUS_NAME, SPI_DEVICE_NAME, (unsigned)sizeof(pump_frame_t));

    /* 初始化 SPI 内部互斥锁 */
    if (rt_mutex_init(&g_spi_mutex_internal, "spi_inner", RT_IPC_FLAG_FIFO) != RT_EOK) {
        LOG_E("Failed to init SPI internal mutex");
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief 底层帧传输：CS拉低 → 全双工传输 → CS拉高
 * @return 传输成功返回 RT_EOK
 */
static int send_frame(const void *tx_data, slave_ctrl_frame_t *recv)
{
    if (spi_dev == RT_NULL)
    {

        LOG_E("SPI transfer failed: NO SPI");
        return -RT_ERROR;
    }

    rt_mutex_take(&g_spi_mutex_internal, RT_WAITING_FOREVER);

    rt_pin_write(SPI_CS_PIN, PIN_LOW);
    rt_hw_us_delay(50);  /* CS 建立时间 50μs（原 20μs），给从机更多准备时间 */

    /* 全双工传输 64 字节：发送主控数据，同时接收从机控制帧 */
    rt_ssize_t ret = rt_spi_transfer(spi_dev,
                                     tx_data,
                                     recv,
                                     sizeof(pump_frame_t));

    rt_hw_us_delay(50);  /* CS 保持时间 50μs（原 20μs），确保从机完成处理 */
    rt_pin_write(SPI_CS_PIN, PIN_HIGH);

    rt_mutex_release(&g_spi_mutex_internal);

    if (ret == sizeof(pump_frame_t)) {
        return RT_EOK;
    }

    LOG_E("SPI transfer failed: expected %u bytes, got %d",
          (unsigned)sizeof(pump_frame_t), (int)ret);
    return -RT_ERROR;
}

/**
 * @brief  通过 SPI 全双工发送完整传感器数据帧，并接收从机控制命令
 *
 * 帧格式参见 spi_sender.h 中的 pump_frame_t / slave_ctrl_frame_t 定义。
 * 接收到的从机帧会同时校验 head 和 tail 魔数，两者都匹配才接受 cmd，
 * 否则返回 0xFF（无效命令）。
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
                          diag_config_frame_t *recv_diag)
{
    /* ── 构建主控发送帧 ── */
    pump_frame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.head                 = 0xAA55;
    frame.acc_x                = ax;
    frame.acc_y                = ay;
    frame.acc_z                = az;
    frame.sq_sum               = sq_sum;
    frame.temp                 = temp;
    frame.current_ma           = current_ma;
    frame.voltage_mv           = voltage_mv;
    frame.power_mw             = power_mw;
    frame.alarm_reason         = alarm_reason;
    frame.sensor_fault         = sensor_fault;
    frame.pump_state           = pump_state;
    frame.fault_type           = fault_type;
    frame.runtime_seconds      = runtime_seconds;
    frame.fault_cnt_imbalance    = fc_imbalance;
    frame.fault_cnt_misalignment = fc_misalign;
    frame.fault_cnt_cavitation   = fc_cavitation;
    frame.fault_cnt_dryrun       = fc_dryrun;
    frame.fault_cnt_bearing      = fc_bearing;
    frame.alarm_cnt_vib          = ac_vib;
    frame.alarm_cnt_temp         = ac_temp;
    frame.vib_threshold          = vib_thr;
    frame.cur_threshold          = cur_thr;
    frame.temp_threshold         = temp_thr;
    frame.threshold_modified     = thr_modified;
    frame.rpm_1x_min_hz          = rpm_min;
    frame.rpm_1x_max_hz          = rpm_max;
    frame.fft_config_modified    = fft_cfg_modified;
    frame.suggestion_fault       = suggestion_fault;
    frame.fft_last_rpm           = fft_last_rpm;
    frame.tail                 = 0x55AA;

    /* ── 全双工传输 ── */
    slave_ctrl_frame_t recv;
    memset(&recv, 0, sizeof(recv));

    if (send_frame(&frame, &recv) != RT_EOK) {
        *recv_cmd = 0xFF;
        if (recv_sub_cmd) *recv_sub_cmd = 0;
        return;
    }

    /* ── 验证接收帧完整性 ── */
    if (recv.head == 0x55AA && recv.tail == 0xAA55) {
        *recv_cmd = recv.cmd;    /* 0x01=启动, 0x00=停止, 或 0x10/0x11/0x12=WiFi结果 */
        if (recv_sub_cmd) *recv_sub_cmd = recv.sub_cmd;
        /* 网页端阈值更新 (sub_cmd=0x20) */
        if (recv.sub_cmd == CMD_THRESHOLD_UPDATE) {
            if (recv_vib_thr)  *recv_vib_thr  = recv.vib_threshold;
            if (recv_cur_thr)  *recv_cur_thr  = recv.cur_threshold;
            if (recv_temp_thr) *recv_temp_thr = recv.temp_threshold;
            LOG_D("Slave threshold update: vib=%lu cur=%d temp=%ld",
                  (unsigned long)recv.vib_threshold,
                  (int)recv.cur_threshold,
                  (long)recv.temp_threshold);
        }
        /* 网页端 FFT 配置更新 (sub_cmd=0x21) */
        if (recv.sub_cmd == CMD_FFT_CONFIG_UPDATE) {
            if (recv_rpm_min) *recv_rpm_min = recv.rpm_1x_min_hz;
            if (recv_rpm_max) *recv_rpm_max = recv.rpm_1x_max_hz;
            LOG_D("Slave FFT config update: rpm_1x_min=%u.%u Hz, rpm_1x_max=%u.%u Hz",
                  recv.rpm_1x_min_hz / 10, recv.rpm_1x_min_hz % 10,
                  recv.rpm_1x_max_hz / 10, recv.rpm_1x_max_hz % 10);
        }
        /* 网页端全部诊断配置更新 (sub_cmd=0x22) — 处理逻辑与 send_diag_config 一致 */
        if (recv.sub_cmd == CMD_DIAG_CONFIG_UPDATE && recv_diag) {
            memset(recv_diag, 0, sizeof(*recv_diag));
            recv_diag->head = FRAME_HEAD_DIAG_CONFIG;
            recv_diag->tail = 0x55AA;
            recv_diag->diag_config_modified = 1;
            memcpy((uint8_t *)recv_diag + 2, (uint8_t *)&recv + 4, 26);
            LOG_D("Slave diag config update received");
        }
        LOG_D("Slave response: cmd=0x%02X sub_cmd=0x%02X", recv.cmd, recv.sub_cmd);
    } else {
        if (recv.head != 0x55AA)
            LOG_W("SPI recv head error: 0x%04X (expected 0x55AA)", recv.head);
        if (recv.tail != 0xAA55)
            LOG_W("SPI recv tail error: 0x%04X (expected 0xAA55)", recv.tail);
        *recv_cmd = 0xFF;
        if (recv_sub_cmd) *recv_sub_cmd = 0;
    }
}

/**
 * @brief  通过 SPI 发送 FFT 频谱分片帧，并接收从机控制命令
 *
 * 与 spi_sender_send_full() 交替调用，实现传感器数据与频谱数据的时分复用。
 * 从机始终回复 slave_ctrl_frame_t（全双工），因此控制命令接收路径不受影响。
 */
void spi_sender_send_fft_chunk(uint8_t chunk_id, uint8_t total_chunks,
                                const uint16_t *bins, uint16_t bin_count,
                                uint8_t *recv_cmd, uint8_t *recv_sub_cmd,
                                uint32_t *recv_vib_thr, int16_t *recv_cur_thr,
                                int32_t *recv_temp_thr,
                                uint16_t *recv_rpm_min, uint16_t *recv_rpm_max,
                                diag_config_frame_t *recv_diag)
{
    fft_spectrum_frame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.head         = FRAME_HEAD_FFT_SPECTRUM;
    frame.chunk_id     = chunk_id;
    frame.total_chunks = total_chunks;

    /* 从源数组拷贝当前分片 */
    uint16_t start_idx = chunk_id * FFT_SPECTRUM_CHUNK_BINS;
    uint16_t copy_count = FFT_SPECTRUM_CHUNK_BINS;
    if (start_idx + copy_count > bin_count)
        copy_count = bin_count - start_idx;

    if (bins && copy_count > 0)
        memcpy(frame.bins, bins + start_idx, copy_count * sizeof(uint16_t));

    /* ── 全双工传输（从机始终回复 slave_ctrl_frame_t） ── */
    slave_ctrl_frame_t recv;
    memset(&recv, 0, sizeof(recv));

    if (send_frame(&frame, &recv) != RT_EOK) {
        *recv_cmd = 0xFF;
        if (recv_sub_cmd) *recv_sub_cmd = 0;
        return;
    }

    /* ── 验证接收帧完整性（与 sensor 帧相同逻辑） ── */
    if (recv.head == 0x55AA && recv.tail == 0xAA55) {
        *recv_cmd = recv.cmd;
        if (recv_sub_cmd) *recv_sub_cmd = recv.sub_cmd;
        if (recv.sub_cmd == CMD_THRESHOLD_UPDATE) {
            if (recv_vib_thr)  *recv_vib_thr  = recv.vib_threshold;
            if (recv_cur_thr)  *recv_cur_thr  = recv.cur_threshold;
            if (recv_temp_thr) *recv_temp_thr = recv.temp_threshold;
        }
        if (recv.sub_cmd == CMD_FFT_CONFIG_UPDATE) {
            if (recv_rpm_min) *recv_rpm_min = recv.rpm_1x_min_hz;
            if (recv_rpm_max) *recv_rpm_max = recv.rpm_1x_max_hz;
        }
        /* 网页端全部诊断配置更新 (sub_cmd=0x22) */
        if (recv.sub_cmd == CMD_DIAG_CONFIG_UPDATE && recv_diag) {
            memset(recv_diag, 0, sizeof(*recv_diag));
            recv_diag->head = FRAME_HEAD_DIAG_CONFIG;
            recv_diag->tail = 0x55AA;
            recv_diag->diag_config_modified = 1;
            memcpy((uint8_t *)recv_diag + 2, (uint8_t *)&recv + 4, 26);
        }
    } else {
        *recv_cmd = 0xFF;
        if (recv_sub_cmd) *recv_sub_cmd = 0;
    }
}

/**
 * @brief 通过 SPI 发送 WiFi 配置帧到联网端
 *
 * 帧格式 (64 字节):
 *   head(0xA55A) | total_len(1B) | seq(0xFF) | payload(49B) | spare(9B) | tail(0x5AA5)
 *
 * 联网端收到后立即在当前 SPI 响应中返回确认 (cmd=0x10 表示已收到)，
 * 实际的 WiFi 连接结果将在后续 SPI 通信中通过 cmd=0x10/0x11/0x12 返回。
 *
 * @return RT_EOK=发送成功, -RT_EINVAL=参数错误, -RT_ERROR=SPI 失败
 */
int spi_sender_send_wifi_config(const char *ssid, const char *password)
{
    if (spi_dev == RT_NULL) {
        LOG_E("SPI not initialized");
        return -RT_ERROR;
    }

    if (!ssid || !password) {
        LOG_E("NULL ssid or password");
        return -RT_EINVAL;
    }

    int ssid_len = (int)strlen(ssid);
    int pwd_len  = (int)strlen(password);

    if (ssid_len < 1 || ssid_len > 32) {
        LOG_E("SSID length %d out of range (1-32)", ssid_len);
        return -RT_EINVAL;
    }
    if (pwd_len < 0 || pwd_len > 32) {
        LOG_E("Password length %d out of range (0-32)", pwd_len);
        return -RT_EINVAL;
    }

    int total = ssid_len + 1 + pwd_len;  /* SSID + '\0' + Password */
    if (total > 49) {
        LOG_E("Total payload %d exceeds 49 bytes", total);
        return -RT_EINVAL;
    }

    /* ── 构建 WiFi 配置帧 ── */
    wifi_config_frame_t frame;
    memset(&frame, 0, sizeof(frame));

    frame.head      = 0xA55A;
    frame.total_len = (uint8_t)total;
    frame.seq       = 0xFF;  /* 单帧，不分包 */

    int off = 0;
    memcpy(frame.payload + off, ssid, ssid_len); off += ssid_len;
    frame.payload[off++] = '\0';
    memcpy(frame.payload + off, password, pwd_len); off += pwd_len;
    /* 剩余 payload 已由 memset 清零 */
    frame.tail = 0x5AA5;

    LOG_I("WiFi config frame: SSID='%s' (%d), PWD len=%d, total=%d",
          ssid, ssid_len, pwd_len, total);

    /* ── 全双工 SPI 传输 ── */
    slave_ctrl_frame_t recv;
    memset(&recv, 0, sizeof(recv));

    rt_mutex_take(&g_spi_mutex_internal, RT_WAITING_FOREVER);

    rt_pin_write(SPI_CS_PIN, PIN_LOW);
    rt_hw_us_delay(50);

    rt_ssize_t ret = rt_spi_transfer(spi_dev, &frame, &recv, sizeof(wifi_config_frame_t));

    rt_hw_us_delay(50);
    rt_pin_write(SPI_CS_PIN, PIN_HIGH);

    rt_mutex_release(&g_spi_mutex_internal);

    if (ret != sizeof(wifi_config_frame_t)) {
        LOG_E("WiFi config SPI transfer failed: expected %u, got %d",
              (unsigned)sizeof(wifi_config_frame_t), (int)ret);
        return -RT_ERROR;
    }

    /* ── 验证响应 ── */
    if (recv.head == 0x55AA && recv.tail == 0xAA55) {
        LOG_I("WiFi config frame sent — slave response cmd=0x%02X", recv.cmd);
    } else {
        LOG_W("WiFi config frame sent but slave response bad: head=0x%04X tail=0x%04X",
              recv.head, recv.tail);
    }

    /* ── 快速轮询：3 次 × 150ms 间隔，用 dummy 传感器帧探测 WiFi 结果 ── */
    {
        pump_frame_t dummy;
        slave_ctrl_frame_t poll_recv;

        for (int i = 0; i < 3; i++) {
            rt_thread_mdelay(150);

            memset(&dummy, 0, sizeof(dummy));
            dummy.head = 0xAA55;
            dummy.tail = 0x55AA;

            memset(&poll_recv, 0, sizeof(poll_recv));

            rt_mutex_take(&g_spi_mutex_internal, RT_WAITING_FOREVER);
            rt_pin_write(SPI_CS_PIN, PIN_LOW);
            rt_hw_us_delay(50);

            rt_ssize_t poll_ret = rt_spi_transfer(spi_dev, &dummy, &poll_recv,
                                                   sizeof(pump_frame_t));

            rt_hw_us_delay(50);
            rt_pin_write(SPI_CS_PIN, PIN_HIGH);
            rt_mutex_release(&g_spi_mutex_internal);

            if (poll_ret != sizeof(pump_frame_t)) continue;

            if (poll_recv.head == 0x55AA && poll_recv.tail == 0xAA55) {
                uint8_t cmd = poll_recv.cmd;
                uint8_t wif_res = spi_sender_check_wifi_result(cmd);
                if (wif_res != WIFI_RESULT_NONE) {
                    LOG_I("WiFi config quick-poll SUCCESS: result=0x%02X (attempt %d)",
                          wif_res, i + 1);
                    return (int)wif_res;  /* 返回结果码，UI 可直接显示 */
                }
            }
        }
    }

    LOG_I("WiFi config quick-poll: no immediate result (will arrive via async path)");
    return RT_EOK;
}

/**
 * @brief  通过 SPI 发送诊断配置帧，并接收从机控制命令
 *
 * 帧头 0xA55C 与传感器帧 (0xAA55)、频谱帧 (0xA55B) 区分。
 * 从机始终回复 slave_ctrl_frame_t（全双工），控制命令接收路径不受影响。
 */
void spi_sender_send_diag_config(const diag_config_frame_t *cfg,
                                  uint8_t *recv_cmd, uint8_t *recv_sub_cmd,
                                  uint32_t *recv_vib_thr, int16_t *recv_cur_thr,
                                  int32_t *recv_temp_thr,
                                  uint16_t *recv_rpm_min, uint16_t *recv_rpm_max,
                                  diag_config_frame_t *recv_diag)
{
    /* ── 构建诊断配置帧 ── */
    diag_config_frame_t frame;
    if (cfg) {
        memcpy(&frame, cfg, sizeof(frame));
    } else {
        memset(&frame, 0, sizeof(frame));
    }
    frame.head = FRAME_HEAD_DIAG_CONFIG;
    frame.tail = 0x55AA;

    /* ── 全双工传输 ── */
    slave_ctrl_frame_t recv;
    memset(&recv, 0, sizeof(recv));

    if (send_frame(&frame, &recv) != RT_EOK) {
        *recv_cmd = 0xFF;
        if (recv_sub_cmd) *recv_sub_cmd = 0;
        return;
    }

    /* ── 验证接收帧完整性 ── */
    if (recv.head == 0x55AA && recv.tail == 0xAA55) {
        *recv_cmd = recv.cmd;
        if (recv_sub_cmd) *recv_sub_cmd = recv.sub_cmd;

        if (recv.sub_cmd == CMD_THRESHOLD_UPDATE) {
            if (recv_vib_thr)  *recv_vib_thr  = recv.vib_threshold;
            if (recv_cur_thr)  *recv_cur_thr  = recv.cur_threshold;
            if (recv_temp_thr) *recv_temp_thr = recv.temp_threshold;
        }
        if (recv.sub_cmd == CMD_FFT_CONFIG_UPDATE) {
            if (recv_rpm_min) *recv_rpm_min = recv.rpm_1x_min_hz;
            if (recv_rpm_max) *recv_rpm_max = recv.rpm_1x_max_hz;
        }
        /* 网页端全部诊断配置更新 (sub_cmd=0x22)
         * — 26 字节配置参数从 recv offset 4 直接 memcpy 到 recv_diag offset 2
         *   (两者字段布局一致，见 spi_sender.h 注释) */
        if (recv.sub_cmd == CMD_DIAG_CONFIG_UPDATE && recv_diag) {
            memset(recv_diag, 0, sizeof(*recv_diag));
            recv_diag->head = FRAME_HEAD_DIAG_CONFIG;
            recv_diag->tail = 0x55AA;
            recv_diag->diag_config_modified = 1;
            /* 26 字节: rpm_min/rpm_max + 10 个诊断参数 */
            memcpy((uint8_t *)recv_diag + 2, (uint8_t *)&recv + 4, 26);
            LOG_D("Slave diag config update received");
        }
    } else {
        *recv_cmd = 0xFF;
        if (recv_sub_cmd) *recv_sub_cmd = 0;
    }
}
