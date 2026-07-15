/**
 * @file    main.c
 * @brief   ESP32-S3 水泵预测性维护项目
 *          异步双任务 + 远程控制 + 状态反馈 + 主控离线检测 + 无限WiFi重连
 *          + LCD 触摸 WiFi 修改（主控端通过 SPI 发送新凭据）
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "mqtt_client.h"
#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "hal/spi_types.h"

/* ==================== 配置宏定义 ==================== */
#define WIFI_SSID           "czl"
#define WIFI_PASS           "20060515"

#define MQTT_BROKER_URL     "mqtt://broker.emqx.io:1883"
#define MQTT_TOPIC_PUB      "/pump/status"
#define MQTT_TOPIC_CTRL     "/pump/control"
#define MQTT_TOPIC_THRESHOLD "/pump/threshold"      /* 网页端 → 阈值修改 */
#define MQTT_TOPIC_WIFICFG   "/pump/wificonfig"     /* 网页端 → WiFi 配置 */

/* ====== SPI 从机配置宏 ====== */
#define SPI_SLAVE_HOST      SPI2_HOST
#define SPI_SLAVE_MOSI      11
#define SPI_SLAVE_MISO      13
#define SPI_SLAVE_SCLK      12
#define SPI_SLAVE_CS        10

/* 主控离线判定阈值（单位：毫秒） */
#define MAIN_CTRL_TIMEOUT_MS    5000    // 5 秒无 SPI 数据认为主控离线
/* 主控离线心跳发送间隔（单位：毫秒） */
#define OFFLINE_HEARTBEAT_MS    1000    // 每秒发一次

/* WiFi 配置超时（单位：毫秒） */
#define WIFI_CONFIG_TIMEOUT_MS  10000
#define WIFI_CONFIG_MAX_ATTEMPTS   1

/*
 * WiFi 凭据版本号 — 修改 WIFI_SSID / WIFI_PASS 后请 +1。
 * 启动时若 NVS 版本与代码版本不一致，自动用编译时默认值覆盖 NVS。
 */
#define WIFI_CONFIG_VERSION     2

static const char *TAG = "PUMP_NET";
static EventGroupHandle_t s_wifi_event_group;

#define WIFI_CONNECTED_BIT      BIT0
#define WIFI_FAIL_BIT           BIT1   // 实际不再使用

/* ==================== 报警原因位标志 ==================== */
#define ALARM_REASON_VIB   0x01
#define ALARM_REASON_TEMP  0x02
#define ALARM_REASON_CUR   0x04
#define ALARM_REASON_LOCAL 0x08   /* 本地 LCD 按钮停止 */

/* ==================== 传感器故障位标志 ==================== */
#define SENSOR_FAULT_MPU6050  0x01
#define SENSOR_FAULT_DS18B20  0x02
#define SENSOR_FAULT_INA219   0x04

/* ==================== 帧类型 magic number ==================== */
#define FRAME_HEAD_SENSOR       0xAA55   /* 传感器数据帧 */
#define FRAME_HEAD_WIFI_CONFIG  0xA55A   /* WiFi 配置帧 */

/* ==================== 从机→主控 子命令码 ==================== */
#define CMD_THRESHOLD_UPDATE    0x20   /* 网页端阈值更新 */
#define CMD_FFT_CONFIG_UPDATE   0x21   /* 网页端 FFT 配置更新 */
#define CMD_DIAG_CONFIG_UPDATE  0x22   /* 网页端 全部诊断配置更新 */

/* ==================== WiFi 配置响应命令 ==================== */
#define CMD_WIFI_OK         0x10
#define CMD_WIFI_FAIL       0x11
#define CMD_WIFI_BADFMT     0x12

/* NVS 存储 key */
#define NVS_NAMESPACE       "wifi_cfg"
#define NVS_KEY_SSID        "ssid"
#define NVS_KEY_PASS        "pass"
#define NVS_KEY_BACK_SSID   "back_ssid"
#define NVS_KEY_BACK_PASS   "back_pass"
#define NVS_KEY_CFG_VER     "cfg_ver"

/* ==================== 定长二进制帧结构体 (64 字节 packed) ==================== */
typedef struct __attribute__((packed)) {
    uint16_t head;          /* 0xAA55 */
    int16_t  acc_x;
    int16_t  acc_y;
    int16_t  acc_z;
    uint32_t sq_sum;
    int16_t  temp;          /* 0.1°C */
    int16_t  current_ma;    /* mA */
    uint16_t voltage_mv;    /* mV */
    uint16_t power_mw;      /* mW */
    uint8_t  alarm_reason;  /* 位标志 */
    uint8_t  sensor_fault;  /* 位标志 */
    uint8_t  pump_state;    /* bit7=复位通知 */
    uint8_t  fault_type;    /* FFT诊断故障类型 */
    uint32_t runtime_seconds;      /* 设备运行时间 (秒) */
    uint16_t fault_cnt_imbalance;    /* 不平衡次数 */
    uint16_t fault_cnt_misalignment; /* 不对中次数 */
    uint16_t fault_cnt_cavitation;   /* 汽蚀次数 */
    uint16_t fault_cnt_dryrun;       /* [废弃] 空转 */
    uint16_t fault_cnt_bearing;      /* 轴承故障次数 */
    uint16_t alarm_cnt_vib;          /* 异常振动报警次数 */
    uint16_t alarm_cnt_temp;         /* 温度过高报警次数 */
    uint32_t vib_threshold;          /* 振动阈值 (加速度平方和) */
    int16_t  cur_threshold;          /* 电流阈值 (mA) */
    int32_t  temp_threshold;         /* 温度阈值 (0.1°C) */
    uint8_t  threshold_modified;     /* 1=阈值已被用户修改 */
    uint16_t rpm_1x_min_hz;          /* FFT 1X基频搜索下限 (×10, Hz) */
    uint16_t rpm_1x_max_hz;          /* FFT 1X基频搜索上限 (×10, Hz) */
    uint8_t  fft_config_modified;    /* 1=FFT配置已被用户修改 */
    uint8_t  suggestion_fault;       /* FFT持续诊断建议类型(0=无) */
    uint16_t fft_last_rpm;           /* 最近一次 FFT 估算转速(RPM) */
    uint8_t  spare[1];               /* 预留 */
    uint16_t tail;          /* 0x55AA */
} pump_frame_t;  /* 64 字节 */

/* WiFi 配置帧（与主控端 wifi_config_frame_t 内存布局一致，64 字节） */
typedef struct __attribute__((packed)) {
    uint16_t head;          /* 0xA55A */
    uint8_t  total_len;     /* SSID + '\0' + Password 总长度 */
    uint8_t  seq;           /* 0xFF = 单帧, 0x00..0xFE = 分包序号 */
    uint8_t  payload[49];   /* SSID\0Password */
    uint8_t  spare[9];      /* 扩展至 64 字节 */
    uint16_t tail;          /* 0x5AA5 */
} wifi_config_frame_t;  /* 64 字节 */

/* FFT 频谱分片帧（与主控端 fft_spectrum_frame_t 内存布局一致，64 字节） */
#define FRAME_HEAD_FFT_SPECTRUM  0xA55B
#define FFT_SPECTRUM_CHUNK_BINS  30
#define FFT_SPECTRUM_CHUNKS      4

typedef struct __attribute__((packed)) {
    uint16_t head;           /* 0xA55B */
    uint8_t  chunk_id;       /* 0-3: 当前分片编号 */
    uint8_t  total_chunks;   /* 4: 总分片数 */
    uint16_t bins[FFT_SPECTRUM_CHUNK_BINS]; /* 30 个频谱 bin */
} fft_spectrum_frame_t;  /* 64 字节 */

/* 诊断配置帧（与主控端 diag_config_frame_t 内存布局一致，64 字节） */
#define FRAME_HEAD_DIAG_CONFIG  0xA55C

typedef struct __attribute__((packed)) {
    uint16_t head;                      /* 0xA55C */
    uint16_t rpm_1x_min_hz;             /* ×10 Hz */
    uint16_t rpm_1x_max_hz;             /* ×10 Hz */
    uint16_t cavitation_hf_ratio;       /* ×1000 */
    uint16_t misalignment_2x1x_ratio;   /* ×100 */
    uint16_t imbalance_2x1x_max;        /* ×100 */
    uint16_t bearing_freq_multiplier;  /* ×10 */
    uint16_t bearing_amp_ratio;        /* ×1000 */
    uint16_t harmonic_tolerance_hz;     /* ×10 */
    uint16_t peak_prominence_min;       /* ×10 */
    uint32_t total_energy_threshold;    /* raw */
    uint16_t harmonic_search_half_width_hz; /* ×10 */
    uint16_t harmonic_search_min_hz;         /* ×10 */
    uint8_t  diag_config_modified;
    uint8_t  spare[31];
    uint16_t tail;                      /* 0x55AA */
} diag_config_frame_t;  /* 64 字节 */

/* SPI 接收联合体（同一 64 字节缓冲区，按帧类型解释） */
typedef union {
    pump_frame_t         sensor;
    wifi_config_frame_t  wifi_cfg;
    fft_spectrum_frame_t fft_spec;
    diag_config_frame_t  diag_cfg;
    uint8_t              raw[64];
} spi_recv_union_t;

/* ==================== 全局变量 ==================== */
static int s_retry_num = 0;                 // 仅用于日志，不再限制重连次数
static pump_frame_t g_shared_pump_data;
static bool g_new_data_flag = false;
static SemaphoreHandle_t g_data_mutex = NULL;

static uint8_t pump_cmd = 1;                // 远程控制命令：1=启动，0=停止

static esp_mqtt_client_handle_t mqtt_client = NULL;

// 主控离线检测相关
static TickType_t g_last_spi_tick = 0;      // 最后一次收到 SPI 数据的 tick
static bool g_main_ctrl_online = false;     // 主控是否在线
static SemaphoreHandle_t g_spi_tick_mutex = NULL;  // 保护 g_last_spi_tick 和 g_main_ctrl_online

/* WiFi 配置相关 */
static bool        g_wifi_config_pending  = false;  /* 有待处理的 WiFi 配置 */
static bool        g_wifi_configuring     = false;  /* 配置进行中（阻止事件回调插队重连） */
static uint8_t     g_wifi_config_result   = 0;      /* 0=未就绪, 0x10=成功, 0x11=失败, 0x12=格式错误 */
static int         g_wifi_result_retries  = 0;      /* 结果重发计数（确保主控端收到） */
#define WIFI_RESULT_RETRY_MAX   5                   /* 最多重发 5 次 */
static char        g_new_ssid[33]         = {0};    /* 新 WiFi SSID（最多 32 字符） */
static char        g_new_pass[33]         = {0};    /* 新 WiFi 密码（最多 32 字符） */
static SemaphoreHandle_t g_wifi_cfg_mutex = NULL;   /* 保护 WiFi 配置数据 */
static bool        g_wifi_got_ip_flag     = false;  /* IP 获取标志（由事件回调设置） */
static SemaphoreHandle_t g_wifi_disconnect_sem = NULL;  /* 断开完成信号量 */
static bool        g_wifi_connect_failed  = false;  /* 连接失败标志（auth fail / ap not found） */

/* WiFi 配置结果反馈（供网页端查询） */
static uint8_t     g_last_wifi_result      = 0;      /* 最近一次 WiFi 配置结果码 */
static uint32_t    g_last_wifi_result_time = 0;      /* 结果产生时间戳（秒） */

/* 网页端阈值更新相关 */
static bool        g_threshold_pending    = false;  /* 有待发送给主控的阈值更新 */
static uint32_t    g_web_vib_threshold    = 0;      /* 网页端设定的振动阈值 */
static int16_t     g_web_cur_threshold    = 0;      /* 网页端设定的电流阈值 (mA) */
static int32_t     g_web_temp_threshold   = 0;      /* 网页端设定的温度阈值 (0.1°C) */
static int         g_threshold_retries    = 0;      /* 阈值重发计数 */
#define THRESHOLD_RETRY_MAX    10                   /* 最多重发 10 次 */

/* 网页端 FFT 配置更新相关 */
static bool        g_fft_config_pending   = false;  /* 有待发送给主控的 FFT 配置更新 */
static uint16_t    g_web_rpm_1x_min_hz    = 0;      /* 网页端设定的 1X 下限 (×10 Hz) */
static uint16_t    g_web_rpm_1x_max_hz    = 0;      /* 网页端设定的 1X 上限 (×10 Hz) */
static int         g_fft_config_retries    = 0;      /* FFT 配置重发计数 */
#define FFT_CONFIG_RETRY_MAX  10                    /* 最多重发 10 次 */

/* 网页端全部诊断配置更新相关 */
static bool        g_diag_config_pending  = false;
static diag_config_frame_t g_web_diag_cfg;
static int         g_diag_config_retries  = 0;
#define DIAG_CONFIG_RETRY_MAX  10

/* 从主控端接收的诊断配置（供网页显示） */
static diag_config_frame_t g_master_diag_cfg;
static bool                g_master_diag_updated = false;

/* FFT 频谱数据（SPI 从机分片重组） */
static uint16_t g_fft_spectrum[120];
static bool     g_fft_spectrum_updated = false;

/* ==================== 前向声明 ==================== */
static void process_wifi_config(void);

/* ==================== WiFi 凭据 NVS 读写 ==================== */

static void nvs_save_wifi(const char *ssid, const char *pass)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_str(handle, NVS_KEY_SSID, ssid);
        nvs_set_str(handle, NVS_KEY_PASS, pass);
        nvs_set_u8(handle, NVS_KEY_CFG_VER, WIFI_CONFIG_VERSION);
        nvs_commit(handle);
        nvs_close(handle);
        ESP_LOGI(TAG, "WiFi saved to NVS: SSID=%s (ver=%u)", ssid, WIFI_CONFIG_VERSION);
    }
}

static esp_err_t nvs_load_wifi(char *ssid_out, size_t ssid_len,
                                char *pass_out, size_t pass_len)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) return err;

    size_t len = ssid_len;
    err = nvs_get_str(handle, NVS_KEY_SSID, ssid_out, &len);
    if (err != ESP_OK) { nvs_close(handle); return err; }

    len = pass_len;
    err = nvs_get_str(handle, NVS_KEY_PASS, pass_out, &len);
    nvs_close(handle);
    return err;
}

static void nvs_save_backup_wifi(const char *ssid, const char *pass)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_str(handle, NVS_KEY_BACK_SSID, ssid);
        nvs_set_str(handle, NVS_KEY_BACK_PASS, pass);
        nvs_commit(handle);
        nvs_close(handle);
    }
}

/* ==================== 字符校验 ==================== */

/**
 * @brief 检查字符串是否仅包含可打印 ASCII 字符（0x20-0x7E）
 */
static bool validate_ascii_printable(const char *str, int max_len)
{
    if (!str) return false;
    int len = strlen(str);
    if (len < 1 || len > max_len) return false;

    for (int i = 0; i < len; i++) {
        uint8_t c = (uint8_t)str[i];
        if (c < 0x20 || c > 0x7E) {
            ESP_LOGW(TAG, "Invalid char 0x%02X at position %d", c, i);
            return false;
        }
    }
    return true;
}

/* ==================== WiFi 配置处理（在 MQTT 任务上下文中运行） ==================== */

static void process_wifi_config(void)
{
    char ssid[33] = {0};
    char pass[33] = {0};
    bool has_config = false;

    /* 获取待处理的 WiFi 配置 */
    if (xSemaphoreTake(g_wifi_cfg_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (g_wifi_config_pending) {
            strncpy(ssid, g_new_ssid, sizeof(ssid) - 1);
            strncpy(pass, g_new_pass, sizeof(pass) - 1);
            has_config = true;
        }
        xSemaphoreGive(g_wifi_cfg_mutex);
    }

    if (!has_config) return;

    /* 标记配置进行中，阻止 event handler 自动重连插队 */
    g_wifi_configuring = true;

    ESP_LOGI(TAG, "=== WiFi Config Processing ===");
    ESP_LOGI(TAG, "New SSID: %s", ssid);

    /* ── ① 备份当前 WiFi 凭据 ── */
    char old_ssid[33] = {0};
    char old_pass[33] = {0};
    if (nvs_load_wifi(old_ssid, sizeof(old_ssid), old_pass, sizeof(old_pass)) != ESP_OK) {
        /* NVS 中没有，使用编译时默认值 */
        strncpy(old_ssid, WIFI_SSID, sizeof(old_ssid) - 1);
        strncpy(old_pass, WIFI_PASS, sizeof(old_pass) - 1);
    }
    nvs_save_backup_wifi(old_ssid, old_pass);
    ESP_LOGI(TAG, "Backup saved: SSID=%s", old_ssid);

    /* ── ② 尝试连接新 WiFi（最多 WIFI_CONFIG_MAX_ATTEMPTS 次） ── */
    bool success = false;

    for (int attempt = 1; attempt <= WIFI_CONFIG_MAX_ATTEMPTS; attempt++) {
        ESP_LOGI(TAG, "--- Attempt %d/%d ---", attempt, WIFI_CONFIG_MAX_ATTEMPTS);

        esp_err_t ret = esp_wifi_disconnect();
        ESP_LOGI(TAG, "Disconnected, ret=%d", ret);

        /* 清掉可能残留的旧断开信号，然后等待本次断开事件完成 */
        xSemaphoreTake(g_wifi_disconnect_sem, 0);
        if (xSemaphoreTake(g_wifi_disconnect_sem, pdMS_TO_TICKS(5000)) != pdTRUE) {
            ESP_LOGW(TAG, "Disconnect wait timed out, proceeding anyway");
        }

        wifi_config_t wifi_cfg = {0};
        strncpy((char *)wifi_cfg.sta.ssid, ssid, sizeof(wifi_cfg.sta.ssid) - 1);
        strncpy((char *)wifi_cfg.sta.password, pass, sizeof(wifi_cfg.sta.password) - 1);
        wifi_cfg.sta.threshold.authmode = WIFI_AUTH_WPA_WPA2_PSK;
        wifi_cfg.sta.pmf_cfg.capable = true;
        wifi_cfg.sta.pmf_cfg.required = false;
        wifi_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;

        ret = esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_set_config failed: %d", ret);
            g_wifi_config_result = CMD_WIFI_BADFMT;
            g_wifi_result_retries = WIFI_RESULT_RETRY_MAX;
            goto restore_old_wifi;
        }

        g_wifi_got_ip_flag = false;
        g_wifi_connect_failed = false;
        ret = esp_wifi_connect();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_connect failed: %d", ret);
            goto restore_old_wifi;
        }
        ESP_LOGI(TAG, "Connecting to '%s' ...", ssid);

        /* 等待连接结果（超时 10 秒，检测 IP 获取或早期失败） */
        TickType_t start = xTaskGetTickCount();
        while ((xTaskGetTickCount() - start) * portTICK_PERIOD_MS < WIFI_CONFIG_TIMEOUT_MS) {
            if (g_wifi_got_ip_flag) {
                success = true;
                break;
            }
            if (g_wifi_connect_failed) {
                ESP_LOGW(TAG, "WiFi connect failed early (auth reject / AP not found)");
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }

        if (success) break;

        ESP_LOGW(TAG, "Attempt %d/%d timed out", attempt, WIFI_CONFIG_MAX_ATTEMPTS);
    }

    /* ── ③ 处理结果 ── */
    if (success) {
        ESP_LOGI(TAG, "WiFi config SUCCESS — connected to %s", ssid);
        nvs_save_wifi(ssid, pass);          /* 持久化新凭据 */
        nvs_save_backup_wifi("", "");       /* 清除备份（已不需要） */
        g_wifi_config_result = CMD_WIFI_OK;
        g_wifi_result_retries = WIFI_RESULT_RETRY_MAX;
    } else {
        ESP_LOGW(TAG, "WiFi config FAILED after %d attempts", WIFI_CONFIG_MAX_ATTEMPTS);

    restore_old_wifi:
        /* 恢复旧 WiFi */
        ESP_LOGW(TAG, "Restoring old WiFi: SSID=%s", old_ssid);
        esp_wifi_disconnect();

        /* 清残留信号 + 等待本次断开完成 */
        xSemaphoreTake(g_wifi_disconnect_sem, 0);
        xSemaphoreTake(g_wifi_disconnect_sem, pdMS_TO_TICKS(5000));

        wifi_config_t old_cfg = {0};
        strncpy((char *)old_cfg.sta.ssid, old_ssid, sizeof(old_cfg.sta.ssid) - 1);
        strncpy((char *)old_cfg.sta.password, old_pass, sizeof(old_cfg.sta.password) - 1);
        old_cfg.sta.threshold.authmode = WIFI_AUTH_WPA_WPA2_PSK;
        old_cfg.sta.pmf_cfg.capable = true;
        old_cfg.sta.pmf_cfg.required = false;
        old_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;

        esp_wifi_set_config(WIFI_IF_STA, &old_cfg);
        esp_wifi_connect();   /* 触发无限重连 */

        if (g_wifi_config_result == 0) {
            g_wifi_config_result = CMD_WIFI_FAIL;
            g_wifi_result_retries = WIFI_RESULT_RETRY_MAX;
        }
    }

    /* 记录结果供网页端查询 */
    g_last_wifi_result      = g_wifi_config_result;
    g_last_wifi_result_time = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;

    /* 清除 pending 标志 */
    if (xSemaphoreTake(g_wifi_cfg_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_wifi_config_pending = false;
        xSemaphoreGive(g_wifi_cfg_mutex);
    }
    g_wifi_configuring = false;

    ESP_LOGI(TAG, "=== WiFi Config Done (result=0x%02X) ===", g_wifi_config_result);
}

/* ==================== MQTT 事件回调 ==================== */
static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED: {
            ESP_LOGI(TAG, "MQTT_EVENT_CONNECTED");
            const char *online_msg = "{\"device\":\"esp32s3_pump_co\",\"status\":\"online\"}";
            esp_mqtt_client_publish(mqtt_client, MQTT_TOPIC_PUB, online_msg, 0, 1, 0);
            esp_mqtt_client_subscribe(mqtt_client, MQTT_TOPIC_CTRL, 0);
            esp_mqtt_client_subscribe(mqtt_client, MQTT_TOPIC_THRESHOLD, 0);
            esp_mqtt_client_subscribe(mqtt_client, MQTT_TOPIC_WIFICFG, 0);
            break;
        }
        case MQTT_EVENT_DATA: {
            char topic[64] = {0};
            char data[512] = {0};
            snprintf(topic, sizeof(topic), "%.*s", event->topic_len, event->topic);
            snprintf(data, sizeof(data), "%.*s", event->data_len, event->data);
            ESP_LOGI(TAG, "MQTT CMD received: topic=%s, data=%s", topic, data);

            /* ── 水泵控制命令 (/pump/control) ── */
            if (strstr(topic, "control")) {
                if (strstr(data, "\"start\"")) {
                    pump_cmd = 1;
                    ESP_LOGI(TAG, "Pump CMD -> START");
                } else if (strstr(data, "\"stop\"")) {
                    pump_cmd = 0;
                    ESP_LOGI(TAG, "Pump CMD -> STOP");
                }
            }
            /* ── 阈值修改 (/pump/threshold) ── */
            else if (strstr(topic, "threshold")) {
                /* 解析 JSON: {"vib_threshold":1200000,"cur_threshold":200,"temp_threshold":270} */
                /* 电流单位 mA，温度单位 0.1°C，振动为原始平方和 */
                uint32_t vib = 0;
                int16_t cur = 0;
                int32_t tmp = 0;
                bool parsed = false;

                /* 简单 JSON 解析（避免引入 cJSON 依赖） */
                char *p;
                p = strstr(data, "\"vib_threshold\"");
                if (p) {
                    p = strchr(p, ':');
                    if (p) vib = (uint32_t)strtoul(p + 1, NULL, 10);
                    parsed = true;
                }
                p = strstr(data, "\"cur_threshold\"");
                if (p) {
                    p = strchr(p, ':');
                    if (p) cur = (int16_t)strtol(p + 1, NULL, 10);
                    parsed = true;
                }
                p = strstr(data, "\"temp_threshold\"");
                if (p) {
                    p = strchr(p, ':');
                    if (p) tmp = (int32_t)strtol(p + 1, NULL, 10);
                    parsed = true;
                }

                /* FFT 配置字段 (rpm_1x_min_hz / rpm_1x_max_hz, 单位 ×10 Hz) */
                uint16_t rpm_min = 0, rpm_max = 0;
                bool fft_parsed = false;
                p = strstr(data, "\"rpm_1x_min_hz\"");
                if (p) {
                    p = strchr(p, ':');
                    if (p) { rpm_min = (uint16_t)strtoul(p + 1, NULL, 10); fft_parsed = true; }
                }
                p = strstr(data, "\"rpm_1x_max_hz\"");
                if (p) {
                    p = strchr(p, ':');
                    if (p) { rpm_max = (uint16_t)strtoul(p + 1, NULL, 10); fft_parsed = true; }
                }

                if (parsed) {
                    if (xSemaphoreTake(g_wifi_cfg_mutex, portMAX_DELAY) == pdTRUE) {
                        g_web_vib_threshold  = vib;
                        g_web_cur_threshold  = cur;
                        g_web_temp_threshold = tmp;
                        g_threshold_pending  = true;
                        g_threshold_retries  = THRESHOLD_RETRY_MAX;
                        xSemaphoreGive(g_wifi_cfg_mutex);
                    }
                    ESP_LOGI(TAG, "Threshold update from web: vib=%lu cur=%d tmp=%ld",
                             (unsigned long)vib, (int)cur, (long)tmp);
                }
                if (fft_parsed) {
                    if (xSemaphoreTake(g_wifi_cfg_mutex, portMAX_DELAY) == pdTRUE) {
                        g_web_rpm_1x_min_hz   = rpm_min;
                        g_web_rpm_1x_max_hz   = rpm_max;
                        g_fft_config_pending   = true;
                        g_fft_config_retries    = FFT_CONFIG_RETRY_MAX;
                        xSemaphoreGive(g_wifi_cfg_mutex);
                    }
                    ESP_LOGI(TAG, "FFT config from web: rpm_1x_min=%u.%u Hz, rpm_1x_max=%u.%u Hz",
                             rpm_min / 10, rpm_min % 10, rpm_max / 10, rpm_max % 10);
                }

                /* 扩展诊断配置字段 (pump_diag_config_t 全部参数) */
                bool diag_parsed = false;
                memset(&g_web_diag_cfg, 0, sizeof(g_web_diag_cfg));

                #define PARSE_U16(field, json_key) do { \
                    p = strstr(data, "\"" json_key "\""); \
                    if (p) { p = strchr(p, ':'); if (p) { \
                        g_web_diag_cfg.field = (uint16_t)strtoul(p + 1, NULL, 10); \
                        diag_parsed = true; } \
                    } } while(0)

                #define PARSE_U32(field, json_key) do { \
                    p = strstr(data, "\"" json_key "\""); \
                    if (p) { p = strchr(p, ':'); if (p) { \
                        g_web_diag_cfg.field = (uint32_t)strtoul(p + 1, NULL, 10); \
                        diag_parsed = true; } \
                    } } while(0)

                PARSE_U16(rpm_1x_min_hz, "rpm_1x_min_hz");
                PARSE_U16(rpm_1x_max_hz, "rpm_1x_max_hz");
                PARSE_U16(cavitation_hf_ratio, "cavitation_hf_ratio");
                PARSE_U16(misalignment_2x1x_ratio, "misalignment_2x1x_ratio");
                PARSE_U16(imbalance_2x1x_max, "imbalance_2x1x_max");
                PARSE_U16(bearing_freq_multiplier, "bearing_freq_multiplier");
                PARSE_U16(bearing_amp_ratio, "bearing_amp_ratio");
                PARSE_U16(harmonic_tolerance_hz, "harmonic_tolerance_hz");
                PARSE_U16(peak_prominence_min, "peak_prominence_min");
                PARSE_U32(total_energy_threshold, "total_energy_threshold");
                PARSE_U16(harmonic_search_half_width_hz, "harmonic_search_half_width_hz");
                PARSE_U16(harmonic_search_min_hz, "harmonic_search_min_hz");

                #undef PARSE_U16
                #undef PARSE_U32

                if (diag_parsed) {
                    if (xSemaphoreTake(g_wifi_cfg_mutex, portMAX_DELAY) == pdTRUE) {
                        g_diag_config_pending = true;
                        g_diag_config_retries = DIAG_CONFIG_RETRY_MAX;
                        /* 0x22 已含 rpm_min/rpm_max，抑制冗余的 0x21 命令
                         * 修复：网页修改FFT高级参数后三端协作不正常的根因
                         * 0x21 只发rpm，抢在0x22之前阻塞SPI，导致高级参数延迟/丢失 */
                        g_fft_config_pending = false;
                        xSemaphoreGive(g_wifi_cfg_mutex);
                    }
                    ESP_LOGI(TAG, "Diag config from web: %u params parsed", (unsigned)diag_parsed);
                }
            }
            /* ── WiFi 配置 (/pump/wificonfig) ── */
            else if (strstr(topic, "wificonfig")) {
                /* 解析 JSON: {"ssid":"MyWiFi","password":"MyPassword"} */
                char ssid[33] = {0};
                char pass[33] = {0};

                char *p = strstr(data, "\"ssid\"");
                if (p) {
                    p = strchr(p, '"');       /* "  s  s  i  d  "  */
                    if (p) p = strchr(p + 1, '"');  /* key 闭引号 */
                    if (p) p = strchr(p + 1, '"');  /* value 开引号 */
                    if (p) {
                        char *q = strchr(p + 1, '"');  /* value 闭引号 */
                        if (q) {
                            int len = q - p - 1;
                            if (len > 32) len = 32;
                            memcpy(ssid, p + 1, len);
                            ssid[len] = '\0';
                        }
                    }
                }
                p = strstr(data, "\"password\"");
                if (p) {
                    p = strchr(p, '"');       /* "  p  a  s  s  w  o  r  d  "  */
                    if (p) p = strchr(p + 1, '"');  /* key 闭引号 */
                    if (p) p = strchr(p + 1, '"');  /* value 开引号 */
                    if (p) {
                        char *q = strchr(p + 1, '"');  /* value 闭引号 */
                        if (q) {
                            int len = q - p - 1;
                            if (len > 32) len = 32;
                            memcpy(pass, p + 1, len);
                            pass[len] = '\0';
                        }
                    }
                }

                if (ssid[0] != '\0') {
                    ESP_LOGI(TAG, "WiFi config from web: SSID='%s'", ssid);
                    if (xSemaphoreTake(g_wifi_cfg_mutex, portMAX_DELAY) == pdTRUE) {
                        strncpy(g_new_ssid, ssid, sizeof(g_new_ssid) - 1);
                        strncpy(g_new_pass, pass, sizeof(g_new_pass) - 1);
                        g_wifi_config_pending = true;
                        g_wifi_config_result = 0;
                        g_last_wifi_result = 0;   /* 清除旧结果，防止网页端误读 */
                        xSemaphoreGive(g_wifi_cfg_mutex);
                    }
                } else {
                    ESP_LOGW(TAG, "WiFi config from web: SSID empty, ignored");
                }
            }
            break;
        }
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "MQTT_EVENT_DISCONNECTED");
            break;
        default:
            break;
    }
}

static void mqtt_app_start(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker = { .address.uri = MQTT_BROKER_URL },
    };
    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    if (mqtt_client == NULL) return;
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);
}

/* ==================== 任务 1：SPI 硬件接收 + 回传命令 ==================== */
static void spi_slave_task(void *pvParameters)
{
    ESP_LOGI(TAG, "[SPI Task] Started on Core %d, frame_size=%u bytes (expected 55)",
             xPortGetCoreID(), (unsigned)sizeof(pump_frame_t));

    spi_recv_union_t local_recv;
    /* SPI 从机响应帧 (64B): head(2) + cmd(1) + sub_cmd(1) + payload(多态复用)
     * sub_cmd=0x20: vib_thr(4) + cur_thr(2) + temp_thr(4) — 偏移 4-13
     * sub_cmd=0x21: 额外 rpm_1x_min(2) + rpm_1x_max(2) — 偏移 14-17
     * sub_cmd=0x22: 复用偏移 4-29 传输全部 12 个诊断参数
     * 其余为保留/填充 + tail(2) */
    uint8_t send_buf[64] = {0};

    while (1) {
        memset(send_buf, 0, sizeof(send_buf));
        /* head = 0x55AA (小端序: 低字节在前) */
        send_buf[0] = 0xAA;  /* head low byte */
        send_buf[1] = 0x55;  /* head high byte */
        send_buf[2] = pump_cmd;
        /* send_buf[3] = sub_cmd, 默认为 0 */

        /* 检查是否有网页端阈值更新需要发送给主控 */
        {
            bool has_threshold = false;
            uint32_t vib_thr = 0;
            int16_t  cur_thr = 0;
            int32_t  tmp_thr = 0;
            if (xSemaphoreTake(g_wifi_cfg_mutex, 0) == pdTRUE) {
                if (g_threshold_pending) {
                    has_threshold = true;
                    vib_thr = g_web_vib_threshold;
                    cur_thr = g_web_cur_threshold;
                    tmp_thr = g_web_temp_threshold;
                    g_threshold_retries--;
                    if (g_threshold_retries <= 0) {
                        g_threshold_pending = false;
                        ESP_LOGI(TAG, "[Thr] Retries exhausted, cleared");
                    }
                }
                xSemaphoreGive(g_wifi_cfg_mutex);
            }
            if (has_threshold) {
                send_buf[3] = CMD_THRESHOLD_UPDATE;  /* sub_cmd = 0x20 */
                /* vib_threshold (uint32_t LE) at offset 4..7 */
                send_buf[4] = (uint8_t)(vib_thr & 0xFF);
                send_buf[5] = (uint8_t)((vib_thr >> 8) & 0xFF);
                send_buf[6] = (uint8_t)((vib_thr >> 16) & 0xFF);
                send_buf[7] = (uint8_t)((vib_thr >> 24) & 0xFF);
                /* cur_threshold (int16_t LE) at offset 8..9 */
                send_buf[8] = (uint8_t)(cur_thr & 0xFF);
                send_buf[9] = (uint8_t)((cur_thr >> 8) & 0xFF);
                /* temp_threshold (int32_t LE) at offset 10..13 */
                send_buf[10] = (uint8_t)(tmp_thr & 0xFF);
                send_buf[11] = (uint8_t)((tmp_thr >> 8) & 0xFF);
                send_buf[12] = (uint8_t)((tmp_thr >> 16) & 0xFF);
                send_buf[13] = (uint8_t)((tmp_thr >> 24) & 0xFF);
                ESP_LOGI(TAG, "[Thr] Sending update to master: vib=%lu cur=%d tmp=%ld (retries_left=%d)",
                         (unsigned long)vib_thr, (int)cur_thr, (long)tmp_thr, g_threshold_retries);
            }
        }

        /* 检查是否有 WiFi 结果需要发送给主控 */
        {
            uint8_t wifi_res = 0;
            if (xSemaphoreTake(g_wifi_cfg_mutex, 0) == pdTRUE) {
                wifi_res = g_wifi_config_result;
                if (wifi_res != 0) {
                    g_wifi_result_retries--;
                    if (g_wifi_result_retries <= 0) {
                        g_wifi_config_result = 0;  /* 重发次数用尽，清除 */
                        ESP_LOGI(TAG, "[WiFi] Result 0x%02X retries exhausted, cleared", wifi_res);
                    }
                }
                xSemaphoreGive(g_wifi_cfg_mutex);
            }
            if (wifi_res != 0) {
                ESP_LOGI(TAG, "[WiFi] Sending result 0x%02X to master (retries_left=%d)",
                         wifi_res, g_wifi_result_retries);
                send_buf[2] = wifi_res;
            }
        }

        /* 检查是否有网页端 FFT 配置更新需要发送给主控
         * 若 diag_config 也待发送，跳过 FFT config — 0x22 已包含 rpm_min/rpm_max */
        {
            bool has_fft_cfg = false;
            bool diag_also_pending = false;
            uint16_t rpm_min = 0, rpm_max = 0;
            if (xSemaphoreTake(g_wifi_cfg_mutex, 0) == pdTRUE) {
                diag_also_pending = g_diag_config_pending;
                if (g_fft_config_pending && !g_diag_config_pending) {
                    has_fft_cfg = true;
                    rpm_min = g_web_rpm_1x_min_hz;
                    rpm_max = g_web_rpm_1x_max_hz;
                    g_fft_config_retries--;
                    if (g_fft_config_retries <= 0) {
                        g_fft_config_pending = false;
                        ESP_LOGI(TAG, "[FFT-CFG] Retries exhausted, cleared");
                    }
                } else if (g_fft_config_pending && g_diag_config_pending) {
                    /* diag config 已包含 rpm, 丢弃冗余的 FFT config */
                    g_fft_config_pending = false;
                    ESP_LOGI(TAG, "[FFT-CFG] Skipped — diag config pending (includes rpm)");
                }
                xSemaphoreGive(g_wifi_cfg_mutex);
            }
            if (has_fft_cfg) {
                send_buf[3] = CMD_FFT_CONFIG_UPDATE;  /* sub_cmd = 0x21 */
                /* rpm_1x_min_hz (uint16_t LE) at offset 14..15 */
                send_buf[14] = (uint8_t)(rpm_min & 0xFF);
                send_buf[15] = (uint8_t)((rpm_min >> 8) & 0xFF);
                /* rpm_1x_max_hz (uint16_t LE) at offset 16..17 */
                send_buf[16] = (uint8_t)(rpm_max & 0xFF);
                send_buf[17] = (uint8_t)((rpm_max >> 8) & 0xFF);
                ESP_LOGI(TAG, "[FFT-CFG] Sending update to master: "
                         "rpm_1x_min=%u.%u Hz, rpm_1x_max=%u.%u Hz (retries_left=%d)",
                         rpm_min / 10, rpm_min % 10, rpm_max / 10, rpm_max % 10,
                         g_fft_config_retries);
            }
        }

        /* 检查是否有网页端全部诊断配置更新需要发送给主控 */
        if (send_buf[3] == 0) {  /* 仅当无其他 sub_cmd 时才发送 */
            bool has_diag = false;
            diag_config_frame_t diag_snapshot;
            memset(&diag_snapshot, 0, sizeof(diag_snapshot));
            if (xSemaphoreTake(g_wifi_cfg_mutex, 0) == pdTRUE) {
                if (g_diag_config_pending) {
                    has_diag = true;
                    memcpy(&diag_snapshot, &g_web_diag_cfg, sizeof(diag_snapshot));
                    g_diag_config_retries--;
                    if (g_diag_config_retries <= 0) {
                        g_diag_config_pending = false;
                        ESP_LOGI(TAG, "[DIAG-CFG] Retries exhausted, cleared");
                    }
                }
                xSemaphoreGive(g_wifi_cfg_mutex);
            }
            if (has_diag) {
                send_buf[3] = CMD_DIAG_CONFIG_UPDATE;  /* sub_cmd = 0x22 */
                /* 26 字节配置参数写入 send_buf offset 4-29
                 * 字段布局与 diag_config_frame_t offset 2-27 一致 */
                memcpy(send_buf + 4, ((uint8_t *)&diag_snapshot) + 2, 26);
                ESP_LOGI(TAG, "[DIAG-CFG] Sending update to master (retries_left=%d)",
                         g_diag_config_retries);
            }
        }

        /* tail = 0xAA55 (小端序: 低字节在前) at offset 62..63 */
        send_buf[62] = 0x55;  /* tail low byte */
        send_buf[63] = 0xAA;  /* tail high byte */

        memset(&local_recv, 0, sizeof(local_recv));

        spi_slave_transaction_t trans = {
            .length    = sizeof(pump_frame_t) * 8,  /* 64 × 8 = 512 bits */
            .tx_buffer = send_buf,
            .rx_buffer = &local_recv,
        };

        esp_err_t ret = spi_slave_queue_trans(SPI_SLAVE_HOST, &trans, portMAX_DELAY);
        if (ret != ESP_OK) continue;

        spi_slave_transaction_t *ret_trans = NULL;
        ret = spi_slave_get_trans_result(SPI_SLAVE_HOST, &ret_trans, portMAX_DELAY);
        if (ret != ESP_OK) continue;

        size_t recv_len = (ret_trans->trans_len / 8);
        uint16_t head_val = local_recv.raw[0] | ((uint16_t)local_recv.raw[1] << 8);

        if (recv_len == sizeof(pump_frame_t)) {
            /* ── WiFi 配置帧检测（head=0xA55A） ── */
            if (head_val == FRAME_HEAD_WIFI_CONFIG) {
                ESP_LOGI(TAG, "[WiFi CFG] ===== WiFi frame received! =====");
                wifi_config_frame_t *wifi = &local_recv.wifi_cfg;

                ESP_LOGI(TAG, "[WiFi CFG] head=0x%04X total_len=%u seq=0x%02X tail=0x%04X",
                         wifi->head, wifi->total_len, wifi->seq, wifi->tail);

                if (wifi->tail == 0x5AA5 && wifi->total_len > 0 &&
                    wifi->total_len <= 64 && wifi->seq == 0xFF) {

                    /* 解析 SSID\0Password */
                    char ssid[33] = {0};
                    char pass[33] = {0};
                    int null_pos = -1;

                    for (int i = 0; i < 49 && i < wifi->total_len; i++) {
                        if (wifi->payload[i] == 0) { null_pos = i; break; }
                    }

                    if (null_pos > 0 && null_pos < wifi->total_len) {
                        int ssid_len = null_pos;
                        int pass_len = wifi->total_len - null_pos - 1;

                        if (ssid_len <= 32 && pass_len <= 32) {
                            memcpy(ssid, wifi->payload, ssid_len);
                            memcpy(pass, wifi->payload + null_pos + 1, pass_len);
                            ssid[ssid_len] = '\0';
                            pass[pass_len] = '\0';

                            ESP_LOGI(TAG, "[WiFi CFG] SSID='%s' (%d), PASS len=%d",
                                     ssid, ssid_len, pass_len);

                            if (validate_ascii_printable(ssid, 32) &&
                                validate_ascii_printable(pass, 32)) {
                                if (xSemaphoreTake(g_wifi_cfg_mutex, portMAX_DELAY) == pdTRUE) {
                                    strncpy(g_new_ssid, ssid, sizeof(g_new_ssid) - 1);
                                    strncpy(g_new_pass, pass, sizeof(g_new_pass) - 1);
                                    g_wifi_config_pending = true;
                                    g_wifi_config_result = 0;
                                    g_last_wifi_result = 0;   /* 清除旧结果，防止网页端误读 */
                                    xSemaphoreGive(g_wifi_cfg_mutex);
                                    ESP_LOGI(TAG, "[WiFi CFG] Queued for processing");
                                }
                            } else {
                                ESP_LOGW(TAG, "[WiFi CFG] Invalid chars in SSID/pwd");
                                if (xSemaphoreTake(g_wifi_cfg_mutex, portMAX_DELAY) == pdTRUE) {
                                    g_wifi_config_result = CMD_WIFI_BADFMT;
                                    g_wifi_result_retries = WIFI_RESULT_RETRY_MAX;
                                    xSemaphoreGive(g_wifi_cfg_mutex);
                                }
                            }
                        } else {
                            ESP_LOGW(TAG, "[WiFi CFG] ssid_len(%d) or pass_len(%d) > 32",
                                     ssid_len, pass_len);
                        }
                    } else {
                        ESP_LOGW(TAG, "[WiFi CFG] Invalid payload format: null_pos=%d total_len=%u",
                                 null_pos, wifi->total_len);
                    }
                } else {
                    ESP_LOGW(TAG, "[WiFi CFG] Frame validation failed: tail=0x%04X (expect 0x5AA5) "
                             "total_len=%u seq=0x%02X",
                             wifi->tail, wifi->total_len, wifi->seq);
                }
                /* WiFi 帧不更新传感器数据，继续下一轮 */
                continue;
            }

            /* ── FFT 频谱分片帧处理（head=0xA55B） ── */
            if (head_val == FRAME_HEAD_FFT_SPECTRUM) {
                fft_spectrum_frame_t *fft = &local_recv.fft_spec;
                uint8_t cid = fft->chunk_id;
                if (cid < FFT_SPECTRUM_CHUNKS) {
                    if (xSemaphoreTake(g_data_mutex, portMAX_DELAY) == pdTRUE) {
                        uint16_t start = cid * FFT_SPECTRUM_CHUNK_BINS;
                        for (int i = 0; i < FFT_SPECTRUM_CHUNK_BINS && (start + i) < 120; i++) {
                            g_fft_spectrum[start + i] = fft->bins[i];
                        }
                        g_fft_spectrum_updated = true;
                        xSemaphoreGive(g_data_mutex);
                    }
                }
                /* FFT 帧也代表主控活跃 */
                if (xSemaphoreTake(g_spi_tick_mutex, portMAX_DELAY) == pdTRUE) {
                    g_last_spi_tick = xTaskGetTickCount();
                    g_main_ctrl_online = true;
                    xSemaphoreGive(g_spi_tick_mutex);
                }
                continue;
            }

            /* ── 诊断配置帧处理（head=0xA55C） ── */
            if (head_val == FRAME_HEAD_DIAG_CONFIG) {
                if (local_recv.diag_cfg.tail == 0x55AA) {
                    if (xSemaphoreTake(g_data_mutex, portMAX_DELAY) == pdTRUE) {
                        memcpy(&g_master_diag_cfg, &local_recv.diag_cfg, sizeof(diag_config_frame_t));
                        g_master_diag_updated = true;
                        xSemaphoreGive(g_data_mutex);
                    }
                }
                if (xSemaphoreTake(g_spi_tick_mutex, portMAX_DELAY) == pdTRUE) {
                    g_last_spi_tick = xTaskGetTickCount();
                    g_main_ctrl_online = true;
                    xSemaphoreGive(g_spi_tick_mutex);
                }
                continue;
            }

            /* ── 传感器数据帧处理（head=0xAA55） ── */
            if (local_recv.sensor.head == 0xAA55 && local_recv.sensor.tail == 0x55AA) {
                // 更新主控最后活动时间
                if (xSemaphoreTake(g_spi_tick_mutex, portMAX_DELAY) == pdTRUE) {
                    g_last_spi_tick = xTaskGetTickCount();
                    g_main_ctrl_online = true;
                    xSemaphoreGive(g_spi_tick_mutex);
                }

                // 处理复位通知（bit7）
                if (local_recv.sensor.pump_state & 0x80) {
                    pump_cmd = 1;
                    ESP_LOGI(TAG, "[SPI] Reset notify, pump_cmd=1");
                }
                // 提取实际水泵运行状态（0=停止, 1=运行）
                uint8_t actual_state = local_recv.sensor.pump_state & 0x7F;
                local_recv.sensor.pump_state = actual_state;

                // 提取报警原因，用于区分"传感器报警停机"和"用户主动停机"
                uint8_t alarm_reason = local_recv.sensor.alarm_reason;

                // 跟踪 pump_cmd 与主控实际状态同步
                // LCD/传感器本地操作会改变 pump_state，但 ESP32S3 的 pump_cmd
                // 不会自动感知。此处检测 pump_state 变化并同步 pump_cmd，
                // 确保网页端下一次 start/stop 命令能产生边沿让主控端检测到。
                //
                // ★ 冷却期：防止 pump_state → pump_cmd → SPI cmd → pump_state
                //   的正反馈振荡。若 pump_state 因远程命令自身而改变，不加冷却
                //   会形成"START→清报警→pump_state=1→同步cmd=1→发START→..."
                //   的无限循环。2 秒冷却期打断此环路。
                //
                // ★ 报警原因过滤：仅当泵停止是用户主动操作（LCD/网页端按钮）
                //   时才同步 pump_cmd=0。若是纯传感器报警（振动/温度/电流），
                //   不同步 pump_cmd，避免传感器报警被误转为"远程停止"。
                {
                    static uint8_t   last_pump_state   = 0xFF;
                    static TickType_t last_sync_tick    = 0;
                    #define PUMP_SYNC_COOLDOWN_MS  2000

                    if (last_pump_state == 0xFF) {
                        /* 首次收到有效帧：仅记录初始状态，不同步 pump_cmd */
                        last_pump_state = actual_state;
                    } else if (actual_state != last_pump_state) {
                        TickType_t now = xTaskGetTickCount();
                        if ((now - last_sync_tick) * portTICK_PERIOD_MS
                            >= PUMP_SYNC_COOLDOWN_MS) {
                            if (actual_state == 1) {
                                /* 泵启动 → 总是同步（不管谁启动的） */
                                pump_cmd = 1;
                            } else {
                                /* 泵停止 (actual_state == 0)
                                 * 仅当非纯传感器报警时才同步 pump_cmd：
                                 * - 纯传感器报警 (VIB|TEMP|CUR) → 不同步
                                 * - 用户操作 (LOCAL|REMOTE) → 同步
                                 * - alarm_reason==0 且无用户位 → 保持窗口
                                 *   （传感器刚恢复但主控 ALARM_MIN_HOLD_TICKS
                                 *    未到期，不同步避免正反馈死锁） */
                                int is_sensor_only =
                                    (alarm_reason & 0x07) != 0   /* VIB|TEMP|CUR */
                                    && (alarm_reason & 0x18) == 0; /* 无 LOCAL|REMOTE */
                                if (!is_sensor_only) {
                                    /* alarm_reason==0：传感器恢复过渡期
                                     * （主控 ALARM_MIN_HOLD_TICKS 未到期），
                                     * 保持 pump_cmd 不变，避免反馈死锁 */
                                    if (alarm_reason != 0) {
                                        pump_cmd = 0;
                                    }
                                }
                            }
                            last_sync_tick = now;
                            ESP_LOGI(TAG, "[SPI] Pump state changed %u->%u, "
                                     "alarm_reason=0x%02X, pump_cmd=%d",
                                     last_pump_state, actual_state,
                                     alarm_reason, pump_cmd);
                            last_pump_state = actual_state;
                        }
                        /* 冷却期内不更新 last_pump_state：保留旧值，
                           等冷却期过后仍能检测到变化并同步。若 pump_state
                           在冷却期内又变回原值，说明是反馈振荡，不应同步。 */
                    }
                }

                // 存入共享区
                if (xSemaphoreTake(g_data_mutex, portMAX_DELAY) == pdTRUE) {
                    memcpy(&g_shared_pump_data, &local_recv.sensor, sizeof(pump_frame_t));
                    g_new_data_flag = true;
                    xSemaphoreGive(g_data_mutex);
                }
            } else {
                ESP_LOGW(TAG, "[SPI] Magic Error! head=0x%04X tail=0x%04X",
                         local_recv.sensor.head, local_recv.sensor.tail);
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        } else {
            ESP_LOGW(TAG, "[SPI] Length Error! recv=%u bits (%u bytes), expected=%u bytes",
                     (unsigned)ret_trans->trans_len, (unsigned)recv_len,
                     (unsigned)sizeof(pump_frame_t));
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

/* ==================== 任务 2：MQTT 上报 + WiFi 配置处理 + 主控离线心跳 ==================== */
static void mqtt_report_task(void *pvParameters)
{
    ESP_LOGI(TAG, "[MQTT Task] Started on Core %d", xPortGetCoreID());
    pump_frame_t tx_snapshot;
    static char json_pub_buf[2560];  /* ponytail: static 避免栈溢出, 原为栈变量 */
    TickType_t last_offline_heartbeat = 0;

    while (1) {
        bool need_to_send = false;
        vTaskDelay(pdMS_TO_TICKS(100));

        /* ── 0. 检查 WiFi 配置请求（优先处理） ── */
        {
            bool pending = false;
            if (xSemaphoreTake(g_wifi_cfg_mutex, 0) == pdTRUE) {
                pending = g_wifi_config_pending;
                xSemaphoreGive(g_wifi_cfg_mutex);
            }
            if (pending) {
                process_wifi_config();
            }
        }

        // 1. 检查是否有新的 SPI 数据上报
        if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (g_new_data_flag) {
                memcpy(&tx_snapshot, &g_shared_pump_data, sizeof(pump_frame_t));
                g_new_data_flag = false;
                need_to_send = true;
            }
            xSemaphoreGive(g_data_mutex);
        }

        if (need_to_send) {
            /* FFT fault type name lookup */
            const char *fault_names[] = {
                "normal", "imbalance", "misalignment", "cavitation", "", "bearing"
            };

            ESP_LOGI(TAG, "[SPI Log] X:%d Y:%d Z:%d SQ:%lu Temp:%d Cur:%dmA V:%umV P:%umW "
                     "AlarmR:0x%02X SnsFault:0x%02X PumpState:%d Fault:%s "
                     "Uptime:%lus VibAlarm:%u TempAlarm:%u",
                     tx_snapshot.acc_x, tx_snapshot.acc_y, tx_snapshot.acc_z,
                     (unsigned long)tx_snapshot.sq_sum,
                     tx_snapshot.temp, tx_snapshot.current_ma,
                     tx_snapshot.voltage_mv, tx_snapshot.power_mw,
                     tx_snapshot.alarm_reason, tx_snapshot.sensor_fault,
                     tx_snapshot.pump_state,
                     (tx_snapshot.fault_type <= 5)
                        ? fault_names[tx_snapshot.fault_type] : "unknown",
                     (unsigned long)tx_snapshot.runtime_seconds,
                     tx_snapshot.alarm_cnt_vib, tx_snapshot.alarm_cnt_temp);

            /* ── 设备运行状态判定 ──
             * 仅真正的传感器报警算"故障报警"，ALARM_REASON_LOCAL 是用户主动操作 */
            const char *status_str;
            uint8_t sensor_alarm = tx_snapshot.alarm_reason &
                                   (ALARM_REASON_VIB | ALARM_REASON_TEMP | ALARM_REASON_CUR);
            if (tx_snapshot.sensor_fault != 0) {
                status_str = "传感器异常";
            } else if (sensor_alarm != 0) {
                status_str = "故障报警";
            } else if (tx_snapshot.pump_state & 0x7F) {
                status_str = "正常运行";
            } else {
                status_str = "已停止";
            }

            /* ── 停机原因（区分传感器报警/本地按钮/远程控制） ── */
            const char *stop_reason_str = "";
            if (tx_snapshot.alarm_reason & ALARM_REASON_LOCAL) {
                stop_reason_str = "本地按钮停止";
            } else if (sensor_alarm != 0 && !(tx_snapshot.pump_state & 0x7F)) {
                stop_reason_str = "传感器报警停机";
            } else if (tx_snapshot.alarm_reason == 0 && !(tx_snapshot.pump_state & 0x7F)) {
                stop_reason_str = "远程控制停止";
            }

            /* ── 传感器状态判定 ── */
            char sensor_str[64];
            if (tx_snapshot.sensor_fault != 0) {
                int off = 0;
                if (tx_snapshot.sensor_fault & SENSOR_FAULT_MPU6050)
                    off += snprintf(sensor_str + off, sizeof(sensor_str) - off,
                                    "MPU6050故障 ");
                if (tx_snapshot.sensor_fault & SENSOR_FAULT_DS18B20)
                    off += snprintf(sensor_str + off, sizeof(sensor_str) - off,
                                    "DS18B20故障 ");
                if (tx_snapshot.sensor_fault & SENSOR_FAULT_INA219)
                    off += snprintf(sensor_str + off, sizeof(sensor_str) - off,
                                    "INA219故障 ");
            } else {
                snprintf(sensor_str, sizeof(sensor_str), "正常运行");
            }

            /* Build fault_str for JSON */
            const char *fault_str = (tx_snapshot.fault_type <= 5)
                                    ? fault_names[tx_snapshot.fault_type]
                                    : "unknown";

            /* ── 构建 FFT 频谱数组字符串 ── */
            static char fft_arr[800];  /* ponytail: static 避免栈溢出 */
            fft_arr[0] = '\0';
            {
                bool has_fft = false;
                uint16_t fft_snap[120];
                if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    if (g_fft_spectrum_updated) {
                        memcpy(fft_snap, g_fft_spectrum, sizeof(fft_snap));
                        g_fft_spectrum_updated = false;
                        has_fft = true;
                    }
                    xSemaphoreGive(g_data_mutex);
                }
                if (has_fft) {
                    int off = snprintf(fft_arr, sizeof(fft_arr), "\"fft_spectrum\":[");
                    for (int i = 0; i < 120; i++) {
                        off += snprintf(fft_arr + off, sizeof(fft_arr) - off,
                                        "%s%u", (i > 0) ? "," : "", fft_snap[i]);
                    }
                    snprintf(fft_arr + off, sizeof(fft_arr) - off, "],");
                }
            }

            /* ── 读取主控端上报的诊断配置 ──
             * ponytail: 不再消费 g_master_diag_updated（之前消费后
             * 后续上报全部归零，网页端刷新即丢配置）。改为始终使用
             * g_master_diag_cfg 的最新值，由 spi_slave_task 写入保证一致性。 */
            diag_config_frame_t diag_snap;
            memset(&diag_snap, 0, sizeof(diag_snap));
            if (xSemaphoreTake(g_data_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                memcpy(&diag_snap, &g_master_diag_cfg, sizeof(diag_snap));
                g_master_diag_updated = false;  /* 仅用于日志/调试，不影响上报 */
                xSemaphoreGive(g_data_mutex);
            }
            /* 若主控尚未发送过诊断配置帧（rpm均为0），使用合理的默认值
             * 避免上报全0 → 网页端显示0 → 用户提交时把0写回主控的死循环 */
            if (diag_snap.rpm_1x_min_hz == 0 && diag_snap.rpm_1x_max_hz == 0) {
                diag_snap.rpm_1x_min_hz = tx_snapshot.rpm_1x_min_hz;
                diag_snap.rpm_1x_max_hz = tx_snapshot.rpm_1x_max_hz;
                /* 使用与 STM32 system_hw_init() 一致的默认值 */
                diag_snap.cavitation_hf_ratio         = 300;
                diag_snap.misalignment_2x1x_ratio     = 70;
                diag_snap.imbalance_2x1x_max          = 25;
                diag_snap.bearing_freq_multiplier     = 50;
                diag_snap.bearing_amp_ratio           = 150;
                diag_snap.harmonic_tolerance_hz       = 30;
                diag_snap.peak_prominence_min         = 40;
                diag_snap.total_energy_threshold      = 80000000;
                diag_snap.harmonic_search_half_width_hz = 200;
                diag_snap.harmonic_search_min_hz      = 400;
            }

            /* ── 构建扩展 JSON（含阈值+FFT配置+WiFi结果字段，网页端可直接显示和修改） ── */
            snprintf(json_pub_buf, sizeof(json_pub_buf),
                "{\"acc_x\":%d,\"acc_y\":%d,\"acc_z\":%d,\"sq_sum\":%lu,"
                "\"temp\":%d,\"cur_ma\":%d,\"voltage_mv\":%u,\"power_mw\":%u,"
                "\"alarm_reason\":%u,\"sensor_fault\":%u,"
                "\"fault_type\":%u,\"fault_name\":\"%s\","
                "\"status\":\"%s\",\"sensor_status\":\"%s\","
                "\"runtime_s\":%lu,"
                "\"fc_imbalance\":%u,\"fc_misalign\":%u,\"fc_cavitation\":%u,"
                "\"fc_bearing\":%u,"
                "\"ac_vib\":%u,\"ac_temp\":%u,"
                "\"stop_reason\":\"%s\","
                "\"vib_threshold\":%lu,\"cur_threshold\":%d,\"temp_threshold\":%ld,"
                "\"threshold_modified\":%u,"
                "\"rpm_1x_min_hz\":%u,\"rpm_1x_max_hz\":%u,\"fft_config_modified\":%u,"
                "\"cavitation_hf_ratio\":%u,\"misalignment_2x1x_ratio\":%u,"
                "\"imbalance_2x1x_max\":%u,\"bearing_freq_multiplier\":%u,"
                "\"bearing_amp_ratio\":%u,\"harmonic_tolerance_hz\":%u,"
                "\"peak_prominence_min\":%u,\"total_energy_threshold\":%lu,"
                "\"harmonic_search_half_width_hz\":%u,\"harmonic_search_min_hz\":%u,"
                "\"diag_config_modified\":%u,"
                "\"suggestion_fault\":%u,\"fft_last_rpm\":%u,"
                "\"wifi_result\":%u,\"wifi_result_time\":%lu,"
                "%s\"unit\":\"pump_01\"}",
                tx_snapshot.acc_x, tx_snapshot.acc_y, tx_snapshot.acc_z,
                (unsigned long)tx_snapshot.sq_sum,
                tx_snapshot.temp, tx_snapshot.current_ma,
                tx_snapshot.voltage_mv, tx_snapshot.power_mw,
                tx_snapshot.alarm_reason, tx_snapshot.sensor_fault,
                tx_snapshot.fault_type, fault_str,
                status_str, sensor_str,
                (unsigned long)tx_snapshot.runtime_seconds,
                tx_snapshot.fault_cnt_imbalance, tx_snapshot.fault_cnt_misalignment,
                tx_snapshot.fault_cnt_cavitation,
                tx_snapshot.fault_cnt_bearing,
                tx_snapshot.alarm_cnt_vib, tx_snapshot.alarm_cnt_temp,
                stop_reason_str,
                (unsigned long)tx_snapshot.vib_threshold,
                (int)tx_snapshot.cur_threshold,
                (long)tx_snapshot.temp_threshold,
                (unsigned int)tx_snapshot.threshold_modified,
                (unsigned int)tx_snapshot.rpm_1x_min_hz,
                (unsigned int)tx_snapshot.rpm_1x_max_hz,
                (unsigned int)tx_snapshot.fft_config_modified,
                (unsigned int)diag_snap.cavitation_hf_ratio,
                (unsigned int)diag_snap.misalignment_2x1x_ratio,
                (unsigned int)diag_snap.imbalance_2x1x_max,
                (unsigned int)diag_snap.bearing_freq_multiplier,
                (unsigned int)diag_snap.bearing_amp_ratio,
                (unsigned int)diag_snap.harmonic_tolerance_hz,
                (unsigned int)diag_snap.peak_prominence_min,
                (unsigned long)diag_snap.total_energy_threshold,
                (unsigned int)diag_snap.harmonic_search_half_width_hz,
                (unsigned int)diag_snap.harmonic_search_min_hz,
                (unsigned int)diag_snap.diag_config_modified,
                (unsigned int)tx_snapshot.suggestion_fault,
                (unsigned int)tx_snapshot.fft_last_rpm,
                (unsigned int)g_last_wifi_result,
                (unsigned long)g_last_wifi_result_time,
                fft_arr);

            if (mqtt_client != NULL) {
                esp_mqtt_client_publish(mqtt_client, MQTT_TOPIC_PUB, json_pub_buf, 0, 1, 0);
            }
        }

        // 2. 主控离线检测
        TickType_t now = xTaskGetTickCount();
        bool main_online = false;
        TickType_t last_tick = 0;

        if (xSemaphoreTake(g_spi_tick_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            main_online = g_main_ctrl_online;
            last_tick = g_last_spi_tick;
            xSemaphoreGive(g_spi_tick_mutex);
        }

        if (main_online) {
            // 主控在线，但检查是否超时
            if ((now - last_tick) * portTICK_PERIOD_MS >= MAIN_CTRL_TIMEOUT_MS) {
                // 超时，置为离线
                if (xSemaphoreTake(g_spi_tick_mutex, portMAX_DELAY) == pdTRUE) {
                    g_main_ctrl_online = false;
                    xSemaphoreGive(g_spi_tick_mutex);
                }
                ESP_LOGW(TAG, "Main controller offline!");
            }
        } else {
            // 主控离线，定时发送心跳通知网页主控离线
            if ((now - last_offline_heartbeat) * portTICK_PERIOD_MS >= OFFLINE_HEARTBEAT_MS) {
                const char *offline_msg = "{\"device\":\"esp32s3_pump_co\",\"status\":\"main_ctrl_offline\"}";
                if (mqtt_client != NULL) {
                    esp_mqtt_client_publish(mqtt_client, MQTT_TOPIC_PUB, offline_msg, 0, 1, 0);
                }
                last_offline_heartbeat = now;
                ESP_LOGW(TAG, "Sent main_ctrl_offline heartbeat");
            }
        }
    }
}

/* ==================== SPI 从机初始化 ==================== */
static void spi_slave_init(void)
{
    g_data_mutex = xSemaphoreCreateMutex();
    g_spi_tick_mutex = xSemaphoreCreateMutex();
    g_wifi_cfg_mutex = xSemaphoreCreateMutex();
    g_wifi_disconnect_sem = xSemaphoreCreateBinary();
    g_last_spi_tick = xTaskGetTickCount();
    g_main_ctrl_online = false;

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SPI_SLAVE_MOSI,
        .miso_io_num = SPI_SLAVE_MISO,
        .sclk_io_num = SPI_SLAVE_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = sizeof(pump_frame_t),  /* 64 bytes */
        .flags = 0,
    };
    spi_slave_interface_config_t slave_cfg = {
        .spics_io_num = SPI_SLAVE_CS,
        .queue_size = 1,
        .mode = 0,
    };
    ESP_ERROR_CHECK(spi_slave_initialize(SPI_SLAVE_HOST, &bus_cfg, &slave_cfg, SPI_DMA_CH_AUTO));

    xTaskCreatePinnedToCore(spi_slave_task, "spi_slave_rx", 4096, NULL, 6, NULL, 1);
    xTaskCreatePinnedToCore(mqtt_report_task, "mqtt_report_tx", 4096, NULL, 3, NULL, 0);
}

/* ==================== Wi‑Fi 事件处理（无限重连） ==================== */
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        s_retry_num++;
        ESP_LOGW(TAG, "Wi-Fi disconnected, retry #%d", s_retry_num);

        /* 通知 process_wifi_config 断开已完成 */
        if (g_wifi_disconnect_sem != NULL) {
            xSemaphoreGive(g_wifi_disconnect_sem);
        }

        /* 如果 WiFi 配置正在进行中，标记连接失败（供 polling loop 早期退出）*/
        if (g_wifi_configuring) {
            g_wifi_connect_failed = true;
        } else {
            vTaskDelay(5000 / portTICK_PERIOD_MS);  // 5 秒后再试
            esp_wifi_connect();
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;   // 重连成功，计数器归零
        g_wifi_got_ip_flag = true;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/**
 * @brief 初始化 WiFi，优先从 NVS 加载凭据，否则使用编译时默认值。
 *
 * NVS 中存在凭据时直接使用（上次 LCD 修改后保存的），
 * 不存在时使用编译时默认值并保存到 NVS。
 * 这样 LCD 修改 WiFi 后断电重启仍保留。
 */
static void wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {0};

    /* 尝试从 NVS 加载保存的 WiFi 凭据（需版本匹配） */
    char saved_ssid[33] = {0};
    char saved_pass[33] = {0};
    bool use_nvs = false;

    if (nvs_load_wifi(saved_ssid, sizeof(saved_ssid),
                      saved_pass, sizeof(saved_pass)) == ESP_OK) {
        /* 检查版本：不一致则忽略 NVS 数据，使用默认值 */
        nvs_handle_t handle;
        uint8_t saved_ver = 0;
        if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
            nvs_get_u8(handle, NVS_KEY_CFG_VER, &saved_ver);
            nvs_close(handle);
        }
        if (saved_ver == WIFI_CONFIG_VERSION) {
            use_nvs = true;
            ESP_LOGI(TAG, "Loaded WiFi from NVS (ver=%u): SSID=%s",
                     saved_ver, saved_ssid);
        } else {
            ESP_LOGI(TAG, "NVS WiFi ver mismatch (NVS=%u, code=%u) — using defaults",
                     saved_ver, WIFI_CONFIG_VERSION);
        }
    }

    if (use_nvs) {
        strncpy((char *)wifi_config.sta.ssid, saved_ssid,
                sizeof(wifi_config.sta.ssid) - 1);
        strncpy((char *)wifi_config.sta.password, saved_pass,
                sizeof(wifi_config.sta.password) - 1);
    } else {
        ESP_LOGI(TAG, "Using compile-time defaults: SSID=%s", WIFI_SSID);
        strncpy((char *)wifi_config.sta.ssid, WIFI_SSID,
                sizeof(wifi_config.sta.ssid) - 1);
        strncpy((char *)wifi_config.sta.password, WIFI_PASS,
                sizeof(wifi_config.sta.password) - 1);
        nvs_save_wifi(WIFI_SSID, WIFI_PASS);
    }

    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* 关闭 Wi-Fi 省电模式 */
    esp_wifi_set_ps(WIFI_PS_NONE);

    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
}

/* ==================== 主函数 ==================== */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_init_sta();
    mqtt_app_start();
    spi_slave_init();

    while (1) {
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}
