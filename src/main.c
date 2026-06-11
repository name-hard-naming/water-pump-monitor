

/**
 * @file    main.c
 * @brief   ESP32-S3 水泵预测性维护项目
 *          异步双任务 + 远程控制 + 状态反馈 + 主控离线检测 + 无限WiFi重连
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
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
#define WIFI_SSID           "vivo S50t"
#define WIFI_PASS           "210512200605"

#define MQTT_BROKER_URL     "mqtt://broker.emqx.io:1883"
#define MQTT_TOPIC_PUB      "/pump/status"
#define MQTT_TOPIC_CTRL     "/pump/control"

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

/* ==================== 定长二进制帧结构体 (44 字节 packed) ==================== */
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
    uint8_t  fault_type;    /* FFT诊断故障类型 (0=正常,1=不平衡,2=不对中,3=汽蚀,4=空转,5=轴承故障) */
    uint32_t runtime_seconds;      /* 设备运行时间 (秒) */
    uint16_t fault_cnt_imbalance;    /* 不平衡次数 */
    uint16_t fault_cnt_misalignment; /* 不对中次数 */
    uint16_t fault_cnt_cavitation;   /* 汽蚀次数 */
    uint16_t fault_cnt_dryrun;       /* 空转次数 */
    uint16_t fault_cnt_bearing;      /* 轴承故障次数 */
    uint16_t alarm_cnt_vib;          /* 异常振动报警次数 */
    uint16_t alarm_cnt_temp;         /* 温度过高报警次数 */
    uint16_t tail;          /* 0x55AA */
} pump_frame_t;  /* 44 字节 */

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
            break;
        }
        case MQTT_EVENT_DATA: {
            char topic[64] = {0};
            char data[32] = {0};
            snprintf(topic, sizeof(topic), "%.*s", event->topic_len, event->topic);
            snprintf(data, sizeof(data), "%.*s", event->data_len, event->data);
            ESP_LOGI(TAG, "MQTT CMD received: topic=%s, data=%s", topic, data);

            if (strstr(data, "\"start\"")) {
                pump_cmd = 1;
                ESP_LOGI(TAG, "Pump CMD -> START");
            } else if (strstr(data, "\"stop\"")) {
                pump_cmd = 0;
                ESP_LOGI(TAG, "Pump CMD -> STOP");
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
    ESP_LOGI(TAG, "[SPI Task] Started on Core %d, frame_size=%u bytes (expected 44)",
             xPortGetCoreID(), (unsigned)sizeof(pump_frame_t));

    pump_frame_t local_recv_frame;
    /* SPI 从机响应帧 (44B): head(2) + cmd(1) + flags(1) + reserve(38) + tail(2) */
    uint8_t send_buf[44] = {0};

    while (1) {
        memset(send_buf, 0, sizeof(send_buf));
        /* head = 0x55AA (小端序: 低字节在前) */
        send_buf[0] = 0xAA;  /* head low byte */
        send_buf[1] = 0x55;  /* head high byte */
        send_buf[2] = pump_cmd;
        /* send_buf[3] = flags, 保留为 0 */
        /* send_buf[4..41] = reserve[38], 保留为 0 */
        /* tail = 0xAA55 (小端序: 低字节在前) */
        send_buf[42] = 0x55;  /* tail low byte */
        send_buf[43] = 0xAA;  /* tail high byte */

        memset(&local_recv_frame, 0, sizeof(pump_frame_t));

        spi_slave_transaction_t trans = {
            .length    = sizeof(pump_frame_t) * 8,  /* 44 × 8 = 352 bits */
            .tx_buffer = send_buf,
            .rx_buffer = &local_recv_frame,
        };

        esp_err_t ret = spi_slave_queue_trans(SPI_SLAVE_HOST, &trans, portMAX_DELAY);
        if (ret != ESP_OK) continue;

        spi_slave_transaction_t *ret_trans = NULL;
        ret = spi_slave_get_trans_result(SPI_SLAVE_HOST, &ret_trans, portMAX_DELAY);
        if (ret != ESP_OK) continue;

        size_t recv_len = (ret_trans->trans_len / 8);
        if (recv_len == sizeof(pump_frame_t)) {
            /* 正常收到 26 字节帧，继续校验 magic */
            if (local_recv_frame.head == 0xAA55 && local_recv_frame.tail == 0x55AA) {
                // 更新主控最后活动时间
                if (xSemaphoreTake(g_spi_tick_mutex, portMAX_DELAY) == pdTRUE) {
                    g_last_spi_tick = xTaskGetTickCount();
                    g_main_ctrl_online = true;
                    xSemaphoreGive(g_spi_tick_mutex);
                }

                // 处理复位通知（bit7）
                if (local_recv_frame.pump_state & 0x80) {
                    pump_cmd = 1;
                    ESP_LOGI(TAG, "[SPI] Reset notify, pump_cmd=1");
                }
                local_recv_frame.pump_state &= 0x7F;

                // 存入共享区
                if (xSemaphoreTake(g_data_mutex, portMAX_DELAY) == pdTRUE) {
                    memcpy(&g_shared_pump_data, &local_recv_frame, sizeof(pump_frame_t));
                    g_new_data_flag = true;
                    xSemaphoreGive(g_data_mutex);
                }
            } else {
                ESP_LOGW(TAG, "[SPI] Magic Error! Flushing...");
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

/* ==================== 任务 2：MQTT 上报 + 主控离线心跳 ==================== */
static void mqtt_report_task(void *pvParameters)
{
    ESP_LOGI(TAG, "[MQTT Task] Started on Core %d", xPortGetCoreID());
    pump_frame_t tx_snapshot;
    char json_pub_buf[512];  /* 扩展以容纳新字段 */
    TickType_t last_offline_heartbeat = 0;

    while (1) {
        bool need_to_send = false;
        vTaskDelay(pdMS_TO_TICKS(100));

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
            /* FFT fault type name lookup (must be before ESP_LOGI) */
            const char *fault_names[] = {
                "normal", "imbalance", "misalignment", "cavitation", "dry-run", "bearing"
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

            /* ── 设备运行状态判定 ── */
            const char *status_str;
            if (tx_snapshot.sensor_fault != 0) {
                status_str = "传感器异常";
            } else if (tx_snapshot.alarm_reason != 0) {
                status_str = "故障报警";
            } else if (tx_snapshot.pump_state & 0x7F) {
                status_str = "正常运行";
            } else {
                status_str = "已停止";
            }

            /* ── 停机原因（含本地按钮停止） ── */
            const char *stop_reason_str = "";
            if (tx_snapshot.alarm_reason == ALARM_REASON_LOCAL) {
                stop_reason_str = "本地按钮停止";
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

            /* ── 构建扩展 JSON ── */
            snprintf(json_pub_buf, sizeof(json_pub_buf),
                "{\"acc_x\":%d,\"acc_y\":%d,\"acc_z\":%d,\"sq_sum\":%lu,"
                "\"temp\":%d,\"cur_ma\":%d,\"voltage_mv\":%u,\"power_mw\":%u,"
                "\"alarm_reason\":%u,\"sensor_fault\":%u,"
                "\"fault_type\":%u,\"fault_name\":\"%s\","
                "\"status\":\"%s\",\"sensor_status\":\"%s\","
                "\"runtime_s\":%lu,"
                "\"fc_imbalance\":%u,\"fc_misalign\":%u,\"fc_cavitation\":%u,"
                "\"fc_dryrun\":%u,\"fc_bearing\":%u,"
                "\"ac_vib\":%u,\"ac_temp\":%u,"
                "\"stop_reason\":\"%s\","
                "\"unit\":\"pump_01\"}",
                tx_snapshot.acc_x, tx_snapshot.acc_y, tx_snapshot.acc_z,
                (unsigned long)tx_snapshot.sq_sum,
                tx_snapshot.temp, tx_snapshot.current_ma,
                tx_snapshot.voltage_mv, tx_snapshot.power_mw,
                tx_snapshot.alarm_reason, tx_snapshot.sensor_fault,
                tx_snapshot.fault_type, fault_str,
                status_str, sensor_str,
                (unsigned long)tx_snapshot.runtime_seconds,
                tx_snapshot.fault_cnt_imbalance, tx_snapshot.fault_cnt_misalignment,
                tx_snapshot.fault_cnt_cavitation, tx_snapshot.fault_cnt_dryrun,
                tx_snapshot.fault_cnt_bearing,
                tx_snapshot.alarm_cnt_vib, tx_snapshot.alarm_cnt_temp,
                stop_reason_str);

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
    g_last_spi_tick = xTaskGetTickCount();
    g_main_ctrl_online = false;

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SPI_SLAVE_MOSI,
        .miso_io_num = SPI_SLAVE_MISO,
        .sclk_io_num = SPI_SLAVE_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = sizeof(pump_frame_t),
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
        // 无限重连，加延时避免过于频繁
        vTaskDelay(5000 / portTICK_PERIOD_MS);  // 5 秒后再试
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;   // 重连成功，计数器归零
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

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

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* ==================== 新增：关闭 Wi-Fi 省电模式 ==================== */
    // WIFI_PS_NONE 表示不休眠，全速运行无线网卡，能将 MQTT 接收延迟稳定在毫秒级
    esp_wifi_set_ps(WIFI_PS_NONE); 
    /* ================================================================= */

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


