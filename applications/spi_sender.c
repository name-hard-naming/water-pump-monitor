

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

#define JSON_BUF_SIZE       256

static struct rt_spi_device *spi_dev = RT_NULL;  /* 指向挂载好的 SPI 设备 */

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


    if ( rt_spi_bus_attach_device(
        spi_dev,
        SPI_DEVICE_NAME,
        SPI_BUS_NAME,
        RT_NULL) != RT_EOK){
        LOG_E("Failed to attach SPI device %s to bus %s", SPI_DEVICE_NAME, SPI_BUS_NAME);
        rt_free(spi_dev);
        spi_dev = RT_NULL;
        return -RT_ERROR;
    }


    /* ===== 新增：手动 CS GPIO 初始化 ===== */
    rt_pin_mode(SPI_CS_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(SPI_CS_PIN, PIN_HIGH);
    /* 3. 配置 SPI 参数：模式 0，8 位数据，5MHz */
    struct rt_spi_configuration cfg = {
        .mode      = RT_SPI_MASTER | RT_SPI_MODE_0 | RT_SPI_MSB,
        .data_width = 8,
        .max_hz    =  1000 * 1000,
    };
    if (rt_spi_configure(spi_dev, &cfg) != RT_EOK) {
        LOG_E("Failed to configure SPI device %s", SPI_DEVICE_NAME);
        rt_free(spi_dev);
        spi_dev = RT_NULL;
        return -RT_ERROR;
    }

    LOG_I("SPI sender ready: bus=%s, device=%s, CS=PA4, mode=0, 5MHz",
          SPI_BUS_NAME, SPI_DEVICE_NAME);

    return RT_EOK;
}



static int send_frame(pump_frame_t *frame, slave_ctrl_frame_t *recv)
{
    if (spi_dev == RT_NULL)
        return -RT_ERROR;

    rt_pin_write(SPI_CS_PIN, PIN_LOW);
    rt_hw_us_delay(20);

    // 全双工传输：发送 pump_frame_t，同时接收 slave_ctrl_frame_t
    rt_err_t ret = rt_spi_transfer(spi_dev,
                                   frame,
                                   recv,
                                   sizeof(pump_frame_t)); // 16字节

    rt_hw_us_delay(20);
    rt_pin_write(SPI_CS_PIN, PIN_HIGH);

    if (ret == sizeof(pump_frame_t)) {
        LOG_D("SPI frame sent, received %d bytes", ret);
        return RT_EOK;
    }
    LOG_E("SPI send failed");
    return -RT_ERROR;
}

/**
 * @brief 发送加速度数据（JSON 格式）
 */
void spi_sender_send_accel(int16_t ax, int16_t ay, int16_t az, int16_t triggered,
                           uint8_t pump_state, uint8_t *recv_cmd)
{
    pump_frame_t frame;
    frame.head = 0xAA55;
    frame.acc_x = ax;
    frame.acc_y = ay;
    frame.acc_z = az;
    frame.sq_sum = ax * ax + ay * ay + az * az;
    frame.alarm = triggered;
    frame.pump_state = pump_state;
    frame.tail = 0x55AA;

    slave_ctrl_frame_t recv = {0};
    send_frame(&frame, &recv);

    // 修改此处：检查 0xAA55
    if (recv.head == 0xAA55) {
        *recv_cmd = recv.cmd;   // 0x01 启动，0x00 停止
    } else {
        // 打印出错时的实际头部值，便于观察
         LOG_W("SPI recv head error: 0x%04X", recv.head);
        *recv_cmd = 0xFF;       // 无效命令
    }
}
