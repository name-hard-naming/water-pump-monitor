/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-16     34069       the first version
 */
//#ifndef APPLICATIONS_SPI_SENDER_H_
//#define APPLICATIONS_SPI_SENDER_H_
//
//#include <rtthread.h>
//
//int spi_sender_init(void);
//void spi_sender_send_accel(int16_t ax, int16_t ay, int16_t az,int16_t triggered);
//
//
//#endif /* APPLICATIONS_SPI_SENDER_H_ */

#ifndef __SPI_SENDER_H__
#define __SPI_SENDER_H__

/* ================= 新增：传感器状态宏定义 ================= */
#define ALARM_NORMAL       0
#define ALARM_VIB_ABNORMAL 1
#define ALARM_INIT_FAIL    2
#define ALARM_READ_FAIL    3

#include <rtthread.h>

typedef struct __attribute__((packed))
{
    uint16_t head;

    int16_t acc_x;
    int16_t acc_y;
    int16_t acc_z;

    uint32_t sq_sum;

    uint8_t alarm;

    uint8_t pump_state;

    uint16_t tail;

} pump_frame_t;


typedef struct __attribute__((packed)) {
    uint16_t head;      // 固定 0x55AA
    uint8_t  cmd;       // 0x01启动，0x00停止
    uint8_t  reserve[13]; // 填充至16字节
} slave_ctrl_frame_t;

int spi_sender_init(void);

void spi_sender_send_accel(int16_t ax, int16_t ay, int16_t az, int16_t triggered,
                           uint8_t pump_state, uint8_t *recv_cmd);
// 新增：专门用于发送传感器异常状态的精简函数
void spi_sender_send_sensor_status(uint8_t status);

#endif

