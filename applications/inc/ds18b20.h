/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-28     34069       the first version
 */
#ifndef APPLICATIONS_DS18B20_H_
#define APPLICATIONS_DS18B20_H
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>      // 必须添加这个头文件，以定义GET_PIN宏及端口号(G)

#define DS18B20_PIN  GET_PIN(G, 9)

int32_t ds18b20_read_temperature(void);

#endif /* APPLICATIONS_DS18B20_H_ */
