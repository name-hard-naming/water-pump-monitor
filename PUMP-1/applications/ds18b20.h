/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-28     34069        the first version
 * 2026-05-31     34069        refactor: remove thread, add direct read API
 */
#ifndef APPLICATIONS_DS18B20_H_
#define APPLICATIONS_DS18B20_H_

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <rthw.h>

/* DS18B20 数据引脚 (OneWire 总线) */
#define DS18B20_PIN  GET_PIN(G, 8)

#define CONNECT_SUCCESS  0
#define CONNECT_FAILED   1

struct ds18b20_device
{
    rt_base_t pin;
    rt_mutex_t lock;
};
typedef struct ds18b20_device *ds18b20_device_t;

uint8_t ds18b20_init(rt_base_t pin);
int32_t ds18b20_get_temperature(rt_base_t pin);
int rt_hw_ds18b20_init(const char *name, struct rt_sensor_config *cfg);

/*
 * 读取一次 DS18B20 温度值（阻塞调用，内部等待转换完成约 750ms）
 * 返回值单位: 0.1°C（例如 256 表示 25.6°C，-105 表示 -10.5°C）
 */
//int32_t ds18b20_read_temperature(void);

/*
 * DS18B20 重新初始化。
 * OneWire 每次读取自带总线复位，此函数作为故障恢复入口。
 */
void ds18b20_reinit(void);

#endif /* APPLICATIONS_DS18B20_H_ */
