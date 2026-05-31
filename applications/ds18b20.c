/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author         Notes
 * 2019-07-24     WillianChan    the first version
 * 2020-07-28     WillianChan    add the inclusion of the board.h
 * 2026-05-31     34069          refactor: remove thread, add ds18b20_read_temperature()
 */
#include <rtthread.h>
#include "board.h"
#include "ds18b20.h"
#include "sensor_dallas_ds18b20.h"

/*
 * 读取一次 DS18B20 温度
 * 直接调用底层 OneWire 驱动，阻塞等待转换完成
 * 返回值单位 0.1°C，正值为零上，负值为零下
 */
int32_t ds18b20_read_temperature(void)
{
    return ds18b20_get_temperature(DS18B20_PIN);
}

/* ========== RT-Thread 传感器框架注册（保留，供其他模块通过传感器API访问） ========== */
static int rt_hw_ds18b20_port(void)
{
    struct rt_sensor_config cfg;
    cfg.intf.user_data = (void *)DS18B20_PIN;
    rt_hw_ds18b20_init("ds18b20", &cfg);
    return RT_EOK;
}
INIT_COMPONENT_EXPORT(rt_hw_ds18b20_port);
