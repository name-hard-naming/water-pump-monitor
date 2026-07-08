/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-21     34069       the first version
 */
#include <rtthread.h>
#include <rtdevice.h>
#include "watchdog_app.h"

#define DBG_TAG "wdt_app"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define WDT_DEVICE_NAME    "wdt"    /* STM32 IWDG 默认的设备名称 */
static rt_device_t wdg_dev = RT_NULL;

/**
 * @brief  启动硬件看门狗
 * @return int RT_EOK 成功
 */
int start_watchdog(void)
{
    rt_err_t ret = RT_EOK;
    rt_uint32_t timeout = 3;       /* 设置超时溢出时间为 3 秒 */

    /* 1. 寻找看门狗设备 */
    wdg_dev = rt_device_find(WDT_DEVICE_NAME);
    if (!wdg_dev) {
        LOG_E("Can't find %s device!", WDT_DEVICE_NAME);
        return -RT_ERROR;
    }

    /* 2. 设置看门狗的溢出时间 (单位：秒) */
    ret = rt_device_control(wdg_dev, RT_DEVICE_CTRL_WDT_SET_TIMEOUT, &timeout);
    if (ret != RT_EOK) {
        LOG_E("Set %s timeout failed, err=%d", WDT_DEVICE_NAME, ret);
        return -RT_ERROR;
    }

    /* 3. 启动看门狗 */
    ret = rt_device_control(wdg_dev, RT_DEVICE_CTRL_WDT_START, RT_NULL);
    if (ret != RT_EOK) {
        LOG_E("Start %s failed, err=%d", WDT_DEVICE_NAME, ret);
        return -RT_ERROR;
    }

    LOG_I("Hardware Watchdog started successfully. Timeout: %d seconds.", timeout);
    return RT_EOK;
}
/* 看门狗不再通过 INIT_APP_EXPORT 自动启动。
 * 改由 main() 在 system_hw_init() 之后、create_threads() 之前显式调用，
 * 消除 INIT_APP_EXPORT 阶段到 main() 入口之间的喂狗空窗期。 */

/**
 * @brief  暴露给其他线程调用的喂狗接口
 */
void feed_dog(void)
{
    if (wdg_dev != RT_NULL) {
        rt_device_control(wdg_dev, RT_DEVICE_CTRL_WDT_KEEPALIVE, RT_NULL);
    }
}
