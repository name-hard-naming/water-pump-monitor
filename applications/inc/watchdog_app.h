/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-31     34069        the first version
 */
#ifndef APPLICATIONS_WATCHDOG_APP_H_
#define APPLICATIONS_WATCHDOG_APP_H_

#include <rtthread.h>

/* 启动硬件看门狗（3 秒超时），由 INIT_APP_EXPORT 自动调用 */
int start_watchdog(void);

/* 喂狗接口，在长时间阻塞操作中周期性调用以防止复位 */
void feed_dog(void);

#endif /* APPLICATIONS_WATCHDOG_APP_H_ */
