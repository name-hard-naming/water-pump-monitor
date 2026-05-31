/*
 * MPU6050 加速度传感器模块
 *  - 带重试机制的初始化（等待 I2C 总线就绪 + 循环重试）
 *  - 重试期间不喂狗：若硬件异常导致长时间无法初始化，由 IWDG 复位系统
 */
#include "mpu6050.h"

#define DBG_TAG "mpu6050"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

static struct mpu6xxx_device *mpu_dev = RT_NULL;

int mpu6050_init(void)
{
    /* 已初始化则直接返回 */
    if (mpu_dev != RT_NULL) {
        return 0;
    }

    /* 1. 等待 I2C 总线设备注册就绪 */
    while (rt_device_find(MPU6XXX_DEVICE_NAME) == RT_NULL) {
        LOG_E("Finding %s failed, retry...", MPU6XXX_DEVICE_NAME);
        rt_thread_mdelay(500);
    }
    LOG_I("I2C bus '%s' found", MPU6XXX_DEVICE_NAME);

    /* 2. 循环尝试初始化 MPU6050，直到成功（不喂狗，由看门狗防止死循环） */
    while (mpu_dev == RT_NULL) {
        mpu_dev = mpu6xxx_init(MPU6XXX_DEVICE_NAME, RT_NULL);
        if (mpu_dev == RT_NULL) {
            LOG_E("MPU6050 init failed, retry in 1s...");
            rt_thread_mdelay(1000);
        }
    }

    LOG_I("MPU6050 init succeed");
    return 0;
}

int mpu6050_read_data(struct mpu6xxx_3axes *accel)
{
    if (mpu_dev == RT_NULL) {
        if (mpu6050_init() != 0) return -1;
    }
    mpu6xxx_get_accel(mpu_dev, accel);
    return 0;
}
