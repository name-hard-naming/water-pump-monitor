/*
 * MPU6050 加速度传感器模块
 *  - 单次初始化（无重试循环），失败后由上层线程在每次读失败时主动调用 reinit
 *  - mpu6050_read_data 校验 mpu6xxx_get_accel 的返回值，失败返回 -1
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

    /* I2C 总线设备不存在则直接失败，不等待（上层线程会在下次读失败时重试） */
    if (rt_device_find(MPU6XXX_DEVICE_NAME) == RT_NULL) {
        LOG_E("I2C bus '%s' not found", MPU6XXX_DEVICE_NAME);
        return -1;
    }
    LOG_I("I2C bus '%s' found", MPU6XXX_DEVICE_NAME);

    /* 单次尝试初始化，失败则返回错误 */
    mpu_dev = mpu6xxx_init(MPU6XXX_DEVICE_NAME, RT_NULL);
    if (mpu_dev == RT_NULL) {
        LOG_E("MPU6050 init failed");
        return -1;
    }

    LOG_I("MPU6050 init succeed");

    /* 设置加速度量程为 ±8g（微型水泵振动可能超 2g，留足余量）
     *   ±2g → 分辨率 0.061 mg/LSB，量程 ±2000 mg
     *   ±8g → 分辨率 0.244 mg/LSB，量程 ±8000 mg
     *   微型泵正常振动 ~100 mg，故障时可达 1000-4000 mg */
    if (mpu6xxx_set_param(mpu_dev, MPU6XXX_ACCEL_RANGE,
                          MPU6XXX_ACCEL_RANGE_8G) != RT_EOK) {
        LOG_W("MPU6050 set accel range to 8g failed, using default");
    } else {
        LOG_I("MPU6050 accel range set to +/-8g");
    }

    /* 配置 DLPF 低通滤波为 188Hz，在 Nyquist=200Hz 抗混叠余量内
     * 尽量保留高频诊断特征（轴承噪声、汽蚀宽频、3X 谐波等）。
     * 工业离心泵 1X≈65Hz 时，3X≈195Hz 仍在 DLPF 通带内。 */
    if (mpu6xxx_set_param(mpu_dev, MPU6XXX_DLPF_CONFIG,
                          MPU6XXX_DLPF_188HZ) != RT_EOK) {
        LOG_W("MPU6050 set DLPF to 188Hz failed, using default");
    } else {
        LOG_I("MPU6050 DLPF set to 188Hz (Nyquist=200Hz, preserves up to 3X for 65Hz pump)");
    }

    return 0;
}

/* 强制重新初始化：丢弃旧设备句柄，下次 read 时自动调用 init */
void mpu6050_reinit(void)
{
    if (mpu_dev != RT_NULL) {
        mpu6xxx_deinit(mpu_dev);
        mpu_dev = RT_NULL;
    }
}

int mpu6050_read_data(struct mpu6xxx_3axes *accel)
{
    if (mpu_dev == RT_NULL) {
        if (mpu6050_init() != 0) return -1;
    }
    if (mpu6xxx_get_accel(mpu_dev, accel) != RT_EOK) {
        return -1;
    }
    return 0;
}
