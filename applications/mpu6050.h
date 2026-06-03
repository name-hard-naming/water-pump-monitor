#ifndef APPLICATIONS_MPU6050_H_
#define APPLICATIONS_MPU6050_H_

#include <rtthread.h>
#include "mpu6xxx.h"

#define MPU6XXX_DEVICE_NAME  "i2c2"

/* 初始化传感器（只需调用一次） */
int mpu6050_init(void);

/* 强制重新初始化（丢弃旧设备，下次读取时自动重建） */
void mpu6050_reinit(void);

/* 读取加速度和陀螺仪数据，通过指针参数返回 */
int mpu6050_read_data(struct mpu6xxx_3axes *accel);

#endif
