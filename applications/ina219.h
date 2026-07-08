/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-28     34069       the first version
 */
#ifndef APPLICATIONS_INA219_H_
#define APPLICATIONS_INA219_H_




#include <rtthread.h>
#include <rtdevice.h>

/* 宏定义 */
#define INA219_I2C_BUS_NAME "i2c1"      /* 根据实际使用修改 */
#define INA219_ADDR         0x40        /* 默认地址，A0/A1接GND */

/* 寄存器地址 */
#define INA219_REG_CONFIG   0x00
#define INA219_REG_SHUNT    0x01
#define INA219_REG_BUS      0x02
#define INA219_REG_POWER    0x03
#define INA219_REG_CURRENT  0x04
#define INA219_REG_CAL      0x05

/* 默认配置值 (32V, 2A, 12-bit, SADC=128样本平均68ms)
 * 必须用硬件平均跨越 PWM 周期，否则单次采样随机落在 PWM 波形任意位置，
 * 导致 ±0.4A 级别波动，小电流水泵读数周期性接近零。 */
#define INA219_CONFIG_DEFAULT 0x39FF

/* 设备结构体 */
struct ina219_device {
    struct rt_i2c_bus_device *i2c_bus;
    rt_uint16_t addr;
    float current_lsb;  /* 电流 LSB (A/bit)，由校准寄存器决定 */
};

/* API函数声明 */
rt_err_t ina219_init(struct ina219_device *dev, const char *i2c_bus_name, rt_uint16_t addr);
rt_err_t ina219_write_reg(struct ina219_device *dev, rt_uint8_t reg, rt_uint16_t value);
rt_err_t ina219_read_reg(struct ina219_device *dev, rt_uint8_t reg, rt_uint16_t *value);
float ina219_get_bus_voltage(struct ina219_device *dev);
float ina219_get_shunt_voltage(struct ina219_device *dev);
float ina219_get_current(struct ina219_device *dev);
float ina219_get_power(struct ina219_device *dev);




#endif /* APPLICATIONS_INA219_H_ */
