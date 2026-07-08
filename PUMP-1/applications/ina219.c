/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-28     34069       the first version
 */
#include "ina219.h"

/* 写寄存器 */
rt_err_t ina219_write_reg(struct ina219_device *dev, rt_uint8_t reg, rt_uint16_t value) {
    rt_uint8_t send_buf[3];
    struct rt_i2c_msg msgs;

    send_buf[0] = reg;
    send_buf[1] = (rt_uint8_t)(value >> 8);     // 高字节
    send_buf[2] = (rt_uint8_t)(value & 0xFF);   // 低字节

    msgs.addr = dev->addr;
    msgs.flags = RT_I2C_WR;
    msgs.buf = send_buf;
    msgs.len = 3;

    if (rt_i2c_transfer(dev->i2c_bus, &msgs, 1) == 1) {
        return RT_EOK;
    } else {
        return -RT_ERROR;
    }
}

/* 读寄存器 */
rt_err_t ina219_read_reg(struct ina219_device *dev, rt_uint8_t reg, rt_uint16_t *value) {
    rt_uint8_t send_buf[1];
    rt_uint8_t recv_buf[2];
    struct rt_i2c_msg msgs[2];

    send_buf[0] = reg;
    msgs[0].addr = dev->addr;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf = send_buf;
    msgs[0].len = 1;

    msgs[1].addr = dev->addr;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf = recv_buf;
    msgs[1].len = 2;

    if (rt_i2c_transfer(dev->i2c_bus, msgs, 2) == 2) {
        *value = ((rt_uint16_t)recv_buf[0] << 8) | recv_buf[1];
        return RT_EOK;
    } else {
        return -RT_ERROR;
    }
}

/* 初始化设备 */
rt_err_t ina219_init(struct ina219_device *dev, const char *i2c_bus_name, rt_uint16_t addr) {
    rt_err_t res;
    rt_uint16_t config;

    /* 获取 I2C 总线设备句柄 */
    dev->i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(i2c_bus_name);
    if (dev->i2c_bus == RT_NULL) {
        rt_kprintf("INA219: I2C bus %s not found!\n", i2c_bus_name);
        return -RT_ERROR;
    }
    dev->addr = addr;

    /* 配置校准寄存器 (最大电流 2A, 分流电阻 0.1Ω) */
    const float max_current = 2.0f;   // 2A
    const float r_shunt = 0.1f;       // 100mΩ
    /* Current_LSB = max_current / 32768, Cal = 0.04096 / (Current_LSB * r_shunt) */
    dev->current_lsb = max_current / 32768.0f;
    rt_uint16_t calibration = (rt_uint16_t)(0.04096f / (dev->current_lsb * r_shunt));
    res = ina219_write_reg(dev, INA219_REG_CAL, calibration);
    if (res != RT_EOK) return res;

    /* 配置 CONFIG 寄存器 */
    res = ina219_write_reg(dev, INA219_REG_CONFIG, INA219_CONFIG_DEFAULT);
    if (res != RT_EOK) return res;

    /* 验证配置是否写入成功（仅检查 CONFIG；CAL 寄存器为易失性，初始化后随时可能归零，
     * 由调用方的运行时 CAL 验证覆盖，参见 main.c 中 INA219 线程的 CAL=0 检测逻辑） */
    res = ina219_read_reg(dev, INA219_REG_CONFIG, &config);
    if (res != RT_EOK) return res;

    if (config != INA219_CONFIG_DEFAULT) {
        rt_kprintf("INA219: Config write verify failed!\n");
        return -RT_ERROR;
    }

    rt_kprintf("INA219: Initialized successfully, calibration=0x%04X\n", calibration);
    return RT_EOK;
}

/* 获取总线电压 (单位: V) */
float ina219_get_bus_voltage(struct ina219_device *dev) {
    rt_uint16_t raw;
    if (ina219_read_reg(dev, INA219_REG_BUS, &raw) != RT_EOK) {
        return -1.0f;
    }
    /* 根据数据手册：1 LSB = 4 mV，并右移3位去除标志位 */
    return (float)((raw >> 3) * 4) / 1000.0f;
}

/* 获取分流电压 (单位: V) */
float ina219_get_shunt_voltage(struct ina219_device *dev) {
    rt_uint16_t raw;
    if (ina219_read_reg(dev, INA219_REG_SHUNT, &raw) != RT_EOK) {
        return -1.0f;
    }
    /* 1 LSB = 10 μV */
    return (float)((int16_t)raw) * 0.00001f;
}

/* 获取电流 (单位: A) */
float ina219_get_current(struct ina219_device *dev) {
    rt_uint16_t raw;
    if (ina219_read_reg(dev, INA219_REG_CURRENT, &raw) != RT_EOK) {
        return -1.0f;
    }
    return (float)((int16_t)raw) * dev->current_lsb;
}

/* 获取功率 (单位: W) */
float ina219_get_power(struct ina219_device *dev) {
    rt_uint16_t raw;
    if (ina219_read_reg(dev, INA219_REG_POWER, &raw) != RT_EOK) {
        return -1.0f;
    }
    return (float)((int16_t)raw) * 20.0f * dev->current_lsb;  // Power_LSB = 20 × Current_LSB
}
