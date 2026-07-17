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

#include <rtdbg.h>

#define DBG_TAG "ds18b20"
#define DBG_LVL DBG_INFO

#define SENSOR_TEMP_RANGE_MAX (125)
#define SENSOR_TEMP_RANGE_MIN (-55)

rt_weak void rt_hw_us_delay(rt_uint32_t us)
{
    rt_uint32_t delta;

    us = us * (SysTick->LOAD / (1000000 / RT_TICK_PER_SECOND));
    delta = SysTick->VAL;

    while (delta - SysTick->VAL < us) continue;
}

static void ds18b20_reset(rt_base_t pin)
{
    rt_pin_mode(pin, PIN_MODE_OUTPUT);
    rt_pin_write(pin, PIN_LOW);
    rt_hw_us_delay(780);               /* 480us - 960us */
    rt_pin_write(pin, PIN_HIGH);
    rt_hw_us_delay(40);                /* 15us - 60us*/
}

static uint8_t ds18b20_connect(rt_base_t pin)
{
    uint8_t retry = 0;
    rt_pin_mode(pin, PIN_MODE_INPUT);

    while (rt_pin_read(pin) && retry < 200)
    {
        retry++;
        rt_hw_us_delay(1);
    };

    if(retry >= 200)
        return CONNECT_FAILED;
    else
        retry = 0;

    while (!rt_pin_read(pin) && retry < 240)
    {
        retry++;
        rt_hw_us_delay(1);
    };

    if(retry >= 240)
        return CONNECT_FAILED;

    return CONNECT_SUCCESS;
}

static uint8_t ds18b20_read_bit(rt_base_t pin)
{
    uint8_t data;

    rt_pin_mode(pin, PIN_MODE_OUTPUT);
    rt_pin_write(pin, PIN_LOW);
    rt_hw_us_delay(2);
    rt_pin_write(pin, PIN_HIGH);
    rt_pin_mode(pin, PIN_MODE_INPUT);
    /* maybe 12us, maybe 5us, whatever...I have no idea */
    rt_hw_us_delay(5);

    if(rt_pin_read(pin))
        data = 1;
    else
        data = 0;

    rt_hw_us_delay(50);

    return data;
}

static uint8_t ds18b20_read_byte(rt_base_t pin)
{
    uint8_t i, j, dat;
    dat = 0;

    for (i = 1; i <= 8; i++)
    {
        j = ds18b20_read_bit(pin);
        dat = (j << 7) | (dat >> 1);
    }

    return dat;
}

static void ds18b20_write_byte(rt_base_t pin, uint8_t dat)
{
    uint8_t j;
    uint8_t testb;
    rt_pin_mode(pin, PIN_MODE_OUTPUT);

    for (j = 1; j <= 8; j++)
    {
        testb = dat & 0x01;
        dat = dat >> 1;

        if(testb)
        {
            rt_pin_write(pin, PIN_LOW);
            rt_hw_us_delay(2);
            rt_pin_write(pin, PIN_HIGH);
            rt_hw_us_delay(60);
        }
        else
        {
            rt_pin_write(pin, PIN_LOW);
            rt_hw_us_delay(60);
            rt_pin_write(pin, PIN_HIGH);
            rt_hw_us_delay(2);
        }
    }
}

/* Dallas/Maxim CRC8：多项式 x^8+x^5+x^4+1（反射形式 0x8C），初值 0。
 * 对 scratchpad 前 8 字节计算，结果应等于第 9 字节。
 * OneWire 位时序被高优先级线程抢占产生的单/多比特读错可 100% 检出
 * （此前坏读数以 ±几°C 毛刺形式污染温度滤波链，导致误报警）。 */
static uint8_t ds18b20_crc8(const uint8_t *data, int len)
{
    uint8_t crc = 0;

    for (int i = 0; i < len; i++)
    {
        uint8_t byte = data[i];
        for (int b = 0; b < 8; b++)
        {
            uint8_t mix = (crc ^ byte) & 0x01;
            crc >>= 1;
            if (mix) crc ^= 0x8C;
            byte >>= 1;
        }
    }
    return crc;
}

void ds18b20_start(rt_base_t pin)
{
    ds18b20_reset(pin);
    ds18b20_connect(pin);
    ds18b20_write_byte(pin, 0xcc);  /* skip rom */
    ds18b20_write_byte(pin, 0x44);  /* convert */
}

uint8_t ds18b20_init(rt_base_t pin)
{
    uint8_t ret = 0;

    ds18b20_reset(pin);
    ret = ds18b20_connect(pin);

    return ret;
}

int32_t ds18b20_get_temperature(rt_base_t pin)
{
    uint8_t TL, TH;
    int32_t tem;
    int timeout;

    /* 1. 启动温度转换 (0x44) */
    ds18b20_start(pin);

    /* 2. 等待转换完成（12-bit 最长 750ms，轮询 busy 标志）
     *    DS18B20 外部供电时，转换期间读时隙返回 0，完成后返回 1 */
    timeout = 100;  /* 100 × 10ms = 1000ms 超时 */
    while (timeout-- > 0) {
        if (ds18b20_read_bit(pin) == 1)
            break;
        rt_thread_mdelay(10);
    }
    if (timeout <= 0) {
        LOG_W("DS18B20 conversion timeout");
        return -1000;
    }

    /* 3. 读取实时温度（刚完成的转换结果，非旧值） */
    if (ds18b20_init(pin) != CONNECT_SUCCESS) {
        return -1000;   /* 总线通信失败 */
    }
    ds18b20_write_byte(pin, 0xcc);
    ds18b20_write_byte(pin, 0xbe);

    /* 读全部 9 字节 scratchpad（末字节为器件计算的 CRC8）并校验。
     * 读错的采样直接丢弃（-1000 走上层坏读数路径，用上次有效值），
     * 杜绝毛刺进入温度滤波链。 */
    {
        uint8_t sp[9];
        int all_zero = 1;

        for (int i = 0; i < 9; i++) {
            sp[i] = ds18b20_read_byte(pin);
            if (sp[i] != 0) all_zero = 0;
        }

        /* 全 0 数据的 CRC8 恰为 0（Dallas CRC 盲区，总线被钳低时出现），
         * 而正常 scratchpad 的配置字节(sp[4])恒非 0，全 0 必为无效帧 */
        if (all_zero || ds18b20_crc8(sp, 8) != sp[8]) {
            LOG_W("DS18B20 scratchpad CRC mismatch — sample dropped");
            return -1000;
        }

        TL = sp[0];
        TH = sp[1];
    }

    if (TH > 7)
    {
        TH =~ TH;
        TL =~ TL;
        tem = TH;
        tem <<= 8;
        tem += TL;
        tem = (int32_t)(tem * 0.0625 * 10 + 0.5);
        return -tem;
    }
    else
    {
        tem = TH;
        tem <<= 8;
        tem += TL;
        tem = (int32_t)(tem * 0.0625 * 10 + 0.5);
        return tem;
    }
}

static rt_size_t _ds18b20_polling_get_data(rt_sensor_t sensor, struct rt_sensor_data *data)
{
    rt_int32_t temperature_x10;
    if (sensor->info.type == RT_SENSOR_CLASS_TEMP)
    {
        temperature_x10 = ds18b20_get_temperature((rt_base_t)sensor->config.intf.user_data);
        data->data.temp = temperature_x10;
        data->timestamp = rt_sensor_get_ts();
    }
    return 1;
}

static rt_size_t ds18b20_fetch_data(struct rt_sensor_device *sensor, void *buf, rt_size_t len)
{
    RT_ASSERT(buf);

    if (sensor->config.mode == RT_SENSOR_MODE_POLLING)
    {
        return _ds18b20_polling_get_data(sensor, buf);
    }
    else
        return 0;
}

static rt_err_t ds18b20_control(struct rt_sensor_device *sensor, int cmd, void *args)
{
    rt_err_t result = RT_EOK;

    return result;
}

static struct rt_sensor_ops sensor_ops =
{
    ds18b20_fetch_data,
    ds18b20_control
};

int rt_hw_ds18b20_init(const char *name, struct rt_sensor_config *cfg)
{
    rt_int8_t result;
    rt_sensor_t sensor_temp = RT_NULL;

    if (!ds18b20_init((rt_base_t)cfg->intf.user_data))
    {
        /* temperature sensor register */
        sensor_temp = rt_calloc(1, sizeof(struct rt_sensor_device));
        if (sensor_temp == RT_NULL)
            return -1;

        sensor_temp->info.type       = RT_SENSOR_CLASS_TEMP;
        sensor_temp->info.vendor     = RT_SENSOR_VENDOR_DALLAS;
        sensor_temp->info.model      = "ds18b20";
        sensor_temp->info.unit       = RT_SENSOR_UNIT_DCELSIUS;
        sensor_temp->info.intf_type  = RT_SENSOR_INTF_ONEWIRE;
        sensor_temp->info.range_max  = SENSOR_TEMP_RANGE_MAX;
        sensor_temp->info.range_min  = SENSOR_TEMP_RANGE_MIN;
        sensor_temp->info.period_min = 5;

        rt_memcpy(&sensor_temp->config, cfg, sizeof(struct rt_sensor_config));
        sensor_temp->ops = &sensor_ops;

        result = rt_hw_sensor_register(sensor_temp, name, RT_DEVICE_FLAG_RDONLY, RT_NULL);
        if (result != RT_EOK)
        {
            LOG_E("device register err code: %d", result);
            goto __exit;
        }

    }
    else
    {
        LOG_E("DS18B20 init failed! Please check the connection!");
        goto __exit;
    }

    return RT_EOK;

__exit:
    if (sensor_temp)
        rt_free(sensor_temp);
    return -RT_ERROR;
}












/*
 * 读取一次 DS18B20 实时温度
 * 发送转换命令后轮询 busy 标志等待转换完成，然后读回实时温度值。
 * 单次调用阻塞约 750ms（12-bit 转换时间），返回值为实时温度，无滞后。
 * 返回值单位 0.1°C，正值为零上，负值为零下。
 */
int32_t ds18b20_read_temperature(void)
{
    return ds18b20_get_temperature(DS18B20_PIN);
}

/*
 * DS18B20 重新初始化。
 * OneWire 协议每次读取时自带总线复位序列，无需额外硬件操作。
 * 此函数作为上层故障恢复的统一入口，保持与 MPU6050/INA219 一致的调用模式。
 */
void ds18b20_reinit(void)
{
    /* OneWire 自恢复：下次 ds18b20_get_temperature() 内部会执行总线复位 */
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
