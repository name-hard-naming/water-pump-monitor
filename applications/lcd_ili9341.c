/*
 * Copyright (c) 2006-2023, RT-Thread Development Team
 * SPDX-License-Identifier: Apache-2.0
 * 修改：稳如泰山高速版软件 SPI 驱动（完全对齐第一版时序，分离控制与数据）
 */

#include <rtthread.h>
#include <rtdevice.h>
#include "board.h"

#include "lcd_ili9341.h"

#define DBG_TAG "ili9341"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define PKG_USING_ILI9341

#ifdef PKG_USING_ILI9341

_lcd_dev lcddev;

// ==================== 寄存器直接操作宏 ====================
#define GPIOC_BSRR      (*(volatile uint32_t *)(0x40020818))
#define GPIOC_IDR       (*(volatile uint32_t *)(0x40020810))

#ifndef SOFT_SPI_SCK_PIN
#define SOFT_SPI_SCK_PIN    GET_PIN(C, 10)
#define SOFT_SPI_MOSI_PIN   GET_PIN(C, 12)
#define SOFT_SPI_MISO_PIN   GET_PIN(C, 11)
#endif

#define SOFT_SPI_SCK_H()    GPIOC_BSRR = (1 << 10)
#define SOFT_SPI_SCK_L()    GPIOC_BSRR = (1 << (10 + 16))
#define SOFT_SPI_MOSI_H()   GPIOC_BSRR = (1 << 12)
#define SOFT_SPI_MOSI_L()   GPIOC_BSRR = (1 << (12 + 16))
#define SOFT_SPI_MISO_VAL() ((GPIOC_IDR & (1 << 11)) ? 1 : 0)

// ==================== 精准延时控制 ====================

// 专门用于发送【初始化指令/控制命令】的稳健延时（完全对齐第一版的微秒级安全感）
static inline void slow_delay(void)
{
    // 大约形成 500kHz~1MHz 的绝对安全波形
    volatile uint32_t i = 25;
    while(i--) { __asm__("nop"); }
}

// 专门用于【大批量刷像素数据】的高速延时
static inline void fast_delay(void)
{
    // 留下微小缓冲防毛刺，让刷屏保持高速
    __asm__("nop"); __asm__("nop"); __asm__("nop");
}

static void soft_spi_init_gpio(void)
{
    rt_pin_mode(SOFT_SPI_SCK_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(SOFT_SPI_MOSI_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(SOFT_SPI_MISO_PIN, PIN_MODE_INPUT);

    // 引脚时钟调成中高速度，波形更平滑
    *(volatile uint32_t *)(0x4002080C) |= (2 << 20) | (2 << 24);

    SOFT_SPI_SCK_H();   // 空闲高电平
    SOFT_SPI_MOSI_H();
}

/* ==================== 终极稳健的高速通信通道 ==================== */

// 硬件引脚反应延迟（专门留给 DC 和 CS 引脚切换使用的缓冲）
static inline void pin_delay(void)
{
    volatile uint32_t i = 15; // 确保引脚电平彻底稳定
    while(i--) { __asm__("nop"); }
}

/* 1. 安全写命令/数据函数 */
static uint8_t soft_spi_transfer_safe(uint8_t tx)
{
    uint8_t rx = 0;
    // 这里使用完全不加 nop 的最快寄存器流，因为我们用临界区保护它
    for (int i = 0; i < 8; i++)
    {
        if (tx & 0x80) SOFT_SPI_MOSI_H();
        else           SOFT_SPI_MOSI_L();
        tx <<= 1;
        __asm__("nop");

        SOFT_SPI_SCK_L();
        __asm__("nop");

        rx <<= 1;
        if (SOFT_SPI_MISO_VAL()) rx |= 0x01;

        SOFT_SPI_SCK_H();
        __asm__("nop");
    }
    return rx;
}

/* 2. 极致大块像素刷屏函数（带中断保护） */
static void soft_spi_send_fast(const uint8_t *data, uint32_t len)
{
    // 【核心改动】：大面积刷屏前，关闭全局中断，禁止 RT-Thread 滴答时钟插队
    rt_base_t level = rt_hw_interrupt_disable();

    for (uint32_t i = 0; i < len; i++)
    {
        uint8_t tx = data[i];
        for (int b = 0; b < 8; b++)
        {
            if (tx & 0x80) SOFT_SPI_MOSI_H();
            else           SOFT_SPI_MOSI_L();
            tx <<= 1;

            SOFT_SPI_SCK_L();
            __asm__("nop"); // 极小的时钟脉宽保持

            SOFT_SPI_SCK_H();
            __asm__("nop");
        }
    }

    // 刷完后立刻恢复中断，不影响操作系统运行
    rt_hw_interrupt_enable(level);
}

// ==================== 底层协议重构（加入引脚稳定延迟） ====================

static void LCD_WR_REG(uint8_t reg)
{
    // 写命令前，给硬件状态机充分的准备时间
    LCD_CS_CLR;
    pin_delay();
    LCD_DC_CLR;
    pin_delay();

    soft_spi_transfer_safe(reg);

    pin_delay();
    LCD_DC_SET;
    pin_delay();
    LCD_CS_SET;
}

static void LCD_WR_DATA(uint8_t data)
{
    LCD_CS_CLR;
    pin_delay();
    LCD_DC_SET;
    pin_delay();

    soft_spi_transfer_safe(data);

    pin_delay();
    LCD_CS_SET;
}

static void LCD_WR_DATA_16(uint16_t data)
{
    uint8_t buf[2];
    buf[0] = data >> 8;
    buf[1] = data & 0xFF;

    LCD_CS_CLR;
    pin_delay();
    LCD_DC_SET;
    pin_delay();

    // 少量数据直接发送
    soft_spi_transfer_safe(buf[0]);
    soft_spi_transfer_safe(buf[1]);

    pin_delay();
    LCD_CS_SET;
}

static void LCD_WR_BUFFER(const uint8_t *buf, uint32_t len)
{
    LCD_CS_CLR;
    pin_delay();
    LCD_DC_SET;
    pin_delay();

    // 大块显存冲刷，内部有中断保护
    soft_spi_send_fast(buf, len);

    pin_delay();
    LCD_CS_SET;
}

static void LCD_ReadData(uint8_t *data, uint16_t length)
{
    LCD_CS_CLR;
    LCD_DC_SET;
    for (uint32_t i = 0; i < length; i++)
        data[i] = soft_spi_transfer_safe(0xFF);
    LCD_CS_SET;
}

// ==================== 其他液晶驱动函数（保持不变） ====================
static void LCD_RESET(void)
{
    LCD_RES_CLR;
    rt_thread_mdelay(50);
    LCD_RES_SET;
    rt_thread_mdelay(120);
}

static void LCD_WriteReg(uint8_t reg, uint16_t regdata)
{
    LCD_WR_REG(reg);
    LCD_WR_DATA(regdata);
}

static void LCD_WriteRAM_Prepare(void)
{
    LCD_WR_REG(lcddev.wramcmd);
}

void LCD_direction(uint8_t direction)
{
    lcddev.setxcmd = 0x2A;
    lcddev.setycmd = 0x2B;
    lcddev.wramcmd = 0x2C;
    switch (direction)
    {
    case 0:
        lcddev.width = LCD_W;
        lcddev.height = LCD_H;
        LCD_WriteReg(0x36, (1<<3) | (0<<6) | (0<<7));
        break;
    case 1:
        lcddev.width = LCD_H;
        lcddev.height = LCD_W;
        LCD_WriteReg(0x36, (1<<3) | (0<<7) | (1<<6) | (1<<5));
        break;
    case 2:
        lcddev.width = LCD_W;
        lcddev.height = LCD_H;
        LCD_WriteReg(0x36, (1<<3) | (1<<6) | (1<<7));
        break;
    case 3:
        lcddev.width = LCD_H;
        lcddev.height = LCD_W;
        LCD_WriteReg(0x36, (1<<3) | (1<<7) | (1<<5));
        break;
    default: break;
    }
}

void LCD_SetWindows(uint16_t xStar, uint16_t yStar, uint16_t xEnd, uint16_t yEnd)
{
    LCD_WR_REG(lcddev.setxcmd);
    LCD_WR_DATA(xStar >> 8);
    LCD_WR_DATA(xStar & 0xFF);
    LCD_WR_DATA(xEnd >> 8);
    LCD_WR_DATA(xEnd & 0xFF);

    LCD_WR_REG(lcddev.setycmd);
    LCD_WR_DATA(yStar >> 8);
    LCD_WR_DATA(yStar & 0xFF);
    LCD_WR_DATA(yEnd >> 8);
    LCD_WR_DATA(yEnd & 0xFF);

    LCD_WriteRAM_Prepare();
}

//void LCD_Clear(uint16_t Color)
//{
//    uint32_t i, m;
//    uint8_t buf[80];
//    for (i = 0; i < 40; i++)
//    {
//        buf[2*i]   = Color >> 8;
//        buf[2*i+1] = Color & 0xFF;
//    }
//    LCD_SetWindows(0, 0, lcddev.width-1, lcddev.height-1);
//    for (i = 0; i < lcddev.height; i++)
//    {
//        for (m = 0; m < lcddev.width; m += 40)
//        {
//            LCD_WR_BUFFER(buf, 80);
//        }
//    }
//}
void LCD_Clear(uint16_t Color)
{
    uint32_t total_pixels = lcddev.width * lcddev.height;

    // 1. 设置全屏窗口
    LCD_SetWindows(0, 0, lcddev.width - 1, lcddev.height - 1);

    // 2. 准备开始写 RAM
    LCD_CS_CLR;
    pin_delay();
    LCD_DC_SET;
    pin_delay();

    // 3. 【核心提速与去灰】：全屏一气呵成刷入颜色，不再频繁拆分成80字节小块
    // 开启中断保护，防止刷屏期间被系统中断打断
    rt_base_t level = rt_hw_interrupt_disable();

    uint8_t high_byte = Color >> 8;
    uint8_t low_byte  = Color & 0xFF;

    for (uint32_t i = 0; i < total_pixels; i++)
    {
        // 发送高字节
        uint8_t tx = high_byte;
        for (int b = 0; b < 8; b++)
        {
            if (tx & 0x80) SOFT_SPI_MOSI_H();
            else           SOFT_SPI_MOSI_L();
            tx <<= 1;
            __asm__("nop"); // 保持我们在第三版摸索出的稳定高速时序
            SOFT_SPI_SCK_L(); __asm__("nop");
            SOFT_SPI_SCK_H(); __asm__("nop");
        }

        // 发送低字节
        tx = low_byte;
        for (int b = 0; b < 8; b++)
        {
            if (tx & 0x80) SOFT_SPI_MOSI_H();
            else           SOFT_SPI_MOSI_L();
            tx <<= 1;
            __asm__("nop");
            SOFT_SPI_SCK_L(); __asm__("nop");
            SOFT_SPI_SCK_H(); __asm__("nop");
        }
    }

    // 4. 恢复中断并释放片选
    rt_hw_interrupt_enable(level);

    pin_delay();
    LCD_CS_SET;
}

void LCD_Fill(uint16_t xsta, uint16_t ysta, uint16_t xend, uint16_t yend, uint16_t color)
{
    uint16_t i, j;
    LCD_SetWindows(xsta, ysta, xend-1, yend-1);
    for (i = ysta; i < yend; i++)
        for (j = xsta; j < xend; j++)
            LCD_WR_DATA_16(color);
}

void lcd_fill_array_spi(uint16_t Xstart, uint16_t Ystart, uint16_t Xend, uint16_t Yend, void *Image)
{
    uint32_t size = (Xend - Xstart + 1) * (Yend - Ystart + 1) * 2;
    LCD_SetWindows(Xstart, Ystart, Xend, Yend);
    LCD_WR_BUFFER((uint8_t*)Image, size);
}

// ==================== 初始化序列 ====================
static void _ili9341_init(void)
{
    LCD_WR_REG(0xCF); LCD_WR_DATA(0x00); LCD_WR_DATA(0xC1); LCD_WR_DATA(0x30);
    LCD_WR_REG(0xED); LCD_WR_DATA(0x64); LCD_WR_DATA(0x03); LCD_WR_DATA(0x12); LCD_WR_DATA(0x81);
    LCD_WR_REG(0xE8); LCD_WR_DATA(0x85); LCD_WR_DATA(0x00); LCD_WR_DATA(0x78);
    LCD_WR_REG(0xCB); LCD_WR_DATA(0x39); LCD_WR_DATA(0x2C); LCD_WR_DATA(0x00); LCD_WR_DATA(0x34); LCD_WR_DATA(0x02);
    LCD_WR_REG(0xF7); LCD_WR_DATA(0x20);
    LCD_WR_REG(0xEA); LCD_WR_DATA(0x00); LCD_WR_DATA(0x00);

    LCD_WR_REG(0xC0); LCD_WR_DATA(0x13);
    LCD_WR_REG(0xC1); LCD_WR_DATA(0x13);
    LCD_WR_REG(0xC5); LCD_WR_DATA(0x22); LCD_WR_DATA(0x35);
    LCD_WR_REG(0xC7); LCD_WR_DATA(0xBD);
    LCD_WR_REG(0x21);
    LCD_WR_REG(0x36); LCD_WR_DATA(0x08);
    LCD_WR_REG(0xB6); LCD_WR_DATA(0x0A); LCD_WR_DATA(0xA2);
    LCD_WR_REG(0x3A); LCD_WR_DATA(0x55);
    LCD_WR_REG(0xF6); LCD_WR_DATA(0x01); LCD_WR_DATA(0x30);
    LCD_WR_REG(0xB1); LCD_WR_DATA(0x00); LCD_WR_DATA(0x1B);
    LCD_WR_REG(0xF2); LCD_WR_DATA(0x00);
    LCD_WR_REG(0x26); LCD_WR_DATA(0x01);

    LCD_WR_REG(0xE0);
    LCD_WR_DATA(0x0F); LCD_WR_DATA(0x35); LCD_WR_DATA(0x31); LCD_WR_DATA(0x0B);
    LCD_WR_DATA(0x0E); LCD_WR_DATA(0x06); LCD_WR_DATA(0x49); LCD_WR_DATA(0xA7);
    LCD_WR_DATA(0x33); LCD_WR_DATA(0x07); LCD_WR_DATA(0x0F); LCD_WR_DATA(0x03);
    LCD_WR_DATA(0x0C); LCD_WR_DATA(0x0A); LCD_WR_DATA(0x00);

    LCD_WR_REG(0xE1);
    LCD_WR_DATA(0x00); LCD_WR_DATA(0x0A); LCD_WR_DATA(0x0F); LCD_WR_DATA(0x04);
    LCD_WR_DATA(0x11); LCD_WR_DATA(0x08); LCD_WR_DATA(0x36); LCD_WR_DATA(0x58);
    LCD_WR_DATA(0x4D); LCD_WR_DATA(0x07); LCD_WR_DATA(0x10); LCD_WR_DATA(0x0C);
    LCD_WR_DATA(0x32); LCD_WR_DATA(0x34); LCD_WR_DATA(0x0F);
}

static void Lcd_pin_init(void)
{
    rt_pin_mode(PKG_ILI_9341_DC_PIN,  PIN_MODE_OUTPUT);
    rt_pin_mode(PKG_ILI_9341_RES_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(PKG_ILI_9341_BLK_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(PKG_ILI_9341_CS_PIN,  PIN_MODE_OUTPUT);
}

static void LCD_Init(void)
{
    soft_spi_init_gpio();
    Lcd_pin_init();

    // 严谨的上电和复位序列
    LCD_CS_SET;
    rt_thread_mdelay(20);

    LCD_RESET();

    _ili9341_init();

    LCD_WR_REG(0x11);
    rt_thread_mdelay(150); // 严格等待命令生效

    LCD_WR_REG(0x29);
    LCD_BLK_CLR;
    LCD_direction(USE_DIRECTION);
}

rt_err_t spi_lcd_init(uint32_t freq)
{
    LCD_Init();
    return RT_EOK;
}

// 测试命令
static uint16_t color_array[] = { WHITE, BLACK, BLUE, BRED, GRED, GBLUE, RED, YELLOW };
static int lcd_spi_test(void)
{
    uint8_t index;
    for (index = 0; index < sizeof(color_array)/sizeof(color_array[0]); index++)
    {
        LCD_Clear(color_array[index]);
        LOG_I("lcd clear color: %#x", color_array[index]);
        rt_thread_mdelay(200);
    }
    return RT_EOK;
}
MSH_CMD_EXPORT(lcd_spi_test, lcd fill color test);

#endif /* PKG_USING_ILI9341 */
