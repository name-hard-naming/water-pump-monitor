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
#define GPIOB_BSRR      (*(volatile uint32_t *)(0x40020418))
#define GPIOC_OSPEEDR   (*(volatile uint32_t *)(0x40020808))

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

// ==================== 快读 DC/CS/RES/BLK 引脚操作（BSRR 直写替代 rt_pin_write） ====================
#undef LCD_DC_CLR
#undef LCD_DC_SET
#undef LCD_CS_CLR
#undef LCD_CS_SET
#undef LCD_RES_CLR
#undef LCD_RES_SET
#undef LCD_BLK_CLR
#define LCD_DC_CLR  GPIOB_BSRR = (1 << (14 + 16))   /* PB14 → low */
#define LCD_DC_SET  GPIOB_BSRR = (1 << 14)           /* PB14 → high */
#define LCD_CS_CLR  GPIOB_BSRR = (1 << (13 + 16))   /* PB13 → low */
#define LCD_CS_SET  GPIOB_BSRR = (1 << 13)           /* PB13 → high */
#define LCD_RES_CLR GPIOB_BSRR = (1 << (12 + 16))   /* PB12 → low */
#define LCD_RES_SET GPIOB_BSRR = (1 << 12)           /* PB12 → high */
#define LCD_BLK_CLR GPIOB_BSRR = (1 << 15)           /* PB15 → high, 开背光 */

// ==================== 时序控制 ====================

static void soft_spi_init_gpio(void)
{
    rt_pin_mode(SOFT_SPI_SCK_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(SOFT_SPI_MOSI_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(SOFT_SPI_MISO_PIN, PIN_MODE_INPUT);

    /* 设置 PC10(SCK) 和 PC12(MOSI) 为最高输出速度（OSPEEDR = 0b11），
       减少 GPIO 上升/下降沿时间，波形更锐利，支持更高 SPI 速率 */
    GPIOC_OSPEEDR |= (3 << 20) | (3 << 24);

    SOFT_SPI_SCK_H();   /* 空闲高电平 */
    SOFT_SPI_MOSI_H();
}

/* ── 单字节 SPI 收发（每个 bit 仅 1 个 NOP，供命令/少量数据） ── */
static uint8_t soft_spi_transfer_safe(uint8_t tx)
{
    uint8_t rx = 0;
    for (int i = 0; i < 8; i++)
    {
        if (tx & 0x80) SOFT_SPI_MOSI_H();
        else           SOFT_SPI_MOSI_L();
        tx <<= 1;
        __asm__("nop");          /* MOSI 建立时间 ≈18ns（BSRR+NOP），ILI9341 要求 ≥10ns */

        SOFT_SPI_SCK_L();
        rx <<= 1;
        if (SOFT_SPI_MISO_VAL()) rx |= 0x01;
        /* SCK 低电平宽度 ≈30ns（BSRR+shift+load+cond），加 GPIO 输出延迟后接近 45ns 规格 */

        SOFT_SPI_SCK_H();
        /* SCK 高电平宽度 ≈24ns（BSRR+branch loop），加上升沿延迟，连续读写已验证可靠 */
    }
    return rx;
}

/* ── 汇编级极速字节发送（IT 条件块消除 MOSI 分支，1 NOP/bit） ── */
__attribute__((always_inline))
static inline void spi_send_byte_asm(uint8_t tx)
{
    volatile uint32_t * const bsrr = &GPIOC_BSRR;
    __asm__ volatile (
        "uxtb   %[tx], %[tx]         \n\t"
        "lsls   %[tx], %[tx], #24    \n\t"  /* 字节移到 bit31..24，MSB 对齐到 C 移出位 */
        "mov    r4, #8               \n\t"  /* 位计数器 */
        "1:                          \n\t"
        "lsls   %[tx], %[tx], #1     \n\t"  /* bit31 → carry（即原字节的 MSB） */
        "ite    cs                   \n\t"  /* if-then-else, 零分支预测 */
        "strcs  %[mh], [%[bs]]       \n\t"  /* MOSI = 1 */
        "strcc  %[ml], [%[bs]]       \n\t"  /* MOSI = 0 */
        "nop                         \n\t"  /* MOSI 保持 ≈18ns */
        "str    %[sl], [%[bs]]       \n\t"  /* SCK ↓ */
        "nop                         \n\t"  /* 拉伸 SCK 低电平 */
        "str    %[sh], [%[bs]]       \n\t"  /* SCK ↑, ILI9341 采样 */
        "subs   r4, r4, #1           \n\t"  /* 计数器--, 置标志 */
        "bne    1b                   \n\t"  /* 8 次循环 */
        : [tx] "+l" (tx)
        : [bs] "l" (bsrr),
          [mh] "l" (1U << 12), [ml] "l" (1U << (12 + 16)),
          [sh] "l" (1U << 10),  [sl] "l" (1U << (10 + 16))
        : "r4", "memory"
    );
}

/* ── 大块数据连续发送（关中断，汇编级极速通路） ── */
static void soft_spi_send_fast(const uint8_t *data, uint32_t len)
{
    rt_base_t level = rt_hw_interrupt_disable();

    for (uint32_t i = 0; i < len; i++)
    {
        spi_send_byte_asm(data[i]);
    }

    rt_hw_interrupt_enable(level);
}

// ==================== 底层协议函数（BSRR 直写，无 pin_delay） ====================

static void LCD_WR_REG(uint8_t reg)
{
    LCD_CS_CLR;             /* CS=0 (BSRR 自带建立时间 ≈22ns，远超 ILI9341 的 15ns) */
    LCD_DC_CLR;             /* DC=0 → 命令模式 */
    soft_spi_transfer_safe(reg);
    LCD_DC_SET;             /* 恢复 DC=1（数据模式） */
    LCD_CS_SET;
}

static void LCD_WR_DATA(uint8_t data)
{
    LCD_CS_CLR;
    LCD_DC_SET;             /* DC=1 → 数据模式 */
    soft_spi_transfer_safe(data);
    LCD_CS_SET;
}

static void LCD_WR_DATA_16(uint16_t data)
{
    LCD_CS_CLR;
    LCD_DC_SET;
    soft_spi_transfer_safe(data >> 8);
    soft_spi_transfer_safe(data & 0xFF);
    LCD_CS_SET;
}

static void LCD_WR_BUFFER(const uint8_t *buf, uint32_t len)
{
    LCD_CS_CLR;
    LCD_DC_SET;
    soft_spi_send_fast(buf, len);   /* 关中断大块 DMA 级速度发送 */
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

void LCD_Clear(uint16_t Color)
{
    uint32_t total_pixels = (uint32_t)lcddev.width * lcddev.height;

    /* 1. 设置全屏窗口 */
    LCD_SetWindows(0, 0, lcddev.width - 1, lcddev.height - 1);

    /* 2. 预建填充缓冲区（240 字节 = 120 像素，平衡 RAM 与 HAL 调用次数） */
    #define CLEAR_CHUNK_PIXELS 120
    uint8_t buf[CLEAR_CHUNK_PIXELS * 2];
    uint8_t hi = Color >> 8;
    uint8_t lo = Color & 0xFF;
    for (uint16_t i = 0; i < CLEAR_CHUNK_PIXELS; i++) {
        buf[2 * i]     = hi;
        buf[2 * i + 1] = lo;
    }

    /* 3. 关中断，批量刷入全屏（缓冲区复用，零逐像素分支） */
    LCD_CS_CLR;
    LCD_DC_SET;

    rt_base_t level = rt_hw_interrupt_disable();

    uint32_t remaining = total_pixels;
    while (remaining > 0) {
        uint16_t chunk_pixels = (remaining >= CLEAR_CHUNK_PIXELS)
                                ? CLEAR_CHUNK_PIXELS
                                : (uint16_t)remaining;
        soft_spi_send_fast(buf, (uint32_t)chunk_pixels * 2);
        remaining -= chunk_pixels;
    }

    rt_hw_interrupt_enable(level);
    LCD_CS_SET;
}

void LCD_Fill(uint16_t xsta, uint16_t ysta, uint16_t xend, uint16_t yend, uint16_t color)
{
    uint32_t pixels = (uint32_t)(xend - xsta) * (yend - ysta);
    LCD_SetWindows(xsta, ysta, xend - 1, yend - 1);

    /* 预建填充缓冲区，复用 LCD_Clear 的批量发送策略 */
    #define FILL_CHUNK 120
    uint8_t buf[FILL_CHUNK * 2];
    uint8_t hi = color >> 8;
    uint8_t lo = color & 0xFF;
    for (uint16_t i = 0; i < FILL_CHUNK; i++) {
        buf[2 * i]     = hi;
        buf[2 * i + 1] = lo;
    }

    LCD_CS_CLR;
    LCD_DC_SET;

    rt_base_t level = rt_hw_interrupt_disable();
    while (pixels > 0) {
        uint16_t n = (pixels >= FILL_CHUNK) ? FILL_CHUNK : (uint16_t)pixels;
        soft_spi_send_fast(buf, (uint32_t)n * 2);
        pixels -= n;
    }
    rt_hw_interrupt_enable(level);

    LCD_CS_SET;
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
