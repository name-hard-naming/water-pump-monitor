/*
 * Copyright (c) 2006-2023, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author        Notes
 * 2023-03-23     Rbb666        First version
 */
#ifndef __LCD_ILI9341_H__
#define __LCD_ILI9341_H__

#ifdef __cplusplus
extern "C"
{
#endif
#include <stdint.h>
#include <rtthread.h>
#include <rtdevice.h>

// 屏幕尺寸（直接定义，避免依赖软件包配置）
#define LCD_W   240
#define LCD_H   320

/* 0-0 angle|1-90 angle|2-180 angle|-270 angle */
#define USE_DIRECTION   0

/* 引脚宏定义（由 board.h 或这里提供）*/
#ifndef PKG_ILI_9341_DC_PIN
#define PKG_ILI_9341_DC_PIN     GET_PIN(E, 9)
#define PKG_ILI_9341_RES_PIN    GET_PIN(E, 8)
#define PKG_ILI_9341_CS_PIN     GET_PIN(E, 7)
#define PKG_ILI_9341_BLK_PIN    GET_PIN(E, 10)
#endif

#define LCD_DC_CLR  rt_pin_write(PKG_ILI_9341_DC_PIN, PIN_LOW)
#define LCD_DC_SET  rt_pin_write(PKG_ILI_9341_DC_PIN, PIN_HIGH)
#define LCD_RES_CLR rt_pin_write(PKG_ILI_9341_RES_PIN, PIN_LOW)
#define LCD_RES_SET rt_pin_write(PKG_ILI_9341_RES_PIN, PIN_HIGH)
#define LCD_CS_CLR  rt_pin_write(PKG_ILI_9341_CS_PIN, PIN_LOW)   // 新增 CS 拉低
#define LCD_CS_SET  rt_pin_write(PKG_ILI_9341_CS_PIN, PIN_HIGH)   // 新增 CS 拉高
#define LCD_BLK_CLR rt_pin_write(PKG_ILI_9341_BLK_PIN, PIN_HIGH)  // 开背光（高电平使能；CLR 命名为历史原因，实为置高）
#define DELAY       rt_thread_mdelay

/* 颜色定义 */
#define WHITE   0xFFFF
#define BLACK   0x0000
#define BLUE    0x001F
#define BRED    0XF81F
#define GRED    0XFFE0
#define GBLUE   0X07FF
#define RED     0xF800
#define MAGENTA 0xF81F
#define GREEN   0x07E0
#define CYAN    0x7FFF
#define YELLOW  0xFFE0
#define BROWN   0XBC40
#define BRRED   0XFC07
#define GRAY    0X8430

typedef struct
{
    uint16_t width;
    uint16_t height;
    uint32_t id;
    uint8_t dir;
    uint16_t wramcmd;
    uint16_t setxcmd;
    uint16_t setycmd;
} _lcd_dev;

extern _lcd_dev lcddev;

void LCD_Clear(uint16_t Color);
void LCD_direction(uint8_t direction);
void LCD_SetCursor(uint16_t Xpos, uint16_t Ypos);
void LCD_SetWindows(uint16_t xStar, uint16_t yStar, uint16_t xEnd, uint16_t yEnd);
void LCD_Fill(uint16_t xsta, uint16_t ysta, uint16_t xend, uint16_t yend, uint16_t color);
void lcd_fill_array_spi(uint16_t x_start, uint16_t y_start, uint16_t x_end, uint16_t y_end, void *pcolor);
rt_err_t spi_lcd_init(uint32_t freq);

#ifdef __cplusplus
}
#endif
#endif
