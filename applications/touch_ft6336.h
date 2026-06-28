/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-06-04     34069        FT6336G touch driver for PUMP-1 LCD
 *                             - Added INT (PB14) and RST (PB12) pin handling
 */

#ifndef APPLICATIONS_TOUCH_FT6336_H_
#define APPLICATIONS_TOUCH_FT6336_H_

#include <rtthread.h>
#include <rtdevice.h>
#include <stdint.h>

/* FT6336G I2C address (7-bit) */
#define FT6336G_I2C_BUS   "i2c3"
#define FT6336G_ADDR      0x38

/* INT & RST GPIO pins (can be overridden in board.h) */
#ifndef FT6336G_INT_PIN
#define FT6336G_INT_PIN   GET_PIN(B, 14)
#endif
#ifndef FT6336G_RST_PIN
#define FT6336G_RST_PIN   GET_PIN(B, 12)
#endif

/* Register definitions */
#define FT6336G_REG_DEV_MODE      0x00   /* Device mode (0x00=normal operating) */
#define FT6336G_REG_GEST_ID       0x01   /* Gesture ID */
#define FT6336G_REG_TD_STATUS     0x02   /* Touch points count (lower 4 bits) */
#define FT6336G_REG_P1_XH         0x03   /* Point 1: [7:6]=Event [5:4]=ID[1:0] [3:0]=X[11:8] */
#define FT6336G_REG_P1_XL         0x04   /* Point 1: X[7:0] */
#define FT6336G_REG_P1_YH         0x05   /* Point 1: [7:4]=ID[3:0] [3:0]=Y[11:8] */
#define FT6336G_REG_P1_YL         0x06   /* Point 1: Y[7:0] */
#define FT6336G_REG_P1_WEIGHT     0x07   /* Point 1: touch pressure */
#define FT6336G_REG_P1_MISC       0x08   /* Point 1: touch area (upper nibble) */

/* Optional config registers (FT6336G) */
#define FT6336G_REG_TH_GROUP      0x80   /* Touch threshold */
#define FT6336G_REG_PERIOD_ACTIVE 0x88   /* Active scan period */

#define FT6336G_POINT_LEN          6     /* 6 bytes per touch point */
#define FT6336G_MAX_TOUCH          2     /* Max 2 simultaneous touches */

/* Touch point event codes (from Pn_XH[7:6]) */
#define FT6336G_EVENT_DOWN         0x00  /* Press down */
#define FT6336G_EVENT_UP           0x01  /* Lift up */
#define FT6336G_EVENT_CONTACT      0x02  /* Move / contact */

/* Touch point data */
struct ft6336g_touch_point {
    uint8_t  event;       /* 0=down, 1=up, 2=contact(move) */
    uint8_t  id;
    uint16_t x;           /* Raw X coordinate */
    uint16_t y;           /* Raw Y coordinate */
};

/* Driver state */
struct ft6336g_dev {
    struct rt_i2c_bus_device *i2c_bus;
    uint8_t  addr;
    uint8_t  touch_count;
    struct ft6336g_touch_point points[FT6336G_MAX_TOUCH];
};

/**
 * @brief Initialize FT6336G touch controller.
 *
 * Performs:
 *   1. Hardware reset via RST pin (PB12): low pulse → 100ms → release → wait 250ms
 *   2. Configures INT pin (PB14) as input with pull-up
 *   3. I2C probe at addr 0x38 with retries
 *   4. Sets normal operating mode
 *
 * @return RT_EOK on success, negative on error
 */
int ft6336g_init(void);

/**
 * @brief Hardware reset the FT6336G via RST pin.
 *
 * Pulses RST low for ~100ms then high, then waits ~250ms for chip to stabilize.
 * Useful as a recovery when I2C communication is lost.
 */
void ft6336g_hw_reset(void);

/**
 * @brief Check if touch data is available (INT pin is low).
 * @return 1 if data ready, 0 if not
 */
int ft6336g_touch_available(void);

/**
 * @brief Read touch data from FT6336G
 * @param dev  Pointer to device struct (filled by init)
 * @return Current number of touch points (0 = no touch)
 */
int ft6336g_read_touch(struct ft6336g_dev *dev);

/**
 * @brief Get touch device pointer (set after init)
 */
struct ft6336g_dev *ft6336g_get_dev(void);

#endif /* APPLICATIONS_TOUCH_FT6336_H_ */
