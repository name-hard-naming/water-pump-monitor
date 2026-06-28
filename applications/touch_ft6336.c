/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-06-04     34069        FT6336G touch driver for PUMP-1 LCD
 *                             - Hardware reset via RST pin (PB12)
 *                             - INT pin (PB14) for touch-available detection
 *                             - Interrupt-driven or poll-based reading
 *
 * FT6336G is a capacitive touch controller using I2C (addr 0x38).
 * It can track up to 2 simultaneous touch points.
 *
 * Pin connections (PUMP-1):
 *   PB13 = I2C3 SCL
 *   PB15 = I2C3 SDA
 *   PB14 = INT  (active-low: pulled low when touch data available)
 *   PB12 = RST  (active-low reset: pulse low to reset chip)
 *
 * Register map (each touch point = 6 bytes):
 *   Pn_XH: [7:6]=Event, [5:4]=ID[1:0], [3:0]=X[11:8]
 *   Pn_XL: [7:0]=X[7:0]
 *   Pn_YH: [7:4]=ID[3:0], [3:0]=Y[11:8]
 *   Pn_YL: [7:0]=Y[7:0]
 *   Pn_WEIGHT: touch pressure
 *   Pn_MISC: touch area (upper nibble)
 *
 * Touch panel resolution for PUMP-1 LCD: matches ILI9341 240x320 portrait.
 * Coordinate mapping (swap X/Y if needed) handled at LVGL input driver level.
 */

#include "touch_ft6336.h"
#include <rtdbg.h>
#include <board.h>

#define DBG_TAG "ft6336g"
#define DBG_LVL DBG_INFO

/* Set to 1 to skip I2C read when INT pin is high (fast-path).
 * Set to 0 to always read I2C (more reliable, slightly more bus traffic). */
#define FT6336G_USE_INT_FASTPATH  0

static struct ft6336g_dev g_touch_dev;
static int g_initialized = 0;

/* ── Hardware pin control ─────────────────────────────────────── */

/**
 * @brief Hardware reset the FT6336G via RST pin.
 *
 * Sequence (per FocalTech datasheet):
 *   1. RST low for ~100ms  (hold chip in reset)
 *   2. RST high            (release reset)
 *   3. Wait ~250ms         (chip boot + self-calibration)
 */
void ft6336g_hw_reset(void)
{
    rt_base_t rst_pin = FT6336G_RST_PIN;

    LOG_D("FT6336G: hardware reset (RST pin %d.%d)",
          (int)(rst_pin >> 8), (int)(rst_pin & 0xFF));

    /* Configure RST as push-pull output */
    rt_pin_mode(rst_pin, PIN_MODE_OUTPUT);

    /* Hold in reset */
    rt_pin_write(rst_pin, PIN_LOW);
    rt_thread_mdelay(100);

    /* Release reset */
    rt_pin_write(rst_pin, PIN_HIGH);
    rt_thread_mdelay(250);  /* Let chip boot and calibrate */

    LOG_D("FT6336G: hardware reset complete");
}

/**
 * @brief Check if touch data is available by reading INT pin.
 *
 * FT6336G INT pin is active-low:
 *   LOW  = touch data ready to read
 *   HIGH = no new data / idle
 *
 * The INT pin auto-clears (goes high) after all touch registers are read.
 */
int ft6336g_touch_available(void)
{
    return (rt_pin_read(FT6336G_INT_PIN) == PIN_LOW);
}

/* ── I2C register access ──────────────────────────────────────── */

/**
 * @brief Write one byte to FT6336G register
 */
static rt_err_t ft6336g_write_reg(struct ft6336g_dev *dev, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };
    struct rt_i2c_msg msgs[1];

    msgs[0].addr  = dev->addr;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf   = buf;
    msgs[0].len   = 2;

    if (rt_i2c_transfer(dev->i2c_bus, msgs, 1) == 1)
        return RT_EOK;

    return -RT_ERROR;
}

/**
 * @brief Read multiple bytes from FT6336G starting at register
 */
static rt_err_t ft6336g_read_regs(struct ft6336g_dev *dev, uint8_t reg,
                                   uint8_t *data, uint8_t len)
{
    struct rt_i2c_msg msgs[2];

    /* First message: write register address */
    msgs[0].addr  = dev->addr;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf   = &reg;
    msgs[0].len   = 1;

    /* Second message: read data */
    msgs[1].addr  = dev->addr;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf   = data;
    msgs[1].len   = len;

    if (rt_i2c_transfer(dev->i2c_bus, msgs, 2) == 2)
        return RT_EOK;

    return -RT_ERROR;
}

/* ── Init / Deinit ────────────────────────────────────────────── */

/**
 * @brief Initialize FT6336G touch controller.
 *
 * Full init sequence:
 *   1. Configure RST pin (PB12) as output and INT pin (PB14) as input-pullup
 *   2. Hardware reset via RST pin
 *   3. I2C probe at address 0x38 with retries
 *   4. Read DEV_MODE register to confirm chip presence
 *   5. Set normal operating mode if needed
 *   6. Clear any stale gesture state
 */
int ft6336g_init(void)
{
    if (g_initialized)
        return RT_EOK;

    struct ft6336g_dev *dev = &g_touch_dev;

    /* ── Step 1: Configure INT pin (input with pull-up) ── */
    rt_pin_mode(FT6336G_INT_PIN, PIN_MODE_INPUT_PULLUP);
    LOG_D("FT6336G: INT pin configured (PB14, input-pullup)");

    /* ── Step 2: Hardware reset ── */
    ft6336g_hw_reset();

    /* ── Step 3: Get I2C bus device ── */
    dev->i2c_bus = rt_i2c_bus_device_find(FT6336G_I2C_BUS);
    if (dev->i2c_bus == RT_NULL) {
        LOG_E("FT6336G: I2C bus '%s' not found", FT6336G_I2C_BUS);
        return -RT_ERROR;
    }
    dev->addr = FT6336G_ADDR;

    /* ── Step 4: Probe chip with retries ──
     * After hardware reset, the chip may need a moment before responding.
     * Try up to 5 times with a short delay between attempts. */
    uint8_t chip_id = 0;
    int retry;
    for (retry = 0; retry < 5; retry++) {
        if (ft6336g_read_regs(dev, FT6336G_REG_DEV_MODE, &chip_id, 1) == RT_EOK)
            break;
        rt_thread_mdelay(10);
    }
    if (retry >= 5) {
        LOG_E("FT6336G: chip not responding at I2C addr 0x%02X (bus %s)",
              FT6336G_ADDR, FT6336G_I2C_BUS);
        return -RT_ERROR;
    }
    LOG_I("FT6336G: chip found, DEV_MODE = 0x%02X", chip_id);

    /* ── Step 5: Normal operating mode ──
     * DEV_MODE should be 0x00 for normal operation.
     * If it's not (e.g., test mode), force it to normal. */
    if (chip_id != 0x00) {
        LOG_W("FT6336G: DEV_MODE=0x%02X, setting to normal mode", chip_id);
        ft6336g_write_reg(dev, FT6336G_REG_DEV_MODE, 0x00);
    }

    /* ── Step 6: Clear any stale gesture / touch state ── */
    uint8_t gest_id;
    ft6336g_read_regs(dev, FT6336G_REG_GEST_ID, &gest_id, 1);

    g_initialized = 1;
    LOG_I("FT6336G touch driver initialized (I2C addr 0x%02X, INT=PB14, RST=PB12)",
          FT6336G_ADDR);
    return RT_EOK;
}

/* ── Touch data reading ───────────────────────────────────────── */

/**
 * @brief Read touch data from FT6336G.
 *
 * Reads TD_STATUS register first. If touches present, reads all touch
 * point registers. Each point is 6 bytes.
 *
 * Two usage modes:
 *   A. Poll-mode (current):  Call periodically; returns 0 if no touch.
 *      Use ft6336g_touch_available() as a fast pre-check to skip I2C.
 *   B. Interrupt-mode (future): Configure GPIO interrupt on INT pin
 *      falling edge to wake an LVGL read thread.
 *
 * Touch panel coordinates may need rotation to match LCD orientation.
 * This driver reports raw panel coordinates; the LVGL input driver
 * handles coordinate mapping.
 *
 * @return Number of touch points (0 = no touch)
 */
int ft6336g_read_touch(struct ft6336g_dev *dev)
{
    if (!dev || !dev->i2c_bus)
        return 0;

#if FT6336G_USE_INT_FASTPATH
    /* Fast path: skip I2C if INT pin is high (no touch data). */
    if (!ft6336g_touch_available()) {
        dev->touch_count = 0;
        return 0;
    }
#endif

    /* Read touch status register to get count */
    uint8_t td_status;
    if (ft6336g_read_regs(dev, FT6336G_REG_TD_STATUS, &td_status, 1) != RT_EOK) {
        return 0;
    }

    dev->touch_count = td_status & 0x0F;
    if (dev->touch_count == 0) {
        return 0;
    }

    /* Limit to max supported points */
    if (dev->touch_count > FT6336G_MAX_TOUCH)
        dev->touch_count = FT6336G_MAX_TOUCH;

    /* Read all touch point registers in one I2C burst
     * (P1 starts at 0x03, each point 6 bytes) */
    uint8_t buf[FT6336G_MAX_TOUCH * FT6336G_POINT_LEN];
    uint8_t read_len = dev->touch_count * FT6336G_POINT_LEN;

    if (ft6336g_read_regs(dev, FT6336G_REG_P1_XH, buf, read_len) != RT_EOK) {
        dev->touch_count = 0;
        return 0;
    }

    /* Parse touch points */
    for (int i = 0; i < dev->touch_count; i++) {
        uint8_t *p = &buf[i * FT6336G_POINT_LEN];
        /* Pn_XH: [7:6]=Event, [5:4]=ID[1:0], [3:0]=X[11:8] */
        uint8_t event = (p[0] >> 6) & 0x03;
        uint8_t id_low = (p[0] >> 4) & 0x03;
        uint16_t x = ((uint16_t)(p[0] & 0x0F) << 8) | p[1];

        /* Pn_YH: [7:4]=ID[3:0], [3:0]=Y[11:8] */
        uint8_t id_high = (p[2] >> 4) & 0x0F;
        uint16_t y = ((uint16_t)(p[2] & 0x0F) << 8) | p[3];

        dev->points[i].event = event;
        dev->points[i].id    = (id_high << 2) | id_low;
        dev->points[i].x     = x;
        dev->points[i].y     = y;
    }

    /*
     * After reading all touch registers, the FT6336G auto-clears the
     * INT pin (drives it high). No explicit register write needed.
     */

    return dev->touch_count;
}

/**
 * @brief Get touch device pointer
 */
struct ft6336g_dev *ft6336g_get_dev(void)
{
    return &g_touch_dev;
}
