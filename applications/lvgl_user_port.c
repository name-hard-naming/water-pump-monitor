/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 * SPDX-License-Identifier: Apache-2.0
 *
 * PUMP-1 LVGL 显示模块
 *  - 正常运行：屏幕中央显示状态 + 振动/电流/温度数值
 *  - 报警状态：屏幕中央显示停止信息 + 报警原因
 *  - 主线程与 LVGL 线程通过互斥锁 + 共享结构体通信
 */
#include "lvgl_user_port.h"
#include "lv_conf.h"
#include "lvgl.h"
#include "lcd_ili9341.h"
#include "spi_sender.h"     /* ALARM_REASON_* / SENSOR_FAULT_* 常量 */
#include "touch_ft6336.h"   /* FT6336G 触摸驱动 */
#include "wifi_config_ui.h"      /* WiFi 配置页面 */
#include "threshold_config_ui.h" /* 阈值修改页面 */
#include <rtthread.h>

/****************************
 * 显示驱动部分
 ****************************/

#define DISP_BUF_SIZE (LCD_W * 10)
static lv_color_t buf[DISP_BUF_SIZE];

static void disp_flush(lv_disp_drv_t *disp_drv, const lv_area_t *area, lv_color_t *color_p)
{
    lcd_fill_array_spi(area->x1, area->y1, area->x2, area->y2, (void *)color_p);
    lv_disp_flush_ready(disp_drv);
}

void lv_port_disp_init(void)
{
    static lv_disp_draw_buf_t draw_buf;
    lv_disp_draw_buf_init(&draw_buf, buf, NULL, DISP_BUF_SIZE);

    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res  = LCD_W;
    disp_drv.ver_res  = LCD_H;
    disp_drv.flush_cb = disp_flush;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);
}

/****************************
 * 触摸输入驱动（FT6336G）
 ****************************/

#define TOUCH_X_MIN  0
#define TOUCH_X_MAX  239
#define TOUCH_Y_MIN  0
#define TOUCH_Y_MAX  319

/*
 * Touch coordinate mapping (adjust to match your panel orientation).
 * Set to 1 to enable each transformation.
 */
#define TOUCH_SWAP_XY   0   /* Swap X and Y axes */
#define TOUCH_INVERT_X  0   /* Mirror X: raw_x → 239 - raw_x */
#define TOUCH_INVERT_Y  0   /* Mirror Y: raw_y → 319 - raw_y */

#define TOUCH_DEBUG      1   /* Set to 0 after verifying coordinates */

static void touch_read_cb(lv_indev_drv_t *indev_drv, lv_indev_data_t *data)
{
    struct ft6336g_dev *touch = ft6336g_get_dev();
    if (!touch) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    int count = ft6336g_read_touch(touch);
    if (count > 0 && touch->points[0].event != 1) {  /* event 1 = lift up */

        /* Read raw coordinates once */
        uint16_t raw_x = touch->points[0].x;
        uint16_t raw_y = touch->points[0].y;

#if TOUCH_DEBUG
        /* Debug: show raw -> mapped coordinates */
        {
            uint16_t dbg_x = raw_x;
            uint16_t dbg_y = raw_y;
#if TOUCH_SWAP_XY
            { uint16_t t = dbg_x; dbg_x = dbg_y; dbg_y = t; }
#endif
#if TOUCH_INVERT_X
            dbg_x = 239 - dbg_x;
#endif
#if TOUCH_INVERT_Y
            dbg_y = 319 - dbg_y;
#endif
            rt_kprintf("[TOUCH] raw(%d,%d) -> lcd(%d,%d) evt=%d\n",
                       raw_x, raw_y, dbg_x, dbg_y, touch->points[0].event);
        }
#endif

        /* Apply coordinate transformations */
#if TOUCH_SWAP_XY
        {
            uint16_t tmp = raw_x;
            raw_x = raw_y;
            raw_y = tmp;
        }
#endif
#if TOUCH_INVERT_X
        raw_x = 239 - raw_x;
#endif
#if TOUCH_INVERT_Y
        raw_y = 319 - raw_y;
#endif

        /* Clamp to display area */
        if (raw_x > 239) raw_x = 239;
        if (raw_y > 319) raw_y = 319;

        data->point.x = raw_x;
        data->point.y = raw_y;
        data->state   = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

void lv_port_indev_init(void)
{
    /* Initialize FT6336G touch controller */
    if (ft6336g_init() != RT_EOK) {
        rt_kprintf("[LVGL] WARNING: Touch init failed, UI will be display-only\n");
        return;
    }

    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type    = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = touch_read_cb;
    lv_indev_drv_register(&indev_drv);

    rt_kprintf("[LVGL] Touch input initialized (FT6336G)\n");
}

/****************************
 * 共享数据（互斥锁保护）
 ****************************/
static struct pump_display_data g_disp = {0};
static rt_mutex_t g_disp_mutex = RT_NULL;

/* 主线程调用 */
void pump_display_update(struct pump_display_data *data)
{
    if (g_disp_mutex) {
        rt_mutex_take(g_disp_mutex, RT_WAITING_FOREVER);
        g_disp = *data;
        rt_mutex_release(g_disp_mutex);
    }
}

/* 读取当前显示数据（线程安全） */
void pump_display_get_current(struct pump_display_data *out)
{
    if (g_disp_mutex && out) {
        rt_mutex_take(g_disp_mutex, RT_WAITING_FOREVER);
        *out = g_disp;
        rt_mutex_release(g_disp_mutex);
    }
}

/****************************
 * 用户界面
 * 中文标签用 my_font_chinese_16（16px，无数字），数值用 Montserrat 14，
 * 两个字体拆成独立标签，靠右对齐排列。
 ****************************/
LV_FONT_DECLARE(my_font_chinese_16);

static lv_obj_t *title_label;       /* 标题 */
static lv_obj_t *vib_pfx, *vib_val; /* 振动: + 数值 */
static lv_obj_t *cur_pfx, *cur_val; /* 电流: + 数值 */
static lv_obj_t *tmp_pfx, *tmp_val; /* 温度: + 数值 */
static lv_obj_t *reason_label;      /* 报警原因 */
static lv_obj_t *reason_p_l, *reason_fault, *reason_p_r; /* (故障名) Montserrat+中文+Montserrat */
static lv_obj_t *warn_fft, *warn_pfx, *warn_fault; /* FFT预警: Montserrat + 中文 + 中文 */
static lv_obj_t *abnormal_label,*abnormal_label_1;      /* 传感器故障标志*/
static lv_obj_t *time0, *time1;//运行时间
static lv_obj_t *fault_title;                           /* 故障统计标题 */
static lv_obj_t *f1_pfx, *f1_val;                       /* 不平衡 */
static lv_obj_t *f2_pfx, *f2_val;                       /* 不对中 */
static lv_obj_t *f3_pfx, *f3_val;                       /* 汽蚀 */
static lv_obj_t *f4_pfx, *f4_val;                       /* 空转 */
static lv_obj_t *f5_pfx, *f5_val;                       /* 轴承故障 */
static lv_obj_t *f6_pfx, *f6_val;                       /* 异常振动 */
static lv_obj_t *f7_pfx, *f7_val;                       /* 温度过高 */
static lv_obj_t *maint_label;                            /* 维修建议 */

/* 批量隐藏/显示 6 个数据标签 */
static void data_labels_set_hidden(int hide)
{
    lv_obj_t *labels[] = {vib_pfx, vib_val, cur_pfx, cur_val, tmp_pfx, tmp_val};
    for (int i = 0; i < 6; i++) {
        if (hide) lv_obj_add_flag(labels[i], LV_OBJ_FLAG_HIDDEN);
        else      lv_obj_clear_flag(labels[i], LV_OBJ_FLAG_HIDDEN);
    }
}

static void display_refresh(void)
{
    /* 检查 WiFi 配置异步结果（超时 + 结果更新） */
    wifi_config_ui_poll_result();

    if (!g_disp_mutex) return;

    struct pump_display_data d;
    rt_mutex_take(g_disp_mutex, RT_WAITING_FOREVER);
    d = g_disp;
    rt_mutex_release(g_disp_mutex);

    /* ── 传感器数据始终显示并更新（正常和报警模式均可见） ── */
    data_labels_set_hidden(0);

    char buf[32];
    /* 振动数值 */
    if (d.sensor_fault & SENSOR_FAULT_MPU6050) {
        rt_snprintf(buf, sizeof(buf), ": ----");
        lv_obj_set_style_text_color(vib_val, lv_color_hex(0xFFA500), 0);  /* 橙色 */
    } else {
        rt_snprintf(buf, sizeof(buf), ": %d", (int)d.vib_sq_sum);
        lv_obj_set_style_text_color(vib_val, lv_color_hex(0xFFFFFF), 0);  /* 白色 */
    }
    lv_label_set_text(vib_val, buf);

    /* 电流数值 */
    if (d.sensor_fault & SENSOR_FAULT_INA219) {
        rt_snprintf(buf, sizeof(buf), ": --.--- A");
        lv_obj_set_style_text_color(cur_val, lv_color_hex(0xFFA500), 0);  /* 橙色 */
    } else {
        rt_snprintf(buf, sizeof(buf), ": %d.%03d A", d.cur_ma / 1000, d.cur_ma % 1000);
        lv_obj_set_style_text_color(cur_val, lv_color_hex(0xFFFFFF), 0);  /* 白色 */
    }
    lv_label_set_text(cur_val, buf);

    /* 温度数值 */
    if (d.sensor_fault & SENSOR_FAULT_DS18B20) {
        rt_snprintf(buf, sizeof(buf), ": --.- C");
        lv_obj_set_style_text_color(tmp_val, lv_color_hex(0xFFA500), 0);  /* 橙色 */
    } else {
        int sign = (d.temp_raw < 0) ? -1 : 1;
        int32_t abs_t = d.temp_raw * sign;
        rt_snprintf(buf, sizeof(buf), ": %s%d.%d C",
                    sign < 0 ? "-" : "", (int)(abs_t / 10), (int)(abs_t % 10));
        lv_obj_set_style_text_color(tmp_val, lv_color_hex(0xFFFFFF), 0);  /* 白色 */
    }
    lv_label_set_text(tmp_val, buf);

    if (d.alarm_active) {
        /* ========== 报警模式：红底白字，数据 + 原因同时显示 ========== */
        lv_label_set_text(title_label, "水泵已经停止");
        lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFF00), 0);
        lv_obj_clear_flag(title_label, LV_OBJ_FLAG_HIDDEN);

        char reason_buf[128];
        int offset = 0;
        offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                              "原因");

        /* 使用 alarm_reason 位标志（优先于旧版独立标志） */
        const char *fault_str = NULL;
        if (d.alarm_reason & ALARM_REASON_VIB) {
            /* 振动报警 → 显示 FFT 诊断的具体故障类型 */
            const char *fault_names[] = {
                "正常", "不平衡", "不对中", "汽蚀", "空转", "轴承故障"
            };
            fault_str = (d.fault_type <= 5)
                        ? fault_names[d.fault_type]
                        : "未知";
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n水泵异常振动");
        }
        if (d.alarm_reason & ALARM_REASON_CUR)
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n水泵空转");
        if (d.alarm_reason & ALARM_REASON_TEMP)
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n水泵温度过高");

        /* 本地按钮停止（ALARM_REASON_LOCAL） */
        if (d.alarm_reason & ALARM_REASON_LOCAL) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n本地按钮停止");
        }
        /* 远程停止（无传感器原因） */
        else if (d.alarm_reason == 0) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n远程控制停止");
        }

        lv_label_set_text(reason_label, reason_buf);
        /* 原因紧挨"温度"下方，隔一行 */
        lv_obj_align_to(reason_label, tmp_pfx, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 4);
        lv_obj_clear_flag(reason_label, LV_OBJ_FLAG_HIDDEN);

        /* 振动报警不显示括号内故障名（reason_label 仅显示"水泵异常振动"） */

        lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x800000), LV_PART_MAIN);

        /* 报警模式下隐藏 FFT 预警，防止残留 */
        lv_obj_add_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);

        /* 传感器故障检查 */
       if (d.sensor_fault != 0) {
           char fault_buf[96];
           int foff = 0;
//           foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
//                               "传感器故障");
           if (d.sensor_fault & SENSOR_FAULT_MPU6050)
               foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
                                   "MPU6050 ");
           if (d.sensor_fault & SENSOR_FAULT_DS18B20)
               foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
                                   "DS18B20 ");
           if (d.sensor_fault & SENSOR_FAULT_INA219)
               foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
                                   "INA219 ");

           lv_label_set_text(abnormal_label_1, fault_buf);
           lv_obj_set_style_text_color(abnormal_label_1, lv_color_hex(0xFFA500), 0); /* 橙色 */
           lv_obj_clear_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
           lv_obj_clear_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
       }
       else{
           lv_obj_add_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
           lv_obj_add_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
       }



    } else {
        /* ========== 正常模式：绿底白字 ========== */
        lv_obj_add_flag(reason_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(reason_p_l, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(reason_fault, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(reason_p_r, LV_OBJ_FLAG_HIDDEN);

        /* 传感器故障检查 */
       if (d.sensor_fault != 0) {
           char fault_buf[96];
           int foff = 0;
//           foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
//                               "传感器故障");
           if (d.sensor_fault & SENSOR_FAULT_MPU6050)
               foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
                                   "MPU6050 ");
           if (d.sensor_fault & SENSOR_FAULT_DS18B20)
               foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
                                   "DS18B20 ");
           if (d.sensor_fault & SENSOR_FAULT_INA219)
               foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff,
                                   "INA219 ");

           lv_label_set_text(abnormal_label_1, fault_buf);
           lv_obj_set_style_text_color(abnormal_label_1, lv_color_hex(0xFFA500), 0); /* 橙色 */
           lv_obj_clear_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
           lv_obj_clear_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
           lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x4A2000), LV_PART_MAIN); /* 暗橙底 */
        } else {
            lv_obj_add_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(title_label, "水泵正常运行");
            lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFF00), 0);
            lv_obj_clear_flag(title_label, LV_OBJ_FLAG_HIDDEN);

            /* FFT 预警：故障已诊断但振动未达报警阈值
             * 拆成 3 个标签避免中英混排导致 ASCII 字符无法渲染 */
            if (d.fault_type != 0) {
                const char *fault_names[] = {
                    "正常", "不平衡", "不对中", "汽蚀", "空转", "轴承故障"
                };
                const char *fault_str = (d.fault_type <= 5)
                                        ? fault_names[d.fault_type] : "未知";
                lv_label_set_text(warn_fault, fault_str);
                lv_obj_clear_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);
                lv_obj_clear_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);
                lv_obj_clear_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x4A004A), LV_PART_MAIN); /* 紫色 */
            } else {
                lv_obj_add_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x006000), LV_PART_MAIN); /* 绿色 */
            }
        }
    }

    /* ── 运行时间更新（正常和报警模式下都显示） ── */
    {
        uint32_t s = d.runtime_seconds;
        char rt_buf[32];
        rt_snprintf(rt_buf, sizeof(rt_buf), ": %uh%um%us",
                    (unsigned int)(s / 3600),
                    (unsigned int)((s % 3600) / 60),
                    (unsigned int)(s % 60));
        lv_label_set_text(time1, rt_buf);
    }

    /* ── 右侧故障次数统计更新（正常和报警模式下都显示） ── */
    {
        char fb[16];
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_imbalance);
        lv_label_set_text(f1_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_misalignment);
        lv_label_set_text(f2_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_cavitation);
        lv_label_set_text(f3_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_dryrun);
        lv_label_set_text(f4_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_bearing);
        lv_label_set_text(f5_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.alarm_cnt_vib);
        lv_label_set_text(f6_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.alarm_cnt_temp);
        lv_label_set_text(f7_val, fb);
    }

    /* ── 维修建议：故障次数 ≥ FAULT_MAINTENANCE_THRESHOLD 时显示 ── */
    {
        #define FAULT_MAINTENANCE_THRESHOLD  10
        const char *suggestion = NULL;
        uint16_t max_cnt = 0;
        /* 取故障次数最多的类型作为主要维修建议 */
        if (d.fault_cnt_imbalance >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_imbalance > max_cnt) {
            max_cnt = d.fault_cnt_imbalance; suggestion = "建议检查叶轮平衡";
        }
        if (d.fault_cnt_misalignment >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_misalignment > max_cnt) {
            max_cnt = d.fault_cnt_misalignment; suggestion = "建议检查联轴器对中";
        }
        if (d.fault_cnt_cavitation >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_cavitation > max_cnt) {
            max_cnt = d.fault_cnt_cavitation; suggestion = "建议检查进口压力/液位";
        }
        if (d.fault_cnt_dryrun >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_dryrun > max_cnt) {
            max_cnt = d.fault_cnt_dryrun; suggestion = "建议检查供水管路";
        }
        if (d.fault_cnt_bearing >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_bearing > max_cnt) {
            max_cnt = d.fault_cnt_bearing; suggestion = "建议维修/更换轴承";
        }
        if (suggestion) {
            lv_label_set_text(maint_label, suggestion);
            lv_obj_clear_flag(maint_label, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(maint_label, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void display_refresh_cb(lv_timer_t *timer)
{
    display_refresh();
}

/* ==================== LCD 按钮回调（LVGL 线程内执行） ==================== */
static void btn_start_handler(lv_event_t *e)
{
    lcd_request_start();
}

static void btn_stop_handler(lv_event_t *e)
{
    lcd_request_stop();
}

static void btn_wifi_handler(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED) return;
    wifi_config_ui_show();
}

static void btn_threshold_handler(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED) return;
    threshold_config_ui_show();
}

void lv_user_gui_init(void)
{
    g_disp_mutex = rt_mutex_create("pump_disp", RT_IPC_FLAG_FIFO);

    /* 默认绿底 */
    lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x006000), LV_PART_MAIN);

    /* ---- 标题（居中靠上，中文） ---- */
    title_label = lv_label_create(lv_scr_act());
    lv_label_set_text(title_label, "正常运行");
    lv_obj_set_style_text_font(title_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFF00), 0);
    lv_obj_align(title_label, LV_ALIGN_TOP_MID, 0, 30);

    /* ---- 数据行：前缀(中文) + 数值(Montserrat) 成对创建 ---- */

    /* 振动行 */
    vib_pfx = lv_label_create(lv_scr_act());
    lv_label_set_text(vib_pfx, "振动");      /* 无冒号，冒号用 Montserrat 显示 */
    lv_obj_set_style_text_font(vib_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(vib_pfx, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(vib_pfx, LV_ALIGN_TOP_LEFT, 5, 100);

    vib_val = lv_label_create(lv_scr_act());
    lv_label_set_text(vib_val, ": ----");
    lv_obj_set_style_text_font(vib_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(vib_val, vib_pfx, LV_ALIGN_OUT_RIGHT_MID, 0, 0);

    /* 电流行 */
    cur_pfx = lv_label_create(lv_scr_act());
    lv_label_set_text(cur_pfx, "电流");
    lv_obj_set_style_text_font(cur_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(cur_pfx, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(cur_pfx, LV_ALIGN_TOP_LEFT, 5, 124);

    cur_val = lv_label_create(lv_scr_act());
    lv_label_set_text(cur_val, ": --.--- A");
    lv_obj_set_style_text_font(cur_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(cur_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(cur_val, cur_pfx, LV_ALIGN_OUT_RIGHT_MID, 0, 0);

    /* 温度行 */
    tmp_pfx = lv_label_create(lv_scr_act());
    lv_label_set_text(tmp_pfx, "温度");
    lv_obj_set_style_text_font(tmp_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(tmp_pfx, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(tmp_pfx, LV_ALIGN_TOP_LEFT, 5, 148);

    tmp_val = lv_label_create(lv_scr_act());
    lv_label_set_text(tmp_val, ": --.- C");
    lv_obj_set_style_text_font(tmp_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(tmp_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(tmp_val, tmp_pfx, LV_ALIGN_OUT_RIGHT_MID, 0, 0);

    /* ---- 报警原因（中文，初始隐藏） ---- */
    reason_label = lv_label_create(lv_scr_act());
    lv_label_set_text(reason_label, "原因");
    lv_obj_set_style_text_font(reason_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(reason_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_label, tmp_pfx, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 4);
    lv_obj_add_flag(reason_label, LV_OBJ_FLAG_HIDDEN);

    /* ---- 振动报警中的 (故障名) — 拆为 Montserrat 括号 + 中文故障名，初始隐藏 ---- */
    reason_p_l = lv_label_create(lv_scr_act());
    lv_label_set_text(reason_p_l, "(");
    lv_obj_set_style_text_font(reason_p_l, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(reason_p_l, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_p_l, reason_label, LV_ALIGN_TOP_LEFT, 100, 17);
    lv_obj_add_flag(reason_p_l, LV_OBJ_FLAG_HIDDEN);

    reason_fault = lv_label_create(lv_scr_act());
    lv_label_set_text(reason_fault, "");
    lv_obj_set_style_text_font(reason_fault, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(reason_fault, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_fault, reason_p_l, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_add_flag(reason_fault, LV_OBJ_FLAG_HIDDEN);

    reason_p_r = lv_label_create(lv_scr_act());
    lv_label_set_text(reason_p_r, ")");
    lv_obj_set_style_text_font(reason_p_r, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(reason_p_r, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_p_r, reason_fault, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_add_flag(reason_p_r, LV_OBJ_FLAG_HIDDEN);

    /* ---- FFT 预警文字（标题下方一行，拆为 3 标签避免中英混排，初始隐藏） ---- */
    warn_fft = lv_label_create(lv_scr_act());
    lv_label_set_text(warn_fft, "FFT");
    lv_obj_set_style_text_font(warn_fft, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(warn_fft, lv_color_hex(0xFFFF00), 0);
    lv_obj_align(warn_fft, LV_ALIGN_TOP_MID, -55, 50);
    lv_obj_add_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);

    warn_pfx = lv_label_create(lv_scr_act());
    lv_label_set_text(warn_pfx, "预警");
    lv_obj_set_style_text_font(warn_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(warn_pfx, lv_color_hex(0xFFFF00), 0);
    lv_obj_align_to(warn_pfx, warn_fft, LV_ALIGN_OUT_RIGHT_MID, 4, 0);
    lv_obj_add_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);

    warn_fault = lv_label_create(lv_scr_act());
    lv_label_set_text(warn_fault, "");
    lv_obj_set_style_text_font(warn_fault, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(warn_fault, lv_color_hex(0xFFFF00), 0);
    lv_obj_align_to(warn_fault, warn_pfx, LV_ALIGN_OUT_RIGHT_MID, 4, 0);
    lv_obj_add_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);

    /* ---- 传感器故障（中文，初始隐藏） ---- */
    abnormal_label = lv_label_create(lv_scr_act());
   lv_label_set_text(abnormal_label, "发生故障的传感器");
   lv_obj_set_style_text_font(abnormal_label, &my_font_chinese_16, 0);
   lv_obj_set_style_text_color(abnormal_label, lv_color_hex(0xFFFFFF), 0);
   lv_obj_align(abnormal_label, LV_ALIGN_BOTTOM_MID, -0, -56);
   lv_obj_add_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);


   /* ---- 传感器内容（初始隐藏） ---- */
     abnormal_label_1 = lv_label_create(lv_scr_act());
     lv_obj_set_style_text_font(abnormal_label_1, &lv_font_montserrat_14, 0);
     lv_obj_set_style_text_color(abnormal_label_1, lv_color_hex(0xFFFFFF), 0);
     lv_obj_align(abnormal_label_1, LV_ALIGN_BOTTOM_MID, 0, -40);
     lv_obj_add_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);

     /* ---- 运行时间--- */
     time0 = lv_label_create(lv_scr_act());
     lv_label_set_text(time0, "设备已运行");
     lv_obj_set_style_text_font(time0, &my_font_chinese_16, 0);
     lv_obj_set_style_text_color(time0, lv_color_hex(0xFFFFFF), 0);
     lv_obj_align(time0,LV_ALIGN_BOTTOM_LEFT, 0, 0);



     /* ---- 运行时间--- */
     time1 = lv_label_create(lv_scr_act());
     lv_label_set_text(time1, ":---");
     lv_obj_set_style_text_font(time1, &lv_font_montserrat_14, 0);
     lv_obj_set_style_text_color(time1, lv_color_hex(0xFFFFFF), 0);
     lv_obj_align_to(time1,time0,LV_ALIGN_BOTTOM_MID, 48, 0);

    /* ---- 右侧：FFT 故障统计 ---- */
    {
        fault_title = lv_label_create(lv_scr_act());
        lv_label_set_text(fault_title, "故障统计");
        lv_obj_set_style_text_font(fault_title, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(fault_title, lv_color_hex(0xFFFF00), 0);
        lv_obj_align(fault_title, LV_ALIGN_TOP_RIGHT, -10, 62);

        #define FAULT_ROW(pfx, val, name, y) do { \
            pfx = lv_label_create(lv_scr_act()); \
            lv_label_set_text(pfx, name); \
            lv_obj_set_style_text_font(pfx, &my_font_chinese_16, 0); \
            lv_obj_set_style_text_color(pfx, lv_color_hex(0xFFFFFF), 0); \
            lv_obj_align(pfx, LV_ALIGN_TOP_LEFT, 150, y); \
            val = lv_label_create(lv_scr_act()); \
            lv_label_set_text(val, ": 0"); \
            lv_obj_set_style_text_font(val, &lv_font_montserrat_14, 0); \
            lv_obj_set_style_text_color(val, lv_color_hex(0xFFFFFF), 0); \
            lv_obj_align_to(val, pfx, LV_ALIGN_OUT_RIGHT_MID, 4, 0); \
        } while(0)

        FAULT_ROW(f1_pfx, f1_val, "不平衡",   86);
        FAULT_ROW(f2_pfx, f2_val, "不对中",  108);
        FAULT_ROW(f3_pfx, f3_val, "汽蚀",    130);
        FAULT_ROW(f4_pfx, f4_val, "空转",    152);
        FAULT_ROW(f5_pfx, f5_val, "轴承故障", 174);
        FAULT_ROW(f6_pfx, f6_val, "异常振动", 196);
        FAULT_ROW(f7_pfx, f7_val, "温度过高", 218);

        #undef FAULT_ROW

        /* 维修建议标签（默认隐藏，故障次数超阈值时显示） */
        maint_label = lv_label_create(lv_scr_act());
        lv_label_set_text(maint_label, "");
        lv_obj_set_style_text_font(maint_label, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(maint_label, lv_color_hex(0xFFD700), LV_STATE_DEFAULT);  /* 金色 */
        lv_obj_align(maint_label, LV_ALIGN_BOTTOM_MID, 0, -16);
        lv_obj_add_flag(maint_label, LV_OBJ_FLAG_HIDDEN);
    }

    /* ---- LCD 启停按钮 ---- */
    {
        /* 开启按钮 — 屏幕左边，标题下两行（标题 y=30, 行高 16, 30+32=62） */
        lv_obj_t *btn_start = lv_btn_create(lv_scr_act());
        lv_obj_set_size(btn_start, 52, 28);
        lv_obj_align(btn_start, LV_ALIGN_TOP_LEFT, 5, 16);
        lv_obj_set_style_bg_color(btn_start, lv_color_hex(0x006000), LV_STATE_DEFAULT);
        lv_obj_add_event_cb(btn_start, btn_start_handler, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl_start = lv_label_create(btn_start);
        lv_label_set_text(lbl_start, "开启");
        lv_obj_set_style_text_font(lbl_start, &my_font_chinese_16, 0);
        lv_obj_center(lbl_start);

        /* 关闭按钮 — 屏幕右边，标题下两行 */
        lv_obj_t *btn_stop = lv_btn_create(lv_scr_act());
        lv_obj_set_size(btn_stop, 52, 28);
        lv_obj_align(btn_stop, LV_ALIGN_TOP_RIGHT, -5, 16);
        lv_obj_set_style_bg_color(btn_stop, lv_color_hex(0x800000), LV_STATE_DEFAULT);
        lv_obj_add_event_cb(btn_stop, btn_stop_handler, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl_stop = lv_label_create(btn_stop);
        lv_label_set_text(lbl_stop, "关闭");
        lv_obj_set_style_text_font(lbl_stop, &my_font_chinese_16, 0);
        lv_obj_center(lbl_stop);

        /* WiFi 按钮 — 屏幕右下角，蓝色 */
        lv_obj_t *btn_wifi = lv_btn_create(lv_scr_act());
        lv_obj_set_size(btn_wifi, 52, 28);
        lv_obj_align(btn_wifi, LV_ALIGN_BOTTOM_RIGHT, -5, -5);
        lv_obj_set_style_bg_color(btn_wifi, lv_color_hex(0x0044AA), LV_STATE_DEFAULT);
        lv_obj_add_event_cb(btn_wifi, btn_wifi_handler, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl_wifi = lv_label_create(btn_wifi);
        lv_label_set_text(lbl_wifi, "WiFi");
        lv_obj_set_style_text_font(lbl_wifi, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(lbl_wifi, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(lbl_wifi);

        /* 修改阈值按钮 — 屏幕左下角，"设备已运行"上方，橙色 */
        lv_obj_t *btn_thr = lv_btn_create(lv_scr_act());
        lv_obj_set_size(btn_thr, 74, 28);
        lv_obj_align(btn_thr, LV_ALIGN_BOTTOM_LEFT, 2, -22);
        lv_obj_set_style_bg_color(btn_thr, lv_color_hex(0xCC6600), LV_STATE_DEFAULT);
        lv_obj_add_event_cb(btn_thr, btn_threshold_handler, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl_thr = lv_label_create(btn_thr);
        lv_label_set_text(lbl_thr, "修改阈值");
        lv_obj_set_style_text_font(lbl_thr, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(lbl_thr, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(lbl_thr);
    }

    /* 500ms 刷新 */
    lv_timer_create(display_refresh_cb, 500, NULL);

    /* WiFi 配置页面（初始隐藏） */
    wifi_config_ui_create(lv_scr_act());
    /* 阈值修改页面（初始隐藏） */
    threshold_config_ui_create(lv_scr_act());
}
