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
#include "spi_sender.h"   /* ALARM_REASON_* / SENSOR_FAULT_* 常量 */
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

void lv_port_indev_init(void)
{
    /* 无触摸屏 */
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
static lv_obj_t *abnormal_label,*abnormal_label_1;      /* 传感器故障标志*/
static lv_obj_t *time0, *time1;//运行时间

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
        if (d.alarm_reason & ALARM_REASON_VIB) {
            /* 振动报警 → 显示 FFT 诊断的具体故障类型 */
            const char *fault_names[] = {
                "正常", "不平衡", "不对中", "汽蚀", "空转", "轴承故障"
            };
            const char *fault_str = (d.fault_type <= 5)
                                    ? fault_names[d.fault_type]
                                    : "未知";
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n水泵异常振动(%s)", fault_str);
        }
        if (d.alarm_reason & ALARM_REASON_CUR)
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n水泵空转");
        if (d.alarm_reason & ALARM_REASON_TEMP)
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n水泵温度过高");

        /* 本地按钮停止（ALARM_REASON_LOCAL） */
        if (d.alarm_reason == ALARM_REASON_LOCAL) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n本地按钮停止");
        }
        /* 远程停止（无传感器原因） */
        else if (d.alarm_reason == 0) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset,
                                  "\n远程控制停止");
        }

        lv_label_set_text(reason_label, reason_buf);
        /* 原因紧挨"水泵已经停止"下方，隔一个中文字宽（16px） */
        lv_obj_align_to(reason_label, title_label, LV_ALIGN_OUT_BOTTOM_MID, 0, 0);
        lv_obj_clear_flag(reason_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x800000), LV_PART_MAIN);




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
            lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x006000), LV_PART_MAIN);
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
    lv_obj_align(vib_pfx, LV_ALIGN_LEFT_MID, 50, -20);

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
    lv_obj_align(cur_pfx, LV_ALIGN_LEFT_MID, 50, 10);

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
    lv_obj_align(tmp_pfx, LV_ALIGN_LEFT_MID, 50, 40);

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
    lv_obj_align(reason_label, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(reason_label, LV_OBJ_FLAG_HIDDEN);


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
    }

    /* 500ms 刷新 */
    lv_timer_create(display_refresh_cb, 500, NULL);
}
