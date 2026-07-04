/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 * SPDX-License-Identifier: Apache-2.0
 *
 * PUMP-1 LVGL 显示模块
 *  - 正常运行：4标签页仪表盘（状态/振动/温电/FFT） + 底部常驻栏
 *  - 报警状态：强制切回"状态"标签页 + 红底 + 报警原因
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
#include "fft_config_ui.h"       /* FFT配置页面 */
#include <rtthread.h>

/* main.c 中定义，LVGL 首次渲染完成后置 1，main 线程超时检测此标志 */
extern volatile int g_lvgl_ready;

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
 ****************************/
LV_FONT_DECLARE(my_font_chinese_16);

/* ---- 图表历史缓冲区（50 点，ext_y_array 外部数组，LVGL 直接读取） ---- */
#define CHART_POINT_CNT  50

static lv_coord_t acc_x_hist[CHART_POINT_CNT];  /* acc_x (mg) */
static lv_coord_t acc_y_hist[CHART_POINT_CNT];  /* acc_y (mg) */
static lv_coord_t acc_z_hist[CHART_POINT_CNT];  /* acc_z (mg) */
static lv_coord_t temp_history[CHART_POINT_CNT];  /* temp_raw / 10 (°C) */
static lv_coord_t cur_history[CHART_POINT_CNT];   /* cur_ma (mA) */

/* ---- 全局 UI 对象 ---- */
static lv_obj_t *g_tabview;
static lv_obj_t *g_tab_status;       /* Tab 0: 状态 */
static lv_obj_t *g_bottom_bar;       /* 底部常驻栏 */

/* 启停按钮（屏幕级，需在 tab 切换回调中显隐） */
static lv_obj_t *g_btn_start;
static lv_obj_t *g_btn_stop;

/* Tab 0 标签 */
static lv_obj_t *title_label;
static lv_obj_t *vib_pfx, *vib_val;
static lv_obj_t *cur_pfx, *cur_val;
static lv_obj_t *tmp_pfx, *tmp_val;
static lv_obj_t *reason_label;
static lv_obj_t *reason_p_l, *reason_fault, *reason_p_r;
static lv_obj_t *warn_fft, *warn_pfx, *warn_fault;
static lv_obj_t *abnormal_label, *abnormal_label_1;
static lv_obj_t *time0, *time1;
static lv_obj_t *fault_title;
static lv_obj_t *f1_pfx, *f1_val;
static lv_obj_t *f2_pfx, *f2_val;
static lv_obj_t *f3_pfx, *f3_val;
static lv_obj_t *f5_pfx, *f5_val;
static lv_obj_t *f6_pfx, *f6_val;
static lv_obj_t *f7_pfx, *f7_val;
static lv_obj_t *maint_label;

/* Charts */
static lv_obj_t *g_chart_vib;
static lv_chart_series_t *g_ser_acc_x, *g_ser_acc_y, *g_ser_acc_z;
static lv_obj_t *g_chart_tc;         /* 温/电 双Y轴图 */
static lv_chart_series_t *g_ser_temp, *g_ser_cur;

/* 图表当前值标签 */
static lv_obj_t *vib_x_pfx, *vib_x_val;
static lv_obj_t *vib_y_pfx, *vib_y_val;
static lv_obj_t *vib_z_pfx, *vib_z_val;
static lv_obj_t *tc_temp_pfx, *tc_temp_val;
static lv_obj_t *tc_cur_pfx, *tc_cur_val;

/* 报警上升沿 + 阈值缓存 */
static int prev_alarm_active = 0;

/* FFT 柱状图（频谱） — Tab 3 实时频谱 */
static lv_obj_t *g_chart_fft;
static lv_chart_series_t *g_ser_fft;
static lv_coord_t fft_bar_data[FFT_DISPLAY_BINS];
static lv_coord_t fft_y_max = 100;
static lv_obj_t *g_fft_rpm_prefix; /* "转速" */
static lv_obj_t *g_fft_rpm_colon;  /* ":" */
static lv_obj_t *g_fft_rpm_val;    /* "1234 RPM" */
static lv_obj_t *g_fft_diag_prefix; /* "诊断" */
static lv_obj_t *g_fft_diag_colon;  /* ":" */
static lv_obj_t *g_fft_diag_val;   /* "正常" */

/* Tab 按钮绘制回调 — 仅覆盖 FFT 按钮 (index 3) 字体为英文
 * ponytail: LV_PART_ITEMS 优先级最高，子 label 字体无效。
 * DRAW_PART_BEGIN 在绘制前直接修改 label_dsc->font 是唯一的 per-button 方案。 */
static void tab_btns_draw_cb(lv_event_t *e)
{
    lv_obj_draw_part_dsc_t *dsc = lv_event_get_draw_part_dsc(e);
    if (dsc->part != LV_PART_ITEMS || dsc->id != 3) return;
    if (dsc->label_dsc) {
        dsc->label_dsc->font = &lv_font_montserrat_14;
    }
}

/* 频谱 X 轴刻度标签 — 频率 Hz */
static void chart_fft_draw_cb(lv_event_t *e)
{
    lv_obj_draw_part_dsc_t *dsc = lv_event_get_draw_part_dsc(e);
    if (!lv_obj_draw_part_check_type(dsc, &lv_chart_class, LV_CHART_DRAW_PART_TICK_LABEL))
        return;
    if (dsc->id == LV_CHART_AXIS_PRIMARY_X && dsc->text) {
        if (dsc->value % 30 == 0)
            lv_snprintf(dsc->text, dsc->text_length, "%d",
                        (int)(dsc->value * 200 / FFT_DISPLAY_BINS));
        else
            dsc->text[0] = '\0';
    }
}

/****************************
 * 前向声明（回调函数在文件末尾定义）
 ****************************/
static void btn_start_handler(lv_event_t *e);
static void btn_stop_handler(lv_event_t *e);
static void btn_wifi_handler(lv_event_t *e);
static void btn_threshold_handler(lv_event_t *e);
static void btn_fft_handler(lv_event_t *e);

/****************************
 * 工具函数
 ****************************/

/* 批量隐藏/显示 6 个数据标签 */
static void data_labels_set_hidden(int hide)
{
    lv_obj_t *labels[] = {vib_pfx, vib_val, cur_pfx, cur_val, tmp_pfx, tmp_val};
    for (int i = 0; i < 6; i++) {
        if (hide) lv_obj_add_flag(labels[i], LV_OBJ_FLAG_HIDDEN);
        else      lv_obj_clear_flag(labels[i], LV_OBJ_FLAG_HIDDEN);
    }
}

/****************************
 * 底部常驻栏
 ****************************/
static void create_bottom_bar(void)
{
    g_bottom_bar = lv_obj_create(lv_scr_act());
    lv_obj_set_size(g_bottom_bar, 240, 54);
    lv_obj_align(g_bottom_bar, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    lv_obj_set_style_bg_color(g_bottom_bar, lv_color_hex(0x2A2A2A), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_bottom_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_bottom_bar, 0, LV_PART_MAIN);
    lv_obj_clear_flag(g_bottom_bar, LV_OBJ_FLAG_SCROLLABLE);

    /* 运行时间：左侧，垂直居中 */
    time0 = lv_label_create(g_bottom_bar);
    lv_label_set_text(time0, "已运行");
    lv_obj_set_style_text_font(time0, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(time0, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(time0, LV_ALIGN_LEFT_MID, 4, 0);

    time1 = lv_label_create(g_bottom_bar);
    lv_label_set_text(time1, ": --:--:--");
    lv_obj_set_style_text_font(time1, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(time1, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(time1, time0, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    /* WiFi 按钮：上排右侧，阈值按钮正上方 */
    lv_obj_t *btn_wifi = lv_btn_create(g_bottom_bar);
    lv_obj_set_size(btn_wifi, 44, 24);
    lv_obj_align(btn_wifi, LV_ALIGN_RIGHT_MID, -2, -13);
    lv_obj_set_style_bg_color(btn_wifi, lv_color_hex(0x0044AA), LV_STATE_DEFAULT);
    lv_obj_add_event_cb(btn_wifi, btn_wifi_handler, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_wifi = lv_label_create(btn_wifi);
    lv_label_set_text(lbl_wifi, "WiFi");
    lv_obj_set_style_text_font(lbl_wifi, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_wifi, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(lbl_wifi);

    /* FFT 按钮：下排右中 */
    lv_obj_t *btn_fft = lv_btn_create(g_bottom_bar);
    lv_obj_set_size(btn_fft, 36, 24);
    lv_obj_align(btn_fft, LV_ALIGN_RIGHT_MID, -42, 13);
    lv_obj_set_style_bg_color(btn_fft, lv_color_hex(0x006688), LV_STATE_DEFAULT);
    lv_obj_add_event_cb(btn_fft, btn_fft_handler, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_fft = lv_label_create(btn_fft);
    lv_label_set_text(lbl_fft, "FFT");
    lv_obj_set_style_text_font(lbl_fft, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(lbl_fft, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(lbl_fft);

    /* 阈值按钮：下排最右侧 */
    lv_obj_t *btn_thr = lv_btn_create(g_bottom_bar);
    lv_obj_set_size(btn_thr, 40, 24);
    lv_obj_align(btn_thr, LV_ALIGN_RIGHT_MID, -2, 13);
    lv_obj_set_style_bg_color(btn_thr, lv_color_hex(0xCC6600), LV_STATE_DEFAULT);
    lv_obj_add_event_cb(btn_thr, btn_threshold_handler, LV_EVENT_CLICKED, NULL);
    lv_obj_t *lbl_thr = lv_label_create(btn_thr);
    lv_label_set_text(lbl_thr, "阈值");
    lv_obj_set_style_text_font(lbl_thr, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(lbl_thr, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(lbl_thr);
}

/****************************
 * Tab 0: 状态页面
 ****************************/
static void create_tab_status(void)
{
    lv_obj_t *p = g_tab_status;  /* parent */

    /* ---- 标题 ---- */
    title_label = lv_label_create(p);
    lv_label_set_text(title_label, "水泵正常运行");
    lv_obj_set_style_text_font(title_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFF00), 0);
    lv_obj_align(title_label, LV_ALIGN_TOP_MID, 0, 5);

    /* ---- 振动行 ---- */
    vib_pfx = lv_label_create(p);
    lv_label_set_text(vib_pfx, "振动");
    lv_obj_set_style_text_font(vib_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(vib_pfx, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(vib_pfx, LV_ALIGN_TOP_LEFT, 4, 55);

    vib_val = lv_label_create(p);
    lv_label_set_text(vib_val, ": ----");
    lv_obj_set_style_text_font(vib_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(vib_val, vib_pfx, LV_ALIGN_OUT_RIGHT_MID, 0, 0);

    /* ---- 电流行 ---- */
    cur_pfx = lv_label_create(p);
    lv_label_set_text(cur_pfx, "电流");
    lv_obj_set_style_text_font(cur_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(cur_pfx, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(cur_pfx, LV_ALIGN_TOP_LEFT, 4, 78);

    cur_val = lv_label_create(p);
    lv_label_set_text(cur_val, ": --.--- A");
    lv_obj_set_style_text_font(cur_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(cur_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(cur_val, cur_pfx, LV_ALIGN_OUT_RIGHT_MID, 0, 0);

    /* ---- 温度行 ---- */
    tmp_pfx = lv_label_create(p);
    lv_label_set_text(tmp_pfx, "温度");
    lv_obj_set_style_text_font(tmp_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(tmp_pfx, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(tmp_pfx, LV_ALIGN_TOP_LEFT, 4, 101);

    tmp_val = lv_label_create(p);
    lv_label_set_text(tmp_val, ": --.- C");
    lv_obj_set_style_text_font(tmp_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(tmp_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(tmp_val, tmp_pfx, LV_ALIGN_OUT_RIGHT_MID, 0, 0);

    /* ---- 报警原因 ---- */
    reason_label = lv_label_create(p);
    lv_label_set_text(reason_label, "原因");
    lv_obj_set_style_text_font(reason_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(reason_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_label, tmp_pfx, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 2);
    lv_obj_add_flag(reason_label, LV_OBJ_FLAG_HIDDEN);

    /* ---- 振动报警中的 (故障名) ---- */
    reason_p_l = lv_label_create(p);
    lv_label_set_text(reason_p_l, "(");
    lv_obj_set_style_text_font(reason_p_l, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(reason_p_l, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_p_l, reason_label, LV_ALIGN_TOP_LEFT, 100, 17);
    lv_obj_add_flag(reason_p_l, LV_OBJ_FLAG_HIDDEN);

    reason_fault = lv_label_create(p);
    lv_label_set_text(reason_fault, "");
    lv_obj_set_style_text_font(reason_fault, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(reason_fault, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_fault, reason_p_l, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_add_flag(reason_fault, LV_OBJ_FLAG_HIDDEN);

    reason_p_r = lv_label_create(p);
    lv_label_set_text(reason_p_r, ")");
    lv_obj_set_style_text_font(reason_p_r, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(reason_p_r, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(reason_p_r, reason_fault, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_add_flag(reason_p_r, LV_OBJ_FLAG_HIDDEN);

    /* ---- FFT 预警 ---- */
    warn_fft = lv_label_create(p);
    lv_label_set_text(warn_fft, "FFT");
    lv_obj_set_style_text_font(warn_fft, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(warn_fft, lv_color_hex(0xFFFF00), 0);
    lv_obj_align(warn_fft, LV_ALIGN_TOP_MID, -55, 24);
    lv_obj_add_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);

    warn_pfx = lv_label_create(p);
    lv_label_set_text(warn_pfx, "预警");
    lv_obj_set_style_text_font(warn_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(warn_pfx, lv_color_hex(0xFFFF00), 0);
    lv_obj_align_to(warn_pfx, warn_fft, LV_ALIGN_OUT_RIGHT_MID, 4, 0);
    lv_obj_add_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);

    warn_fault = lv_label_create(p);
    lv_label_set_text(warn_fault, "");
    lv_obj_set_style_text_font(warn_fault, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(warn_fault, lv_color_hex(0xFFFF00), 0);
    lv_obj_align_to(warn_fault, warn_pfx, LV_ALIGN_OUT_RIGHT_MID, 4, 0);
    lv_obj_add_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);

    /* ---- 传感器故障 ---- */
    abnormal_label = lv_label_create(p);
    lv_label_set_text(abnormal_label, "故障传感器");
    lv_obj_set_style_text_font(abnormal_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(abnormal_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(abnormal_label, LV_ALIGN_BOTTOM_LEFT, 4, -30);
    lv_obj_add_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);

    abnormal_label_1 = lv_label_create(p);
    lv_obj_set_style_text_font(abnormal_label_1, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(abnormal_label_1, lv_color_hex(0xFFA500), 0);
    lv_obj_align(abnormal_label_1, LV_ALIGN_BOTTOM_LEFT, 4, -14);
    lv_obj_add_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);

    /* ---- 右侧故障统计 ---- */
    {
        fault_title = lv_label_create(p);
        lv_label_set_text(fault_title, "故障统计");
        lv_obj_set_style_text_font(fault_title, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(fault_title, lv_color_hex(0xFFFF00), 0);
        lv_obj_align(fault_title, LV_ALIGN_TOP_RIGHT, -24, 55);

        #define FAULT_ROW(pfx, val, name, y) do { \
            pfx = lv_label_create(p); \
            lv_label_set_text(pfx, name); \
            lv_obj_set_style_text_font(pfx, &my_font_chinese_16, 0); \
            lv_obj_set_style_text_color(pfx, lv_color_hex(0xFFFFFF), 0); \
            lv_obj_align(pfx, LV_ALIGN_TOP_LEFT, 130, y); \
            val = lv_label_create(p); \
            lv_label_set_text(val, ": 0"); \
            lv_obj_set_style_text_font(val, &lv_font_montserrat_14, 0); \
            lv_obj_set_style_text_color(val, lv_color_hex(0xFFFFFF), 0); \
            lv_obj_align_to(val, pfx, LV_ALIGN_OUT_RIGHT_MID, 2, 0); \
        } while(0)

        FAULT_ROW(f1_pfx, f1_val, "不平衡",   78);
        FAULT_ROW(f2_pfx, f2_val, "不对中",  100);
        FAULT_ROW(f3_pfx, f3_val, "汽蚀",    122);
        FAULT_ROW(f5_pfx, f5_val, "轴承故障", 144);
        FAULT_ROW(f6_pfx, f6_val, "异常振动", 166);
        FAULT_ROW(f7_pfx, f7_val, "温度过高", 188);

        #undef FAULT_ROW
    }

    /* ---- 维修建议 ---- */
    maint_label = lv_label_create(p);
    lv_label_set_text(maint_label, "");
    lv_obj_set_style_text_font(maint_label, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(maint_label, lv_color_hex(0xFFD700), LV_STATE_DEFAULT);
    lv_obj_align(maint_label, LV_ALIGN_BOTTOM_MID, 0, 3);
    lv_obj_add_flag(maint_label, LV_OBJ_FLAG_HIDDEN);

    /* 启停按钮和 WiFi 按钮已移至屏幕级和底部栏 */
}

/****************************
 * Tab 1: 振动折线图
 ****************************/
static void create_tab_vib(void)
{
    lv_obj_t *p = lv_tabview_add_tab(g_tabview, "振动");
    lv_obj_set_scrollbar_mode(p, LV_SCROLLBAR_MODE_OFF);

    /* 三轴数值标签（ASCII 前缀 + 英文数值，避免混合字体方框） */
    vib_x_pfx = lv_label_create(p);
    lv_label_set_text(vib_x_pfx, "X:");
    lv_obj_set_style_text_font(vib_x_pfx, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_x_pfx, lv_color_hex(0xFF4444), 0);
    lv_obj_align(vib_x_pfx, LV_ALIGN_TOP_LEFT, 4, 4);

    vib_x_val = lv_label_create(p);
    lv_label_set_text(vib_x_val, "----");
    lv_obj_set_style_text_font(vib_x_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_x_val, lv_color_hex(0xFF4444), 0);
    lv_obj_align_to(vib_x_val, vib_x_pfx, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    vib_y_pfx = lv_label_create(p);
    lv_label_set_text(vib_y_pfx, "Y:");
    lv_obj_set_style_text_font(vib_y_pfx, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_y_pfx, lv_color_hex(0x44DD44), 0);
    lv_obj_align(vib_y_pfx, LV_ALIGN_TOP_LEFT, 87, 4);

    vib_y_val = lv_label_create(p);
    lv_label_set_text(vib_y_val, "----");
    lv_obj_set_style_text_font(vib_y_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_y_val, lv_color_hex(0x44DD44), 0);
    lv_obj_align_to(vib_y_val, vib_y_pfx, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    vib_z_pfx = lv_label_create(p);
    lv_label_set_text(vib_z_pfx, "Z:");
    lv_obj_set_style_text_font(vib_z_pfx, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_z_pfx, lv_color_hex(0x4488FF), 0);
    lv_obj_align(vib_z_pfx, LV_ALIGN_TOP_LEFT, 159, 4);

    vib_z_val = lv_label_create(p);
    lv_label_set_text(vib_z_val, "----");
    lv_obj_set_style_text_font(vib_z_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(vib_z_val, lv_color_hex(0x4488FF), 0);
    lv_obj_align_to(vib_z_val, vib_z_pfx, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    /* 三轴折线图（范围 ±4000 mg，覆盖 ±8g 量程） */
    g_chart_vib = lv_chart_create(p);
    lv_obj_set_size(g_chart_vib, 185, 170);
    lv_obj_align(g_chart_vib, LV_ALIGN_TOP_LEFT, 35, 24);
    lv_chart_set_type(g_chart_vib, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(g_chart_vib, CHART_POINT_CNT);
    lv_chart_set_range(g_chart_vib, LV_CHART_AXIS_PRIMARY_Y, -4000, 4000);
    lv_chart_set_update_mode(g_chart_vib, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_axis_tick(g_chart_vib, LV_CHART_AXIS_PRIMARY_Y, 4, 2, 5, 2, true, 55);
    lv_obj_set_style_text_color(g_chart_vib, lv_color_hex(0xCCCCCC), LV_PART_TICKS);

    /* X 轴 — 红色 */
    g_ser_acc_x = lv_chart_add_series(g_chart_vib, lv_color_hex(0xFF4444), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(g_chart_vib, g_ser_acc_x, acc_x_hist);
    lv_chart_set_all_value(g_chart_vib, g_ser_acc_x, LV_CHART_POINT_NONE);

    /* Y 轴 — 绿色 */
    g_ser_acc_y = lv_chart_add_series(g_chart_vib, lv_color_hex(0x44DD44), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(g_chart_vib, g_ser_acc_y, acc_y_hist);
    lv_chart_set_all_value(g_chart_vib, g_ser_acc_y, LV_CHART_POINT_NONE);

    /* Z 轴 — 蓝色 */
    g_ser_acc_z = lv_chart_add_series(g_chart_vib, lv_color_hex(0x4488FF), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(g_chart_vib, g_ser_acc_z, acc_z_hist);
    lv_chart_set_all_value(g_chart_vib, g_ser_acc_z, LV_CHART_POINT_NONE);

    /* 隐藏数据点标记，只保留连线 */
    lv_obj_set_style_size(g_chart_vib, 0, LV_PART_INDICATOR);
}

/****************************
 * Tab 2: 温/电 双Y轴折线图
 ****************************/
static void create_tab_temp_cur(void)
{
    lv_obj_t *p = lv_tabview_add_tab(g_tabview, "温电");

    /* 温/电数值标签（中文前缀 + 英文数值，避免混合字体方框） */
    tc_temp_pfx = lv_label_create(p);
    lv_label_set_text(tc_temp_pfx, "温度");
    lv_obj_set_style_text_font(tc_temp_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(tc_temp_pfx, lv_color_hex(0xFF8800), 0);
    lv_obj_align(tc_temp_pfx, LV_ALIGN_TOP_LEFT, 4, 4);

    tc_temp_val = lv_label_create(p);
    lv_label_set_text(tc_temp_val, "--.-C");
    lv_obj_set_style_text_font(tc_temp_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(tc_temp_val, lv_color_hex(0xFF8800), 0);
    lv_obj_align_to(tc_temp_val, tc_temp_pfx, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    tc_cur_pfx = lv_label_create(p);
    lv_label_set_text(tc_cur_pfx, "电流");
    lv_obj_set_style_text_font(tc_cur_pfx, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(tc_cur_pfx, lv_color_hex(0x00AAFF), 0);
    lv_obj_align(tc_cur_pfx, LV_ALIGN_TOP_LEFT, 130, 4);

    tc_cur_val = lv_label_create(p);
    lv_label_set_text(tc_cur_val, "----mA");
    lv_obj_set_style_text_font(tc_cur_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(tc_cur_val, lv_color_hex(0x00AAFF), 0);
    lv_obj_align_to(tc_cur_val, tc_cur_pfx, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    /* 双Y轴图 */
    g_chart_tc = lv_chart_create(p);
    lv_obj_set_size(g_chart_tc, 158, 170);
    lv_obj_align(g_chart_tc, LV_ALIGN_TOP_LEFT, 15, 24);
    lv_chart_set_type(g_chart_tc, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(g_chart_tc, CHART_POINT_CNT);
    lv_chart_set_range(g_chart_tc, LV_CHART_AXIS_PRIMARY_Y, 0, 80);
    lv_chart_set_range(g_chart_tc, LV_CHART_AXIS_SECONDARY_Y, 0, 3000);
    lv_chart_set_update_mode(g_chart_tc, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_div_line_count(g_chart_tc, 4, 10);
    lv_chart_set_axis_tick(g_chart_tc, LV_CHART_AXIS_PRIMARY_Y, 4, 2, 5, 2, true, 30);
    lv_chart_set_axis_tick(g_chart_tc, LV_CHART_AXIS_SECONDARY_Y, 4, 2, 5, 2, true, 50);
    lv_obj_set_style_text_color(g_chart_tc, lv_color_hex(0xCCCCCC), LV_PART_TICKS);

    /* 温度（橙色，左轴） */
    g_ser_temp = lv_chart_add_series(g_chart_tc, lv_color_hex(0xFF8800), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(g_chart_tc, g_ser_temp, temp_history);
    lv_chart_set_all_value(g_chart_tc, g_ser_temp, LV_CHART_POINT_NONE);

    /* 电流（蓝色，右轴） */
    g_ser_cur = lv_chart_add_series(g_chart_tc, lv_color_hex(0x00AAFF), LV_CHART_AXIS_SECONDARY_Y);
    lv_chart_set_ext_y_array(g_chart_tc, g_ser_cur, cur_history);
    lv_chart_set_all_value(g_chart_tc, g_ser_cur, LV_CHART_POINT_NONE);
}

/****************************
 * Tab 3: FFT 实时频谱
 ****************************/
static void create_tab_fft(void)
{
    lv_obj_t *p = lv_tabview_add_tab(g_tabview, "FFT");
    lv_obj_set_scrollbar_mode(p, LV_SCROLLBAR_MODE_OFF);

    /* 标题：FFT (英文字体) + 实时频谱 (中文字体) */
    {
        lv_obj_t *t1 = lv_label_create(p);
        lv_label_set_text(t1, "FFT ");
        lv_obj_set_style_text_font(t1, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(t1, lv_color_hex(0xFFFF00), 0);
        lv_obj_align(t1, LV_ALIGN_TOP_MID, -30, 4);
        lv_obj_t *t2 = lv_label_create(p);
        lv_label_set_text(t2, "实时频谱");
        lv_obj_set_style_text_font(t2, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t2, lv_color_hex(0xFFFF00), 0);
        lv_obj_align_to(t2, t1, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    }

    /* 频谱柱状图 — draw_size=50 参照温电图电流轴，容纳 4 位刻度数字 */
    g_chart_fft = lv_chart_create(p);
    lv_obj_set_size(g_chart_fft, 187, 155);
    lv_obj_align(g_chart_fft, LV_ALIGN_TOP_LEFT, 27, 24);
    lv_chart_set_type(g_chart_fft, LV_CHART_TYPE_BAR);
    lv_chart_set_point_count(g_chart_fft, FFT_DISPLAY_BINS);
    lv_chart_set_range(g_chart_fft, LV_CHART_AXIS_PRIMARY_Y, 0, fft_y_max);
    lv_chart_set_range(g_chart_fft, LV_CHART_AXIS_PRIMARY_X, 0, FFT_DISPLAY_BINS);
    lv_chart_set_axis_tick(g_chart_fft, LV_CHART_AXIS_PRIMARY_Y, 4, 2, 5, 2, true, 50);
    lv_chart_set_axis_tick(g_chart_fft, LV_CHART_AXIS_PRIMARY_X, 0, 0, FFT_DISPLAY_BINS, 10, true, 22);
    lv_obj_set_style_text_color(g_chart_fft, lv_color_hex(0xCCCCCC), LV_PART_TICKS);
    lv_obj_set_style_text_font(g_chart_fft, &lv_font_montserrat_14, LV_PART_TICKS);

    g_ser_fft = lv_chart_add_series(g_chart_fft, lv_color_hex(0x00CCFF), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_ext_y_array(g_chart_fft, g_ser_fft, fft_bar_data);
    memset(fft_bar_data, 0, sizeof(fft_bar_data));
    lv_obj_add_event_cb(g_chart_fft, chart_fft_draw_cb, LV_EVENT_DRAW_PART_BEGIN, NULL);

    /* 频率标尺由 chart_fft_draw_cb 在 chart tick 上绘制，无需手动 label */

    /* 诊断信息 — 同行布局，冒号单独用英文字体
     * 左边: 转速 : 1234 RPM    右边: 诊断 : 正常 */
    /* ── 左侧组：左对齐 ── */
    g_fft_rpm_prefix = lv_label_create(p);
    lv_label_set_text(g_fft_rpm_prefix, "转速");
    lv_obj_set_style_text_font(g_fft_rpm_prefix, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(g_fft_rpm_prefix, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(g_fft_rpm_prefix, LV_ALIGN_TOP_LEFT, 5, 210);

    g_fft_rpm_colon = lv_label_create(p);
    lv_label_set_text(g_fft_rpm_colon, ":");
    lv_obj_set_style_text_font(g_fft_rpm_colon, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_fft_rpm_colon, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(g_fft_rpm_colon, g_fft_rpm_prefix, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    g_fft_rpm_val = lv_label_create(p);
    lv_label_set_text(g_fft_rpm_val, "-- RPM");
    lv_obj_set_style_text_font(g_fft_rpm_val, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_fft_rpm_val, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(g_fft_rpm_val, g_fft_rpm_colon, LV_ALIGN_OUT_RIGHT_MID, 2, 0);

    /* ── 右侧组：右对齐，从最右往左链 ── */
    g_fft_diag_val = lv_label_create(p);
    lv_label_set_text(g_fft_diag_val, "--");
    lv_obj_set_style_text_font(g_fft_diag_val, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(g_fft_diag_val, lv_color_hex(0xFFFF00), 0);
    lv_obj_align(g_fft_diag_val, LV_ALIGN_TOP_RIGHT, 11, 210);

    g_fft_diag_colon = lv_label_create(p);
    lv_label_set_text(g_fft_diag_colon, ":");
    lv_obj_set_style_text_font(g_fft_diag_colon, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(g_fft_diag_colon, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(g_fft_diag_colon, LV_ALIGN_TOP_RIGHT, -37, 210);

    g_fft_diag_prefix = lv_label_create(p);
    lv_label_set_text(g_fft_diag_prefix, "诊断");
    lv_obj_set_style_text_font(g_fft_diag_prefix, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(g_fft_diag_prefix, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align_to(g_fft_diag_prefix, g_fft_diag_colon, LV_ALIGN_OUT_LEFT_MID, 0, 0);
}

/****************************
 * 显示刷新（500ms 定时器）
 ****************************/
static void display_refresh(void)
{
    /* 检查 WiFi 配置异步结果 */
    wifi_config_ui_poll_result();

    if (!g_disp_mutex || !g_tabview) return;

    struct pump_display_data d;
    rt_mutex_take(g_disp_mutex, RT_WAITING_FOREVER);
    d = g_disp;
    rt_mutex_release(g_disp_mutex);

    /* ===== 图表数据推送 ===== */

    /* 三轴加速度（mg 原始值） */
    lv_chart_set_next_value(g_chart_vib, g_ser_acc_x, (lv_coord_t)d.acc_x);
    lv_chart_set_next_value(g_chart_vib, g_ser_acc_y, (lv_coord_t)d.acc_y);
    lv_chart_set_next_value(g_chart_vib, g_ser_acc_z, (lv_coord_t)d.acc_z);

    /* 温度（0.1°C → °C） */
    lv_chart_set_next_value(g_chart_tc, g_ser_temp,
        (lv_coord_t)(d.temp_raw / 10));

    /* 电流（mA） */
    lv_chart_set_next_value(g_chart_tc, g_ser_cur,
        (lv_coord_t)d.cur_ma);

    /* 振动图标签 — 三轴拆分 */
    {
        char buf[16];
        if (d.sensor_fault & SENSOR_FAULT_MPU6050) {
            lv_label_set_text(vib_x_val, "----");
            lv_label_set_text(vib_y_val, "----");
            lv_label_set_text(vib_z_val, "----");
            lv_obj_set_style_text_color(vib_x_val, lv_color_hex(0xFFA500), 0);
            lv_obj_set_style_text_color(vib_y_val, lv_color_hex(0xFFA500), 0);
            lv_obj_set_style_text_color(vib_z_val, lv_color_hex(0xFFA500), 0);
        } else {
            rt_snprintf(buf, sizeof(buf), "%-5d", (int)d.acc_x);
            lv_label_set_text(vib_x_val, buf);
            rt_snprintf(buf, sizeof(buf), "%-5d", (int)d.acc_y);
            lv_label_set_text(vib_y_val, buf);
            rt_snprintf(buf, sizeof(buf), "%-5d", (int)d.acc_z);
            lv_label_set_text(vib_z_val, buf);
            lv_obj_set_style_text_color(vib_x_val, lv_color_hex(0xFF4444), 0);
            lv_obj_set_style_text_color(vib_y_val, lv_color_hex(0x44DD44), 0);
            lv_obj_set_style_text_color(vib_z_val, lv_color_hex(0x4488FF), 0);
        }
    }

    /* 温/电图标签 — 温度/电流拆分 */
    {
        char buf[16];
        if (d.sensor_fault & SENSOR_FAULT_DS18B20) {
            lv_label_set_text(tc_temp_val, "----C");
            lv_obj_set_style_text_color(tc_temp_val, lv_color_hex(0xFFA500), 0);
        } else {
            int sign = (d.temp_raw < 0) ? -1 : 1;
            int32_t abs_t = d.temp_raw * sign;
            rt_snprintf(buf, sizeof(buf), "%s%d.%dC",
                        sign < 0 ? "-" : "", (int)(abs_t / 10), (int)(abs_t % 10));
            lv_label_set_text(tc_temp_val, buf);
            lv_obj_set_style_text_color(tc_temp_val, lv_color_hex(0xFF8800), 0);
        }
        if (d.sensor_fault & SENSOR_FAULT_INA219) {
            lv_label_set_text(tc_cur_val, "----mA");
            lv_obj_set_style_text_color(tc_cur_val, lv_color_hex(0xFFA500), 0);
        } else {
            rt_snprintf(buf, sizeof(buf), "%dmA", d.cur_ma);
            lv_label_set_text(tc_cur_val, buf);
            lv_obj_set_style_text_color(tc_cur_val, lv_color_hex(0x00AAFF), 0);
        }
    }

    /* FFT 频谱数据更新 — 始终更新，不依赖 fresh 标志
     * ponytail: fft_spectrum_fresh 可能被多线程竞态破坏，无条件更新
     * 频谱柱状图，Y 轴缩小阈值从 /4 加宽到 /10 防止泵停机时跳变。 */
    {
        lv_coord_t fft_max = 1;
        for (int i = 0; i < FFT_DISPLAY_BINS; i++) {
            lv_coord_t v = (lv_coord_t)d.fft_spectrum[i];
            fft_bar_data[i] = v;
            if (v > fft_max) fft_max = v;
        }

        /* Y 轴自适应：放大 80% 立即响应，缩小 10% 才响应（宽滞后防抖） */
        if (fft_max > fft_y_max * 8 / 10 || fft_max < fft_y_max / 10) {
            fft_y_max = fft_max * 5 / 4;
            if (fft_y_max < 50) fft_y_max = 50;
            lv_chart_set_range(g_chart_fft, LV_CHART_AXIS_PRIMARY_Y, 0, fft_y_max);
        }
        lv_chart_refresh(g_chart_fft);

        /* 诊断信息 — 分别更新中/英文标签 */
        {
            const char *fault_names[] = {"正常", "不平衡", "不对中", "汽蚀", "", "轴承故障"};
            const char *fn = (d.fft_last_fault <= 5) ? fault_names[d.fft_last_fault] : "?";
            char buf[16];
            if (g_fft_rpm_val) {
                if (d.fft_last_rpm > 0.1f) {
                    int rpm_int = (int)(d.fft_last_rpm + 0.5f);
                    rt_snprintf(buf, sizeof(buf), "%d RPM", rpm_int);
                } else
                    rt_snprintf(buf, sizeof(buf), "-- RPM");
                lv_label_set_text(g_fft_rpm_val, buf);
            }
            if (g_fft_diag_val)
                lv_label_set_text(g_fft_diag_val, fn);
        }
    }

    /* ===== 报警上升沿 → 强制切回 Tab 0，并显式显示启停按钮 ===== */
    if (d.alarm_active && !prev_alarm_active) {
        lv_tabview_set_act(g_tabview, 0, LV_ANIM_ON);
        /* ponytail: 动画模式下 LV_EVENT_VALUE_CHANGED 延迟触发，显式清隐藏避免按钮消失 */
        lv_obj_clear_flag(g_btn_start, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(g_btn_stop, LV_OBJ_FLAG_HIDDEN);
    }
    prev_alarm_active = d.alarm_active;

    /* ===== 底部常驻栏运行时间 ===== */
    {
        uint32_t s = d.runtime_seconds;
        char rt_buf[32];
        rt_snprintf(rt_buf, sizeof(rt_buf), ": %uh%um%us",
                    (unsigned int)(s / 3600),
                    (unsigned int)((s % 3600) / 60),
                    (unsigned int)(s % 60));
        lv_label_set_text(time1, rt_buf);
    }

    /* ===== Tab 0 状态页面数据更新 ===== */

    /* 传感器数据始终显示 */
    data_labels_set_hidden(0);

    char buf[32];

    /* 振动数值 */
    if (d.sensor_fault & SENSOR_FAULT_MPU6050) {
        rt_snprintf(buf, sizeof(buf), ": ----");
        lv_obj_set_style_text_color(vib_val, lv_color_hex(0xFFA500), 0);
    } else {
        rt_snprintf(buf, sizeof(buf), ": %d", (int)d.vib_sq_sum);
        lv_obj_set_style_text_color(vib_val, lv_color_hex(0xFFFFFF), 0);
    }
    lv_label_set_text(vib_val, buf);

    /* 电流数值 */
    if (d.sensor_fault & SENSOR_FAULT_INA219) {
        rt_snprintf(buf, sizeof(buf), ": --.--- A");
        lv_obj_set_style_text_color(cur_val, lv_color_hex(0xFFA500), 0);
    } else {
        rt_snprintf(buf, sizeof(buf), ": %d.%03d A", d.cur_ma / 1000, d.cur_ma % 1000);
        lv_obj_set_style_text_color(cur_val, lv_color_hex(0xFFFFFF), 0);
    }
    lv_label_set_text(cur_val, buf);

    /* 温度数值 */
    if (d.sensor_fault & SENSOR_FAULT_DS18B20) {
        rt_snprintf(buf, sizeof(buf), ": --.- C");
        lv_obj_set_style_text_color(tmp_val, lv_color_hex(0xFFA500), 0);
    } else {
        int sign = (d.temp_raw < 0) ? -1 : 1;
        int32_t abs_t = d.temp_raw * sign;
        rt_snprintf(buf, sizeof(buf), ": %s%d.%d C",
                    sign < 0 ? "-" : "", (int)(abs_t / 10), (int)(abs_t % 10));
        lv_obj_set_style_text_color(tmp_val, lv_color_hex(0xFFFFFF), 0);
    }
    lv_label_set_text(tmp_val, buf);

    if (d.alarm_active) {
        /* ===== 报警模式 ===== */
        lv_label_set_text(title_label, "水泵已经停止");
        lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFF00), 0);
        lv_obj_clear_flag(title_label, LV_OBJ_FLAG_HIDDEN);

        char reason_buf[128];
        int offset = 0;
        int has_reason = 0;  /* 跟踪是否至少有一个报警原因被添加 */
        offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset, "原因");

        if (d.alarm_reason & ALARM_REASON_VIB) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset, "\n水泵异常振动");
            has_reason = 1;
        }
        if (d.alarm_reason & ALARM_REASON_CUR) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset, "\n水泵空转");
            has_reason = 1;
        }
        if (d.alarm_reason & ALARM_REASON_TEMP) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset, "\n水泵温度过高");
            has_reason = 1;
        }
        if (d.alarm_reason & ALARM_REASON_LOCAL) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset, "\n本地按钮停止");
            has_reason = 1;
        }
        if (d.alarm_reason & ALARM_REASON_REMOTE) {
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset, "\n远程控制停止");
            has_reason = 1;
        }
        /* 兜底：报警活跃但 alarm_reason 为 0 且无任何报警位 */
        if (!has_reason && d.alarm_reason == 0)
            offset += rt_snprintf(reason_buf + offset, sizeof(reason_buf) - offset, "\n远程控制停止");

        lv_label_set_text(reason_label, reason_buf);
        lv_obj_align_to(reason_label, tmp_pfx, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 2);
        lv_obj_clear_flag(reason_label, LV_OBJ_FLAG_HIDDEN);

        lv_obj_set_style_bg_color(g_tab_status, lv_color_hex(0x800000), LV_PART_MAIN);

        /* 报警模式下隐藏 FFT 预警 */
        lv_obj_add_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);

        /* 传感器故障 */
        if (d.sensor_fault != 0) {
            char fault_buf[96];
            int foff = 0;
            if (d.sensor_fault & SENSOR_FAULT_MPU6050)
                foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff, "MPU6050 ");
            if (d.sensor_fault & SENSOR_FAULT_DS18B20)
                foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff, "DS18B20 ");
            if (d.sensor_fault & SENSOR_FAULT_INA219)
                foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff, "INA219 ");
            lv_label_set_text(abnormal_label_1, fault_buf);
            lv_obj_set_style_text_color(abnormal_label_1, lv_color_hex(0xFFA500), 0);
            lv_obj_clear_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
        }

    } else {
        /* ===== 正常模式 ===== */
        lv_obj_add_flag(reason_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(reason_p_l, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(reason_fault, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(reason_p_r, LV_OBJ_FLAG_HIDDEN);

        if (d.sensor_fault != 0) {
            char fault_buf[96];
            int foff = 0;
            if (d.sensor_fault & SENSOR_FAULT_MPU6050)
                foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff, "MPU6050 ");
            if (d.sensor_fault & SENSOR_FAULT_DS18B20)
                foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff, "DS18B20 ");
            if (d.sensor_fault & SENSOR_FAULT_INA219)
                foff += rt_snprintf(fault_buf + foff, sizeof(fault_buf) - foff, "INA219 ");
            lv_label_set_text(abnormal_label_1, fault_buf);
            lv_obj_set_style_text_color(abnormal_label_1, lv_color_hex(0xFFA500), 0);
            lv_obj_clear_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(g_tab_status, lv_color_hex(0x4A2000), LV_PART_MAIN);
            lv_label_set_text(title_label, "传感器异常");
            lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFA500), 0);
            lv_obj_clear_flag(title_label, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(abnormal_label, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(abnormal_label_1, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(title_label, "水泵正常运行");
            lv_obj_set_style_text_color(title_label, lv_color_hex(0xFFFF00), 0);
            lv_obj_clear_flag(title_label, LV_OBJ_FLAG_HIDDEN);

            /* FFT 预警 */
            if (d.fault_type != 0) {
                const char *fault_names[] = {"正常", "不平衡", "不对中", "汽蚀", "", "轴承故障"};
                const char *fault_str = (d.fault_type <= 5) ? fault_names[d.fault_type] : "未知";
                lv_label_set_text(warn_fault, fault_str);
                lv_obj_clear_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);
                lv_obj_clear_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);
                lv_obj_clear_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_style_bg_color(g_tab_status, lv_color_hex(0x4A004A), LV_PART_MAIN);
            } else {
                lv_obj_add_flag(warn_fft, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(warn_pfx, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(warn_fault, LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_style_bg_color(g_tab_status, lv_color_hex(0x006000), LV_PART_MAIN);
            }
        }
    }

    /* ===== 右侧故障统计更新 ===== */
    {
        char fb[16];
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_imbalance);
        lv_label_set_text(f1_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_misalignment);
        lv_label_set_text(f2_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_cavitation);
        lv_label_set_text(f3_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.fault_cnt_bearing);
        lv_label_set_text(f5_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.alarm_cnt_vib);
        lv_label_set_text(f6_val, fb);
        rt_snprintf(fb, sizeof(fb), ": %u", (unsigned int)d.alarm_cnt_temp);
        lv_label_set_text(f7_val, fb);
    }

    /* ===== 维修建议 ===== */
    {
        #define FAULT_MAINTENANCE_THRESHOLD  10
        const char *suggestion = NULL;
        uint16_t max_cnt = 0;
        if (d.fault_cnt_imbalance >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_imbalance > max_cnt) {
            max_cnt = d.fault_cnt_imbalance; suggestion = "建议检查叶轮平衡";
        }
        if (d.fault_cnt_misalignment >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_misalignment > max_cnt) {
            max_cnt = d.fault_cnt_misalignment; suggestion = "建议检查联轴器对中";
        }
        if (d.fault_cnt_cavitation >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_cavitation > max_cnt) {
            max_cnt = d.fault_cnt_cavitation; suggestion = "建议检查进口压力或液位";
        }
        if (d.fault_cnt_bearing >= FAULT_MAINTENANCE_THRESHOLD && d.fault_cnt_bearing > max_cnt) {
            max_cnt = d.fault_cnt_bearing; suggestion = "建议维修或更换轴承";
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

/* ==================== Tab 切换回调：启停按钮仅状态页可见 ==================== */
static void tabview_change_cb(lv_event_t *e)
{
    uint16_t act = lv_tabview_get_tab_act(g_tabview);
    if (act == 0) {
        lv_obj_clear_flag(g_btn_start, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(g_btn_stop, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(g_btn_start, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(g_btn_stop, LV_OBJ_FLAG_HIDDEN);
    }
}

/* ==================== LCD 按钮回调 ==================== */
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

static void btn_fft_handler(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED) return;
    fft_config_ui_show();
}

/****************************
 * 主界面初始化
 ****************************/
void lv_user_gui_init(void)
{
    g_disp_mutex = rt_mutex_create("pump_disp", RT_IPC_FLAG_FIFO);

    /* 屏幕背景 */
    lv_obj_set_style_bg_color(lv_scr_act(), lv_color_hex(0x1A1A1A), LV_PART_MAIN);

    /* ---- Tabview（4 标签页，顶部标签 28px 高，底部栏 54px，内容区 238px） ---- */
    g_tabview = lv_tabview_create(lv_scr_act(), LV_DIR_TOP, 28);
    lv_obj_set_size(g_tabview, 240, 266);
    lv_obj_align(g_tabview, LV_ALIGN_TOP_LEFT, 0, 0);

    /* Tabview 整体背景 */
    lv_obj_set_style_bg_color(g_tabview, lv_color_hex(0x222222), LV_PART_MAIN);
    lv_obj_set_style_bg_color(lv_tabview_get_content(g_tabview), lv_color_hex(0x006000), LV_PART_MAIN);

    /* 标签按钮：LV_PART_ITEMS 设置全局中文，再单独覆盖 FFT 按钮为英文
     * ponytail: btnmatrix 通过 LV_PART_ITEMS 渲染文字，不能用子 label 的 LV_PART_MAIN */
    {
        lv_obj_t *tab_btns = lv_tabview_get_tab_btns(g_tabview);
        lv_obj_set_style_text_font(tab_btns, &my_font_chinese_16, LV_PART_ITEMS);
        lv_obj_set_style_bg_color(tab_btns, lv_color_hex(0x1A1A1A), LV_PART_MAIN);
    }

    /* ---- 创建各标签页 ---- */

    /* Tab 0: 状态 */
    g_tab_status = lv_tabview_add_tab(g_tabview, "状态");
    lv_obj_set_style_bg_color(g_tab_status, lv_color_hex(0x006000), LV_PART_MAIN);
    lv_obj_clear_flag(g_tab_status, LV_OBJ_FLAG_SCROLLABLE);
    create_tab_status();

    /* Tab 1: 振动 */
    create_tab_vib();

    /* Tab 2: 温/电 */
    create_tab_temp_cur();

    /* Tab 3: FFT */
    create_tab_fft();

    /* FFT tab button font: LV_PART_ITEMS overrides child label fonts.
     * Use DRAW_PART_BEGIN callback to modify font at draw time. */
    {
        lv_obj_t *btns = lv_tabview_get_tab_btns(g_tabview);
        lv_obj_add_event_cb(btns, tab_btns_draw_cb, LV_EVENT_DRAW_PART_BEGIN, NULL);
    }

    /* ---- 启停按钮（屏幕级，紧贴 tab 按钮栏下方靠边，仅状态页可见） ---- */
    {
        g_btn_start = lv_btn_create(lv_scr_act());
        lv_obj_set_size(g_btn_start, 48, 26);
        lv_obj_align(g_btn_start, LV_ALIGN_TOP_LEFT, 4, 28);
        lv_obj_set_style_bg_color(g_btn_start, lv_color_hex(0x006000), LV_STATE_DEFAULT);
        lv_obj_add_event_cb(g_btn_start, btn_start_handler, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl_start = lv_label_create(g_btn_start);
        lv_label_set_text(lbl_start, "开启");
        lv_obj_set_style_text_font(lbl_start, &my_font_chinese_16, 0);
        lv_obj_center(lbl_start);

        g_btn_stop = lv_btn_create(lv_scr_act());
        lv_obj_set_size(g_btn_stop, 48, 26);
        lv_obj_align(g_btn_stop, LV_ALIGN_TOP_RIGHT, -4, 28);
        lv_obj_set_style_bg_color(g_btn_stop, lv_color_hex(0x800000), LV_STATE_DEFAULT);
        lv_obj_add_event_cb(g_btn_stop, btn_stop_handler, LV_EVENT_CLICKED, NULL);
        lv_obj_t *lbl_stop = lv_label_create(g_btn_stop);
        lv_label_set_text(lbl_stop, "关闭");
        lv_obj_set_style_text_font(lbl_stop, &my_font_chinese_16, 0);
        lv_obj_center(lbl_stop);
    }

    /* 注册 tab 切换事件，控制启停按钮显隐 */
    lv_obj_add_event_cb(g_tabview, tabview_change_cb, LV_EVENT_VALUE_CHANGED, NULL);

    /* ---- 底部常驻栏 ---- */
    create_bottom_bar();

    /* ---- 定时器 ---- */
    lv_timer_create(display_refresh_cb, 500, NULL);

    /* ---- 覆盖页面（初始隐藏） ---- */
    wifi_config_ui_create(lv_scr_act());
    threshold_config_ui_create(lv_scr_act());
    fft_config_ui_create(lv_scr_act());

    /* 通知 main 线程：LVGL 首次渲染已完成，蓝屏应该已被 UI 覆盖 */
    g_lvgl_ready = 1;
}
