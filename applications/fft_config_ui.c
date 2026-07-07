/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-07-03     34069        FFT config UI for PUMP-1
 * 2026-07-07     34069        bisect → full 4-page diag config editor (Step 4)
 *
 * 诊断配置页面（240×320 覆盖层，4 页翻页）
 *  页1/4: 基频搜索范围
 *  页2/4: 故障判断阈值
 *  页3/4: 轴承检测参数
 *  页4/4: 高级参数
 */

#include "fft_config_ui.h"
#include "lvgl_user_port.h"
#include <rtthread.h>
#include <string.h>
#include <stdlib.h>

LV_FONT_DECLARE(my_font_chinese_16);

/* ==================== 参数编码宏 ==================== */
#define SCALE_RPM         10
#define SCALE_RATIO_1000  1000
#define SCALE_RATIO_100   100
#define SCALE_MUL_10      10

/* ==================== 静态变量 ==================== */
static lv_obj_t *g_page     = NULL;
static lv_obj_t *g_panel[4];
static lv_obj_t *g_keyboard = NULL;
static lv_obj_t *g_active_ta = NULL;
static int      g_current_page = 0;

/* 页1: 基频 */
static lv_obj_t *g_ta_rpm_min = NULL;
static lv_obj_t *g_ta_rpm_max = NULL;
/* 页2: 故障阈值 */
static lv_obj_t *g_ta_cavitation   = NULL;
static lv_obj_t *g_ta_misalignment = NULL;
static lv_obj_t *g_ta_imbalance    = NULL;
static lv_obj_t *g_ta_total_energy = NULL;
/* 页3: 轴承检测 */
static lv_obj_t *g_ta_bearing_mul = NULL;
static lv_obj_t *g_ta_bearing_amp = NULL;
static lv_obj_t *g_ta_harmonic_tol = NULL;
static lv_obj_t *g_ta_peak_prom   = NULL;
/* 页4: 高级参数 */
static lv_obj_t *g_ta_harm_half = NULL;
static lv_obj_t *g_ta_harm_min  = NULL;

/* 共享控件 */
static lv_obj_t *g_result_label = NULL;
static lv_obj_t *g_btn_ok       = NULL;
static lv_obj_t *g_page_label   = NULL;

/* ==================== 前向声明 ==================== */
static void load_page_values(int page);
static void switch_to_page(int page);

/* ==================== 结果提示 ==================== */

static void show_result(const char *msg, lv_color_t color)
{
    if (!g_result_label) return;
    lv_label_set_text(g_result_label, msg);
    lv_obj_set_style_text_color(g_result_label, color, 0);
    if (g_btn_ok) lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
}

/* ==================== textarea 焦点回调 ==================== */

static void ta_focus_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *ta = lv_event_get_target(e);
    if (code == LV_EVENT_FOCUSED && g_keyboard) {
        g_active_ta = ta;
        lv_keyboard_set_textarea(g_keyboard, ta);
    }
}

/* ==================== 创建一行: 标签 + 输入框 ==================== */

#define TA_W  230
#define TA_H  28

static lv_obj_t *create_input_row(lv_obj_t *parent, const char *label_cn,
                                   const char *placeholder, int y_pos)
{
    lv_obj_t *cn = lv_label_create(parent);
    lv_label_set_text(cn, label_cn);
    lv_obj_set_style_text_font(cn, &my_font_chinese_16, 0);
    lv_obj_set_style_text_color(cn, lv_color_hex(0xFFFFFF), 0);
    lv_obj_align(cn, LV_ALIGN_TOP_LEFT, 5, y_pos);

    lv_obj_t *ta = lv_textarea_create(parent);
    lv_textarea_set_one_line(ta, true);
    lv_textarea_set_max_length(ta, 12);
    lv_textarea_set_placeholder_text(ta, placeholder);
    lv_obj_set_width(ta, TA_W);
    lv_obj_set_height(ta, TA_H);
    lv_obj_align(ta, LV_ALIGN_TOP_MID, 0, y_pos + 16);
    lv_obj_set_style_text_font(ta, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(ta, lv_color_hex(0x1A1A3E), LV_PART_MAIN);
    lv_obj_set_style_text_color(ta, lv_color_hex(0xFFFFFF), 0);
    lv_obj_add_event_cb(ta, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    return ta;
}

/* ==================== 页面切换 ==================== */

static void switch_to_page(int page)
{
    if (page < 0 || page > 3) return;
    if (g_panel[g_current_page])
        lv_obj_add_flag(g_panel[g_current_page], LV_OBJ_FLAG_HIDDEN);

    g_current_page = page;
    if (g_panel[page])
        lv_obj_clear_flag(g_panel[page], LV_OBJ_FLAG_HIDDEN);

    char buf[8];
    rt_snprintf(buf, sizeof(buf), "%d/4", page + 1);
    lv_label_set_text(g_page_label, buf);
    load_page_values(page);
}

/* ==================== 导航按钮 ==================== */

static void btn_prev_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    if (g_current_page > 0) switch_to_page(g_current_page - 1);
}

static void btn_next_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    if (g_current_page < 3) switch_to_page(g_current_page + 1);
}

static void btn_close_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    fft_config_ui_hide();
}

/* ==================== 加载页面值 ==================== */

static void load_page_values(int page)
{
    struct pump_display_data cur;
    memset(&cur, 0, sizeof(cur));
    pump_display_get_current(&cur);
    char buf[32];

    switch (page) {
    case 0:
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_rpm_1x_min_hz / SCALE_RPM,
                    cur.fft_rpm_1x_min_hz % SCALE_RPM);
        lv_textarea_set_text(g_ta_rpm_min, buf);
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_rpm_1x_max_hz / SCALE_RPM,
                    cur.fft_rpm_1x_max_hz % SCALE_RPM);
        lv_textarea_set_text(g_ta_rpm_max, buf);
        rt_snprintf(buf, sizeof(buf), "%lu", (unsigned long)cur.fft_total_energy_threshold);
        lv_textarea_set_text(g_ta_total_energy, buf);
        if (g_keyboard) lv_keyboard_set_textarea(g_keyboard, g_ta_rpm_min);
        g_active_ta = g_ta_rpm_min;
        break;
    case 1:
        rt_snprintf(buf, sizeof(buf), "0.%03u", cur.fft_cavitation_hf_ratio);
        lv_textarea_set_text(g_ta_cavitation, buf);
        rt_snprintf(buf, sizeof(buf), "0.%02u", cur.fft_misalignment_2x1x_ratio);
        lv_textarea_set_text(g_ta_misalignment, buf);
        rt_snprintf(buf, sizeof(buf), "0.%02u", cur.fft_imbalance_2x1x_max);
        lv_textarea_set_text(g_ta_imbalance, buf);
        if (g_keyboard) lv_keyboard_set_textarea(g_keyboard, g_ta_cavitation);
        g_active_ta = g_ta_cavitation;
        break;
    case 2:
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_bearing_freq_multiplier / SCALE_MUL_10,
                    cur.fft_bearing_freq_multiplier % SCALE_MUL_10);
        lv_textarea_set_text(g_ta_bearing_mul, buf);
        rt_snprintf(buf, sizeof(buf), "0.%03u", cur.fft_bearing_amp_ratio);
        lv_textarea_set_text(g_ta_bearing_amp, buf);
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_harmonic_tolerance_hz / SCALE_MUL_10,
                    cur.fft_harmonic_tolerance_hz % SCALE_MUL_10);
        lv_textarea_set_text(g_ta_harmonic_tol, buf);
        if (g_keyboard) lv_keyboard_set_textarea(g_keyboard, g_ta_bearing_mul);
        g_active_ta = g_ta_bearing_mul;
        break;
    case 3:
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_peak_prominence_min / SCALE_MUL_10,
                    cur.fft_peak_prominence_min % SCALE_MUL_10);
        lv_textarea_set_text(g_ta_peak_prom, buf);
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_harmonic_search_half_width_hz / SCALE_MUL_10,
                    cur.fft_harmonic_search_half_width_hz % SCALE_MUL_10);
        lv_textarea_set_text(g_ta_harm_half, buf);
        rt_snprintf(buf, sizeof(buf), "%u.%u",
                    cur.fft_harmonic_search_min_hz / SCALE_MUL_10,
                    cur.fft_harmonic_search_min_hz % SCALE_MUL_10);
        lv_textarea_set_text(g_ta_harm_min, buf);
        if (g_keyboard) lv_keyboard_set_textarea(g_keyboard, g_ta_peak_prom);
        g_active_ta = g_ta_peak_prom;
        break;
    }

    lv_label_set_text(g_result_label, "");
    if (g_btn_ok) lv_obj_clear_state(g_btn_ok, LV_STATE_DISABLED);
}

/* ==================== 提交 ==================== */

/*
 * ponytail: 空 textarea = 保持当前值不变。
 * 用户只需修改想改的参数，不用每页都填一遍。
 */
static uint32_t parse_or_keep(lv_obj_t *ta, float min_val, float max_val,
                               uint32_t cur_val, float scale, int *err)
{
    if (!ta) { *err = 1; return cur_val; }
    const char *str = lv_textarea_get_text(ta);
    if (!str || strlen(str) == 0) return cur_val;  /* 空 = 不改 */
    char *end;
    float f = (float)strtod(str, &end);
    if (*end != '\0' || f < min_val || f > max_val) { *err = 1; return 0; }
    return (uint32_t)(f * scale + 0.5f);
}

static void do_submit(void)
{
    /* 读取当前值作为空 textarea 的默认 */
    struct pump_display_data cur;
    memset(&cur, 0, sizeof(cur));
    pump_display_get_current(&cur);
    int err = 0;

    uint16_t rpm_min = parse_or_keep(g_ta_rpm_min, 1.0f, 200.0f,
                                      cur.fft_rpm_1x_min_hz, SCALE_RPM, &err);
    uint16_t rpm_max = parse_or_keep(g_ta_rpm_max, 1.0f, 200.0f,
                                      cur.fft_rpm_1x_max_hz, SCALE_RPM, &err);
    if (err) { show_result("基频范围输入错误", lv_color_hex(0xFFA500)); return; }
    if (rpm_min >= rpm_max) {
        show_result("最低必须小于最高", lv_color_hex(0xFFA500)); return;
    }

    uint16_t cav  = parse_or_keep(g_ta_cavitation,   0.05f, 0.95f,
                                   cur.fft_cavitation_hf_ratio, SCALE_RATIO_1000, &err);
    uint16_t mis  = parse_or_keep(g_ta_misalignment, 0.10f, 5.00f,
                                   cur.fft_misalignment_2x1x_ratio, SCALE_RATIO_100, &err);
    uint16_t imb  = parse_or_keep(g_ta_imbalance,    0.05f, 2.00f,
                                   cur.fft_imbalance_2x1x_max, SCALE_RATIO_100, &err);
    uint32_t te   = (uint32_t)parse_or_keep(g_ta_total_energy, 1000000.0f, 500000000.0f,
                                   cur.fft_total_energy_threshold, 1.0f, &err);
    if (err) { show_result("故障阈值输入错误", lv_color_hex(0xFFA500)); return; }

    uint16_t bmul = parse_or_keep(g_ta_bearing_mul, 1.0f, 20.0f,
                                   cur.fft_bearing_freq_multiplier, SCALE_MUL_10, &err);
    uint16_t bamp = parse_or_keep(g_ta_bearing_amp, 0.05f, 1.00f,
                                   cur.fft_bearing_amp_ratio, SCALE_RATIO_1000, &err);
    uint16_t htol = parse_or_keep(g_ta_harmonic_tol, 0.5f, 20.0f,
                                   cur.fft_harmonic_tolerance_hz, SCALE_MUL_10, &err);
    uint16_t pprom = parse_or_keep(g_ta_peak_prom, 1.0f, 20.0f,
                                    cur.fft_peak_prominence_min, SCALE_MUL_10, &err);
    if (err) { show_result("轴承参数输入错误", lv_color_hex(0xFFA500)); return; }

    uint16_t hhalf = parse_or_keep(g_ta_harm_half, 2.0f, 60.0f,
                                    cur.fft_harmonic_search_half_width_hz, SCALE_MUL_10, &err);
    uint16_t hmin  = parse_or_keep(g_ta_harm_min,  5.0f, 200.0f,
                                    cur.fft_harmonic_search_min_hz, SCALE_MUL_10, &err);
    if (err) { show_result("高级参数输入错误", lv_color_hex(0xFFA500)); return; }

    struct pump_display_data diag;
    memset(&diag, 0, sizeof(diag));
    diag.fft_rpm_1x_min_hz              = rpm_min;
    diag.fft_rpm_1x_max_hz              = rpm_max;
    diag.fft_cavitation_hf_ratio        = cav;
    diag.fft_misalignment_2x1x_ratio    = mis;
    diag.fft_imbalance_2x1x_max         = imb;
    diag.fft_total_energy_threshold     = te;
    diag.fft_bearing_freq_multiplier    = bmul;
    diag.fft_bearing_amp_ratio          = bamp;
    diag.fft_harmonic_tolerance_hz      = htol;
    diag.fft_peak_prominence_min        = pprom;
    diag.fft_harmonic_search_half_width_hz = hhalf;
    diag.fft_harmonic_search_min_hz     = hmin;

    lcd_set_diag_config(&diag);
    show_result("全部配置已保存", lv_color_hex(0x00FF00));

    rt_kprintf("[DIAG-UI] Submitted (modified params only)\n");
}

/* ==================== 按钮回调 ==================== */

static void btn_ok_event_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_CLICKED) return;
    do_submit();
}

static void kb_ready_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) do_submit();
    if (code == LV_EVENT_CANCEL) fft_config_ui_hide();
}

/* ==================== 创建页面面板 ==================== */

static lv_obj_t *create_page_panel(lv_obj_t *parent)
{
    lv_obj_t *panel = lv_obj_create(parent);
    lv_obj_set_size(panel, 240, 292);
    lv_obj_set_pos(panel, 0, 28);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0x3A3A5C), LV_PART_MAIN);
    lv_obj_set_style_border_width(panel, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(panel, 0, LV_PART_MAIN);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(panel, LV_OBJ_FLAG_HIDDEN);
    return panel;
}

/* ==================== UI 创建 ==================== */

void fft_config_ui_create(lv_obj_t *parent)
{
    /* ── 根页面 ── */
    g_page = lv_obj_create(parent);
    lv_obj_set_size(g_page, 240, 320);
    lv_obj_align(g_page, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_bg_color(g_page, lv_color_hex(0x3A3A5C), LV_PART_MAIN);
    lv_obj_set_style_border_width(g_page, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(g_page, 0, LV_PART_MAIN);
    lv_obj_add_flag(g_page, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(g_page, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_CLICK_FOCUSABLE | LV_OBJ_FLAG_SCROLLABLE);

    /* ── 标题栏 ── */
    {
        lv_obj_t *t1 = lv_label_create(g_page);
        lv_label_set_text(t1, "诊断");
        lv_obj_set_style_text_font(t1, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t1, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align(t1, LV_ALIGN_TOP_MID, -30, 5);

        g_page_label = lv_label_create(g_page);
        lv_label_set_text(g_page_label, "1/4");
        lv_obj_set_style_text_font(g_page_label, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(g_page_label, lv_color_hex(0x06b6d4), 0);
        lv_obj_align_to(g_page_label, t1, LV_ALIGN_OUT_RIGHT_MID, 4, 0);

        lv_obj_t *t2 = lv_label_create(g_page);
        lv_label_set_text(t2, "配置");
        lv_obj_set_style_text_font(t2, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(t2, lv_color_hex(0xFFFFFF), 0);
        lv_obj_align_to(t2, g_page_label, LV_ALIGN_OUT_RIGHT_MID, 4, 0);
    }

    /* ── 关闭按钮 ── */
    {
        lv_obj_t *btn = lv_btn_create(g_page);
        lv_obj_set_size(btn, 36, 30);
        lv_obj_align(btn, LV_ALIGN_TOP_LEFT, 5, 2);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x660000), LV_PART_MAIN);
        lv_obj_add_event_cb(btn, btn_close_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, "X");
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    /* ── 页1/4: 基频范围+底噪 ── */
    g_panel[0] = create_page_panel(g_page);
    {
        lv_obj_t *h = lv_label_create(g_panel[0]);
        lv_label_set_text(h, "基频搜索范围与底噪阈值");
        lv_obj_set_style_text_font(h, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(h, lv_color_hex(0xAAAAAA), 0);
        lv_obj_align(h, LV_ALIGN_TOP_MID, 0, 2);
    }
    g_ta_rpm_min     = create_input_row(g_panel[0], "最低转速(Hz):", "e.g. 8.0", 24);
    g_ta_rpm_max     = create_input_row(g_panel[0], "最高转速(Hz):", "e.g. 120.0", 79);
    g_ta_total_energy = create_input_row(g_panel[0], "底噪阈值(>通过):", "e.g. 80000000", 134);

    /* ── 页2/4: 故障判断阈值 ── */
    g_panel[1] = create_page_panel(g_page);
    {
        lv_obj_t *h = lv_label_create(g_panel[1]);
        lv_label_set_text(h, "故障判断阈值");
        lv_obj_set_style_text_font(h, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(h, lv_color_hex(0xAAAAAA), 0);
        lv_obj_align(h, LV_ALIGN_TOP_MID, 0, 2);
    }
    g_ta_cavitation   = create_input_row(g_panel[1], "汽蚀比值(>触发):", "e.g. 0.300", 24);
    g_ta_misalignment = create_input_row(g_panel[1], "不对中比(>触发):", "e.g. 0.70", 79);
    g_ta_imbalance    = create_input_row(g_panel[1], "不平衡比(<触发):", "e.g. 0.25", 134);

    /* ── 页3/4: 轴承检测参数 ── */
    g_panel[2] = create_page_panel(g_page);
    {
        lv_obj_t *h = lv_label_create(g_panel[2]);
        lv_label_set_text(h, "轴承故障与谐波检测参数");
        lv_obj_set_style_text_font(h, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(h, lv_color_hex(0xAAAAAA), 0);
        lv_obj_align(h, LV_ALIGN_TOP_MID, 0, 2);
    }
    g_ta_bearing_mul = create_input_row(g_panel[2], "轴承倍数(x1X):", "e.g. 5.0", 24);
    g_ta_bearing_amp = create_input_row(g_panel[2], "轴承幅比(x1X峰):", "e.g. 0.150", 79);
    g_ta_harmonic_tol = create_input_row(g_panel[2], "谐波容差(Hz):", "e.g. 3.0", 134);

    /* ── 页4/4: 峰值与高级参数 ── */
    g_panel[3] = create_page_panel(g_page);
    {
        lv_obj_t *h = lv_label_create(g_panel[3]);
        lv_label_set_text(h, "峰值检测与2X谐波搜索");
        lv_obj_set_style_text_font(h, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(h, lv_color_hex(0xAAAAAA), 0);
        lv_obj_align(h, LV_ALIGN_TOP_MID, 0, 2);
    }
    g_ta_peak_prom = create_input_row(g_panel[3], "峰值显著性(x均值):", "e.g. 4.0", 24);
    g_ta_harm_half = create_input_row(g_panel[3], "2X搜索半宽(Hz):", "e.g. 20.0", 79);
    g_ta_harm_min  = create_input_row(g_panel[3], "2X搜索下限(Hz):", "e.g. 40.0", 134);

    /* ── 结果提示 ── */
    g_result_label = lv_label_create(g_page);
    lv_label_set_text(g_result_label, "");
    lv_obj_set_style_text_font(g_result_label, &my_font_chinese_16, 0);
    lv_obj_align(g_result_label, LV_ALIGN_BOTTOM_MID, 0, -100);

    /* ── 底部导航: [上一页] [确定] [下一页] ── */
    {
        lv_obj_t *btn = lv_btn_create(g_page);
        lv_obj_set_size(btn, 56, 28);
        lv_obj_align(btn, LV_ALIGN_BOTTOM_LEFT, 5, -72);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x334466), LV_PART_MAIN);
        lv_obj_add_event_cb(btn, btn_prev_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, "上一页");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }
    {
        g_btn_ok = lv_btn_create(g_page);
        lv_obj_set_size(g_btn_ok, 56, 28);
        lv_obj_align(g_btn_ok, LV_ALIGN_BOTTOM_MID, 0, -72);
        lv_obj_set_style_bg_color(g_btn_ok, lv_color_hex(0x006600), LV_PART_MAIN);
        lv_obj_add_event_cb(g_btn_ok, btn_ok_event_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(g_btn_ok);
        lv_label_set_text(l, "确定");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }
    {
        lv_obj_t *btn = lv_btn_create(g_page);
        lv_obj_set_size(btn, 56, 28);
        lv_obj_align(btn, LV_ALIGN_BOTTOM_RIGHT, -5, -72);
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x334466), LV_PART_MAIN);
        lv_obj_add_event_cb(btn, btn_next_cb, LV_EVENT_CLICKED, NULL);
        lv_obj_t *l = lv_label_create(btn);
        lv_label_set_text(l, "下一页");
        lv_obj_set_style_text_font(l, &my_font_chinese_16, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(l);
    }

    /* ── 数字键盘 ── */
    g_keyboard = lv_keyboard_create(g_page);
    lv_obj_set_size(g_keyboard, 240, 65);
    lv_obj_align(g_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_mode(g_keyboard, LV_KEYBOARD_MODE_NUMBER);
    lv_obj_add_event_cb(g_keyboard, kb_ready_cb, LV_EVENT_ALL, NULL);
    {
        lv_obj_t *kb_ta = lv_obj_get_child(g_keyboard, 0);
        if (kb_ta) lv_obj_add_flag(kb_ta, LV_OBJ_FLAG_HIDDEN);
    }

    rt_kprintf("[DIAG-UI] Created (Step 4: full 4-page diag config, hidden)\n");
}

/* ==================== 公开接口 ==================== */

void fft_config_ui_show(void)
{
    if (!g_page) return;

    /* 只加载首页。其他页在 do_submit() 中懒加载（空 textarea = 保持当前值） */
    switch_to_page(0);
    lv_obj_clear_flag(g_page, LV_OBJ_FLAG_HIDDEN);
    rt_kprintf("[DIAG-UI] Page shown\n");
}

void fft_config_ui_hide(void)
{
    if (!g_page) return;
    lv_obj_add_flag(g_page, LV_OBJ_FLAG_HIDDEN);
    rt_kprintf("[DIAG-UI] Page hidden\n");
}
