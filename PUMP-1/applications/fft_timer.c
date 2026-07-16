/*
 * FFT 采样精确定时器 — TIM3 400Hz 硬件定时器
 *
 * 用硬件定时器中断替代 rt_thread_mdelay(2) 的不精确延时，
 * 确保 FFT 采样间隔精确为 2.5ms，消除频谱抖动。
 *
 * STM32F407ZG @168MHz: APB1 = 42MHz, TIM3 时钟 = 84MHz
 * PSC=83 → 1MHz, ARR=2499 → 400Hz (2.5ms)
 */

#include <rtthread.h>
#include <board.h>
#include "fft_timer.h"

#define DBG_TAG "fft_timer"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* TIM3 句柄 */
static TIM_HandleTypeDef g_htim3;

/* 采样节拍信号量 — ISR 释放, 振动线程获取 */
static rt_sem_t g_sample_sem = RT_NULL;

/* 定时器是否正在运行 */
static int g_timer_running = 0;

/* ==================== TIM3 中断服务 ==================== */

void TIM3_IRQHandler(void)
{
    rt_interrupt_enter();

    if (__HAL_TIM_GET_FLAG(&g_htim3, TIM_FLAG_UPDATE) != RESET)
    {
        __HAL_TIM_CLEAR_FLAG(&g_htim3, TIM_FLAG_UPDATE);
        /* 释放信号量唤醒振动线程（ISR 上下文安全） */
        rt_sem_release(g_sample_sem);
    }

    rt_interrupt_leave();
}

/* ==================== 公共 API ==================== */

int fft_timer_init(void)
{
    if (g_sample_sem != RT_NULL) return 0;  /* 已初始化 */

    /* 创建采样信号量（初始值 0，最大值 2：最多缓存一个节拍） */
    g_sample_sem = rt_sem_create("fft_smpl", 0, RT_IPC_FLAG_FIFO);
    if (g_sample_sem == RT_NULL)
    {
        LOG_E("Failed to create sample semaphore");
        return -1;
    }

    /* 启用 TIM3 时钟 */
    __HAL_RCC_TIM3_CLK_ENABLE();

    /* 配置 NVIC：TIM3 中断优先级 2（高于振动线程优先级 8，减小调度延迟） */
    HAL_NVIC_SetPriority(TIM3_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);

    /* 配置 TIM3 基础时基
     *  APB1 定时器时钟 = HAL_RCC_GetPCLK1Freq() × 2 = 84MHz
     *  Prescaler = 84 - 1 → 1MHz 计数频率
     *  Period    = 2500 - 1 → 400Hz (2.5ms) */
    g_htim3.Instance = TIM3;
    g_htim3.Init.Prescaler         = 83;   /* 84MHz / 84 = 1MHz */
    g_htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    g_htim3.Init.Period            = 2499; /* 1MHz / 2500 = 400Hz */
    g_htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    g_htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&g_htim3) != HAL_OK)
    {
        LOG_E("TIM3 base init failed");
        rt_sem_delete(g_sample_sem);
        g_sample_sem = RT_NULL;
        return -1;
    }

    LOG_I("TIM3 400Hz sample timer ready (PSC=83 ARR=2499)");
    return 0;
}

int fft_timer_start(void)
{
    if (g_sample_sem == RT_NULL || g_timer_running) return -1;

    /* 清空累积的信号量（上次采集可能残留） */
    while (rt_sem_take(g_sample_sem, 0) == RT_EOK) { }

    __HAL_TIM_SET_COUNTER(&g_htim3, 0);
    __HAL_TIM_CLEAR_FLAG(&g_htim3, TIM_FLAG_UPDATE);

    if (HAL_TIM_Base_Start_IT(&g_htim3) != HAL_OK)
    {
        LOG_E("TIM3 start failed");
        return -1;
    }

    g_timer_running = 1;
    return 0;
}

int fft_timer_stop(void)
{
    if (!g_timer_running) return 0;

    HAL_TIM_Base_Stop_IT(&g_htim3);
    __HAL_TIM_SET_COUNTER(&g_htim3, 0);
    g_timer_running = 0;
    return 0;
}

rt_err_t fft_timer_wait(rt_int32_t timeout)
{
    if (g_sample_sem == RT_NULL) return -RT_ERROR;
    return rt_sem_take(g_sample_sem, timeout);
}
