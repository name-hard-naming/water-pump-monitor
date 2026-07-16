/*
 * FFT 采样精确定时器 (TIM3 硬件定时器, 400Hz)
 * - 替代 rt_thread_mdelay(2) 的不精确延时
 * - 消除采样时序抖动，从根源提升 FFT 频谱稳定性
 */
#ifndef APPLICATIONS_FFT_TIMER_H_
#define APPLICATIONS_FFT_TIMER_H_

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化 TIM3 硬件定时器和采样信号量（系统启动时调用一次） */
int fft_timer_init(void);

/* 启动 400Hz 采样节拍 */
int fft_timer_start(void);

/* 停止采样节拍 */
int fft_timer_stop(void);

/* 阻塞等待下一个采样节拍到达（替代 mdelay(2)） */
rt_err_t fft_timer_wait(rt_int32_t timeout);

#ifdef __cplusplus
}
#endif

#endif /* APPLICATIONS_FFT_TIMER_H_ */
