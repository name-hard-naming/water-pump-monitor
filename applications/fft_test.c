/**
 * @file fft_test.c
 * @brief CMSIS-DSP FFT test — verify arm_math.h can be included and FFT functions compile
 */

#include <rtthread.h>
#include <board.h>
#include <arm_math.h>

#define DBG_TAG    "fft_test"
#define DBG_LVL    DBG_LOG
#include <rtdbg.h>

/* FFT parameters */
#define FFT_SIZE  256

static float32_t fft_input[FFT_SIZE * 2];
static float32_t fft_output[FFT_SIZE];
static arm_rfft_fast_instance_f32 fft_instance;

/**
 * @brief Test CMSIS-DSP FFT initialization and execution
 */
static int fft_test(void)
{
    arm_status status;

    /* Initialize RFFT instance */
    status = arm_rfft_fast_init_f32(&fft_instance, FFT_SIZE);
    if (status != ARM_MATH_SUCCESS)
    {
        LOG_E("CMSIS-DSP FFT init failed: %d", status);
        return -RT_ERROR;
    }

    /* Generate a simple test signal (sine wave) */
    for (int i = 0; i < FFT_SIZE; i++)
    {
        fft_input[i] = 10.0f * arm_sin_f32(2.0f * PI * 50.0f * i / FFT_SIZE);
    }

    /* Execute RFFT */
    arm_rfft_fast_f32(&fft_instance, fft_input, fft_output, 0);

    /* Calculate magnitude */
    float32_t max_magnitude = 0.0f;
    for (int i = 0; i < FFT_SIZE / 2; i++)
    {
        float32_t real = fft_output[2 * i];
        float32_t imag = fft_output[2 * i + 1];
        float32_t mag;
        arm_sqrt_f32(real * real + imag * imag, &mag);
        if (mag > max_magnitude)
        {
            max_magnitude = mag;
        }
    }

    LOG_I("CMSIS-DSP FFT test PASSED");
    LOG_I("FFT_SIZE=%d, max_magnitude=%.2f", FFT_SIZE, max_magnitude);

    return RT_EOK;
}

#ifdef RT_USING_FINSH
#include <finsh.h>
MSH_CMD_EXPORT(fft_test, CMSIS-DSP FFT function test);
#endif
