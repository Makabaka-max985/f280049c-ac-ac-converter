/**
 * @file           ctrl.c
 * @brief          逆变频率设定、相位步进和调压斜坡
 */
#include "ctrl.h"
#include <math.h>

#if !defined(__TI_COMPILER_VERSION__) || !defined(__TMS320C28XX_TMU__)
#define __divf32(a, b) ((a) / (b))
#endif

#define CTRL_TWO_PI                 (6.28318530718f)
#define CTRL_LINE_TO_PHASE_PEAK     (0.81649658f) /* sqrt(2/3) */
#define CTRL_FREQ_STEP_HZ            (0.025f)      /* 每1 ms步进，25 Hz/s */

volatile float g_ctrl_frequency_hz;
volatile float g_ctrl_line_voltage_v;

static float Ctrl_Quantize(float value, float min, float max)
{
    if (value <= min) return min;
    if (value >= max) return max;
    return __divf32((float)(uint16_t)(value * 10.0f + 0.5f), 10.0f);
}

static void Ctrl_SetFrequency(Ctrl_t *ctrl, float frequency_hz)
{
    ctrl->frequency_hz = frequency_hz;
    ctrl->omega_rad_s = CTRL_TWO_PI * frequency_hz;
    ctrl->phase_step_rad = ctrl->omega_rad_s * (1.0f / CTRL_SAMPLE_HZ);
}

static void Ctrl_StartRamp(Ctrl_t *ctrl)
{
    /* 调压从当前幅值起步，目标线电压有效值换算为相电压峰值。 */
    ctrl->ramp_start_v = ctrl->amplitude_v;
    ctrl->ramp_target_v = ctrl->line_voltage_v * CTRL_LINE_TO_PHASE_PEAK;
    ctrl->ramp_step_v = (ctrl->ramp_target_v - ctrl->ramp_start_v) * ctrl->ramp_inv_frames;
    ctrl->ramp_count = (ctrl->ramp_target_v == ctrl->ramp_start_v) ? ctrl->ramp_frames : 0UL;
}

/**
 * @brief          初始化逆变调频调压参数和软启动斜坡
 * @param[out]     ctrl 调频调压状态
 * @param[in]      line_voltage_v 初始线电压有效值，单位V
 * @param[in]      frequency_hz 初始输出频率，单位Hz
 * @param[in]      softstart_s 软启动和调压斜坡时长，单位s
 * @retval         none 无返回值。
 *
 * @note           初始参数由Inverter_Init校验，须在开启ADC中断前调用。
 */
void Ctrl_Init(Ctrl_t *ctrl, float line_voltage_v, float frequency_hz, float softstart_s)
{
    const float frames = softstart_s * CTRL_SAMPLE_HZ;

    ctrl->ramp_frames = (uint32_t)frames;
    if ((float)ctrl->ramp_frames < frames) ctrl->ramp_frames++;
    ctrl->ramp_inv_frames = __divf32(1.0f, (float)ctrl->ramp_frames);
    ctrl->line_voltage_v = Ctrl_Quantize(line_voltage_v, CTRL_VLINE_MIN_V, CTRL_VLINE_MAX_V);
    ctrl->frequency_target_hz = Ctrl_Quantize(frequency_hz, CTRL_FREQ_MIN_HZ, CTRL_FREQ_MAX_HZ);
    Ctrl_SetFrequency(ctrl, ctrl->frequency_target_hz);
    g_ctrl_line_voltage_v = ctrl->line_voltage_v;
    g_ctrl_frequency_hz = ctrl->frequency_hz;
    Ctrl_Reset(ctrl);
}

/**
 * @brief          清零相位和幅值，重新建立启动斜坡
 * @param[in,out]  ctrl 已初始化的调频调压状态
 * @retval         none 无返回值。
 *
 * @note           斜坡从零开始，终点取当前线电压设定。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Ctrl_Reset, ".TI.ramfunc")
#endif
void Ctrl_Reset(Ctrl_t *ctrl)
{
    ctrl->phase_rad = 0.0f;
    ctrl->amplitude_v = 0.0f;
    Ctrl_StartRamp(ctrl);
}

/**
 * @brief          提交下一档预设频率，按30、50、60 Hz循环
 * @param[in]      ctrl 已初始化的调频调压状态
 * @retval         none 无返回值。
 *
 * @note           以当前频率目标为基准，由1 ms调参任务应用。
 */
void Ctrl_SelectNextFrequency(const Ctrl_t *ctrl)
{
    const float target_hz = ctrl->frequency_target_hz;

    if (target_hz < 30.0f || target_hz >= 60.0f) g_ctrl_frequency_hz = 30.0f;
    else if (target_hz < 50.0f) g_ctrl_frequency_hz = 50.0f;
    else g_ctrl_frequency_hz = 60.0f;
}

/**
 * @brief          读取并应用调试器写入的频率和线电压目标
 * @param[in,out]  ctrl 已初始化的调频调压状态
 * @param[in]      running 逆变正在预装或运行时为true，频率按斜率过渡
 * @retval         none 无返回值。
 *
 * @note           每1 ms由ADC中断调用。频率限制在20.0～100.0 Hz，
 *                 线电压有效值限制在0.0～36.0 V，均舍入至一位小数。
 *                 在线改频保持相位连续，停机时直接采用目标频率。
 *                 改压从当前幅值起步，非有限输入沿用上次有效目标。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Ctrl_UpdateSetpoints, ".TI.ramfunc")
#endif
void Ctrl_UpdateSetpoints(Ctrl_t *ctrl, bool running)
{
    const float requested_hz = g_ctrl_frequency_hz;
    float frequency_hz;
    float line_voltage_v = g_ctrl_line_voltage_v;

    if ((requested_hz != ctrl->frequency_target_hz) && isfinite(requested_hz))
        ctrl->frequency_target_hz = Ctrl_Quantize(requested_hz, CTRL_FREQ_MIN_HZ, CTRL_FREQ_MAX_HZ);

    frequency_hz = ctrl->frequency_target_hz;
    if (frequency_hz != ctrl->frequency_hz)
    {
        if (running)
        {
            const float max_hz = ctrl->frequency_hz + CTRL_FREQ_STEP_HZ;
            const float min_hz = ctrl->frequency_hz - CTRL_FREQ_STEP_HZ;
            if (frequency_hz > max_hz) frequency_hz = max_hz;
            if (frequency_hz < min_hz) frequency_hz = min_hz;
        }
        Ctrl_SetFrequency(ctrl, frequency_hz);
    }
    if ((line_voltage_v != ctrl->line_voltage_v) && isfinite(line_voltage_v))
    {
        line_voltage_v = Ctrl_Quantize(line_voltage_v, CTRL_VLINE_MIN_V, CTRL_VLINE_MAX_V);
        if (line_voltage_v != ctrl->line_voltage_v)
        {
            ctrl->line_voltage_v = line_voltage_v;
            Ctrl_StartRamp(ctrl);
        }
    }
}

/**
 * @brief          按有效设定推进输出相位和幅值斜坡
 * @param[in,out]  ctrl 已初始化的调频调压状态
 * @retval         none 无返回值。
 *
 * @note           由ADC快速环每25 us调用，幅值为斜坡当前的相电压峰值。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Ctrl_Step, ".TI.ramfunc")
#endif
void Ctrl_Step(Ctrl_t *ctrl)
{
    ctrl->phase_rad += ctrl->phase_step_rad;
    if (ctrl->phase_rad >= CTRL_TWO_PI) ctrl->phase_rad -= CTRL_TWO_PI;

    if (ctrl->ramp_count < ctrl->ramp_frames)
    {
        /* 按帧数插值，末帧直接取目标值。 */
        ctrl->ramp_count++;
        ctrl->amplitude_v = (ctrl->ramp_count == ctrl->ramp_frames) ? ctrl->ramp_target_v :
            ctrl->ramp_start_v + (float)ctrl->ramp_count * ctrl->ramp_step_v;
    }
}
