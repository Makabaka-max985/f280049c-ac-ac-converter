/**
  ******************************************************************************
  * @file    pfc.c
  * @brief   单相全桥PFC控制：SOGI锁相、母线电压PI外环与QPR电流内环
  ******************************************************************************
  */

#include "pfc.h"
#include "pfc_adc.h"
#include "driverlib.h"
#include "board.h"
#include "device.h"
#include "app_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* 快速路径显式使用TMU除法/开方；保留PR浮点表达式顺序。
 * F280049C使用TMU0指令。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(__TMS320C28XX_TMU__)
#define sqrtf(x) __sqrtf(x)
#else
#define __divf32(a, b) ((a) / (b))
#endif

#define PFC_EPWM_A                   myEPWM3_BASE
#define PFC_EPWM_B                   myEPWM4_BASE

/** @brief SOGI正交信号发生器及PLL相位跟踪、频率和锁定判定状态。 */
typedef struct
{
    float sample_period_s;
    float nominal_omega;

    float b0;
    float a1;
    float a2;

    float qb0;
    float qb1;
    float qb2;

    float input[3]; /* 下标0/1/2分别为当前值、前一拍和前两拍 */
    float alpha[3];
    float beta[3];

    float sine; /* 电流参考使用的单位幅值同步正弦 */
    float cosine;

    float frequency_hz;
    float integral;
    float phase_error;

    uint16_t lock_count;
    uint16_t unlock_count;
    uint16_t locked;
} SimplePll_t;

#define PLL_PI                      (3.14159265358979323846f)
#define PLL_SOGI_K                  (0.50f)
#define PLL_BANDWIDTH_HZ            (5.00f)
#define PLL_DAMPING                 (0.707f)

#define PLL_MIN_FREQUENCY_HZ        (45.00f)
#define PLL_MAX_FREQUENCY_HZ        (55.00f)
#define PLL_LOCK_MIN_HZ             (49.00f)
#define PLL_LOCK_MAX_HZ             (51.00f)

#define PLL_LOCK_ERROR              (0.05f)
#define PLL_UNLOCK_ERROR            (0.15f)
#define PLL_LOCK_SAMPLES            (4000U)
#define PLL_UNLOCK_SAMPLES          (1000U)

/**
 * @brief          将PLL及PFC控制量限制在指定闭区间内
 * @param[in]      x 待限幅数值
 * @param[in]      min 下限，必须小于或等于max
 * @param[in]      max 上限
 * @return         限幅后的数值。
 */
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(PFC_Clamp)
#endif
static inline float PFC_Clamp(float x, float min, float max)
{
    if (x > max) return max;
    if (x < min) return min;
    return x;
}

/**
 * @brief          清空SOGI历史量、PLL积分量和锁定判定状态
 * @param[in,out]  pll 已配置系数的PLL实例指针，不得为NULL
 * @retval         none 无返回值。
 *
 * @note           保留离散系数与采样周期；初始相位和频率采用diansai26A的初值。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(SimplePll_Reset, ".TI.ramfunc")
#endif
static void SimplePll_Reset(SimplePll_t *pll)
{
    uint16_t i;

    for (i = 0U; i < 3U; i++)
    {
        pll->input[i] = 0.0f;
        pll->alpha[i] = 0.0f;
        pll->beta[i] = 0.0f;
    }

    pll->sine = 0.0f;
    pll->cosine = 1.0f;
    pll->frequency_hz = pll->nominal_omega * (1.0f / (2.0f * PLL_PI));
    pll->integral = 0.0f;
    pll->phase_error = 0.0f;
    pll->lock_count = 0U;
    pll->unlock_count = 0U;
    pll->locked = 0U;
}

/**
 * @brief          计算SOGI双线性离散系数并初始化单相锁相环
 * @param[out]     pll PLL实例指针，不得为NULL
 * @param[in]      sample_frequency_hz 采样频率，单位Hz，必须为正值
 * @param[in]      nominal_frequency_hz 电网标称频率，单位Hz，必须为正值
 * @retval         none 无返回值。
 *
 * @note           本工程以20 kHz采样、50 Hz电网频率初始化，系数仅在初始化时计算。
 */
static void SimplePll_Init(SimplePll_t *pll,
                    float sample_frequency_hz,
                    float nominal_frequency_hz)
{
    float x;
    float y;
    float inverse_denominator;

    pll->sample_period_s = 1.0f / sample_frequency_hz;
    pll->nominal_omega = 2.0f * PLL_PI * nominal_frequency_hz;

    // SOGI 双线性离散化系数，只在初始化时计算一次。
    x = 2.0f * PLL_SOGI_K *
        pll->nominal_omega * pll->sample_period_s;
    y = pll->nominal_omega * pll->sample_period_s *
        pll->nominal_omega * pll->sample_period_s;
    inverse_denominator = 1.0f / (x + y + 4.0f);

    pll->b0 = x * inverse_denominator;
    pll->a1 = 2.0f * (4.0f - y) * inverse_denominator;
    pll->a2 = (x - y - 4.0f) * inverse_denominator;
    pll->qb0 = 0.5f * y * inverse_denominator;
    pll->qb1 = 2.0f * pll->qb0;
    pll->qb2 = pll->qb0;

    SimplePll_Reset(pll);
}

/**
 * @brief          执行一次SOGI正交分解、相位跟踪及锁定判定
 * @param[in,out]  pll 已初始化的PLL实例指针，不得为NULL
 * @param[in]      normalized_input 按交流电压峰值基准归一化的瞬时电压，必须为有限值
 * @retval         none 无返回值。
 *
 * @note           以20 kHz调用。输入限于±1.5，估计频率限于45～55 Hz。
 *                 锁定要求相位误差和49～51 Hz条件连续满足200 ms，失锁判据需持续50 ms。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(SimplePll_Run, ".TI.ramfunc")
#endif
static void SimplePll_Run(SimplePll_t *pll, float normalized_input)
{
    const float loop_omega = 2.0f * PLL_PI * PLL_BANDWIDTH_HZ;
    const float kp = 2.0f * PLL_DAMPING * loop_omega;
    const float ki = loop_omega * loop_omega;
    const float min_omega = 2.0f * PLL_PI * PLL_MIN_FREQUENCY_HZ;
    const float max_omega = 2.0f * PLL_PI * PLL_MAX_FREQUENCY_HZ;

    float omega;
    float delta;
    float sin_delta;
    float cos_delta;
    float sine_next;
    float cosine_next;
    float normalize;

    // 1. SOGI 生成与电网电压正交的 alpha/beta 分量。
    pll->input[0] = PFC_Clamp(normalized_input, -1.50f, 1.50f);
    pll->alpha[0] = pll->b0 * (pll->input[0] - pll->input[2]) +
                    pll->a1 * pll->alpha[1] +
                    pll->a2 * pll->alpha[2];
    pll->beta[0] = pll->qb0 * pll->input[0] +
                   pll->qb1 * pll->input[1] +
                   pll->qb2 * pll->input[2] +
                   pll->a1 * pll->beta[1] +
                   pll->a2 * pll->beta[2];

    // 2. 正交坐标相位检测器与 PI 环路滤波器。
    pll->phase_error = pll->cosine * pll->alpha[0] +
                       pll->sine * pll->beta[0];
    pll->integral += ki * pll->phase_error * pll->sample_period_s;
    pll->integral = PFC_Clamp(pll->integral,
                              min_omega - pll->nominal_omega,
                              max_omega - pll->nominal_omega);

    omega = pll->nominal_omega +
            kp * pll->phase_error +
            pll->integral;
    omega = PFC_Clamp(omega, min_omega, max_omega);
    pll->frequency_hz = __divf32(omega, 2.0f * PLL_PI);

    // 3. 用小角度近似递推正余弦并归一化，避免快速环调用sinf/cosf及长期幅值漂移。
    delta = omega * pll->sample_period_s;
    sin_delta = delta - __divf32(delta * delta * delta, 6.0f);
    cos_delta = 1.0f - 0.5f * delta * delta;
    sine_next = pll->sine * cos_delta + pll->cosine * sin_delta;
    cosine_next = pll->cosine * cos_delta - pll->sine * sin_delta;
    normalize = 1.5f -
                0.5f * (sine_next * sine_next + cosine_next * cosine_next);
    pll->sine = sine_next * normalize;
    pll->cosine = cosine_next * normalize;

    // 锁定与失锁均需连续满足条件，避免单点噪声切换状态。
    if (pll->locked == 0U)
    {
        if ((fabsf(pll->phase_error) < PLL_LOCK_ERROR) &&
            (pll->frequency_hz >= PLL_LOCK_MIN_HZ) &&
            (pll->frequency_hz <= PLL_LOCK_MAX_HZ))
        {
            if (pll->lock_count < PLL_LOCK_SAMPLES)
            {
                pll->lock_count++;
            }
        }
        else
        {
            pll->lock_count = 0U;
        }

        if (pll->lock_count >= PLL_LOCK_SAMPLES)
        {
            pll->locked = 1U;
            pll->unlock_count = 0U;
        }
    }
    else
    {
        if ((fabsf(pll->phase_error) > PLL_UNLOCK_ERROR) ||
            (pll->frequency_hz < PLL_MIN_FREQUENCY_HZ) ||
            (pll->frequency_hz > PLL_MAX_FREQUENCY_HZ))
        {
            if (pll->unlock_count < PLL_UNLOCK_SAMPLES)
            {
                pll->unlock_count++;
            }
        }
        else
        {
            pll->unlock_count = 0U;
        }

        if (pll->unlock_count >= PLL_UNLOCK_SAMPLES)
        {
            pll->locked = 0U;
            pll->lock_count = 0U;
            pll->unlock_count = 0U;
        }
    }

    pll->input[2] = pll->input[1];
    pll->input[1] = pll->input[0];
    pll->alpha[2] = pll->alpha[1];
    pll->alpha[1] = pll->alpha[0];
    pll->beta[2] = pll->beta[1];
    pll->beta[1] = pll->beta[0];
}

#define PFC_TWO_PI                  (6.28318530717958647692f)

/* 控制周期：快速环20 kHz，标称电网50 Hz。 */
#define PFC_CONTROL_HZ              PFC_ADC_SAMPLE_HZ
#define PFC_TS                      (1.0f / PFC_CONTROL_HZ)
#define PFC_LINE_HZ                 (50.0f)
#define PFC_SQRT2                   (1.41421356f)

/* PWM：ePWM3/4，两桥臂；上下管由各模块死区生成。 */
#define PFC_MOD_LIMIT               (0.97f)

/* 并网许可的输入有效值范围及PLL标幺基准。 */
#define PFC_VAC_RMS_MIN_V           (28.0f)
#define PFC_VAC_RMS_MAX_V           (43.0f)
#define PFC_VAC_PEAK_BASE_V         (50.9117f)

/* 母线电压外环：200点分频至100 Hz，PI输出为有功功率指令。 */
#define PFC_VDC_DEFAULT_V           (60.0f)
#define PFC_VDC_OVP_AVG_V           (85.0f)
#define PFC_VDC_OVP_INST_V          (95.0f)
#define PFC_VDC_DIV_MIN_V           (10.0f)
#define PFC_VLOOP_DIV               (200U)
#define PFC_VLOOP_HZ                (100.0f)
#define PFC_VLOOP_TS                (0.01f)
#define PFC_VDC_RAMP_VPS            (3.0f)
#define PFC_VPI_KP                  (4.0f)
#define PFC_VPI_KI                  (20.0f)
#define PFC_POWER_LIMIT_W           (150.0f)

/* 电流内环与过流保护：ADC饱和连续3帧判定，RMS按20 ms窗口判定。 */
#define PFC_CURRENT_MAX_RMS_A       (4.00f)
/* 电流参考上升斜率，下降时直接跟随受限目标。 */
#define PFC_CURRENT_RAMP_APS        (20.0f)
#define PFC_CURRENT_TRIP_RMS_A      (4.50f)
#define PFC_ADC_SATURATION_SAMPLES  (3U)
#define PFC_CURRENT_ADC_MAX         (4095U) /* 12位ADC满码 */

/*误差以0.1 A为基值，QPR输出为归一化调制度。 */
#define PFC_CURRENT_ERROR_BASE_A    (0.10f)
#define PFC_QPR_BW_HZ               (5.0f)
#define PFC_QPR_LIMIT               (0.08f)

/* 电流环默认值和上限使用VOFA刻度，换算后写入QPR系数。 */
#define PFC_IKP_DEFAULT             (20.0f)
#define PFC_IKR_DEFAULT             (90.0f)
#define PFC_IKP_MAX                 (24.0f)
#define PFC_IKR_MAX                 (240.0f)
#define PFC_QPR_VOFA_SCALE          (PFC_VDC_DEFAULT_V / PFC_CURRENT_ERROR_BASE_A)

/* 电网就绪判定：固定400点RMS窗口，连续3个合格窗口后允许启动。 */
#define PFC_LINE_SAMPLES            (400U)
#define PFC_READY_CYCLES            (3U)
#define PFC_PLL_LOST_SAMPLES        (1000U)

typedef struct
{
    float kp;
    float ki;
    float integral;
} PFC_PI_t;

/* PFC独立使用diansai26A的QPR递推，避免影响逆变现有PR控制器。 */
typedef struct
{
    float kp;
    float b0;
    float b2;
    float a1;
    float a2;
    float error_1;
    float error_2;
    float resonant_1;
    float resonant_2;
} QprController_t;

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(QprController_Reset, ".TI.ramfunc")
#endif
static void QprController_Reset(QprController_t *controller)
{
    controller->error_1 = 0.0f;
    controller->error_2 = 0.0f;
    controller->resonant_1 = 0.0f;
    controller->resonant_2 = 0.0f;
}

static float QprController_Init(QprController_t *controller,
                                float sample_frequency_hz,
                                float resonant_frequency_hz,
                                float resonant_bandwidth_hz,
                                float kp, float kr)
{
    float c = 2.0f * sample_frequency_hz;
    float w0 = PFC_TWO_PI * resonant_frequency_hz;
    float wc = PFC_TWO_PI * resonant_bandwidth_hz;
    float denominator = c * c + 2.0f * wc * c + w0 * w0;

    float unit_b0 = __divf32(2.0f * wc * c, denominator);

    controller->kp = kp;
    controller->b0 = kr * unit_b0;
    controller->b2 = -controller->b0;
    controller->a1 = __divf32(-2.0f * c * c + 2.0f * w0 * w0, denominator);
    controller->a2 = __divf32(c * c - 2.0f * wc * c + w0 * w0, denominator);
    QprController_Reset(controller);
    return unit_b0;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(QprController_Run, ".TI.ramfunc")
#endif
static float QprController_Run(QprController_t *controller, float error)
{
    float resonant = controller->b0 * error +
                     controller->b2 * controller->error_2 -
                     controller->a1 * controller->resonant_1 -
                     controller->a2 * controller->resonant_2;
    float output = controller->kp * error + resonant;

    controller->error_2 = controller->error_1;
    controller->error_1 = error;
    controller->resonant_2 = controller->resonant_1;
    controller->resonant_1 = resonant;
    return output;
}

typedef struct
{
    volatile PFC_State_t state;
    volatile PFC_Fault_t fault;
    uint16_t run_request;
    uint16_t start_pending; /* ePWM首组比较值装载确认 */
    uint16_t iac_saturation_count;
    uint16_t pll_lost_count;

    SimplePll_t pll;
    QprController_t qpr;
    float qpr_unit_b0;
    PFC_PI_t vpi;

    float vac_v;
    volatile float vac_rms_v;
    float iac_rms_a;
    volatile float vdc_v;
    float vdc_filtered_v;
    float vdc_control_v;

    float iref_a;
    float current_target_rms_a;

    float current_ref_rms_a;
    float vdc_ref_ramp_v;

    float vac2_sum;
    float iac2_sum;
    uint16_t line_count;

    float vdc_sum;
    uint16_t vdc_count;

    uint16_t ready_count;
    uint16_t ac_ready;
} PFC_Context_t;

/* ADC中断串行维护控制上下文；后台通过PFC_GetStatus读取一致性快照。 */
static PFC_Context_t g_pfc;
static uint16_t g_pfc_output_permit = 0U; /* 初始化时保存的硬件输出许可 */

/* 后台先写数值再发布索引；中断读取完成后释放。 */
static volatile float s_tune_value;
static volatile PFC_TuneParam_t s_tune_param = PFC_TUNE_COUNT;

bool PFC_QueueTune(PFC_TuneParam_t param, float value)
{
    static const float max_value[PFC_TUNE_COUNT] =
    {
        PFC_IKP_MAX, PFC_IKR_MAX,
        2.0f * PFC_VPI_KP, 2.0f * PFC_VPI_KI
    };

    if (((uint16_t)param >= (uint16_t)PFC_TUNE_COUNT) ||
        (s_tune_param != PFC_TUNE_COUNT) || (g_pfc.fault != PFC_FAULT_NONE) ||
        !isfinite(value) || (value < 0.0f) || (value > max_value[param])) return false;

    s_tune_value = value;
    s_tune_param = param;
    return true;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_ApplyTune, ".TI.ramfunc")
#endif
static void PFC_ApplyTune(void)
{
    const float value = s_tune_value;

    if (g_pfc.fault == PFC_FAULT_NONE)
    {
        /* 固定频率和带宽，保留PI积分；改变Kr时保留有增益的谐振历史。 */
        switch (s_tune_param)
        {
            case PFC_TUNE_IKP:
                g_pfc.qpr.kp = value * (1.0f / PFC_QPR_VOFA_SCALE);
                break;
            case PFC_TUNE_IKR:
                g_pfc.qpr.b0 = value * (1.0f / PFC_QPR_VOFA_SCALE) * g_pfc.qpr_unit_b0;
                g_pfc.qpr.b2 = -g_pfc.qpr.b0;
                if (value == 0.0f) QprController_Reset(&g_pfc.qpr);
                break;
            case PFC_TUNE_VKP: g_pfc.vpi.kp = value; break;
            case PFC_TUNE_VKI: g_pfc.vpi.ki = value; break;
            default: break;
        }
    }
    s_tune_param = PFC_TUNE_COUNT;
}

/**
 * @brief          触发PFC两桥臂Trip封锁
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           使用ePWM3/ePWM4的一次性OST事件，板级TZA/TZB须配置为安全关断电平。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_PowerOff, ".TI.ramfunc")
#endif
static void PFC_PowerOff(void)
{
    const uint16_t mid = EPWM_getTimeBasePeriod(PFC_EPWM_A) / 2U;

    g_pfc.start_pending = 0U;
    g_pfc.iac_saturation_count = 0U;
    EPWM_forceTripZoneEvent(PFC_EPWM_A, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(PFC_EPWM_B, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_setCounterCompareValue(PFC_EPWM_A, EPWM_COUNTER_COMPARE_A, mid);
    EPWM_setCounterCompareValue(PFC_EPWM_B, EPWM_COUNTER_COMPARE_A, mid);
}

/**
 * @brief          将双极性调制度换算为全桥两桥臂CMPA比较值
 * @param[in]      m 与Vac同方向定义的桥侧归一化电压，正常范围为±PFC_MOD_LIMIT
 * @retval         none 无返回值。
 *
 * @note           先限制到±0.97，再将控制方向映射到ePWM3/4。比较值限制在[1, TBPRD-1]。
 *                 NaN/Inf触发数值故障；时基同步、死区及互补输出由板级配置提供。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_SetModulation, ".TI.ramfunc")
#endif
static void PFC_SetModulation(float m)
{
    uint16_t period = EPWM_getTimeBasePeriod(PFC_EPWM_A);
    uint16_t a;
    uint16_t b;

    // NaN/Inf不能进入浮点转整数和比较寄存器。
    if (!isfinite(m))
    {
        PFC_Trip(PFC_FAULT_NUMERIC);
        return;
    }
    m = PFC_Clamp(m, -PFC_MOD_LIMIT, PFC_MOD_LIMIT);
    // Vac为AC_P_FILT减AC_N，正调制度应使PAH（ePWM3A）占空比高于PBH（ePWM4A）。
    a = (uint16_t)((0.5f + 0.5f * m) * (float)period);
    b = (uint16_t)((0.5f - 0.5f * m) * (float)period);
    EPWM_setCounterCompareValue(PFC_EPWM_A, EPWM_COUNTER_COMPARE_A, a);
    EPWM_setCounterCompareValue(PFC_EPWM_B, EPWM_COUNTER_COMPARE_A, b);
}

/**
 * @brief          持续统计交流电压电流有效值，供OLED和PFC控制读取
 * @param[in]      vac 当前交流瞬时电压，单位V
 * @param[in]      iac 当前交流瞬时电流，单位A
 * @retval         0U 统计窗口尚未完成。
 * @retval         1U 已完成本窗口的有效值更新。
 *
 * @note           每400次20 kHz调用更新一次，对应固定20 ms窗口，不随PLL频率自适应。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_UpdateMeter, ".TI.ramfunc")
#endif
static uint16_t PFC_UpdateMeter(float vac, float iac)
{
    g_pfc.vac2_sum += vac * vac;
    g_pfc.iac2_sum += iac * iac;

    if (++g_pfc.line_count < PFC_LINE_SAMPLES)
    {
        return 0U;
    }

    g_pfc.vac_rms_v = sqrtf(__divf32(g_pfc.vac2_sum, (float)PFC_LINE_SAMPLES));
    g_pfc.iac_rms_a = sqrtf(__divf32(g_pfc.iac2_sum, (float)PFC_LINE_SAMPLES));

    g_pfc.vac2_sum = 0.0f;
    g_pfc.iac2_sum = 0.0f;
    g_pfc.line_count = 0U;
    return 1U;
}

/* 电压在28～43 V且PLL已锁定，连续三个窗口满足才允许就绪。 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_UpdateAcReady, ".TI.ramfunc")
#endif
static void PFC_UpdateAcReady(void)
{
    if ((g_pfc.vac_rms_v >= PFC_VAC_RMS_MIN_V) &&
        (g_pfc.vac_rms_v <= PFC_VAC_RMS_MAX_V) &&
        (g_pfc.pll.locked != 0U))
    {
        if (g_pfc.ready_count < PFC_READY_CYCLES) g_pfc.ready_count++;
    }
    else
    {
        g_pfc.ready_count = 0U;
    }

    g_pfc.ac_ready = (g_pfc.ready_count >= PFC_READY_CYCLES) ? 1U : 0U;
}

/**
 * @brief          计算母线电压的10 ms分块平均值
 * @param[in]      vdc 本次母线瞬时电压，单位V
 * @retval         0U 未累计满200个样本。
 * @retval         1U 已更新平均母线电压。
 *
 * @note           RUN时以20 kHz采样，每200点产生一次10 ms平均值。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_UpdateBusAverage, ".TI.ramfunc")
#endif
static uint16_t PFC_UpdateBusAverage(float vdc)
{
    g_pfc.vdc_sum += vdc;
    if (++g_pfc.vdc_count < PFC_VLOOP_DIV) return 0U;

    g_pfc.vdc_control_v = __divf32(g_pfc.vdc_sum, (float)PFC_VLOOP_DIV);
    g_pfc.vdc_sum = 0.0f;
    g_pfc.vdc_count = 0U;
    return 1U;
}

/**
 * @brief          更新电压外环的功率和电流有效值目标
 *
 * @note           由10 ms母线平均值触发，母线参考以3 V/s向目标变化。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_UpdateVoltageLoop, ".TI.ramfunc")
#endif
static void PFC_UpdateVoltageLoop(void)
{
    float ramp_step;
    float vac_rms;
    float power_limit;
    float power_command_w;
    float error;
    float unsat;

    ramp_step = PFC_VDC_RAMP_VPS / PFC_VLOOP_HZ;

    if (g_pfc.vdc_ref_ramp_v < PFC_VDC_DEFAULT_V)
    {
        g_pfc.vdc_ref_ramp_v += ramp_step;
        if (g_pfc.vdc_ref_ramp_v > PFC_VDC_DEFAULT_V)
            g_pfc.vdc_ref_ramp_v = PFC_VDC_DEFAULT_V;
    }
    else if (g_pfc.vdc_ref_ramp_v > PFC_VDC_DEFAULT_V)
    {
        g_pfc.vdc_ref_ramp_v -= ramp_step;
        if (g_pfc.vdc_ref_ramp_v < PFC_VDC_DEFAULT_V)
            g_pfc.vdc_ref_ramp_v = PFC_VDC_DEFAULT_V;
    }

    vac_rms = (g_pfc.vac_rms_v > PFC_VAC_RMS_MIN_V) ?
              g_pfc.vac_rms_v : PFC_VAC_RMS_MIN_V;

    power_limit = vac_rms * PFC_CURRENT_MAX_RMS_A;
    if (power_limit > PFC_POWER_LIMIT_W) power_limit = PFC_POWER_LIMIT_W;

    // PI饱和时只允许能使功率指令回到输出范围的积分。
    error = g_pfc.vdc_ref_ramp_v - g_pfc.vdc_control_v;
    unsat = g_pfc.vpi.kp * error + g_pfc.vpi.integral;
    if (((unsat > 0.0f) && (unsat < power_limit)) ||
        ((unsat >= power_limit) && (error < 0.0f)) ||
        ((unsat <= 0.0f) && (error > 0.0f)))
    {
        g_pfc.vpi.integral += g_pfc.vpi.ki * error * PFC_VLOOP_TS;
        g_pfc.vpi.integral = PFC_Clamp(g_pfc.vpi.integral, -power_limit, power_limit);
    }
    power_command_w =
        PFC_Clamp(g_pfc.vpi.kp * error + g_pfc.vpi.integral, 0.0f, power_limit);

    g_pfc.current_target_rms_a = __divf32(power_command_w, vac_rms);
}

/**
 * @brief          清空QPR和PI状态并归零电流参考
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           保留PLL状态、采样统计及控制器系数；用于运行切换和故障处理。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_ResetCurrentControl, ".TI.ramfunc")
#endif
static void PFC_ResetCurrentControl(void)
{
    QprController_Reset(&g_pfc.qpr);
    g_pfc.vpi.integral = 0.0f;
    g_pfc.iref_a = 0.0f;
    g_pfc.current_target_rms_a = 0.0f;
    g_pfc.current_ref_rms_a = 0.0f;
}

/**
 * @brief          复位PLL、控制器、电压平均及电网就绪统计
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           以当前母线测量值初始化外环反馈与参考斜坡，重新累计交流有效值。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_ResetControl, ".TI.ramfunc")
#endif
static void PFC_ResetControl(void)
{
    SimplePll_Reset(&g_pfc.pll);
    PFC_ResetCurrentControl();

    g_pfc.vac_rms_v = 0.0f;
    g_pfc.iac_rms_a = 0.0f;
    g_pfc.vac2_sum = 0.0f;
    g_pfc.iac2_sum = 0.0f;
    g_pfc.line_count = 0U;
    g_pfc.pll_lost_count = 0U;

    g_pfc.vdc_sum = 0.0f;
    g_pfc.vdc_count = 0U;
    g_pfc.vdc_control_v = g_pfc.vdc_v;
    g_pfc.vdc_ref_ramp_v = g_pfc.vdc_v;

    g_pfc.ready_count = 0U;
    g_pfc.ac_ready = 0U;
}

/**
 * @brief          初始化PFC使能引脚、锁相环及双环控制器
 * @param[in]      output_permit 硬件输出许可：0仅允许观察，非0允许后续进入RUN
 * @retval         none 无返回值。
 *
 * @note           调用前须完成板级ePWM初始化；输出许可由工作模式和输出开关决定。
 *                 本函数保存许可但不启动输出；初始化结束为STOP且两桥臂保持Trip封锁。
 */
void PFC_Init(uint16_t output_permit)
{
    g_pfc_output_permit = output_permit;
    memset(&g_pfc, 0, sizeof(g_pfc));
    PFC_ADC_Init();
    s_tune_param = PFC_TUNE_COUNT;

    g_pfc.state = PFC_STATE_STOP;
    g_pfc.fault = PFC_FAULT_NONE;

    SimplePll_Init(&g_pfc.pll, PFC_CONTROL_HZ, PFC_LINE_HZ);
    g_pfc.qpr_unit_b0 = QprController_Init(&g_pfc.qpr,
                                          PFC_CONTROL_HZ,
                                          PFC_LINE_HZ,
                                          PFC_QPR_BW_HZ,
                                          PFC_IKP_DEFAULT * (1.0f / PFC_QPR_VOFA_SCALE),
                                          PFC_IKR_DEFAULT * (1.0f / PFC_QPR_VOFA_SCALE));
    g_pfc.vpi.kp = PFC_VPI_KP;
    g_pfc.vpi.ki = PFC_VPI_KI;
    PFC_PowerOff();
}

/** @brief 参考diansai26A，READY时复位双环并预装Vac/Vdc前馈。 */
static void PFC_EnterRun(void)
{
    float vdc_ff;

    if ((g_pfc.state != PFC_STATE_READY) ||
        (g_pfc.ac_ready == 0U) ||
        (g_pfc.pll.locked == 0U) ||
        (g_pfc.run_request == 0U) ||
        (g_pfc_output_permit == 0U) ||
        (g_pfc.start_pending != 0U)) return;

    PFC_ResetCurrentControl();
    g_pfc.vdc_sum = 0.0f;
    g_pfc.vdc_count = 0U;
    g_pfc.vdc_control_v = g_pfc.vdc_v;
    g_pfc.vdc_ref_ramp_v = g_pfc.vdc_v;
    g_pfc.pll_lost_count = 0U;

    vdc_ff = (g_pfc.vdc_v > PFC_VDC_DIV_MIN_V) ?
             g_pfc.vdc_v : PFC_VDC_DIV_MIN_V;

    // C2000比较值为影子装载，先预装参考工程的纯前馈再确认放行。
    PFC_SetModulation(__divf32(g_pfc.vac_v, vdc_ff));
    if (g_pfc.fault == PFC_FAULT_NONE) g_pfc.start_pending = 1U;
}

/** @brief 每1 ms推进参考工程的STOP/SYNC/READY/RUN/FAULT状态机。 */
void PFC_Process(void)
{
    switch (g_pfc.state)
    {
        case PFC_STATE_STOP:
        case PFC_STATE_FAULT:
        case PFC_STATE_RUN:
            return;

        case PFC_STATE_SYNC:
            if (g_pfc.ac_ready != 0U) g_pfc.state = PFC_STATE_READY;
            return;

        case PFC_STATE_READY:
            if (g_pfc.ac_ready == 0U)
            {
                PFC_PowerOff();
                g_pfc.state = PFC_STATE_SYNC;
            }
            else PFC_EnterRun();
            return;

        default:
            PFC_Trip(PFC_FAULT_INTERNAL);
            return;
    }
}

/**
 * @brief          处理PFC一帧采样并执行PLL、保护及电压电流双环控制
 * @param[in]      vac_raw 交流电压原始码值：ADCA SOC0，ADCIN A8
 * @param[in]      iac_raw 交流电流原始码值：ADCA SOC1，ADCIN A6
 * @param[in]      vdc_raw 母线电压原始码值：ADCB SOC1，ADCIN B3
 * @retval         none 无返回值。
 *
 * @note           由ADC中断二分频至20 kHz调用，三路输入均为12位ADC码值。
 *                 RUN时检查RMS过流及平均过压，启动和运行时检查ADC饱和。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_FastLoop, ".TI.ramfunc")
#endif
void PFC_FastLoop(uint16_t vac_raw,
                  uint16_t iac_raw,
                  uint16_t vdc_raw)
{
    const PFC_ADC_Measurement_t *sample;
    PFC_State_t state;
    float vac;
    float iac;
    float vdc;
    float iref;
    float current_ctrl;
    float vdc_divisor_v;
    uint16_t meter_ready;
    uint16_t vdc_average_ready = 0U;

    // 参考工程控制使用未滤波母线值；保留本板滤波测量供显示及其他模块使用。
    sample = PFC_ADC_Process(vac_raw, iac_raw, vdc_raw);
    vac = sample->vac_v;
    iac = sample->iac_a;
    vdc = (sample->bus_voltage_unfiltered_v > 0.0f) ? sample->bus_voltage_unfiltered_v : 0.0f;

    g_pfc.vac_v = vac;
    g_pfc.vdc_v = vdc;
    g_pfc.vdc_filtered_v = (sample->bus_voltage_v > 0.0f) ? sample->bus_voltage_v : 0.0f;
    // 模式2按RUN期间的平均母线电压判定过压。
    if ((APP_POWER_MODE != 2U) && (sample->bus_voltage_unfiltered_v >= PFC_VDC_OVP_INST_V))
    {
        PFC_Trip(PFC_FAULT_VDC);
    }

    // 保留停机时的实时计量；参考工程先推进PLL，再判断电网有效值就绪。
    state = g_pfc.state;
    if ((state == PFC_STATE_SYNC) || (state == PFC_STATE_READY) ||
        (state == PFC_STATE_RUN))
        SimplePll_Run(&g_pfc.pll, __divf32(vac, PFC_VAC_PEAK_BASE_V));

    meter_ready = PFC_UpdateMeter(vac, iac);
    if (s_tune_param != PFC_TUNE_COUNT) PFC_ApplyTune();
    if ((state != PFC_STATE_SYNC) && (state != PFC_STATE_READY) &&
        (state != PFC_STATE_RUN)) return;
    if (meter_ready != 0U) PFC_UpdateAcReady();
    if ((state != PFC_STATE_RUN) && (g_pfc.start_pending == 0U)) return;

    // A6连续3帧达到ADC端点时锁存故障，避免使用削顶的电流反馈。
    if ((iac_raw == 0U) || (iac_raw >= PFC_CURRENT_ADC_MAX))
    {
        if (++g_pfc.iac_saturation_count >= PFC_ADC_SATURATION_SAMPLES)
        {
            PFC_Trip(PFC_FAULT_CURRENT);
            return;
        }
    }
    else
    {
        g_pfc.iac_saturation_count = 0U;
    }

    if ((state == PFC_STATE_RUN) && (meter_ready != 0U) &&
        (g_pfc.iac_rms_a >= PFC_CURRENT_TRIP_RMS_A))
    {
        PFC_Trip(PFC_FAULT_CURRENT);
        return;
    }

    // 模式2短时失锁仍处于RUN，母线过压检测继续按10 ms窗口运行。
    if ((APP_POWER_MODE == 2U) && (state == PFC_STATE_RUN))
    {
        vdc_average_ready = PFC_UpdateBusAverage(vdc);
        if ((vdc_average_ready != 0U) && (g_pfc.vdc_control_v >= PFC_VDC_OVP_AVG_V))
        {
            PFC_Trip(PFC_FAULT_VDC);
            return;
        }
    }

    // 参考工程：PLL持续失锁1000点才退回同步，失锁期间不更新调制度。
    if (g_pfc.pll.locked == 0U)
    {
        if ((state == PFC_STATE_RUN) && (++g_pfc.pll_lost_count < PFC_PLL_LOST_SAMPLES))
            return;
        PFC_PowerOff();
        PFC_ResetControl();
        g_pfc.state = (g_pfc.run_request != 0U) ? PFC_STATE_SYNC : PFC_STATE_STOP;
        return;
    }
    g_pfc.pll_lost_count = 0U;

    if ((g_pfc.vac_rms_v < PFC_VAC_RMS_MIN_V) ||
        (g_pfc.vac_rms_v > PFC_VAC_RMS_MAX_V))
    {
        PFC_PowerOff();
        PFC_ResetControl();
        g_pfc.state = (g_pfc.run_request != 0U) ? PFC_STATE_SYNC : PFC_STATE_STOP;
        return;
    }

    if (g_pfc.start_pending != 0U)
    {
        // 只确认ePWM两路首组比较值已装载，不等待交流过零。
        if (g_pfc.iac_saturation_count != 0U) return;
        if (EPWM_getCounterCompareShadowStatus(PFC_EPWM_A, EPWM_COUNTER_COMPARE_A) ||
            EPWM_getCounterCompareShadowStatus(PFC_EPWM_B, EPWM_COUNTER_COMPARE_A)) return;

        g_pfc.start_pending = 0U;
        g_pfc.state = PFC_STATE_RUN;
        EPWM_clearTripZoneFlag(PFC_EPWM_A, EPWM_TZ_FLAG_OST | EPWM_TZ_INTERRUPT);
        EPWM_clearTripZoneFlag(PFC_EPWM_B, EPWM_TZ_FLAG_OST | EPWM_TZ_INTERRUPT);
    }

    if ((APP_POWER_MODE != 2U) || (state != PFC_STATE_RUN))
        vdc_average_ready = PFC_UpdateBusAverage(vdc);

    if (vdc_average_ready != 0U)
    {
        PFC_UpdateVoltageLoop();
        if ((APP_POWER_MODE != 2U) && (g_pfc.vdc_control_v >= PFC_VDC_OVP_AVG_V))
        {
            PFC_Trip(PFC_FAULT_VDC);
            return;
        }
    }

    // 电流有效值参考限制上升速率，目标下降时直接跟随。
    if (g_pfc.current_ref_rms_a < g_pfc.current_target_rms_a)
    {
        g_pfc.current_ref_rms_a += PFC_CURRENT_RAMP_APS * PFC_TS;
        if (g_pfc.current_ref_rms_a > g_pfc.current_target_rms_a)
        {
            g_pfc.current_ref_rms_a = g_pfc.current_target_rms_a;
        }
    }
    else
    {
        g_pfc.current_ref_rms_a = g_pfc.current_target_rms_a;
    }

    // 有效值参考乘sqrt(2)和PLL正弦，生成与电网同步的瞬时电流参考。
    iref = PFC_SQRT2 * g_pfc.current_ref_rms_a * g_pfc.pll.sine;
    g_pfc.iref_a = iref;

    // diansai26A：电流误差归一化，QPR输出限幅后直接从前馈调制度扣除。
    current_ctrl = QprController_Run(&g_pfc.qpr,
                                     __divf32(iref - iac, PFC_CURRENT_ERROR_BASE_A));
    current_ctrl = PFC_Clamp(current_ctrl, -PFC_QPR_LIMIT, PFC_QPR_LIMIT);
    vdc_divisor_v = (vdc > PFC_VDC_DIV_MIN_V) ? vdc : PFC_VDC_DIV_MIN_V;
    PFC_SetModulation(__divf32(vac, vdc_divisor_v) - current_ctrl);
}

/**
 * @brief          置位运行请求并从停止或故障状态重新进入同步
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           STOP/FAULT状态下清除故障并复位控制器，保持输出封锁，等待电网重新就绪。
 *                 由ADC中断命令处理路径调用；再次请求启动前应排除原故障原因。
 */
void PFC_Start(void)
{
    if ((g_pfc.state == PFC_STATE_STOP) || (g_pfc.state == PFC_STATE_FAULT))
        PFC_BeginSync();

    g_pfc.run_request = 1U;
}

/**
 * @brief          撤销运行请求、封锁输出并复位PFC控制状态
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           进入STOP并清除故障码；由ADC中断命令处理路径调用。
 */
void PFC_Stop(void)
{
    g_pfc.run_request = 0U;
    g_pfc.state = PFC_STATE_STOP;
    g_pfc.fault = PFC_FAULT_NONE;
    PFC_PowerOff();
    PFC_ResetControl();
}

void PFC_BeginSync(void)
{
    PFC_Stop();
    g_pfc.state = PFC_STATE_SYNC;
}

/**
 * @brief          记录PFC故障并立即封锁桥臂与驱动使能
 * @param[in]      fault 待记录的故障码，应为非PFC_FAULT_NONE的有效枚举值
 * @retval         none 无返回值。
 *
 * @note           撤销运行请求并清空电流控制状态，进入FAULT；由ADC中断控制或保护路径调用。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_Trip, ".TI.ramfunc")
#endif
void PFC_Trip(PFC_Fault_t fault)
{
    g_pfc.run_request = 0U;
    g_pfc.state = PFC_STATE_FAULT;
    g_pfc.fault = fault;
    PFC_PowerOff();

    PFC_ResetCurrentControl();
}

/**
 * @brief          读取PFC状态和主要测量值的一致性快照
 * @param[out]     status 接收状态的结构体指针；为NULL时直接返回
 * @retval         none 无返回值。
 *
 * @note           复制期间短暂关闭全局中断，并恢复调用前的中断使能状态，可由后台显示任务调用。
 */
void PFC_GetStatus(PFC_Status_t *status)
{
    bool irq_was_disabled;

    if (status == NULL) return;

    irq_was_disabled = Interrupt_disableGlobal();

    status->state = g_pfc.state;
    status->vac_rms_v = g_pfc.vac_rms_v;
    status->iac_rms_a = g_pfc.iac_rms_a;

    if (!irq_was_disabled) Interrupt_enableGlobal();
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_ReadInstantaneous, ".TI.ramfunc")
#endif
void PFC_ReadInstantaneous(PFC_Instantaneous_t *sample)
{
    sample->pll_sine = g_pfc.pll.sine;
    sample->iref_a = g_pfc.iref_a;
    sample->vdc_v = g_pfc.vdc_filtered_v;
    sample->vdc_ref_v = (g_pfc.state == PFC_STATE_RUN) ?
                         g_pfc.vdc_ref_ramp_v : 0.0f;
}

/**
 * @brief          查询PFC是否处于RUN状态
 * @param[in]      none
 * @retval         0U 当前未运行。
 * @retval         1U 当前状态为RUN。
 *
 * @note           仅反映软件状态，不额外读取Trip硬件标志或驱动EN引脚。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_IsRunning, ".TI.ramfunc")
#endif
uint16_t PFC_IsRunning(void)
{
    return (g_pfc.state == PFC_STATE_RUN) ? 1U : 0U;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_IsFaulted, ".TI.ramfunc")
#endif
uint16_t PFC_IsFaulted(void)
{
    return (g_pfc.fault != PFC_FAULT_NONE) ? 1U : 0U;
}

/**
 * @brief          读取最近一次快速环滤波后的母线电压
 * @param[in]      none
 * @return         母线滤波电压，单位V。
 *
 * @note           初始化后首帧采样前为0；本接口不进行额外采样或平均。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_GetBusVoltage, ".TI.ramfunc")
#endif
float PFC_GetBusVoltage(void)
{
    return g_pfc.vdc_filtered_v;
}

/**
 * @brief          读取电压外环使用的最近一次母线平均电压
 * @param[in]      none
 * @return         母线控制电压，单位V。
 *
 * @note           RUN期间每200个快速环样本更新一次；控制复位时赋为当前母线瞬时值。
 */
float PFC_GetBusControlVoltage(void)
{
    return g_pfc.vdc_control_v;
}
