/**
  ******************************************************************************
  * @file    inverter.c
  * @brief   三相逆变控制：电压/电流准PR、SVPWM、软启动与瞬时过流封锁
  ******************************************************************************
  */

#include "inverter.h"
#include "ctrl.h"
#include "pr.h"
#include "driverlib.h"
#include "board.h"

#include <math.h>
#include <stddef.h>
#include <string.h>


#if defined(__TI_COMPILER_VERSION__) && defined(__TMS320C28XX_TMU__)
#define sqrtf(x) __sqrtf(x)
#define sinf(x) __sin(x)
#else
#define __divf32(a, b) ((a) / (b))
#endif

#define INV_EPWM_A                  EPWM1_BASE
#define INV_EPWM_B                  EPWM2_BASE
#define INV_EPWM_C                  myEPWM2_BASE

#define INV_PI                      (3.1415926f)

#define INV_ADC_VREF                (3.3f)
#define INV_ADC_FULL                (4096.0f)
#define INV_ADC_V_PER_COUNT         (INV_ADC_VREF / INV_ADC_FULL)
#define INV_FILTER_N                (8U)
#define INV_ZERO_SAMPLES            (2048U)

#define INV_PWM_LIMIT               (0.995f)
#define INV_INV_SQRT3               (0.57735027f) /* 1/sqrt(3) */

#define INV_RMS_VALID_RATIO         (0.25f) /* 两路读数均须达到设定值的25% */
#define INV_RMS_TRIM_KI             (0.20f) /* 幅值修正积分增益，单位1/s */
#define INV_RMS_TRIM_MAX            (0.05f)
#define INV_ILIM_LPF_ALPHA          (0.031f) /* 40 kHz下约200 Hz一阶低通，平滑电流矢量幅值 */
#define INV_VSCALE_MIN              (0.05f) /* 过流降压时允许的最低电压比例 */
#define INV_VSCALE_FOLD_GAIN        (10.0f) /* 过流降压积分增益，1/(A*s) */
#define INV_VSCALE_REC_GAIN         (2.0f) /* 过流解除后回升增益，1/(A*s) */

/* 0.995调制度将最小占空比限制在0.25%，须留出至少一个计数。 */
#if myEPWM0_TBPRD < 401
#error PWM period is too short for the modulation limit
#endif

/* 传感器标定倍率：电压为V/V，电流为A/V；均在扣除ADC引脚零偏后使用。 */
#define INV_K_UAB                       (49.5135f)
#define INV_K_UBC                       (50.3984f)
#define INV_K_IA                        (11.2409f)
#define INV_K_IC                        (11.6267f)

/* 电压外环：电压误差[V] -> 相电流参考[A]；Kp、Kr单位为A/V。 */
#define INV_VPR_KP                  (0.30f)
#define INV_VPR_KR                  (7.5f)
#define INV_VPR_BW_HZ               (1.5f)

/* 电流内环：电流误差[A] -> 桥侧相电压补偿[V]；Kp、Kr单位为V/A。 */
#define INV_IPR_KP                  (0.244f)
#define INV_IPR_KR                  (20.000f)
#define INV_IPR_BW_HZ               (3.0f)
#define INV_IPR_VCOMP_LIMIT_V       (8.0f) /* A、C各自的峰值限幅 */

static const float s_pr_default[INV_PR_GAIN_COUNT] =
{
    INV_IPR_KP, INV_IPR_KR, INV_VPR_KP, INV_VPR_KR
};

/* VOFA+写参上限，按各环的比例增益与谐振增益单独配置。 */
static const float s_pr_gain_max[INV_PR_GAIN_COUNT] =
{
    [INV_PR_GAIN_IPR_KP] = 2.0f,
    [INV_PR_GAIN_IPR_KR] = 70.0f,
    [INV_PR_GAIN_VPR_KP] = 0.7f,
    [INV_PR_GAIN_VPR_KR] = 35.0f
};

/** @brief 电压通道8点滑动平均的环形缓存与累计状态。 */
typedef struct
{
    uint16_t buf[INV_FILTER_N];
    uint32_t sum;
    uint16_t index;
    uint16_t count;
} Inverter_Filter_t;

/* 每个整周期的平方和。计量任务在后续空闲帧读取已完成的窗口。 */
typedef struct
{
    float uab;
    float ubc;
    float ia;
    float ic;
} Inverter_Squares_t;

typedef struct
{
    Inverter_Config_t config; /* 初始化时复制的配置，运行期间由本模块持有 */
    volatile Inverter_State_t state;
    volatile Inverter_Fault_t fault;
    uint16_t start_pending;

    Ctrl_t ctrl;
    float bus_v;

    volatile float uab_rms_v;
    volatile float ubc_rms_v;
    volatile float ia_rms_a;
    volatile float ic_rms_a;
    float ia_a;
    float ic_a;

    float uab_v;
    float ubc_v;
    uint16_t pr_requested;
    uint16_t pr_active;
    float pr_gain[INV_PR_GAIN_COUNT];
    float vpr_unit_b0;
    float ipr_unit_b0;
    PR_Coeffs_t vpr;
    PR_State_t vpr_a;
    PR_State_t vpr_c;
    PR_Coeffs_t ipr;
    PR_State_t ipr_a;
    PR_State_t ipr_c;
    float iref_limit_a;
    float i_mag_filt_a;
    float v_limit_scale;

    float zero_uab;
    float zero_ubc;
    float zero_ia;
    float zero_ic;
    uint32_t zero_sum_uab;
    uint32_t zero_sum_ubc;
    uint32_t zero_sum_ia;
    uint32_t zero_sum_ic;
    uint32_t zero_count;
    uint16_t zero_ready;

    Inverter_Filter_t filter[2];
    uint16_t filter_ready;

    Inverter_Squares_t meter_sum;
    Inverter_Squares_t meter_snapshot;
    float meter_inv_samples;
    uint16_t meter_count;
    uint16_t meter_samples;
    uint16_t meter_step;
    float rms_trim;
    uint16_t rms_trim_window_ready;
    uint16_t rms_trim_snapshot_ready;
    uint16_t pwm_window_limited;
    uint16_t pwm_snapshot_limited;
    uint16_t current_window_limited;
    uint16_t current_snapshot_limited;
} Inverter_Context_t;

static Inverter_Context_t g_inv;

/* 后台先写数值，再发布索引；ADC中断处理后释放该槽位。 */
static volatile float s_pr_pending_value;
static volatile Inverter_PrGain_t s_pr_pending_gain = INV_PR_GAIN_COUNT;

bool Inverter_QueuePrGain(Inverter_PrGain_t gain, float value)
{
    if (((uint16_t)gain >= (uint16_t)INV_PR_GAIN_COUNT) ||
        (s_pr_pending_gain != INV_PR_GAIN_COUNT) ||
        (g_inv.fault != INV_FAULT_NONE) ||
        !isfinite(value) || (value < 0.0f) || (value > s_pr_gain_max[gain]))
        return false;

    s_pr_pending_value = value;
    s_pr_pending_gain = gain;
    return true;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_ApplyPendingPrGain, ".TI.ramfunc")
#endif
static void Inverter_ApplyPendingPrGain(void)
{
    const Inverter_PrGain_t gain = s_pr_pending_gain;
    const float value = s_pr_pending_value;

    if (((uint16_t)gain < (uint16_t)INV_PR_GAIN_COUNT) &&
        (g_inv.fault == INV_FAULT_NONE))
    {
        /* 频率和带宽不变，仅更新该增益对应的系数，保留A/C两相历史。 */
        g_inv.pr_gain[gain] = value;
        switch (gain)
        {
            case INV_PR_GAIN_IPR_KP: g_inv.ipr.kp = value; break;
            case INV_PR_GAIN_IPR_KR: g_inv.ipr.b0 = value * g_inv.ipr_unit_b0; break;
            case INV_PR_GAIN_VPR_KP: g_inv.vpr.kp = value; break;
            case INV_PR_GAIN_VPR_KR: g_inv.vpr.b0 = value * g_inv.vpr_unit_b0; break;
            default: break;
        }
    }
    s_pr_pending_gain = INV_PR_GAIN_COUNT;
}

float Inverter_GetUabRms(void)
{
    return g_inv.uab_rms_v;
}

float Inverter_GetUbcRms(void)
{
    return g_inv.ubc_rms_v;
}

float Inverter_GetIaRms(void)
{
    return g_inv.ia_rms_a;
}

float Inverter_GetIcRms(void)
{
    return g_inv.ic_rms_a;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_IsCalibrated, ".TI.ramfunc")
#endif
bool Inverter_IsCalibrated(void)
{
    return g_inv.zero_ready != 0U;
}

/**
 * @brief          将输入值限制在指定闭区间内
 * @param[in]      x 待限幅数值
 * @param[in]      min 下限，必须小于或等于max
 * @param[in]      max 上限
 * @return         限幅后的数值。
 */
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(Inverter_Clamp)
#endif
static inline float Inverter_Clamp(float x, float min, float max)
{
    if (x > max) return max;
    if (x < min) return min;
    return x;
}

/** @brief 计算等幅值Clarke变换下的三相电流矢量幅值。 */
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(Inverter_VectorMag)
#endif
static float Inverter_VectorMag(float a, float c)
{
    const float i_beta = (a + 2.0f * c) * INV_INV_SQRT3;
    return sqrtf(a * a + i_beta * i_beta);
}

/** @brief 限流时按电流矢量幅值平滑压低电压指令，恢复后缓慢回升至1.0。 */
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(Inverter_UpdateCurrentFoldback)
#endif
static inline void Inverter_UpdateCurrentFoldback(void)
{
    const float i_mag = Inverter_VectorMag(g_inv.ia_a, g_inv.ic_a);
    const float dt_s = 1.0f / CTRL_SAMPLE_HZ;
    float err;

    g_inv.i_mag_filt_a += INV_ILIM_LPF_ALPHA * (i_mag - g_inv.i_mag_filt_a);
    err = g_inv.i_mag_filt_a - g_inv.iref_limit_a;
    if (err > 0.0f)
        g_inv.v_limit_scale -= INV_VSCALE_FOLD_GAIN * err * dt_s;
    else if (g_inv.v_limit_scale < 1.0f)
        g_inv.v_limit_scale += INV_VSCALE_REC_GAIN * (-err) * dt_s;

    g_inv.v_limit_scale = Inverter_Clamp(g_inv.v_limit_scale, INV_VSCALE_MIN, 1.0f);
    if ((i_mag > g_inv.iref_limit_a) || (g_inv.v_limit_scale < 0.999f))
        g_inv.current_window_limited = 1U;
}

/** @brief 电压环计算电流参考，经αβ矢量圆形限幅后，叠加电流环补偿到正弦前馈。 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_ApplyPr, ".TI.ramfunc")
#endif
static void Inverter_ApplyPr(float *ref_a, float *ref_c)
{
    const float va = (2.0f * g_inv.uab_v + g_inv.ubc_v) * (1.0f / 3.0f);
    const float vc = -(g_inv.uab_v + 2.0f * g_inv.ubc_v) * (1.0f / 3.0f);
    const float limit_a = g_inv.iref_limit_a;
    float iref_a = PR_Update(&g_inv.vpr, &g_inv.vpr_a, *ref_a - va, limit_a);
    float iref_c = PR_Update(&g_inv.vpr, &g_inv.vpr_c, *ref_c - vc, limit_a);
    /* 按等幅值Clarke变换做αβ矢量圆形限幅，限流时保持三相参考对称正弦。 */
    const float i_beta = (iref_a + 2.0f * iref_c) * INV_INV_SQRT3;
    const float i_mag_sq = iref_a * iref_a + i_beta * i_beta;
    const float limit_sq = limit_a * limit_a;

    if (i_mag_sq > limit_sq)
    {
        float scale = __divf32(limit_a, sqrtf(i_mag_sq));
        iref_a *= scale;
        iref_c *= scale;
        g_inv.current_window_limited = 1U;
    }
    else if (i_mag_sq >= (0.98f * limit_sq))
    {
        g_inv.current_window_limited = 1U;
    }

    /* 电流正方向为桥侧流向滤波器，内环补偿叠加到相电压正弦前馈。 */
    *ref_a += PR_Update(&g_inv.ipr, &g_inv.ipr_a,
                        iref_a - g_inv.ia_a, INV_IPR_VCOMP_LIMIT_V);
    *ref_c += PR_Update(&g_inv.ipr, &g_inv.ipr_c,
                        iref_c - g_inv.ic_a, INV_IPR_VCOMP_LIMIT_V);
}

/**
 * @brief          压入一个ADC样本并计算滑动平均值
 * @param[in,out]  f 滤波器实例指针，不得为NULL
 * @param[in]      x 本次ADC原始码值
 * @return         当前有效样本的平均码值。
 *
 * @note           窗口长度为8；启动阶段按已有样本数求平均，不补零。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_FilterPush, ".TI.ramfunc")
#endif
static float Inverter_FilterPush(Inverter_Filter_t *f, uint16_t x)
{
    f->sum += x;
    if (f->count >= INV_FILTER_N)
        f->sum -= f->buf[f->index];
    else
        f->count++;

    f->buf[f->index] = x;
    f->index = (uint16_t)((f->index + 1U) % INV_FILTER_N);
    if (f->count == INV_FILTER_N) return (float)f->sum * (1.0f / INV_FILTER_N);
    return __divf32((float)f->sum, (float)f->count);
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_ResetPr, ".TI.ramfunc")
#endif
static void Inverter_ResetPr(void)
{
    PR_Reset(&g_inv.vpr_a);
    PR_Reset(&g_inv.vpr_c);
    PR_Reset(&g_inv.ipr_a);
    PR_Reset(&g_inv.ipr_c);
    g_inv.pr_active = 0U;
}

/**
 * @brief          按当前输出频率重算电压环和电流环准PR系数
 * @retval         none 无返回值。
 *
 * @note           在线改频时只更新系数，保持A/C相谐振历史连续。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_UpdatePrCoeffs, ".TI.ramfunc")
#endif
static void Inverter_UpdatePrCoeffs(void)
{
    const float w0 = g_inv.ctrl.omega_rad_s;

    /* 保存Kr=1的分子系数，在线调Kr时可直接更新增益。 */
    PR_Init(&g_inv.vpr, g_inv.pr_gain[INV_PR_GAIN_VPR_KP], 1.0f, w0,
            2.0f * INV_PI * INV_VPR_BW_HZ, CTRL_SAMPLE_HZ);
    PR_Init(&g_inv.ipr, g_inv.pr_gain[INV_PR_GAIN_IPR_KP], 1.0f, w0,
            2.0f * INV_PI * INV_IPR_BW_HZ, CTRL_SAMPLE_HZ);
    g_inv.vpr_unit_b0 = g_inv.vpr.b0;
    g_inv.ipr_unit_b0 = g_inv.ipr.b0;
    g_inv.vpr.b0 *= g_inv.pr_gain[INV_PR_GAIN_VPR_KR];
    g_inv.ipr.b0 *= g_inv.pr_gain[INV_PR_GAIN_IPR_KR];
}

/* 保留已发布的有效值，下一完整窗口结束后更新。 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_ClearMeterSum, ".TI.ramfunc")
#endif
static void Inverter_ClearMeterSum(void)
{
    g_inv.meter_sum.uab = 0.0f;
    g_inv.meter_sum.ubc = 0.0f;
    g_inv.meter_sum.ia = 0.0f;
    g_inv.meter_sum.ic = 0.0f;
    g_inv.meter_count = 0U;
}

static void Inverter_ResetMeter(void)
{
    Inverter_ClearMeterSum();
    g_inv.meter_step = 0U;
    g_inv.rms_trim_window_ready = 0U;
    g_inv.rms_trim_snapshot_ready = 0U;
    g_inv.pwm_window_limited = 0U;
    g_inv.current_window_limited = 0U;
}

/* 单个输出周期取最接近的整数采样点数。 */
static void Inverter_UpdateMeterPeriod(void)
{
    g_inv.meter_samples = (uint16_t)(__divf32(CTRL_SAMPLE_HZ, g_inv.ctrl.frequency_hz) + 0.5f);
    g_inv.meter_inv_samples = __divf32(1.0f, (float)g_inv.meter_samples);
}

/**
 * @brief          根据闭环稳态线电压有效值修正正弦参考幅值
 * @retval         none 无返回值。
 *
 * @note           每个有效统计窗口更新一次，修正范围为±5%。
 */
#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(Inverter_UpdateRmsTrim)
#endif
static void Inverter_UpdateRmsTrim(void)
{
    const float target_v = g_inv.ctrl.line_voltage_v;
    const float min_valid_v = INV_RMS_VALID_RATIO * target_v;
    const float measured_v = 0.5f * (g_inv.uab_rms_v + g_inv.ubc_rms_v);
    const float error_v = target_v - measured_v;

    if ((target_v > 0.0f) && (g_inv.state == INV_STATE_RUN) &&
        (g_inv.rms_trim_snapshot_ready != 0U) &&
        (g_inv.current_snapshot_limited == 0U) &&
        (g_inv.uab_rms_v > min_valid_v) && (g_inv.ubc_rms_v > min_valid_v) &&
        ((g_inv.pwm_snapshot_limited == 0U) || (error_v < 0.0f)))
    {
        const float dt_s = (float)g_inv.meter_samples * (1.0f / CTRL_SAMPLE_HZ);
        const float step = INV_RMS_TRIM_KI * dt_s * __divf32(error_v, target_v);
        g_inv.rms_trim = Inverter_Clamp(g_inv.rms_trim + step,
                                       -INV_RMS_TRIM_MAX, INV_RMS_TRIM_MAX);
    }
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_MeterTask, ".TI.ramfunc")
#endif
void Inverter_MeterTask(void)
{
    const Inverter_Squares_t *sum = &g_inv.meter_snapshot;
    float inv_samples = g_inv.meter_inv_samples;

    /* 错开四路开方，每次调用最多发布一路OLED测量值。 */
    switch (g_inv.meter_step)
    {
        case 0U: return;
        case 1U:
            g_inv.uab_rms_v = sqrtf(sum->uab * inv_samples);
            g_inv.meter_step = 2U;
            break;
        case 2U:
            g_inv.ubc_rms_v = sqrtf(sum->ubc * inv_samples);
            g_inv.meter_step = 3U;
            break;
        case 3U:
            g_inv.ia_rms_a = sqrtf(sum->ia * inv_samples);
            g_inv.meter_step = 4U;
            break;
        default:
            g_inv.ic_rms_a = sqrtf(sum->ic * inv_samples);
            Inverter_UpdateRmsTrim();
            g_inv.meter_step = 0U;
            break;
    }
}

static void Inverter_ResetControl(void)
{
    g_inv.i_mag_filt_a = 0.0f;
    g_inv.v_limit_scale = 1.0f;
    g_inv.rms_trim = 0.0f;
    Ctrl_Reset(&g_inv.ctrl);
    Inverter_ResetMeter();
    g_inv.filter_ready = 0U;

    if (g_inv.pr_requested != 0U)
    {
        Inverter_UpdatePrCoeffs();
        Inverter_ResetPr();
    }
}

/**
 * @brief          触发三相ePWM的一次性Trip事件以封锁桥臂输出
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           三相映射为ePWM1、ePWM2及myEPWM2；当前工程myEPWM2对应ePWM6。
 *                 板级初始化须将TZA/TZB动作配置为安全关断电平。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_PowerOff, ".TI.ramfunc")
#endif
static void Inverter_PowerOff(void)
{
    g_inv.start_pending = 0U;
    EPWM_forceTripZoneEvent(INV_EPWM_A, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(INV_EPWM_B, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(INV_EPWM_C, EPWM_TZ_FORCE_EVENT_OST);
    g_inv.pr_requested = 0U;
    Inverter_ResetPr();
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(Inverter_IsPwmBlocked)
#endif
static inline bool Inverter_IsPwmBlocked(void)
{
    uint16_t flags = EPWM_getTripZoneFlagStatus(INV_EPWM_A) |
                     EPWM_getTripZoneFlagStatus(INV_EPWM_B) |
                     EPWM_getTripZoneFlagStatus(INV_EPWM_C);
    return (flags & EPWM_TZ_FLAG_OST) != 0U;
}

Inverter_Stage_t Inverter_GetStage(void)
{
    bool irq_was_disabled = Interrupt_disableGlobal();
    Inverter_Stage_t stage;

    switch (g_inv.state)
    {
        case INV_STATE_CAL: stage = INV_STAGE_CAL; break;
        case INV_STATE_WAIT_BUS:
            stage = (g_inv.start_pending != 0U) ? INV_STAGE_PRELOAD : INV_STAGE_WAIT;
            break;
        case INV_STATE_RUN:
            if (Inverter_IsPwmBlocked()) stage = INV_STAGE_PWM_BLOCKED;
            else stage = (g_inv.ctrl.ramp_count < g_inv.ctrl.ramp_frames) ?
                             INV_STAGE_RAMP : INV_STAGE_RUN;
            break;
        default:
            stage = (g_inv.fault == INV_FAULT_PWM_BLOCKED) ?
                         INV_STAGE_PWM_BLOCKED : INV_STAGE_FAULT;
            break;
    }
    if (!irq_was_disabled) Interrupt_enableGlobal();
    return stage;
}

/**
 * @brief          完成四路采样的零偏标定、物理量换算和有效值统计
 * @param[in]      uab_raw Uab的ADC码值
 * @param[in]      ubc_raw Ubc的ADC码值
 * @param[in]      ia_raw Ia的ADC码值
 * @param[in]      ic_raw Ic的ADC码值
 * @retval         0U 本帧用于零偏标定。
 * @retval         1U 本帧已完成物理量换算。
 *
 * @note           封锁桥臂且各通道被测量为零时标定，累计2048帧，约51.2 ms。
 *                 Uab/Ubc做8点平均，Ia/Ic取本帧，按Ib = -Ia - Ic重构B相电流。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_UpdateMeasurements, ".TI.ramfunc")
#endif
static uint16_t Inverter_UpdateMeasurements(uint16_t uab_raw, uint16_t ubc_raw,
                                            uint16_t ia_raw, uint16_t ic_raw)
{
    // 标定帧只累计整数码值，避免浮点累加舍入误差。
    if (g_inv.zero_ready == 0U)
    {
        g_inv.zero_sum_uab += uab_raw;
        g_inv.zero_sum_ubc += ubc_raw;
        g_inv.zero_sum_ia  += ia_raw;
        g_inv.zero_sum_ic  += ic_raw;

        if (++g_inv.zero_count >= INV_ZERO_SAMPLES)
        {
            const float scale = INV_ADC_V_PER_COUNT / (float)INV_ZERO_SAMPLES;
            g_inv.zero_uab = (float)g_inv.zero_sum_uab * scale;
            g_inv.zero_ubc = (float)g_inv.zero_sum_ubc * scale;
            g_inv.zero_ia  = (float)g_inv.zero_sum_ia * scale;
            g_inv.zero_ic  = (float)g_inv.zero_sum_ic * scale;
            g_inv.zero_ready = 1U;
            g_inv.filter_ready = 0U;
            if (g_inv.state != INV_STATE_FAULT) g_inv.state = INV_STATE_WAIT_BUS;
        }
        return 0U;
    }

    // 复位后从第一笔有效样本开始填充两个电压滤波窗口。
    if (g_inv.filter_ready == 0U)
    {
        memset(g_inv.filter, 0, sizeof(g_inv.filter));
        g_inv.filter_ready = 1U;
    }

    g_inv.uab_v = (Inverter_FilterPush(&g_inv.filter[0], uab_raw) *
                   INV_ADC_V_PER_COUNT - g_inv.zero_uab) * INV_K_UAB;
    g_inv.ubc_v = (Inverter_FilterPush(&g_inv.filter[1], ubc_raw) *
                   INV_ADC_V_PER_COUNT - g_inv.zero_ubc) * INV_K_UBC;

    // ADC码值高于零点时，电流正方向为桥侧流向滤波器。
    g_inv.ic_a = ((float)ic_raw * INV_ADC_V_PER_COUNT - g_inv.zero_ic) * INV_K_IC;
    g_inv.ia_a = ((float)ia_raw * INV_ADC_V_PER_COUNT - g_inv.zero_ia) * INV_K_IA;

    /* 调频过渡期继续采样和保护，到达目标后再统计整周期RMS。 */
    if (g_inv.meter_samples == 0U) return 1U;

    // 累计一个输出周期的平方和，到达窗口长度后发布有效值。
    g_inv.meter_sum.uab += g_inv.uab_v * g_inv.uab_v;
    g_inv.meter_sum.ubc += g_inv.ubc_v * g_inv.ubc_v;
    g_inv.meter_sum.ia += g_inv.ia_a * g_inv.ia_a;
    g_inv.meter_sum.ic += g_inv.ic_a * g_inv.ic_a;

    if (++g_inv.meter_count >= g_inv.meter_samples)
    {
        g_inv.meter_snapshot = g_inv.meter_sum;
        g_inv.rms_trim_snapshot_ready = g_inv.rms_trim_window_ready;
        g_inv.rms_trim_window_ready = (g_inv.pr_active != 0U) &&
                                      (g_inv.ctrl.ramp_count >= g_inv.ctrl.ramp_frames);
        /* PWM计算在采样之后，限幅计入下一采样时刻所在的窗口。 */
        g_inv.pwm_snapshot_limited = g_inv.pwm_window_limited;
        g_inv.pwm_window_limited = 0U;
        g_inv.current_snapshot_limited = g_inv.current_window_limited;
        g_inv.current_window_limited = 0U;
        g_inv.meter_step = 1U;
        Inverter_ClearMeterSum();
    }
    return 1U;
}

/**
 * @brief          采用最小最大值零序注入更新三相SVPWM比较值
 * @param[in]      a A相电压相对母线半电压的归一化指令
 * @param[in]      c C相电压相对母线半电压的归一化指令
 * @retval         none 无返回值。
 *
 * @note           B相按b = -a - c重构；输入允许超过±1，零序注入后按0.995统一缩放。
 *                 调制度限幅保证CMPA处于[1, TBPRD-1]；输入含NaN/Inf时触发数值故障。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_SetPwm, ".TI.ramfunc")
#endif
static void Inverter_SetPwm(float a, float c)
{
    float b = -a - c;
    float vmax = a;
    float vmin = a;
    float zero;
    float max_mod;
    float scale = 1.0f;
    const float period = (float)myEPWM0_TBPRD;
    uint16_t cmp_a;
    uint16_t cmp_b;
    uint16_t cmp_c;

    if (!isfinite(a) || !isfinite(b) || !isfinite(c))
    {
        Inverter_Trip(INV_FAULT_NUMERIC);
        return;
    }

    if (b > vmax) vmax = b;
    if (c > vmax) vmax = c;
    if (b < vmin) vmin = b;
    if (c < vmin) vmin = c;

    // 标准 min-max 零序注入：把三相占空比居中于可用 PWM 窗口。
    zero = -0.5f * (vmax + vmin);
    a += zero;
    b += zero;
    c += zero;

    max_mod = fabsf(a);
    if (fabsf(b) > max_mod) max_mod = fabsf(b);
    if (fabsf(c) > max_mod) max_mod = fabsf(c);

    // 只在零序注入后做一次最终限幅，并保持三相电压矢量方向不变。
    if (max_mod > INV_PWM_LIMIT)
    {
        g_inv.pwm_window_limited = 1U;
        scale = __divf32(INV_PWM_LIMIT, max_mod);
        a *= scale;
        b *= scale;
        c *= scale;
    }

    cmp_a = (uint16_t)((0.5f + 0.5f * a) * period);
    cmp_b = (uint16_t)((0.5f + 0.5f * b) * period);
    cmp_c = (uint16_t)((0.5f + 0.5f * c) * period);
    EPWM_setCounterCompareValue(INV_EPWM_A, EPWM_COUNTER_COMPARE_A, cmp_a);
    EPWM_setCounterCompareValue(INV_EPWM_B, EPWM_COUNTER_COMPARE_A, cmp_b);
    EPWM_setCounterCompareValue(INV_EPWM_C, EPWM_COUNTER_COMPARE_A, cmp_c);
}

/**
 * @brief          校验逆变配置并初始化SVPWM控制上下文
 * @param[in]      config 配置结构体指针，调用期间有效；成功后复制到内部保存
 * @retval         none 无返回值。
 *
 * @note           须在板级ePWM初始化后调用。初始化后保持PWM封锁，等待零偏标定。
 *                 空指针或配置越界会触发数值故障，参数范围见Inverter_Config_t。
 */
void Inverter_Init(const Inverter_Config_t *config)
{
    uint16_t i;

    memset(&g_inv, 0, sizeof(g_inv));
    for (i = 0U; i < INV_PR_GAIN_COUNT; i++) g_inv.pr_gain[i] = s_pr_default[i];

    g_inv.state = INV_STATE_CAL;
    g_inv.fault = INV_FAULT_NONE;
    Inverter_PowerOff();
    if ((config == NULL) ||
        !isfinite(config->voltage_v) || config->voltage_v < CTRL_VLINE_MIN_V ||
        config->voltage_v > CTRL_VLINE_MAX_V ||
        !isfinite(config->frequency_hz) || config->frequency_hz < CTRL_FREQ_MIN_HZ ||
        config->frequency_hz > CTRL_FREQ_MAX_HZ ||
        !isfinite(config->softstart_s) || config->softstart_s < 0.001f ||
        config->softstart_s > 60.0f ||
        !isfinite(config->current_limit_a) || config->current_limit_a <= 0.0f ||
        !isfinite(config->current_trip_a) || config->current_trip_a <= 0.0f ||
        config->current_limit_a > config->current_trip_a ||
        !isfinite(config->bus_min_v) || config->bus_min_v <= 0.0f)
    {
        g_inv.fault = INV_FAULT_NUMERIC;
        g_inv.state = INV_STATE_FAULT;
        return;
    }
    g_inv.config = *config;
    g_inv.iref_limit_a = config->current_limit_a;
    g_inv.v_limit_scale = 1.0f;
    g_inv.zero_uab = 1.65f;
    g_inv.zero_ubc = 1.65f;
    g_inv.zero_ia = 1.65f;
    g_inv.zero_ic = 1.65f;

    Ctrl_Init(&g_inv.ctrl, config->voltage_v, config->frequency_hz, config->softstart_s);
    Inverter_UpdateMeterPeriod();
}

/**
 * @brief          根据运行许可、零偏状态及母线电压推进逆变状态机
 * @param[in]      request 经母线和故障联锁后的运行请求
 * @param[in]      bus_v 当前直流母线电压，单位V
 * @retval         none 无返回值。
 *
 * @note           在ADC中断中先于Inverter_FastLoop调用。标定完成且获得许可后检查母线电压。
 *                 三相CMPA装载TBPRD/2后才清除OST。退出RUN时封锁PWM。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_Process, ".TI.ramfunc")
#endif
void Inverter_Process(Inverter_Request_t request, float bus_v)
{
    Inverter_State_t next;

    g_inv.bus_v = bus_v;
    if (g_inv.fault != INV_FAULT_NONE) next = INV_STATE_FAULT;
    else if (g_inv.zero_ready == 0U) next = INV_STATE_CAL;
    else if (request == INV_REQUEST_STOP) next = INV_STATE_WAIT_BUS;
    else if (!isfinite(bus_v))
    {
        Inverter_Trip(INV_FAULT_NUMERIC);
        return;
    }
    else if (bus_v < g_inv.config.bus_min_v)
    {
        Inverter_Trip(INV_FAULT_UV);
        return;
    }
    else next = INV_STATE_RUN;

    if (next != INV_STATE_RUN) g_inv.start_pending = 0U;
    if (next == g_inv.state) return;
    if (next == INV_STATE_RUN)
    {
        if (g_inv.start_pending == 0U)
        {
            uint16_t mid = EPWM_getTimeBasePeriod(INV_EPWM_A) / 2U;

            // 三相中点写入影子寄存器，保持OST直至PERIOD装载。
            g_inv.pr_requested = (request == INV_REQUEST_CLOSED_LOOP) ? 1U : 0U;
            Inverter_ResetControl();
            EPWM_setCounterCompareValue(INV_EPWM_A, EPWM_COUNTER_COMPARE_A, mid);
            EPWM_setCounterCompareValue(INV_EPWM_B, EPWM_COUNTER_COMPARE_A, mid);
            EPWM_setCounterCompareValue(INV_EPWM_C, EPWM_COUNTER_COMPARE_A, mid);
            g_inv.start_pending = 1U;
            return;
        }

        if (EPWM_getCounterCompareShadowStatus(INV_EPWM_A, EPWM_COUNTER_COMPARE_A) ||
            EPWM_getCounterCompareShadowStatus(INV_EPWM_B, EPWM_COUNTER_COMPARE_A) ||
            EPWM_getCounterCompareShadowStatus(INV_EPWM_C, EPWM_COUNTER_COMPARE_A)) return;

        g_inv.start_pending = 0U;
        EPWM_clearTripZoneFlag(INV_EPWM_A, EPWM_TZ_FLAG_OST | EPWM_TZ_INTERRUPT);
        EPWM_clearTripZoneFlag(INV_EPWM_B, EPWM_TZ_FLAG_OST | EPWM_TZ_INTERRUPT);
        EPWM_clearTripZoneFlag(INV_EPWM_C, EPWM_TZ_FLAG_OST | EPWM_TZ_INTERRUPT);
        if (Inverter_IsPwmBlocked())
        {
            Inverter_Trip(INV_FAULT_PWM_BLOCKED);
            return;
        }
    }
    else if (g_inv.state == INV_STATE_RUN)
    {
        Inverter_PowerOff();
    }
    g_inv.state = next;
}

/**
 * @brief          处理一帧逆变采样并执行过流检测、软启动、闭环控制和SVPWM更新
 * @param[in]      uab_raw Uab原始码值：ADCC SOC1，ADCIN C1
 * @param[in]      ubc_raw Ubc原始码值：ADCC SOC2，ADCIN C0
 * @param[in]      ia_raw Ia原始码值：ADCB SOC2，ADCIN B0
 * @param[in]      ic_raw Ic原始码值：ADCC SOC0，ADCIN C3
 * @retval         none 无返回值。
 *
 * @note           由ADC中断以40 kHz调用，四路输入均为12位ADC码值。
 *                 标定后持续更新测量值，仅在RUN状态检查三相过流并更新SVPWM。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_FastLoop, ".TI.ramfunc")
#endif
void Inverter_FastLoop(uint16_t uab_raw, uint16_t ubc_raw,
                       uint16_t ia_raw, uint16_t ic_raw)
{
    float ref_a;
    float ref_c;
    float phase_peak_v;
    float bus_gain;
    float ib_a;

    if (s_pr_pending_gain != INV_PR_GAIN_COUNT) Inverter_ApplyPendingPrGain();

    /* 停止或故障时继续更新OLED所用的线电压测量。 */
    if (Inverter_UpdateMeasurements(uab_raw, ubc_raw, ia_raw, ic_raw) == 0U) return;
    if (g_inv.state != INV_STATE_RUN) return;

    /* 三相三线用A/C采样重构B相，三相共用峰值过流门槛。 */
    ib_a = -g_inv.ia_a - g_inv.ic_a;
    if ((fabsf(g_inv.ia_a) > g_inv.config.current_trip_a) ||
        (fabsf(ib_a) > g_inv.config.current_trip_a) ||
        (fabsf(g_inv.ic_a) > g_inv.config.current_trip_a))
    {
        Inverter_Trip(INV_FAULT_OCP);
        return;
    }

    if ((g_inv.pr_requested != 0U) &&
        ((g_inv.ctrl.line_voltage_v > 0.0f) || (g_inv.ctrl.amplitude_v > 0.0f)))
        Inverter_UpdateCurrentFoldback();
    Ctrl_Step(&g_inv.ctrl);
    if (g_inv.ctrl.amplitude_v == 0.0f) g_inv.rms_trim = 0.0f;

    /* 生成相差120°的A、C相参考，B相由SVPWM按三相平衡关系重构。 */
    phase_peak_v = g_inv.ctrl.amplitude_v * (1.0f + g_inv.rms_trim) * g_inv.v_limit_scale;
    ref_a = phase_peak_v * sinf(g_inv.ctrl.phase_rad);
    ref_c = phase_peak_v * sinf(g_inv.ctrl.phase_rad + 2.0f * INV_PI / 3.0f);

    if ((g_inv.pr_requested != 0U) && (g_inv.ctrl.amplitude_v > 0.0f))
    {
        g_inv.pr_active = 1U;
        Inverter_ApplyPr(&ref_a, &ref_c);
    }
    else if (g_inv.pr_active != 0U)
    {
        /* 降至零幅值后退出双PR，三相回到相同的占空比。 */
        Inverter_ResetPr();
    }

    // 用母线电压归一化相电压指令，交由SVPWM统一限幅。
    bus_gain = __divf32(2.0f, g_inv.bus_v);
    Inverter_SetPwm(ref_a * bus_gain, ref_c * bus_gain);
}

/**
 * @brief          提交线电压步进命令
 * @param[in]      delta_v 线电压有效值增量，单位V；必须为有限值
 * @retval         none 无返回值。
 *
 * @note           以当前有效设定为基准，限幅0.0～36.0 V；由ADC中断串行调用。
 */
void Inverter_AdjustVoltage(float delta_v)
{
    if (!isfinite(delta_v)) return;
    g_ctrl_line_voltage_v = Inverter_Clamp(g_inv.ctrl.line_voltage_v + delta_v,
                                           CTRL_VLINE_MIN_V, CTRL_VLINE_MAX_V);
}

/**
 * @brief          提交输出频率步进命令
 * @param[in]      delta_hz 频率增量，单位Hz；必须为有限值
 * @retval         none 无返回值。
 *
 * @note           以上次频率目标为基准，限幅20.0～100.0 Hz；由ADC中断串行调用。
 */
void Inverter_AdjustFrequency(float delta_hz)
{
    if (!isfinite(delta_hz)) return;
    g_ctrl_frequency_hz = Inverter_Clamp(g_inv.ctrl.frequency_target_hz + delta_hz,
                                         CTRL_FREQ_MIN_HZ, CTRL_FREQ_MAX_HZ);
}

void Inverter_SelectNextFrequency(void)
{
    Ctrl_SelectNextFrequency(&g_inv.ctrl);
}

/**
 * @brief          应用频率和线电压目标，同步更新准PR系数和RMS窗口
 * @retval         none 无返回值。
 *
 * @note           ADC中断中每1 ms调用一次，与PFC快环和RMS发布错帧。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_UpdateSetpoints, ".TI.ramfunc")
#endif
void Inverter_UpdateSetpoints(void)
{
    const float frequency_hz = g_inv.ctrl.frequency_hz;
    const float line_voltage_v = g_inv.ctrl.line_voltage_v;
    const bool running = (g_inv.state == INV_STATE_RUN) || (g_inv.start_pending != 0U);
    bool frequency_changed;
    bool frequency_settled;
    const bool metering = (g_inv.meter_samples != 0U);

    if (g_inv.ctrl.ramp_frames == 0UL) return;
    Ctrl_UpdateSetpoints(&g_inv.ctrl, running);
    frequency_changed = (frequency_hz != g_inv.ctrl.frequency_hz);
    frequency_settled = (g_inv.ctrl.frequency_hz == g_inv.ctrl.frequency_target_hz);

    if (frequency_changed && (g_inv.pr_requested != 0U)) Inverter_UpdatePrCoeffs();

    if (metering != frequency_settled || (frequency_settled && frequency_changed))
    {
        if (frequency_settled) Inverter_UpdateMeterPeriod();
        else g_inv.meter_samples = 0U;
        Inverter_ResetMeter();
    }
    else if (line_voltage_v != g_inv.ctrl.line_voltage_v)
    {
        Inverter_ResetMeter();
    }
}

/**
 * @brief          清除可复位故障并恢复到标定或等待母线状态
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           复位后保持输出封锁，是否再次运行由后续运行许可决定。
 *                 初始化配置非法时不清除故障，须修正参数并重新调用Inverter_Init。
 */
void Inverter_ClearFault(void)
{
    if (g_inv.fault == INV_FAULT_NONE) return;
    if (g_inv.config.softstart_s <= 0.0f) return; // 初始化参数错误需重新初始化

    Inverter_PowerOff();
    g_inv.fault = INV_FAULT_NONE;
    g_inv.state = (g_inv.zero_ready != 0U) ? INV_STATE_WAIT_BUS : INV_STATE_CAL;
    Inverter_ResetControl();
}

/**
 * @brief          封锁三相输出并记录逆变故障状态
 * @param[in]      fault 待记录的故障码，应为非INV_FAULT_NONE的有效枚举值
 * @retval         none 无返回值。
 *
 * @note           故障保持至显式复位；由ADC中断中的控制或保护路径串行调用。
 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_Trip, ".TI.ramfunc")
#endif
void Inverter_Trip(Inverter_Fault_t fault)
{
    Inverter_PowerOff();
    g_inv.fault = fault;
    g_inv.state = INV_STATE_FAULT;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(Inverter_IsFaulted, ".TI.ramfunc")
#endif
uint16_t Inverter_IsFaulted(void)
{
    return (g_inv.fault != INV_FAULT_NONE) ? 1U : 0U;
}
