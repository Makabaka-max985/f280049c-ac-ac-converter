/**
 * @file  pr.h
 * @brief 准比例谐振（QPR）控制器接口。
 */
#ifndef PR_H
#define PR_H

#ifdef __cplusplus
extern "C" {
#endif

/** 离散系数。同参数的多个通道可以共享一份。 */
typedef struct
{
    float kp;        /**< 比例增益。 */
    float b0;        /**< 共振支路分子系数，b2 = -b0。 */
    float a2;        /**< 共振支路归一化分母系数。 */
    float stiffness; /**< 1 + a1 + a2，直接由连续参数计算以减小相消误差。 */
} PR_Coeffs_t;

/** 单路历史。每个独立反馈通道需要自己的状态。 */
typedef struct
{
    float e1; /**< 上一拍误差。 */
    float e2; /**< 上两拍误差。 */
    float y1; /**< 上一拍限幅后的共振输出。 */
    float y2; /**< 上两拍限幅后的共振输出。 */
} PR_State_t;

/**
 * @brief          通过双线性变换计算准PR系数。
 * @param[out]     coeffs 离散系数。
 * @param[in]      kp 比例增益，单位为输出量单位/误差单位。
 * @param[in]      kr 共振增益，与kp单位相同。
 * @param[in]      w0 共振角频率，rad/s。
 * @param[in]      wc 阻尼角频率，rad/s。
 * @param[in]      sample_hz PR实际调用频率，Hz。
 * @note           w0、wc和sample_hz须为有限正值。启动时复位通道历史，
 *                 运行中小步跟踪频率时保留历史，保持谐振输出连续。
 */
void PR_Init(PR_Coeffs_t *coeffs, float kp, float kr,
             float w0, float wc, float sample_hz);

/** @brief 清除一路误差和共振历史，供启动、停机、故障及改频时调用。 */
void PR_Reset(PR_State_t *state);

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(PR_Clamp)
#pragma FUNC_ALWAYS_INLINE(PR_Update)
#endif
static inline float PR_Clamp(float value, float min, float max)
{
    if (value > max) value = max;
    if (value < min) value = min;
    return value;
}

/**
 * @brief          执行一次准PR计算并更新本通道历史。
 * @param[in]      coeffs 已初始化的离散系数。
 * @param[in,out]  state 本通道历史。
 * @param[in]      error 当前误差，由调用方计算参考值减反馈值。
 * @param[in]      limit 对称输出限幅，须为有限正值，单位与输出相同。
 * @return         限制在[-limit, limit]内的比例与共振输出之和。
 * @note           调用间隔必须与PR_Init配置的采样频率一致。
 */
static inline float PR_Update(const PR_Coeffs_t *coeffs, PR_State_t *state,
                              float error, float limit)
{
    float p = coeffs->kp * error;
    /* y[n] = b0*(e[n]-e[n-2]) - a1*y[n-1] - a2*y[n-2]。
     * 将反馈项写成相邻历史之差，减小高采样频率下的舍入误差。
     */
    float yr = state->y1 + coeffs->a2 * (state->y1 - state->y2) +
               coeffs->b0 * (error - state->e2) - coeffs->stiffness * state->y1;
    float hi = limit - PR_Clamp(p, 0.0f, limit);
    float lo = -limit - PR_Clamp(p, -limit, 0.0f);

    /* 扣除比例项占用的同向余量，将限幅后的共振输出写回历史。 */
    yr = PR_Clamp(yr, lo, hi);
    state->e2 = state->e1;
    state->e1 = error;
    state->y2 = state->y1;
    state->y1 = yr;
    return PR_Clamp(p + yr, -limit, limit);
}

#ifdef __cplusplus
}
#endif

#endif /* PR_H */
