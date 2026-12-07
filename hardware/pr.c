/**
 * @file  pr.c
 * @brief 准比例谐振控制器的离散化、限幅与状态更新。
 */
#include "pr.h"

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PR_Init, ".TI.ramfunc")
#endif
void PR_Init(PR_Coeffs_t *coeffs, float kp, float kr,
             float w0, float wc, float sample_hz)
{
    /* G(s) = Kp + 2*Kr*wc*s / (s^2 + 2*wc*s + w0^2)。
     * 令 s = k*(1-z^-1)/(1+z^-1)，其中 k = 2*Fs。
     */
    const float k = 2.0f * sample_hz;
    const float w0_sq = w0 * w0;
    const float damping = 2.0f * wc * k;
    const float a0 = k * k + damping + w0_sq;
#if defined(__TI_COMPILER_VERSION__) && defined(__TMS320C28XX_TMU__)
    const float inv_a0 = __divf32(1.0f, a0);
#else
    const float inv_a0 = 1.0f / a0;
#endif

    coeffs->kp = kp;
    coeffs->b0 = kr * damping * inv_a0;
    coeffs->a2 = 1.0f - 2.0f * damping * inv_a0;
    coeffs->stiffness = 4.0f * w0_sq * inv_a0;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PR_Reset, ".TI.ramfunc")
#endif
void PR_Reset(PR_State_t *state)
{
    state->e1 = 0.0f;
    state->e2 = 0.0f;
    state->y1 = 0.0f;
    state->y2 = 0.0f;
}
