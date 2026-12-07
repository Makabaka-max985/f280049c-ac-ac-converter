#include "pfc_adc.h"
#include <string.h>

static PFC_ADC_Measurement_t g_pfc_adc;
static struct
{
    float x1;
    float x2;
    float y1;
    float y2;
    float lpf_v;
    uint16_t initialized;
} g_pfc_adc_filter;

void PFC_ADC_Init(void)
{
    memset(&g_pfc_adc, 0, sizeof(g_pfc_adc));
    memset(&g_pfc_adc_filter, 0, sizeof(g_pfc_adc_filter));
}

float PFC_ADC_Convert(PFC_Sample_t channel, uint16_t raw)
{
    switch (channel)
    {
        case PFC_SAMPLE_VDC: return ((float)raw - PFC_VDC_ZERO) * PFC_VDC_GAIN;
        case PFC_SAMPLE_VAC: return PFC_VAC_SIGN * ((float)raw - PFC_VAC_ZERO) * PFC_VAC_GAIN;
        case PFC_SAMPLE_IAC: return PFC_IAC_SIGN * ((float)raw - PFC_IAC_ZERO) * PFC_IAC_GAIN;
        default: return 0.0f;
    }
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(PFC_ADC_Process, ".TI.ramfunc")
#endif
const PFC_ADC_Measurement_t *PFC_ADC_Process(uint16_t vac_raw,
                                         uint16_t iac_raw,
                                         uint16_t vdc_raw)
{
    float input_v;
    float notched_v;

    g_pfc_adc.vac_v = PFC_ADC_Convert(PFC_SAMPLE_VAC, vac_raw);
    g_pfc_adc.iac_a = PFC_ADC_Convert(PFC_SAMPLE_IAC, iac_raw);
    input_v = PFC_ADC_Convert(PFC_SAMPLE_VDC, vdc_raw);
    g_pfc_adc.bus_voltage_unfiltered_v = input_v;

    if (g_pfc_adc_filter.initialized == 0U)
    {
        g_pfc_adc_filter.x1 = input_v;
        g_pfc_adc_filter.x2 = input_v;
        g_pfc_adc_filter.y1 = input_v;
        g_pfc_adc_filter.y2 = input_v;
        g_pfc_adc_filter.lpf_v = input_v;
        g_pfc_adc_filter.initialized = 1U;
        notched_v = input_v;
    }
    else
    {
        // 二阶陷波：y=b0*x+b1*x1+b2*x2-a1*y1-a2*y2。
        notched_v = PFC_ADC_VDC_NOTCH_B0 * input_v +
                    PFC_ADC_VDC_NOTCH_B1 * g_pfc_adc_filter.x1 +
                    PFC_ADC_VDC_NOTCH_B2 * g_pfc_adc_filter.x2 -
                    PFC_ADC_VDC_NOTCH_A1 * g_pfc_adc_filter.y1 -
                    PFC_ADC_VDC_NOTCH_A2 * g_pfc_adc_filter.y2;
        g_pfc_adc_filter.x2 = g_pfc_adc_filter.x1;
        g_pfc_adc_filter.x1 = input_v;
        g_pfc_adc_filter.y2 = g_pfc_adc_filter.y1;
        g_pfc_adc_filter.y1 = notched_v;

        // 一阶低通：与参考工程一致，alpha=2*pi*fc/(Fs+2*pi*fc)。
        g_pfc_adc_filter.lpf_v += PFC_ADC_VDC_LPF_ALPHA *
                                 (notched_v - g_pfc_adc_filter.lpf_v);
    }

    g_pfc_adc.bus_voltage_v = g_pfc_adc_filter.lpf_v;
    return &g_pfc_adc;
}
