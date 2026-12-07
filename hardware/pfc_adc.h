/** @file pfc_adc.h
 *  @brief PFC采样换算及母线滤波；ADC触发和读取仍由板级与main负责。
 */
#ifndef PFC_ADC_H
#define PFC_ADC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A8交流电压保留本板标定。 */
#define PFC_VAC_ZERO                (2002.0f)
#define PFC_VAC_GAIN                (0.19212f) /* V/码 */
#define PFC_VAC_SIGN                (1.0f)
/* A6单端直采传感器输出；倍率按实测0.77 A与OLED 1.2 A初调。 */
#define PFC_IAC_ZERO                (2664.0f)
#define PFC_IAC_GAIN                (0.0252f) /* A/码 */
#define PFC_IAC_SIGN                (-1.0f)
/* 母线沿用本板实测标定。 */
#define PFC_VDC_ZERO                (2150.0f)
#define PFC_VDC_GAIN                (0.146407f)

/* 实际由40 kHz ADC中断二分频调用，不能按40 kHz计算滤波系数。 */
#define PFC_ADC_SAMPLE_HZ           (20000.0f)
#define PFC_ADC_VDC_LPF_HZ          (500.0f)
#define PFC_ADC_VDC_LPF_ALPHA       \
    ((6.28318530718f * PFC_ADC_VDC_LPF_HZ) / \
     (PFC_ADC_SAMPLE_HZ + 6.28318530718f * PFC_ADC_VDC_LPF_HZ))

/* 参考工程：Fs=20 kHz，f0=100 Hz，Q=5，a0已归一化。
 * 改采样频率或陷波频率时，须重新计算全部五个系数。
 */
#define PFC_ADC_VDC_NOTCH_B0        (0.99686876f)
#define PFC_ADC_VDC_NOTCH_B1        (-1.99275373f)
#define PFC_ADC_VDC_NOTCH_B2        (0.99686876f)
#define PFC_ADC_VDC_NOTCH_A1        (-1.99275373f)
#define PFC_ADC_VDC_NOTCH_A2        (0.99373752f)

typedef enum
{
    PFC_SAMPLE_VDC = 0,
    PFC_SAMPLE_VAC,
    PFC_SAMPLE_IAC
} PFC_Sample_t;

typedef struct
{
    float vac_v;                    /* A8：带符号瞬时电压，V */
    float iac_a;                    /* A6：带符号瞬时电流，A */
    float bus_voltage_unfiltered_v; /* B3：换算值，瞬时过压保护使用 */
    float bus_voltage_v;            /* 再经500 Hz一阶低通后，V，保留符号 */
} PFC_ADC_Measurement_t;

/** 清除测量和滤波历史；首帧以当前电压建立初值，避免从0缓慢爬升。 */
void PFC_ADC_Init(void);
/** 仅换算，保留正负号；后台OLED调用不推进滤波状态。 */
float PFC_ADC_Convert(PFC_Sample_t channel, uint16_t raw);
/** 每50 us调用一次；返回模块内部结果，仅在同一中断内读取。 */
const PFC_ADC_Measurement_t *PFC_ADC_Process(uint16_t vac_raw,
                                         uint16_t iac_raw,
                                         uint16_t vdc_raw);

#ifdef __cplusplus
}
#endif

#endif
