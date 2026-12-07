#ifndef CTRL_H
#define CTRL_H

#include <stdbool.h>
#include <stdint.h>

#define CTRL_SAMPLE_HZ              (40000.0f) /* ADC控制周期25 us */
#define CTRL_FREQ_MIN_HZ             (20.0f)
#define CTRL_FREQ_MAX_HZ             (100.0f)
#define CTRL_VLINE_MIN_V             (0.0f)
#define CTRL_VLINE_MAX_V             (36.0f)

/* 在CCS Expressions中写入目标，控制中断按0.1 Hz、0.1 V分辨率应用。 */
extern volatile float g_ctrl_frequency_hz;
extern volatile float g_ctrl_line_voltage_v;

typedef struct
{
    float frequency_hz;
    float frequency_target_hz;
    float line_voltage_v;
    float omega_rad_s;
    float phase_rad;
    float phase_step_rad;

    float amplitude_v;
    float ramp_start_v;
    float ramp_target_v;
    float ramp_step_v;
    float ramp_inv_frames;
    uint32_t ramp_count;
    uint32_t ramp_frames;
} Ctrl_t;

void Ctrl_Init(Ctrl_t *ctrl, float line_voltage_v, float frequency_hz, float softstart_s);
void Ctrl_Reset(Ctrl_t *ctrl);
void Ctrl_SelectNextFrequency(const Ctrl_t *ctrl);
void Ctrl_UpdateSetpoints(Ctrl_t *ctrl, bool running);
void Ctrl_Step(Ctrl_t *ctrl);

#endif
