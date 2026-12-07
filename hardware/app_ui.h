#ifndef APP_UI_H
#define APP_UI_H

#include <stdint.h>
#include "inverter.h"

/* 命令由后台提交，ADC ISR消费；保留原CCS命令数值。 */
enum
{
    APP_CMD_NONE = 0U,
    APP_CMD_START_OPEN_LOOP = 1U,
    APP_CMD_STOP = 2U,
    APP_CMD_CLEAR = 3U,
    APP_CMD_START_CLOSED_LOOP = 4U,
    APP_CMD_RESTART = 5U,
    APP_CMD_VOLT_DOWN = 10U,
    APP_CMD_VOLT_UP,
    APP_CMD_FREQ_DOWN,
    APP_CMD_FREQ_UP,
    APP_CMD_FREQ_PRESET
};

/* 状态和ADC快照由main.c维护，后台只读码值并提交命令。 */
extern volatile uint16_t g_app_command;
extern volatile Inverter_Request_t g_app_run_request;
extern volatile uint16_t g_adc_ia_raw;
extern volatile uint16_t g_adc_ic_raw;
extern volatile uint16_t g_adc_uab_raw;
extern volatile uint16_t g_adc_ubc_raw;
extern volatile uint16_t g_adc_vdc_raw;
extern volatile uint16_t g_adc_A8_raw;
extern volatile uint16_t g_adc_A6_raw;

void App_UI_Init(void);
void App_UI_Task(uint32_t now_ms);

#endif
