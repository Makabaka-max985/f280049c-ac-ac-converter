/* 后台按键和OLED任务；不在控制中断内执行I2C或格式化。 */
#include "app_ui.h"
#include "app_config.h"
#include "drv_oled.h"
#include "key.h"
#include "pfc.h"
#include "pfc_adc.h"
#include <math.h>
#include <string.h>

#define OLED_ROW_INTERVAL_MS        (50UL)
#define OLED_RETRY_INTERVAL_MS      (250UL)

static uint16_t g_oled_page = (APP_POWER_MODE == 1U) ? 0U : 1U;

/* 标签6字符、码值4字符、带符号数值和单位6字符，固定填满16字符行。 */
static void App_OledFormat(char text[17], const char *label,
                           uint16_t raw, float value, char unit)
{
    uint16_t i;
    uint16_t code = (raw > 9999U) ? 9999U : raw;
    uint16_t tenths;

    for (i = 0U; i < 6U; i++)
    {
        if (*label != '\0') text[i] = *label++;
        else text[i] = ' ';
    }

    text[9] = (char)('0' + (code % 10U));
    code /= 10U;
    text[8] = (code != 0U) ? (char)('0' + (code % 10U)) : ' ';
    code /= 10U;
    text[7] = (code != 0U) ? (char)('0' + (code % 10U)) : ' ';
    code /= 10U;
    text[6] = (code != 0U) ? (char)('0' + code) : ' ';

    if (!isfinite(value) || fabsf(value) >= 99.95f)
    {
        text[10] = ' ';
        text[11] = 'O';
        text[12] = 'V';
        text[13] = 'R';
        text[14] = ' ';
        text[15] = unit;
        text[16] = '\0';
        return;
    }

    tenths = (uint16_t)(fabsf(value) * 10.0f + 0.5f);
    /* 舍入为零时统一显示正零。 */
    text[10] = (value < 0.0f && tenths != 0U) ? '-' : '+';
    text[11] = (char)('0' + (tenths / 100U));
    text[12] = (char)('0' + ((tenths / 10U) % 10U));
    text[13] = '.';
    text[14] = (char)('0' + (tenths % 10U));
    text[15] = unit;
    text[16] = '\0';
}

static void App_KeyTask(uint32_t now_ms)
{
    KEY_Event_t key = KEY_Scan(now_ms);
    if (key == KEY_EVENT_K1_LONG)
    {
#if APP_POWER_MODE == 2U
        g_app_command = APP_CMD_RESTART;
#elif APP_POWER_MODE == 3U
        PFC_Status_t pfc;
        PFC_GetStatus(&pfc);
        g_app_command = (pfc.state == PFC_STATE_STOP || pfc.state == PFC_STATE_FAULT) ?
                            APP_CMD_START_CLOSED_LOOP : APP_CMD_STOP;
#else
        g_app_command = (g_app_run_request == INV_REQUEST_STOP) ?
                            APP_CMD_START_CLOSED_LOOP : APP_CMD_STOP;
#endif
    }
    else if ((key == KEY_EVENT_K2) || (key == KEY_EVENT_K2_LONG))
        g_app_command = APP_CMD_FREQ_PRESET;
    else if ((key == KEY_EVENT_K3) || (key == KEY_EVENT_K3_LONG)) g_oled_page ^= 1U;
}

static void App_OledTask(uint32_t now_ms)
{
    static uint32_t last_ms = 0UL;
    static uint16_t row = 0U;
    static uint32_t retry_ms = 0UL;
    static char shown[4][16];
    static uint16_t valid_rows = 0U;
    char text[17];
    uint16_t raw;
    uint16_t first = 0U;
    uint16_t end = 16U;
    uint16_t row_bit = 1U << row;

    /* 限制恢复频率，故障期间继续处理按键。 */
    if (OLED_IsReady() == 0U)
    {
        if ((uint32_t)(now_ms - retry_ms) >= OLED_RETRY_INTERVAL_MS)
        {
            retry_ms = now_ms;
            if (OLED_Recover() != 0U) valid_rows = 0U;
        }
        return;
    }

    /* 100kHz全宽行约占24ms，限速给两次传输之间留出总线空闲时间。 */
    if ((uint32_t)(now_ms - last_ms) < OLED_ROW_INTERVAL_MS) return;
    last_ms = now_ms;
    /* 逆变页四路与PFC页的交流电压、电流均显示整周期有效值。 */
    if (g_oled_page == 0U)
    {
        switch (row)
        {
            case 0U:
                raw = g_adc_ia_raw;
                App_OledFormat(text, "B0Ia :", raw,
                               Inverter_GetIaRms(), 'A'); break;
            case 1U:
                raw = g_adc_ic_raw;
                App_OledFormat(text, "C3Ic :", raw,
                               Inverter_GetIcRms(), 'A'); break;
            case 2U:
                raw = g_adc_uab_raw;
                App_OledFormat(text, "C1UAB:", raw,
                               Inverter_GetUabRms(), 'V'); break;
            default:
                raw = g_adc_ubc_raw;
                App_OledFormat(text, "C0UBC:", raw,
                               Inverter_GetUbcRms(), 'V'); break;
        }
    }
    else
    {
        PFC_Status_t pfc;

        switch (row)
        {
            case 0U:
                raw = g_adc_vdc_raw;
                App_OledFormat(text, "B3VDC:", raw,
                               PFC_ADC_Convert(PFC_SAMPLE_VDC, raw), 'V'); break;
            case 1U:
                raw = g_adc_A8_raw;
                PFC_GetStatus(&pfc);
                App_OledFormat(text, "UacA8:", raw, pfc.vac_rms_v, 'V'); break;
            case 2U:
                raw = g_adc_A6_raw;
                PFC_GetStatus(&pfc);
                App_OledFormat(text, "IacA6:", raw, pfc.iac_rms_a, 'A'); break;
            default:
            {
                const char *state;
#if APP_POWER_MODE == 2U
                const char *inv;
#endif

                PFC_GetStatus(&pfc);
#if APP_POWER_MODE == 2U
                switch (pfc.state)
                {
                    case PFC_STATE_STOP:  state = "STP"; break;
                    case PFC_STATE_SYNC:  state = "SYN"; break;
                    case PFC_STATE_READY:
                        state = (g_app_run_request == INV_REQUEST_STOP) ? "K1" : "RDY";
                        break;
                    case PFC_STATE_RUN:   state = "RUN"; break;
                    default:              state = "FLT"; break;
                }

                switch (Inverter_GetStage())
                {
                    case INV_STAGE_CAL:         inv = "CAL"; break;
                    case INV_STAGE_WAIT:        inv = "WAIT"; break;
                    case INV_STAGE_PRELOAD:     inv = "PRE"; break;
                    case INV_STAGE_RAMP:        inv = "RAMP"; break;
                    case INV_STAGE_RUN:         inv = "RUN"; break;
                    case INV_STAGE_PWM_BLOCKED: inv = "TRIP"; break;
                    default:                    inv = "FLT"; break;
                }
                memset(text, ' ', 16U);
                memcpy(text, "PFC ", 4U);
                memcpy(&text[4], state, strlen(state));
                memcpy(&text[8], "INV ", 4U);
                memcpy(&text[12], inv, strlen(inv));
#else
                switch (pfc.state)
                {
                    case PFC_STATE_STOP:  state = "STOP"; break;
                    case PFC_STATE_SYNC:  state = "SYNC"; break;
                    case PFC_STATE_READY: state = "READY"; break;
                    case PFC_STATE_RUN:   state = "RUN"; break;
                    default:              state = "FAULT"; break;
                }
                memset(text, ' ', 16U);
                memcpy(text, "PFC: ", 5U);
                memcpy(&text[5], state, strlen(state));
#endif
                text[16] = '\0';
                break;
            }
        }
    }
    if ((valid_rows & row_bit) != 0U)
    {
        while ((first < end) && (text[first] == shown[row][first])) first++;
        while ((end > first) && (text[end - 1U] == shown[row][end - 1U])) end--;
    }
    if (first < end)
    {
        if (OLED_ShowLine16Part(row * 2U, text, first, end - first) == 0U) return;
        memcpy(shown[row], text, sizeof(shown[row]));
        valid_rows |= row_bit;
    }
    row = (row + 1U) % 4U;
}

void App_UI_Init(void)
{
    KEY_Init();
    OLED_Init();
}

void App_UI_Task(uint32_t now_ms)
{
    App_KeyTask(now_ms);
    App_OledTask(now_ms);
}
