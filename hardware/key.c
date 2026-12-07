#include "key.h"
#include "driverlib.h"

#define KEY_DEBOUNCE_MS       (20UL)
#define KEY_LONG_PRESS_MS     (1000UL)

typedef struct
{
    uint16_t raw;
    uint16_t stable;
    uint16_t long_sent;
    uint32_t changed_ms;
    uint32_t pressed_ms;
} KEY_State_t;

static KEY_State_t g_key[3];

void KEY_Init(void)
{
    uint16_t i;
    for (i = 0U; i < 3U; i++)
    {
        g_key[i].raw = 1U;
        g_key[i].stable = 1U;
        g_key[i].long_sent = 0U;
        g_key[i].changed_ms = 0UL;
        g_key[i].pressed_ms = 0UL;
    }
}

KEY_Event_t KEY_Scan(uint32_t now_ms)
{
    const uint32_t pins[3] = {KEY1_GPIO_PIN, KEY2_GPIO_PIN, KEY3_GPIO_PIN};
    KEY_Event_t event = KEY_EVENT_NONE;
    uint16_t i;

    for (i = 0U; i < 3U; i++)
    {
        uint16_t raw = GPIO_readPin(pins[i]);
        KEY_State_t *key = &g_key[i];
        if (raw != key->raw)
        {
            key->raw = raw;
            key->changed_ms = now_ms;
        }
        if ((uint32_t)(now_ms - key->changed_ms) >= KEY_DEBOUNCE_MS &&
            key->stable != key->raw)
        {
            key->stable = key->raw;
            if (key->stable == 0U)
            {
                key->pressed_ms = now_ms;
                key->long_sent = 0U;
            }
            else if (key->long_sent == 0U && event == KEY_EVENT_NONE)
            {
                /* 短按在释放时产生，避免长按同时执行短按动作。 */
                event = (KEY_Event_t)(KEY_EVENT_K1 + i);
            }
        }
        if (key->stable == 0U && key->raw == 0U && key->long_sent == 0U &&
            (uint32_t)(now_ms - key->pressed_ms) >= KEY_LONG_PRESS_MS &&
            event == KEY_EVENT_NONE)
        {
            key->long_sent = 1U;
            event = (KEY_Event_t)(KEY_EVENT_K1_LONG + i);
        }
    }
    return event;
}
