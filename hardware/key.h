#ifndef HARDWARE_KEY_H
#define HARDWARE_KEY_H

#include <stdint.h>


/* ==========================================================================
 * 按键GPIO定义
 *
 * 原理图对应关系：
 * K1 -> SPICS  -> F280049C Pin66 -> GPIO57
 * K2 -> SCIBTX -> F280049C Pin85 -> GPIO56
 * K3 -> SPICLK -> F280049C Pin65 -> GPIO40
 * ========================================================================== */

#define KEY1_GPIO_PIN      57U
#define KEY2_GPIO_PIN      56U
#define KEY3_GPIO_PIN      40U


/* ==========================================================================
 * 按键事件
 * ========================================================================== */

typedef enum
{
    KEY_EVENT_NONE = 0U,

    KEY_EVENT_K1,
    KEY_EVENT_K2,
    KEY_EVENT_K3,
    KEY_EVENT_K1_LONG,
    KEY_EVENT_K2_LONG,
    KEY_EVENT_K3_LONG

} KEY_Event_t;


/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/**
 * @brief 初始化按键驱动
 *
 * GPIO硬件配置由SysConfig和Board_init()完成，
 * 本函数只初始化按键的软件状态。
 */
void KEY_Init(void);


/**
 * @brief 扫描按键
 *
 * 每按下一次，只返回一次按键事件。
 * 传入毫秒时基，非阻塞20ms消抖；短按释放时触发，长按1秒触发。
 *
 * @return KEY_Event_t
 */
KEY_Event_t KEY_Scan(uint32_t now_ms);


#endif /* HARDWARE_KEY_H */
