#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 0=采样/校零；1=外接直流母线逆变；2=PFC+三相逆变；3=仅PFC。 */
#define APP_POWER_MODE              (2U)
#define APP_PFC_OUTPUT_MODE         ((APP_POWER_MODE == 2U) || (APP_POWER_MODE == 3U))
/* 输出总开关；模式1/2/3均需启动命令才允许输出。 */
#define APP_OUTPUT_ENABLE           (1U)

/* 各模式都发送4路JustFloat，230400 baud下每1 ms发送20字节。 */
#define APP_VOFA_ENABLE             (1U)
#define APP_VOFA_BAUD_RATE          (230400UL)
#define APP_VOFA_CHANNELS           (4U)
#define APP_VOFA_PERIOD_MS          (1U)

/* 原共用EN#固定输出低电平，供逆变驱动输入使用。 */
#define BOARD_PWM_EN_GPIO           (34U)
#define BOARD_PWM_EN_PIN_CONFIG     GPIO_34_GPIO34

#endif
