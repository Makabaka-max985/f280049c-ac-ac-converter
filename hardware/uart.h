#ifndef HARDWARE_UART_H
#define HARDWARE_UART_H

#include <stdbool.h>
#include <stdint.h>

#define UART_COMMAND_CAPACITY       (32U)

/** @brief 初始化SCIA收发和FIFO中断，在开启全局中断前调用。 */
void UART_Init(void);

/** @brief 在后台读取一条完整命令，支持LF和CRLF。 */
bool UART_ReadCommand(char line[UART_COMMAND_CAPACITY]);

/** @brief 在Timer0中断中提交JustFloat数据，忙或超过配置通道数时返回false。 */
bool UART_SendFloatFrame(const float *data, uint16_t count);

#endif /* HARDWARE_UART_H */
