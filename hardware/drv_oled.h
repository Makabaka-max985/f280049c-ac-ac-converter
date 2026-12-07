#ifndef HARDWARE_DRV_OLED_H
#define HARDWARE_DRV_OLED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* SSD1306 128×64，SysConfig配置I2CA为100 kHz，GPIO26/SDA、GPIO27/SCL。 */
void OLED_Init(void);
uint16_t OLED_IsReady(void);

/* 只更新行内[first, first + count)字符，两页均写成功时返回1。 */
uint16_t OLED_ShowLine16Part(uint16_t page, const char text[16],
                             uint16_t first, uint16_t count);

/* 在后台释放I2C总线、复位外设并重发显示配置。 */
uint16_t OLED_Recover(void);

#ifdef __cplusplus
}
#endif

#endif /* HARDWARE_DRV_OLED_H */
