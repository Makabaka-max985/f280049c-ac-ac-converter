#include "drv_oled.h"
#include "oled_font.h"

#include "driverlib.h"
#include "device.h"
#include "board.h"

/* 硬件I2CA驱动SSD1306。GPIO模式只用于释放卡住的总线。 */
#ifndef OLED_I2C_BASE
#define OLED_I2C_BASE I2CA_BASE
#endif

#ifndef OLED_I2C_TARGET_ADDRESS
#define OLED_I2C_TARGET_ADDRESS 0x3CU
#endif

#define OLED_I2C_TIMEOUT_US     5000U
#define OLED_I2C_CLEAR_DELAY_US 5U
#define OLED_I2C_SCL_WAIT_US   100U

#define OLED_MAX_COLUMN        128U

static uint16_t s_oled_ready = 0U;

/* ========================================================================== */
/* F280049C I2CA low-level                                                    */
/* ========================================================================== */

/* SCL开漏释放之后，确认实际回到高电平再继续。 */
static uint16_t OLED_I2C_WaitSclHigh(void)
{
    uint16_t timeout = OLED_I2C_SCL_WAIT_US;

    while (GPIO_readPin(OLED_I2C_I2CSCL_GPIO) == 0U)
    {
        if (timeout == 0U) return 0U;
        DEVICE_DELAY_US(1U);
        timeout--;
    }
    return 1U;
}

static uint16_t OLED_I2C_ClearBus(void)
{
    uint16_t pulses;
    uint16_t ready;

    /* 单主机总线。先释放控制器，再用开漏GPIO检查两根线。 */
    I2C_disableModule(OLED_I2C_BASE);
    GPIO_setDirectionMode(OLED_I2C_I2CSDA_GPIO, GPIO_DIR_MODE_IN);
    GPIO_setDirectionMode(OLED_I2C_I2CSCL_GPIO, GPIO_DIR_MODE_IN);
    GPIO_setPinConfig(GPIO_26_GPIO26);
    GPIO_setPinConfig(GPIO_27_GPIO27);
    GPIO_setPadConfig(OLED_I2C_I2CSDA_GPIO, GPIO_PIN_TYPE_OD | GPIO_PIN_TYPE_PULLUP);
    GPIO_setPadConfig(OLED_I2C_I2CSCL_GPIO, GPIO_PIN_TYPE_OD | GPIO_PIN_TYPE_PULLUP);
    GPIO_writePin(OLED_I2C_I2CSDA_GPIO, 1U);
    GPIO_writePin(OLED_I2C_I2CSCL_GPIO, 1U);
    GPIO_setDirectionMode(OLED_I2C_I2CSDA_GPIO, GPIO_DIR_MODE_OUT);
    GPIO_setDirectionMode(OLED_I2C_I2CSCL_GPIO, GPIO_DIR_MODE_OUT);
    DEVICE_DELAY_US(OLED_I2C_CLEAR_DELAY_US);

    ready = OLED_I2C_WaitSclHigh();
    if (ready != 0U && GPIO_readPin(OLED_I2C_I2CSDA_GPIO) == 0U)
    {
        /* 从机可能停在待发送或ACK位，最多补9个SCL时钟。 */
        for (pulses = 0U; pulses < 9U; pulses++)
        {
            GPIO_writePin(OLED_I2C_I2CSCL_GPIO, 0U);
            DEVICE_DELAY_US(OLED_I2C_CLEAR_DELAY_US);
            GPIO_writePin(OLED_I2C_I2CSCL_GPIO, 1U);
            ready = OLED_I2C_WaitSclHigh();
            if (ready == 0U) break;
            DEVICE_DELAY_US(OLED_I2C_CLEAR_DELAY_US);
            if (GPIO_readPin(OLED_I2C_I2CSDA_GPIO) != 0U)
            {
                /* SCL低时拉低SDA，SCL释放为高后再释放SDA，形成STOP。 */
                GPIO_writePin(OLED_I2C_I2CSCL_GPIO, 0U);
                GPIO_writePin(OLED_I2C_I2CSDA_GPIO, 0U);
                DEVICE_DELAY_US(OLED_I2C_CLEAR_DELAY_US);
                GPIO_writePin(OLED_I2C_I2CSCL_GPIO, 1U);
                ready = OLED_I2C_WaitSclHigh();
                DEVICE_DELAY_US(OLED_I2C_CLEAR_DELAY_US);
                GPIO_writePin(OLED_I2C_I2CSDA_GPIO, 1U);
                DEVICE_DELAY_US(OLED_I2C_CLEAR_DELAY_US);
                break;
            }
        }
    }

    ready = (ready != 0U) && (GPIO_readPin(OLED_I2C_I2CSCL_GPIO) != 0U) &&
            (GPIO_readPin(OLED_I2C_I2CSDA_GPIO) != 0U);
    GPIO_setDirectionMode(OLED_I2C_I2CSDA_GPIO, GPIO_DIR_MODE_IN);
    GPIO_setDirectionMode(OLED_I2C_I2CSCL_GPIO, GPIO_DIR_MODE_IN);
    GPIO_setPadConfig(OLED_I2C_I2CSDA_GPIO, GPIO_PIN_TYPE_STD | GPIO_PIN_TYPE_PULLUP);
    GPIO_setPadConfig(OLED_I2C_I2CSCL_GPIO, GPIO_PIN_TYPE_STD | GPIO_PIN_TYPE_PULLUP);
    GPIO_setPinConfig(OLED_I2C_I2CSDA_PIN_CONFIG);
    GPIO_setPinConfig(OLED_I2C_I2CSCL_PIN_CONFIG);

    if (ready == 0U) return 0U;

    /* 复位整个外设，清除残留的STP和FIFO状态，复用板级时钟配置。 */
    SysCtl_resetPeripheral(SYSCTL_PERIPH_RES_I2CA);
    OLED_I2C_init();
    I2C_enableFIFO(OLED_I2C_BASE);
    return 1U;
}

static uint16_t OLED_I2C_WaitBusIdle(void)
{
    uint32_t timeout = OLED_I2C_TIMEOUT_US;

    while (I2C_getStopConditionStatus(OLED_I2C_BASE) || I2C_isBusBusy(OLED_I2C_BASE))
    {
        if (timeout == 0U) return 0U;
        DEVICE_DELAY_US(1U);
        timeout--;
    }
    return 1U;
}

static uint16_t OLED_I2C_HasError(uint16_t status)
{
    return (status & (I2C_STS_ARB_LOST | I2C_STS_NO_ACK)) != 0U;
}

/* SSD1306固定长度事务。先填FIFO再START，硬件在计数归零时发送STOP。 */
static uint16_t OLED_I2C_Write(unsigned char control,
                               const unsigned char *data,
                               uint16_t length)
{
    uint16_t i = 0U;
    uint16_t status;
    uint32_t timeout;

    if (OLED_I2C_WaitBusIdle() == 0U) goto failed;

    I2C_clearStatus(OLED_I2C_BASE, I2C_STS_NO_ACK | I2C_STS_ARB_LOST |
                    I2C_STS_STOP_CONDITION);
    I2C_setTargetAddress(OLED_I2C_BASE, (uint16_t)OLED_I2C_TARGET_ADDRESS);
    I2C_setConfig(OLED_I2C_BASE, I2C_CONTROLLER_SEND_MODE);
    I2C_setDataCount(OLED_I2C_BASE, (uint16_t)(length + 1U));

    I2C_putData(OLED_I2C_BASE, (uint16_t)(control & 0xFFU));
    while ((i < length) && (i < (uint16_t)I2C_FIFO_TXFULL - 1U))
    {
        I2C_putData(OLED_I2C_BASE, (uint16_t)(data[i] & 0xFFU));
        i++;
    }
    I2C_sendStartCondition(OLED_I2C_BASE);
    I2C_sendStopCondition(OLED_I2C_BASE);

    timeout = OLED_I2C_TIMEOUT_US;
    while (i < length)
    {
        if (OLED_I2C_HasError(I2C_getStatus(OLED_I2C_BASE)) != 0U) goto failed;
        if (I2C_getTxFIFOStatus(OLED_I2C_BASE) < I2C_FIFO_TXFULL)
        {
            I2C_putData(OLED_I2C_BASE, (uint16_t)(data[i] & 0xFFU));
            i++;
            timeout = OLED_I2C_TIMEOUT_US;
        }
        else
        {
            if (timeout == 0U) goto failed;
            DEVICE_DELAY_US(1U);
            timeout--;
        }
    }

    timeout = OLED_I2C_TIMEOUT_US;
    for (;;)
    {
        status = I2C_getStatus(OLED_I2C_BASE);
        if (OLED_I2C_HasError(status) != 0U) goto failed;
        if ((status & I2C_STS_STOP_CONDITION) != 0U &&
            !I2C_getStopConditionStatus(OLED_I2C_BASE))
        {
            I2C_clearStatus(OLED_I2C_BASE, I2C_STS_STOP_CONDITION);
            return 1U;
        }
        if (timeout == 0U) goto failed;
        DEVICE_DELAY_US(1U);
        timeout--;
    }

failed:
    /* 失败后释放引脚。恢复任务会清总线并重新初始化，避免再强发STOP。 */
    I2C_disableModule(OLED_I2C_BASE);
    return 0U;
}

static uint16_t OLED_WriteCommand(unsigned char command)
{
    return OLED_I2C_Write(0x00U, &command, 1U);
}

static uint16_t OLED_Display_On(void)
{
    return OLED_WriteCommand(0x8DU) &&
           OLED_WriteCommand(0x14U) &&
           OLED_WriteCommand(0xAFU);
}

static uint16_t OLED_Clear(void)
{
    static const unsigned char blank[OLED_MAX_COLUMN] = {0U};
    unsigned char position[3] = {0U, 0x10U, 0x00U};
    uint16_t page;

    for (page = 0U; page < 8U; page++)
    {
        position[0] = (unsigned char)(0xB0U + page);
        if ((OLED_I2C_Write(0x00U, position, 3U) == 0U) ||
            (OLED_I2C_Write(0x40U, blank, OLED_MAX_COLUMN) == 0U)) return 0U;
    }
    return 1U;
}

uint16_t OLED_ShowLine16Part(uint16_t page, const char text[16],
                             uint16_t first, uint16_t count)
{
    unsigned char data[OLED_MAX_COLUMN];
    unsigned char position[3];
    uint16_t x;
    uint16_t half;
    uint16_t col;
    uint16_t i;

    if ((page >= 7U) || (s_oled_ready == 0U) ||
        (first >= 16U) || (count == 0U) || (count > 16U - first)) return 0U;

    x = 8U * first;
    position[1] = (unsigned char)(0x10U | (x >> 4U));
    position[2] = (unsigned char)(x & 0x0FU);
    /* 两个显存页使用同一列起点，只传输变动字符覆盖的像素。 */
    for (half = 0U; half < 2U; half++)
    {
        for (col = 0U; col < count; col++)
        {
            unsigned char c = (unsigned char)text[first + col];
            if ((c < ' ') || (c > '~')) c = '?';
            for (i = 0U; i < 8U; i++)
            {
                data[col * 8U + i] = F8X16[(uint16_t)(c - ' ') * 16U + half * 8U + i];
            }
        }

        position[0] = (unsigned char)(0xB0U + page + half);
        if ((OLED_I2C_Write(0x00U, position, 3U) == 0U) ||
            (OLED_I2C_Write(0x40U, data, 8U * count) == 0U))
        {
            s_oled_ready = 0U;
            return 0U;
        }
    }
    return 1U;
}

static uint16_t OLED_Configure(void)
{
    static const unsigned char commands[] =
    {
        0x00U, 0x10U, 0x40U,  /* 起始列和显示起始行 */
        0x81U, 0xCFU,         /* 对比度 */
        0xA1U, 0xC8U, 0xA6U,  /* SEG/COM方向，正常显示 */
        0xA8U, 0x3FU,         /* 64行扫描 */
        0xD3U, 0x00U,         /* 显示偏移 */
        0xD5U, 0x80U,         /* 显示时钟 */
        0xD9U, 0xF1U,         /* 预充电 */
        0xDAU, 0x12U,         /* COM引脚配置 */
        0xDBU, 0x30U,         /* VCOMH */
        0x20U, 0x02U,         /* 页寻址 */
        0xA4U                 /* 显示显存内容 */
    };

    return OLED_I2C_Write(0x00U, commands, sizeof(commands));
}


void OLED_Init(void)
{
    s_oled_ready = 0U;

    /* 四线模块无RES脚。冷启动先等电源稳定，关屏后清显存。 */
    DEVICE_DELAY_US(200000U);
    if (OLED_I2C_ClearBus() && OLED_WriteCommand(0xAEU) &&
        OLED_Configure() && OLED_Clear() && OLED_Display_On())
    {
        s_oled_ready = 1U;
    }
}

uint16_t OLED_IsReady(void)
{
    return s_oled_ready;
}


uint16_t OLED_Recover(void)
{
    s_oled_ready = 0U;
    if (OLED_I2C_ClearBus() == 0U) return 0U;
    /* 运行时保留面板显示，恢复配置后由UI重写各行。 */
    if (OLED_Configure() && OLED_Display_On()) s_oled_ready = 1U;
    return s_oled_ready;
}
