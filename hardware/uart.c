#include "uart.h"
#include "app_config.h"
#include "device.h"
#include "driverlib.h"
#include <limits.h>

#define UART_FRAME_MAX_WORDS (APP_VOFA_CHANNELS + 1U)
#define UART_FRAME_MAX_BYTES (UART_FRAME_MAX_WORDS * 4U)
#define UART_JUSTFLOAT_TAIL  (0x7F800000UL)  /* 线上字节顺序：00 00 80 7F */

/* FIFO深度16字节，剩4字节时补入最多3个float，即12字节。 */
#define UART_FIFO_TRIGGER    SCI_FIFO_TX4
#define UART_BURST_WORDS     (3U)

#if (APP_VOFA_PERIOD_MS < 1U) || (APP_VOFA_PERIOD_MS > 65535U)
#error Invalid VOFA sample period
#endif
#if (APP_VOFA_BAUD_RATE / 1000UL) * APP_VOFA_PERIOD_MS <= UART_FRAME_MAX_BYTES * 10UL
#error VOFA baud rate is too low for the selected frame period
#endif

typedef char UART_Float_Must_Be_32_Bits[(sizeof(float) * CHAR_BIT == 32U) ? 1 : -1];

/* ADC中断提交整帧，SCI中断续发。两者使用非嵌套中断。 */
static volatile uint32_t s_frame[UART_FRAME_MAX_WORDS];
static volatile uint16_t s_frame_words;
static volatile uint16_t s_next_word;

/* RX中断提交整行，后台复制完成后释放。忙时丢弃后续整行。 */
static volatile char s_rx_line[UART_COMMAND_CAPACITY];
static volatile bool s_rx_ready;
static uint16_t s_rx_length;
static bool s_rx_discard;

typedef union
{
    float value;
    uint32_t bits;
} UART_FloatBits_t;

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(UART_FillFifo)
#endif
static inline void UART_FillFifo(void)
{
    uint16_t index = s_next_word;
    const uint16_t frame_words = s_frame_words;
    uint16_t end = index + UART_BURST_WORDS;

    if (end > frame_words) end = frame_words;
    while (index < end)
    {
        const uint32_t word = s_frame[index++];

        /* C28x的char为16位，逐次写入线路上的8位数据，小端发送。 */
        SCI_writeCharNonBlocking(SCIA_BASE, (uint16_t)(word & 0xFFUL));
        SCI_writeCharNonBlocking(SCIA_BASE, (uint16_t)((word >> 8U) & 0xFFUL));
        SCI_writeCharNonBlocking(SCIA_BASE, (uint16_t)((word >> 16U) & 0xFFUL));
        SCI_writeCharNonBlocking(SCIA_BASE, (uint16_t)(word >> 24U));
    }
    s_next_word = index;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(UART_TxISR, ".TI.ramfunc")
#endif
static __interrupt void UART_TxISR(void)
{
    if (SCI_getTxFIFOStatus(SCIA_BASE) <= UART_FIFO_TRIGGER) UART_FillFifo();
    if (s_next_word == s_frame_words) SCI_disableInterrupt(SCIA_BASE, SCI_INT_TXFF);
    SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_TXFF);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP9);
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(UART_RxISR, ".TI.ramfunc")
#endif
static __interrupt void UART_RxISR(void)
{
    uint16_t remaining;

    SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_RXFF);
    remaining = (uint16_t)SCI_getRxFIFOStatus(SCIA_BASE);

    if (SCI_getOverflowStatus(SCIA_BASE))
    {
        s_rx_length = 0U;
        s_rx_discard = true;
        SCI_resetRxFIFO(SCIA_BASE);
        SCI_clearOverflowStatus(SCIA_BASE);
        remaining = 0U;
    }

    while (remaining-- != 0U)
    {
        const uint16_t word = HWREGH(SCIA_BASE + SCI_O_RXBUF);
        const uint16_t ch = word & SCI_RXBUF_SAR_M;

        if ((word & (SCI_RXBUF_SCIFFPE | SCI_RXBUF_SCIFFFE)) != 0U)
        {
            s_rx_length = 0U;
            s_rx_discard = true;
        }
        else if (ch == '\n')
        {
            if (!s_rx_discard && !s_rx_ready && (s_rx_length != 0U))
            {
                if (s_rx_line[s_rx_length - 1U] == '\r') s_rx_length--;
                s_rx_line[s_rx_length] = '\0';
                s_rx_ready = (s_rx_length != 0U);
            }
            s_rx_length = 0U;
            s_rx_discard = false;
        }
        else if (s_rx_ready || (s_rx_length >= UART_COMMAND_CAPACITY - 1U) ||
                 ((ch < ' ' || ch > '~') && (ch != '\r')))
        {
            s_rx_length = 0U;
            s_rx_discard = true;
        }
        else if (!s_rx_discard)
        {
            s_rx_line[s_rx_length++] = (char)ch;
        }
    }

    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP9);
}

void UART_Init(void)
{
    /* SCIA使用GPIO28接收、GPIO29发送，底板排针连线见README。 */
    GPIO_setPinConfig(GPIO_28_SCIA_RX);
    GPIO_setPadConfig(28U, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(28U, GPIO_QUAL_ASYNC);
    GPIO_setPinConfig(GPIO_29_SCIA_TX);
    GPIO_setPadConfig(29U, GPIO_PIN_TYPE_STD);
    SCI_performSoftwareReset(SCIA_BASE);
    SCI_setConfig(SCIA_BASE, DEVICE_LSPCLK_FREQ, APP_VOFA_BAUD_RATE,
                  SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE);
    SCI_resetChannels(SCIA_BASE);
    SCI_enableFIFO(SCIA_BASE);
    SCI_resetTxFIFO(SCIA_BASE);
    SCI_resetRxFIFO(SCIA_BASE);
    SCI_enableRxModule(SCIA_BASE);
    SCI_setFIFOInterruptLevel(SCIA_BASE, UART_FIFO_TRIGGER, SCI_FIFO_RX1);
    SCI_disableInterrupt(SCIA_BASE, SCI_INT_TXFF);
    SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_TXFF | SCI_INT_RXFF);
    Interrupt_register(INT_SCIA_TX, &UART_TxISR);
    Interrupt_register(INT_SCIA_RX, &UART_RxISR);
    Interrupt_enable(INT_SCIA_TX);
    Interrupt_enable(INT_SCIA_RX);
    SCI_enableInterrupt(SCIA_BASE, SCI_INT_RXFF);
}

bool UART_ReadCommand(char line[UART_COMMAND_CAPACITY])
{
    uint16_t i = 0U;

    if (!s_rx_ready) return false;
    do
    {
        line[i] = s_rx_line[i];
    } while (line[i++] != '\0');
    s_rx_ready = false;
    return true;
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(UART_SendFloatFrame, ".TI.ramfunc")
#endif
bool UART_SendFloatFrame(const float *data, uint16_t count)
{
    uint16_t i;

    /* 缓冲区或FIFO仍忙时整帧跳过，保持已提交的数据完整。 */
    if ((count == 0U) || (count > APP_VOFA_CHANNELS) ||
        (s_next_word != s_frame_words) ||
        (SCI_getTxFIFOStatus(SCIA_BASE) > UART_FIFO_TRIGGER)) return false;

    /* SCI复位同时影响TX，等上一帧离开发送移位寄存器再恢复接收。 */
    if ((SCI_getRxStatus(SCIA_BASE) & SCI_RXSTATUS_ERROR) != 0U)
    {
        if (SCI_getTxFIFOStatus(SCIA_BASE) != SCI_FIFO_TX0 ||
            (HWREGH(SCIA_BASE + SCI_O_CTL2) & SCI_CTL2_TXEMPTY) == 0U) return false;
        s_rx_length = 0U;
        s_rx_discard = true;
        SCI_performSoftwareReset(SCIA_BASE);
        SCI_resetRxFIFO(SCIA_BASE);
        SCI_clearOverflowStatus(SCIA_BASE);
        SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_RXFF);
    }

    for (i = 0U; i < count; i++)
    {
        UART_FloatBits_t encoded;
        encoded.value = data[i];
        s_frame[i] = encoded.bits;
    }
    s_frame[count] = UART_JUSTFLOAT_TAIL;
    s_frame_words = count + 1U;

    /* 首批先写入FIFO，余下数据由FIFO中断续发。 */
    s_next_word = 0U;
    UART_FillFifo();
    SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_TXFF);
    if (s_next_word < s_frame_words) SCI_enableInterrupt(SCIA_BASE, SCI_INT_TXFF);
    return true;
}
