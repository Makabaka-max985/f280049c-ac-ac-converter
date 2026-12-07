#include "driverlib.h"
#include "device.h"
#include "board.h"
#include "app_ui.h"
#include "pfc.h"
#include "inverter.h"
#include "app_config.h"
#include "uart.h"

#if APP_VOFA_ENABLE
#include <stdlib.h>
#include <string.h>
#endif

/* ADC/PWM静态配置由SysConfig生成：100MHz TBCLK，40kHz中心对齐，死区0.5us。 */
#define APP_BUS_START_V             (30.0f)
/* 模式2接入范围围绕60 V设定值，欠压判据从接入后开始。 */
#define APP_PFC_BUS_READY_MIN_V     (58.0f)
#define APP_PFC_BUS_READY_MAX_V     (62.0f)
#define APP_PFC_BUS_UV_V            (45.0f)
#define APP_PFC_BUS_UV_FRAMES       (800U)  /* 40 kHz下连续20 ms欠压才触发保护 */
#define APP_BUS_STABLE_MS           (500U)
#define APP_PWM_WRITE_MARGIN        (50U)   /* 离下一PERIOD装载至少留0.5us */
#define APP_INV_SETPOINT_FRAME      ((APP_POWER_MODE == 2U) ? 2U : 1U)
#define APP_VOFA_FRAME              (APP_INV_SETPOINT_FRAME + 2U)

/* 逆变启动设定。电压取线电压有效值，限流取相电流矢量峰值，过流阈值取单相瞬时峰值。 */
static const Inverter_Config_t g_inverter_config =
{
    .voltage_v = 32.0f,
    .frequency_hz = 50.0f,
    .softstart_s = 2.0f,
    .current_limit_a = 5.0f,
    .current_trip_a = 8.0f,
    .bus_min_v = 30.0f
};

typedef enum
{
    APP_FAULT_NONE = 0U,
    APP_FAULT_ADC_OVERFLOW = 2U,
    APP_FAULT_PWM_DEADLINE = 3U,
    APP_FAULT_BUS_UV = 4U
} App_Fault_t;

/* 后台提交命令，控制中断消费并更新运行请求。故障复位后仍保持停止。 */
volatile uint16_t g_app_command = APP_CMD_NONE;
volatile Inverter_Request_t g_app_run_request = INV_REQUEST_STOP;
static volatile App_Fault_t g_app_fault = APP_FAULT_NONE;

volatile uint16_t g_adc_ia_raw = 0U;
volatile uint16_t g_adc_ic_raw = 0U;
volatile uint16_t g_adc_uab_raw = 0U;
volatile uint16_t g_adc_ubc_raw = 0U;
volatile uint16_t g_adc_vdc_raw = 0U;
volatile uint16_t g_adc_A8_raw = 0U;
volatile uint16_t g_adc_A6_raw = 0U;

static volatile uint32_t g_tick_ms = 0UL;
static uint16_t g_bus_stable_ms = 0U;
static uint16_t g_bus_ready = 0U;
static bool g_bus_uv_armed;
static uint16_t g_bus_uv_frames = 0U;

static void App_Timer_Init(void);
static void App_ADC_ReadRaw(void);
static void App_CommandTask(void);
static void App_PowerTask(void);
static void App_Trip(App_Fault_t fault);
static uint32_t App_GetMs(void);
#if APP_VOFA_ENABLE
static void App_TuneTask(void);
static void App_WaveformTask(void);
#endif
__interrupt void App_ADC_ISR(void);
__interrupt void App_Timer_ISR(void);

void main(void)
{
    Device_init();
    DINT;
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    /* Board_init期间也不运行载波，防止生成文件提前输出PWM。 */
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    Board_init();
    /* 先写低电平锁存值，再将原共用EN#配置为输出。 */
    GPIO_writePin(BOARD_PWM_EN_GPIO, 0U);
    GPIO_setPinConfig(BOARD_PWM_EN_PIN_CONFIG);
    GPIO_setPadConfig(BOARD_PWM_EN_GPIO, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(BOARD_PWM_EN_GPIO, GPIO_DIR_MODE_OUT);
    App_Timer_Init();
    PFC_Init((APP_OUTPUT_ENABLE != 0U) && APP_PFC_OUTPUT_MODE);
    Inverter_Init(&g_inverter_config);
    /* 模式0/2上电只锁相，模式2由K1提交运行请求。 */
    if ((APP_POWER_MODE == 0U) || (APP_POWER_MODE == 2U)) PFC_BeginSync();
    App_UI_Init();
#if APP_VOFA_ENABLE
    UART_Init();
#endif

    Interrupt_register(INT_ADCA1, &App_ADC_ISR);
    Interrupt_register(INT_TIMER0, &App_Timer_ISR);
    ADC_clearInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
    Interrupt_enable(INT_ADCA1);
    Interrupt_enable(INT_TIMER0);
    CPUTimer_startTimer(CPUTIMER0_BASE);
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    EINT;
    while (1)
    {
        uint32_t now_ms = App_GetMs();
#if APP_VOFA_ENABLE
        App_TuneTask();
#endif
        App_UI_Task(now_ms);
    }
}

static void App_Timer_Init(void)
{
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0U);
    CPUTimer_setPeriod(CPUTIMER0_BASE, DEVICE_SYSCLK_FREQ / 1000UL - 1UL);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_clearOverflowFlag(CPUTIMER0_BASE);
    CPUTimer_setEmulationMode(CPUTIMER0_BASE, CPUTIMER_EMULATIONMODE_STOPAFTERNEXTDECREMENT);
    CPUTimer_enableInterrupt(CPUTIMER0_BASE);
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(App_ADC_ReadRaw)
#endif
static void App_ADC_ReadRaw(void)
{
    g_adc_ia_raw = ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER2);  /* B0 */
    g_adc_ic_raw = ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER0);  /* C3 */
    g_adc_uab_raw = ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER1); /* C1 */
    g_adc_ubc_raw = ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER2); /* C0 */
    g_adc_vdc_raw = ADC_readResult(ADCBRESULT_BASE, ADC_SOC_NUMBER1); /* B3 */
    g_adc_A8_raw = ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER0);
    g_adc_A6_raw = ADC_readResult(ADCARESULT_BASE, ADC_SOC_NUMBER1);
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(App_ModuleFaultActive)
#endif
static bool App_ModuleFaultActive(void)
{
    return (Inverter_IsFaulted() != 0U) ||
           (APP_PFC_OUTPUT_MODE && (PFC_IsFaulted() != 0U));
}

static void App_ResetRunRequest(void)
{
    g_app_run_request = INV_REQUEST_STOP;
    g_bus_stable_ms = 0U;
    g_bus_ready = 0U;
    g_bus_uv_armed = false;
    g_bus_uv_frames = 0U;
}

#if defined(__TI_COMPILER_VERSION__)
#pragma FUNC_ALWAYS_INLINE(App_PfcBusInRange)
#endif
static inline bool App_PfcBusInRange(float vdc)
{
    return (vdc >= APP_PFC_BUS_READY_MIN_V) && (vdc <= APP_PFC_BUS_READY_MAX_V);
}

static void App_Trip(App_Fault_t fault)
{
    /* 锁存首个应用故障，后续控制帧继续测量，同时保持PWM封锁。 */
    if (g_app_fault != APP_FAULT_NONE) return;
    g_app_fault = fault;
    App_ResetRunRequest();

    switch (fault)
    {
        case APP_FAULT_BUS_UV:
            PFC_Trip(PFC_FAULT_VDC);
            Inverter_Trip(INV_FAULT_UV);
            break;
        case APP_FAULT_PWM_DEADLINE:
            PFC_Trip(PFC_FAULT_TIMING);
            Inverter_Trip(INV_FAULT_TIMING);
            break;
        default:
            PFC_Trip(PFC_FAULT_ADC);
            Inverter_Trip(INV_FAULT_ADC);
            break;
    }
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(App_ADC_ISR, ".TI.ramfunc")
#endif
__interrupt void App_ADC_ISR(void)
{
    static uint16_t div2 = 0U;
    /* 模式2的1 ms任务与PFC快环错帧，减少两级闭环同时运行时的峰值耗时。 */
    static uint16_t div40 = (APP_POWER_MODE == 2U) ? 1U : 0U;
    float bus;
    bool overflow;
    bool late = false;

    /* 本次PERIOD已触发采样；用SOCA事件标志检查是否跨过下一装载点。 */
    EPWM_clearADCTriggerFlag(EPWM1_BASE, EPWM_SOC_A);
    /* ADCA SOC2指示本帧转换结束；进入中断时B/C已完成。 */
    App_ADC_ReadRaw();
    /* 响应前已溢出时先封锁输出，仍继续测量和处理命令；标志统一在帧末清理。 */
    overflow = ADC_getInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
    if (overflow) App_Trip(APP_FAULT_ADC_OVERFLOW);
    if (++div40 >= 40U)
    {
        div40 = 0U;
        /* 本帧已溢出时，清故障命令留到下一个1 ms任务处理。 */
        if (!overflow) App_CommandTask();
        PFC_Process();
        App_PowerTask();
    }
    div2 ^= 1U;
    if (div2 == 0U)
        PFC_FastLoop(g_adc_A8_raw, g_adc_A6_raw, g_adc_vdc_raw);

    bus = PFC_GetBusVoltage();
    if (APP_POWER_MODE == 2U)
    {
        /* PFC退出RUN即封锁逆变，重新就绪须重新累计母线稳定时间。 */
        if (PFC_IsRunning() == 0U)
        {
            g_bus_ready = 0U;
            g_bus_stable_ms = 0U;
        }
        else if ((div2 != 0U) && (div40 != 0U) && (g_bus_ready == 0U) &&
                 (g_bus_stable_ms >= APP_BUS_STABLE_MS))
        {
            /* 在不执行PFC快环和1 ms任务的帧预装逆变PWM。 */
            if (App_PfcBusInRange(PFC_GetBusControlVoltage()))
            {
                g_bus_ready = 1U;
                g_bus_uv_armed = true;
            }
            else g_bus_stable_ms = 0U;
        }

        if (g_bus_uv_armed && (bus < APP_PFC_BUS_UV_V) && (PFC_IsFaulted() == 0U))
        {
            if (++g_bus_uv_frames >= APP_PFC_BUS_UV_FRAMES)
                App_Trip(APP_FAULT_BUS_UV);
        }
        else
        {
            g_bus_uv_frames = 0U;
        }
    }
    Inverter_Process((g_app_fault == APP_FAULT_NONE && g_bus_ready != 0U &&
                      APP_OUTPUT_ENABLE != 0U && APP_POWER_MODE != 0U) ?
                         g_app_run_request : INV_REQUEST_STOP,
                     bus);
    Inverter_FastLoop(g_adc_uab_raw, g_adc_ubc_raw, g_adc_ia_raw, g_adc_ic_raw);

    /* 两级PWM比较值已写入，先检查装载时限，再执行辅助任务。 */
    if ((g_app_run_request != INV_REQUEST_STOP) ||
        (APP_POWER_MODE == 3U && PFC_IsRunning() != 0U))
    {
        const bool near_period =
            (EPWM_getTimeBaseCounterDirection(EPWM1_BASE) == EPWM_TIME_BASE_STATUS_COUNT_UP) &&
            (EPWM_getTimeBaseCounterValue(EPWM1_BASE) >= myEPWM0_TBPRD - APP_PWM_WRITE_MARGIN);
        /* 最后读取SOCA，覆盖读取计数期间恰好经过PERIOD的情形。 */
        late = EPWM_getADCTriggerFlagStatus(EPWM1_BASE, EPWM_SOC_A) || near_period;
    }

    /* 模块自身跳闸后同步撤销运行请求和母线就绪，避免后续帧误判超时或重新启动PFC。 */
    if (App_ModuleFaultActive())
    {
        if ((APP_POWER_MODE == 2U) && (g_app_run_request != INV_REQUEST_STOP) &&
            (PFC_IsFaulted() == 0U)) PFC_Stop();
        App_ResetRunRequest();
    }
    /* 调参、波形发送、RMS发布分帧运行，结果供后续控制帧使用。 */
    if (!overflow && !late && (div2 != 0U) && (div40 != 0U))
    {
        if (div40 == APP_INV_SETPOINT_FRAME) Inverter_UpdateSetpoints();
#if APP_VOFA_ENABLE
        else if (div40 == APP_VOFA_FRAME) App_WaveformTask();
#endif
        else Inverter_MeterTask();
    }

    /* 先收尾ADC，再执行软件关断，避免关断代码把超时进一步拖成溢出。 */
    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    if (ADC_getInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1))
    {
        overflow = true;
        ADC_clearInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
        ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    }
    if (overflow) App_Trip(APP_FAULT_ADC_OVERFLOW);
    else if (late && ((g_app_run_request != INV_REQUEST_STOP) ||
                     (APP_POWER_MODE == 3U && PFC_IsRunning() != 0U)))
        App_Trip(APP_FAULT_PWM_DEADLINE);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

#if APP_VOFA_ENABLE
static void App_TuneTask(void)
{
#if APP_POWER_MODE == 3U
    static const char *const keys[PFC_TUNE_COUNT] =
    {
        "PFC_IKP", "PFC_IKR", "PFC_VKP", "PFC_VKI"
    };
#else
    static const char *const keys[INV_PR_GAIN_COUNT] =
    {
        "IPR_KP", "IPR_KR", "VPR_KP", "VPR_KR"
    };
#endif
    char line[UART_COMMAND_CAPACITY];
    char *separator;
    char *end;
    float value;
    uint16_t i;

    if (!UART_ReadCommand(line)) return;

    separator = strchr(line, '=');
    if (separator == NULL) return;
    *separator++ = '\0';
    value = strtof(separator, &end);
    if (end == separator || *end != '\0') return;

    for (i = 0U; i < sizeof(keys) / sizeof(keys[0]); i++)
    {
        if (strcmp(line, keys[i]) != 0) continue;
#if APP_POWER_MODE == 3U
        (void)PFC_QueueTune((PFC_TuneParam_t)i, value);
#else
        (void)Inverter_QueuePrGain((Inverter_PrGain_t)i, value);
#endif
        return;
    }
}

#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(App_WaveformTask, ".TI.ramfunc")
#endif
static void App_WaveformTask(void)
{
    static uint16_t ticks;
    float samples[APP_VOFA_CHANNELS];

    if (++ticks < APP_VOFA_PERIOD_MS) return;
    ticks = 0U;
#if (APP_POWER_MODE == 0U) || (APP_POWER_MODE == 3U)
    PFC_Instantaneous_t pfc;
    PFC_ReadInstantaneous(&pfc);
    samples[1] = (float)g_adc_A6_raw; /* Iac原始ADC码 */
    samples[3] = pfc.iref_a;
#if APP_POWER_MODE == 3U
    samples[0] = pfc.vdc_v;
    samples[2] = pfc.vdc_ref_v;
#else
    samples[0] = (float)g_adc_A8_raw;
    samples[2] = pfc.pll_sine;
#endif
#else
    if (!Inverter_IsCalibrated()) return;
    samples[0] = (float)g_adc_uab_raw;
    samples[1] = (float)g_adc_ubc_raw;
    samples[2] = (float)g_adc_ia_raw;
    samples[3] = (float)g_adc_ic_raw;
#endif

    /* 上一帧未发送完时跳过本次采样。 */
    (void)UART_SendFloatFrame(samples, sizeof(samples) / sizeof(samples[0]));
}
#endif

/* Timer0只提供后台时基。 */
#if defined(__TI_COMPILER_VERSION__) && defined(_FLASH)
#pragma CODE_SECTION(App_Timer_ISR, ".TI.ramfunc")
#endif
__interrupt void App_Timer_ISR(void)
{
    g_tick_ms++;
    CPUTimer_clearOverflowFlag(CPUTIMER0_BASE);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

static uint32_t App_GetMs(void)
{
    bool disabled = Interrupt_disableGlobal();
    uint32_t now_ms = g_tick_ms;
    if (!disabled) Interrupt_enableGlobal();
    return now_ms;
}

static void App_CommandTask(void)
{
    uint16_t command = g_app_command;
    g_app_command = APP_CMD_NONE;
    switch (command)
    {
        case APP_CMD_START_OPEN_LOOP:
        case APP_CMD_START_CLOSED_LOOP:
            if ((g_app_fault != APP_FAULT_NONE) || App_ModuleFaultActive()) break;
            if ((APP_POWER_MODE == 0U) && (command == APP_CMD_START_OPEN_LOOP))
                PFC_Start();
            else if (APP_POWER_MODE == 3U)
            {
                if (APP_OUTPUT_ENABLE != 0U) PFC_Start();
            }
            else if (((APP_POWER_MODE == 1U) || (APP_POWER_MODE == 2U)) &&
                     (APP_OUTPUT_ENABLE != 0U))
            {
                /* 启动请求带上运行模式，重复启动命令保持这次请求。 */
                if (g_app_run_request == INV_REQUEST_STOP)
                {
                    g_app_run_request = (command == APP_CMD_START_CLOSED_LOOP) ?
                                            INV_REQUEST_CLOSED_LOOP : INV_REQUEST_OPEN_LOOP;
                }
                if (APP_POWER_MODE == 2U) PFC_Start();
            }
            break;
        case APP_CMD_STOP:
            App_ResetRunRequest();
            if (PFC_IsFaulted() == 0U) PFC_Stop();
            break;
        case APP_CMD_RESTART:
        case APP_CMD_CLEAR:
            if ((command == APP_CMD_RESTART) &&
                ((APP_POWER_MODE != 2U) || (APP_OUTPUT_ENABLE == 0U))) break;
            /* 首次启动保留已建立的PLL同步；清障或有运行请求时复位。 */
            if ((command == APP_CMD_CLEAR) || (g_app_run_request != INV_REQUEST_STOP) ||
                (g_app_fault != APP_FAULT_NONE) || App_ModuleFaultActive())
            {
                App_ResetRunRequest();
                g_app_fault = APP_FAULT_NONE;
                PFC_Stop();
                Inverter_ClearFault();
            }
            if (command == APP_CMD_RESTART)
            {
                g_app_run_request = INV_REQUEST_CLOSED_LOOP;
                PFC_Start();
            }
            break;
        case APP_CMD_VOLT_DOWN:  Inverter_AdjustVoltage(-0.1f); break;
        case APP_CMD_VOLT_UP:    Inverter_AdjustVoltage(0.1f); break;
        case APP_CMD_FREQ_DOWN:  Inverter_AdjustFrequency(-5.0f); break;
        case APP_CMD_FREQ_UP:    Inverter_AdjustFrequency(5.0f); break;
        case APP_CMD_FREQ_PRESET: Inverter_SelectNextFrequency(); break;
        default: break;
    }
}

static void App_PowerTask(void)
{
    float bus = (APP_POWER_MODE == 1U) ? PFC_GetBusVoltage() : PFC_GetBusControlVoltage();
    const bool bus_in_range = (APP_POWER_MODE == 2U) ?
        App_PfcBusInRange(bus) : (bus >= APP_BUS_START_V);
    if ((g_app_run_request == INV_REQUEST_STOP) || (g_app_fault != APP_FAULT_NONE) ||
        App_ModuleFaultActive() ||
        ((APP_POWER_MODE == 2U) && (PFC_IsRunning() == 0U)))
    {
        g_bus_ready = 0U;
        g_bus_stable_ms = 0U;
        return;
    }
    /* 连续合格500 ms后，模式2由下一奇数帧发出逆变许可。 */
    if (g_bus_ready == 0U)
    {
        if (bus_in_range)
        {
            if (g_bus_stable_ms < APP_BUS_STABLE_MS) ++g_bus_stable_ms;
            if ((APP_POWER_MODE != 2U) && (g_bus_stable_ms >= APP_BUS_STABLE_MS))
                g_bus_ready = 1U;
        }
        else g_bus_stable_ms = 0U;
    }
}
