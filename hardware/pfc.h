/**
 * @file           pfc.h
 * @brief          单相全桥PFC模块的状态、故障和控制接口。
 */

#ifndef PFC_H
#define PFC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    PFC_TUNE_IKP,
    PFC_TUNE_IKR,
    PFC_TUNE_VKP,
    PFC_TUNE_VKI,
    PFC_TUNE_COUNT
} PFC_TuneParam_t;

/* 后台只提交参数；20 kHz控制中断应用。 */
bool PFC_QueueTune(PFC_TuneParam_t param, float value);

/** @brief PFC运行状态。 */
typedef enum
{
    PFC_STATE_STOP = 0, ///< 已停止，PWM输出封锁，驱动使能撤销。
    PFC_STATE_SYNC, ///< 等待PLL锁定及交流输入有效值满足就绪条件。
    PFC_STATE_READY, ///< 交流输入已就绪，等待输出许可和运行检查。
    PFC_STATE_RUN, ///< 运行中，执行母线电压外环与电流内环。
    PFC_STATE_FAULT ///< 已记录故障，输出封锁且运行请求已清除。
} PFC_State_t;

/** @brief PFC模块记录的故障码。 */
typedef enum
{
    PFC_FAULT_NONE = 0, ///< 无故障。
    PFC_FAULT_INTERNAL = 2, ///< 状态机进入无效状态。
    PFC_FAULT_VDC, ///< 母线瞬时过压，或双环运行中的平均母线电压过压。
    PFC_FAULT_CURRENT, ///< ADC饱和或交流电流有效值达到保护门槛。
    PFC_FAULT_ADC, ///< 应用层检测到ADC中断溢出。
    PFC_FAULT_TIMING, ///< 应用层检测到PWM比较值更新超时。
    PFC_FAULT_NUMERIC ///< 调制度出现非有限值。
} PFC_Fault_t;

/** @brief 由PFC_GetStatus读取的状态及测量值快照。 */
typedef struct
{
    PFC_State_t state; ///< 当前运行状态。
    float vac_rms_v; ///< 最近一次计量窗口的交流输入电压有效值，单位V。
    float iac_rms_a; ///< 最近一次计量窗口的交流输入电流有效值，单位A。
} PFC_Status_t;

/** @brief VOFA+快环快照，包含PLL正弦、电流参考和母线电压。 */
typedef struct
{
    float pll_sine; ///< PLL同步正弦，幅值为1。
    float iref_a; ///< 电流内环瞬时参考，单位A。
    float vdc_v;
    float vdc_ref_v; ///< 双环运行中的母线参考，其他状态为0。
} PFC_Instantaneous_t;

/** @brief 由ADC中断中的波形任务读取快环快照。 */
void PFC_ReadInstantaneous(PFC_Instantaneous_t *sample);

/**
 * @brief          初始化PFC锁相环及双环控制器
 * @param[in]      output_permit 硬件输出许可：0仅允许观察，非0允许后续进入RUN
 * @retval         none 无返回值。
 *
 * @note           调用前须完成板级ePWM初始化；输出许可由工作模式和输出开关决定。
 *                 本函数保存许可但不启动输出；初始化结束为STOP且两桥臂保持Trip封锁。
 */
void PFC_Init(uint16_t output_permit);
/**
 * @brief          查询PFC是否处于RUN状态
 * @param[in]      none
 * @retval         0U 当前未运行。
 * @retval         1U 当前状态为RUN。
 *
 * @note           仅反映软件状态，不额外读取Trip硬件标志或驱动EN引脚。
 */
uint16_t PFC_IsRunning(void);
/**
 * @brief          查询PFC是否处于故障锁存状态
 * @param[in]      none
 * @retval         0U 当前无故障。
 * @retval         1U 当前存在已锁存故障。
 */
uint16_t PFC_IsFaulted(void);
/**
 * @brief          读取最近一次快速环滤波后的母线电压
 * @param[in]      none
 * @return         母线滤波电压（负值钳零），单位V。
 *
 * @note           初始化后首帧采样前为0；快速环已执行100 Hz二阶陷波和500 Hz一阶低通。
 */
float PFC_GetBusVoltage(void);
/**
 * @brief          读取电压外环使用的最近一次母线平均电压
 * @param[in]      none
 * @return         母线控制电压，单位V。
 *
 * @note           RUN期间每200个快速环样本更新一次；对滤波后的母线求平均，控制复位时赋为当前滤波值。
 */
float PFC_GetBusControlVoltage(void);
/**
 * @brief          根据启动请求和电网就绪状态推进PFC状态机
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           由ADC中断以1 kHz调用。电网就绪后先进入READY，再核对输出许可和PLL锁定。
 *                 READY时预装Vac/Vdc，确认CMPA装载后使能输出。
 */
void PFC_Process(void);
/**
 * @brief          处理PFC一帧采样并执行PLL、保护及电压电流双环控制
 * @param[in]      vac_raw 交流电压原始码值：ADCA SOC0，ADCIN A8
 * @param[in]      iac_raw 交流电流原始码值：ADCA SOC1，ADCIN A6
 * @param[in]      vdc_raw 母线电压原始码值：ADCB SOC1，ADCIN B3
 * @retval         none 无返回值。
 *
 * @note           由ADC中断二分频至20 kHz调用，三路输入均为12位ADC码值。
 *                 RUN时检查RMS过流和10 ms平均过压，ADC连续3帧饱和触发关断。
 */
void PFC_FastLoop(uint16_t vac_raw, uint16_t iac_raw, uint16_t vdc_raw);

/** @brief 复位并启动PLL同步，保持PWM封锁，等待独立的运行请求。 */
void PFC_BeginSync(void);

/**
 * @brief          置位运行请求并从停止或故障状态重新进入同步
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           STOP/FAULT状态下清除故障并复位控制器，保持输出封锁，等待电网重新就绪。
 *                 由ADC中断命令处理路径调用；再次请求启动前应排除原故障原因。
 */
void PFC_Start(void);
/**
 * @brief          撤销运行请求、封锁输出并复位PFC控制状态
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           进入STOP并清除故障码；由ADC中断命令处理路径调用。
 */
void PFC_Stop(void);
/**
 * @brief          记录PFC故障并立即封锁桥臂与驱动使能
 * @param[in]      fault 待记录的故障码，应为非PFC_FAULT_NONE的有效枚举值
 * @retval         none 无返回值。
 *
 * @note           撤销运行请求并清空电流控制状态，进入FAULT；由ADC中断控制或保护路径调用。
 */
void PFC_Trip(PFC_Fault_t fault);
/**
 * @brief          读取PFC状态和主要测量值的一致性快照
 * @param[out]     status 接收状态的结构体指针；为NULL时直接返回
 * @retval         none 无返回值。
 *
 * @note           复制期间短暂关闭全局中断，并恢复调用前的中断使能状态，可由后台显示任务调用。
 */
void PFC_GetStatus(PFC_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif
