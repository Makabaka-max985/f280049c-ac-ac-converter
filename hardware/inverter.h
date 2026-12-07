/**
 * @file           inverter.h
 * @brief          三相逆变模块的配置、运行状态与SVPWM控制接口。
 */

#ifndef __INVERTER_H
#define __INVERTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/** @brief 经应用层联锁后的逆变运行请求，启动时锁存开闭环模式。 */
typedef enum
{
    INV_REQUEST_STOP = 0,
    INV_REQUEST_OPEN_LOOP,
    INV_REQUEST_CLOSED_LOOP
} Inverter_Request_t;

/** @brief 三相逆变运行状态。 */
typedef enum
{
    INV_STATE_CAL = 0, ///< 采集静态样本，标定电压和电流零偏。
    INV_STATE_WAIT_BUS, ///< 标定已完成，等待应用层给出运行许可。
    INV_STATE_RUN, ///< 运行中，逐帧执行过流检查并更新三相PWM。
    INV_STATE_FAULT ///< 已记录故障，三相PWM保持封锁。
} Inverter_State_t;

/** @brief 三相逆变模块记录的故障码。 */
typedef enum
{
    INV_FAULT_NONE = 0, ///< 无故障。
    INV_FAULT_OCP, ///< 任一相瞬时电流绝对值超过设定门槛。
    INV_FAULT_ADC, ///< 应用层检测到ADC中断溢出。
    INV_FAULT_TIMING, ///< 应用层检测到PWM比较值更新超时。
    INV_FAULT_NUMERIC, ///< 配置非法，或母线电压、调制指令出现非有限值。
    INV_FAULT_UV, ///< 运行许可有效时，母线电压低于最低工作电压。
    INV_FAULT_PWM_BLOCKED ///< 启动时有桥臂仍处于一次性Trip封锁。
} Inverter_Fault_t;

typedef enum
{
    INV_STAGE_CAL,
    INV_STAGE_WAIT,
    INV_STAGE_PRELOAD,
    INV_STAGE_RAMP,
    INV_STAGE_RUN,
    INV_STAGE_FAULT,
    INV_STAGE_PWM_BLOCKED
} Inverter_Stage_t;

/** @brief 后台读取逆变启动阶段及三路PWM的一次性Trip状态。 */
Inverter_Stage_t Inverter_GetStage(void);

/** @brief 逆变初始化配置，由Inverter_Init复制到模块内部。 */
typedef struct
{
    float voltage_v; ///< 初始线电压有效值，范围0.0～36.0 V。
    float frequency_hz; ///< 初始输出频率，范围20.0～100.0 Hz。
    float softstart_s; ///< 启动和调压的线性斜坡时长，单位s，范围0.001～60。
    float current_limit_a; ///< 连续限流的电流参考矢量幅值（相电流峰值）上限，单位A，须为有限正值且不大于过流门槛。
    float current_trip_a; ///< 任一相瞬时电流绝对值的过流门槛，单位A，须为有限正值。
    float bus_min_v; ///< 允许逆变运行的最低母线电压，单位V，须为有限正值。
} Inverter_Config_t;

/**
 * @brief          校验逆变配置并初始化SVPWM控制上下文
 * @param[in]      config 配置结构体指针，调用期间有效；成功后复制到内部保存
 * @retval         none 无返回值。
 *
 * @note           须在板级ePWM初始化后调用。初始化后保持PWM封锁，等待零偏标定。
 *                 空指针或配置越界会触发数值故障，参数范围见Inverter_Config_t。
 */
void Inverter_Init(const Inverter_Config_t *config);

typedef enum
{
    INV_PR_GAIN_IPR_KP = 0,
    INV_PR_GAIN_IPR_KR,
    INV_PR_GAIN_VPR_KP,
    INV_PR_GAIN_VPR_KR,
    INV_PR_GAIN_COUNT
} Inverter_PrGain_t;

/** @brief 后台提交一项准PR增益，ADC中断应用；已有待处理命令时返回false。 */
bool Inverter_QueuePrGain(Inverter_PrGain_t gain, float value);

/** 读取最近一个完整计量窗口的线电压（V）和相电流（A）有效值。 */
float Inverter_GetUabRms(void);
float Inverter_GetUbcRms(void);
float Inverter_GetIaRms(void);
float Inverter_GetIcRms(void);

/**
 * @brief          查询逆变采样是否已完成零偏标定
 * @retval         true 已完成校零。
 * @retval         false 正在校零。
 */
bool Inverter_IsCalibrated(void);

/**
 * @brief          根据运行许可、零偏状态及母线电压推进逆变状态机
 * @param[in]      request 经母线和故障联锁后的运行请求
 * @param[in]      bus_v 当前直流母线电压，单位V
 * @retval         none 无返回值。
 *
 * @note           在ADC中断中先于Inverter_FastLoop调用。标定完成且获得许可后检查母线电压。
 *                 三相CMPA装载TBPRD/2后才清除OST。退出RUN时封锁PWM。
 */
void Inverter_Process(Inverter_Request_t request, float bus_v);
/**
 * @brief          处理一帧逆变采样并执行过流检测、软启动、闭环控制和SVPWM更新
 * @param[in]      uab_raw Uab原始码值：ADCC SOC1，ADCIN C1
 * @param[in]      ubc_raw Ubc原始码值：ADCC SOC2，ADCIN C0
 * @param[in]      ia_raw Ia原始码值：ADCB SOC2，ADCIN B0
 * @param[in]      ic_raw Ic原始码值：ADCC SOC0，ADCIN C3
 * @retval         none 无返回值。
 *
 * @note           由ADC中断以40 kHz调用，四路输入均为12位ADC码值。
 *                 标定后持续更新测量值，仅在RUN状态检查三相过流并更新SVPWM。
 */
void Inverter_FastLoop(uint16_t uab_raw, uint16_t ubc_raw,
                       uint16_t ia_raw, uint16_t ic_raw);

/* 在不执行PFC滤波的ADC帧中调用，分帧发布OLED用的Uab、Ubc、Ia、Ic有效值。 */
void Inverter_MeterTask(void);

/**
 * @brief          封锁三相输出并记录逆变故障状态
 * @param[in]      fault 待记录的故障码，应为非INV_FAULT_NONE的有效枚举值
 * @retval         none 无返回值。
 *
 * @note           故障保持至显式复位；由ADC中断中的控制或保护路径串行调用。
 */
void Inverter_Trip(Inverter_Fault_t fault);

/* ADC中断内提交基于当前有效设定的步进命令。 */
void Inverter_AdjustVoltage(float delta_v);
void Inverter_AdjustFrequency(float delta_hz);
/**
 * @brief          提交下一档预设频率
 * @retval         none 无返回值。
 * @note           由ADC中断中的命令任务调用，按30、50、60 Hz循环。
 */
void Inverter_SelectNextFrequency(void);
/* ADC中断内每1 ms应用CCS或步进目标，同步更新准PR与RMS窗口。 */
void Inverter_UpdateSetpoints(void);

/**
 * @brief          清除可复位故障并恢复到标定或等待母线状态
 * @param[in]      none
 * @retval         none 无返回值。
 *
 * @note           复位后保持输出封锁，是否再次运行由后续运行许可决定。
 *                 初始化配置非法时不清除故障，须修正参数并重新调用Inverter_Init。
 */
void Inverter_ClearFault(void);

/**
 * @brief          查询逆变器是否处于故障锁存状态
 * @param[in]      none
 * @retval         0U 当前无故障。
 * @retval         1U 当前存在已锁存故障。
 */
uint16_t Inverter_IsFaulted(void);

#ifdef __cplusplus
}
#endif

#endif /* __INVERTER_H */
