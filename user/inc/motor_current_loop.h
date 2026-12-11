#ifndef MOTOR_CURRENT_LOOP_H
#define MOTOR_CURRENT_LOOP_H

#include <stdint.h>
#include "pid.h"

// ADC 参考电压（V）。
#ifndef MOTOR_CURRENT_VREF_VOLTS
#define MOTOR_CURRENT_VREF_VOLTS 3.3f
#endif

// 电流采样偏置电压（V）。
#ifndef MOTOR_CURRENT_BIAS_VOLTS
#define MOTOR_CURRENT_BIAS_VOLTS 1.65f
#endif

// 分流电阻值（Ω）。
#ifndef MOTOR_CURRENT_SHUNT_OHMS
#define MOTOR_CURRENT_SHUNT_OHMS 0.01f
#endif

// 放大器增益。
#ifndef MOTOR_CURRENT_GAIN
#define MOTOR_CURRENT_GAIN 20.0f
#endif

// ADC 最大计数值。
#ifndef MOTOR_CURRENT_ADC_MAX
#define MOTOR_CURRENT_ADC_MAX 4095.0f
#endif

// d 轴电流环 PID 默认参数（辨识完成后由 AutoTunePID 自动覆盖为最优值）。
// Kp 单位: V/A  (每安培误差输出电压)
// Ki 单位: V/(A·s) (内部自动乘 dt)
// Kd 单位: V/(A/s)
#ifndef MOTOR_CURRENT_PID_D_KP
#define MOTOR_CURRENT_PID_D_KP       1.0f
#define MOTOR_CURRENT_PID_D_KI       1000.0f
#define MOTOR_CURRENT_PID_D_KD       0.0f
#endif

// q 轴电流环 PID 默认参数。
#ifndef MOTOR_CURRENT_PID_Q_KP
#define MOTOR_CURRENT_PID_Q_KP       1.0f
#define MOTOR_CURRENT_PID_Q_KI       1000.0f
#define MOTOR_CURRENT_PID_Q_KD       0.0f
#endif

// 电流采样参数。
typedef struct
{
    float vref_volts;
    float bias_volts;       // 两通道平均零点，保留给状态/兼容接口
    float bias_u_volts;     // U 相采样放大器独立零点
    float bias_w_volts;     // W 相采样放大器独立零点
    float shunt_ohms;
    float gain;
    float adc_max;
    
    // 电机本体辨识参数
    uint16_t pole_pairs;        // 极对数
    float    zero_angle_offset; // 机械零点偏置(弧度)
    int8_t   uvw_dir;           // 相序方向 (1 或 -1)
} MotorCurrentParams;

// 电流采样数据。
typedef struct
{
    uint16_t iu_raw;
    uint16_t iw_raw;
    float iu_a;
    float iw_a;
} MotorCurrentSample;

// Clarke 变换输出（α-β）。
typedef struct
{
    float alpha;
    float beta;
} MotorClarkeFrame;

// Park 变换输出（d-q）。
typedef struct
{
    float d;
    float q;
} MotorParkFrame;

/* 遥测所需的同一拍 FOC 数据，避免主循环读取时被 20 kHz ISR 拆帧。 */
typedef struct
{
    MotorCurrentSample sample;
    MotorParkFrame park;
    float target_q;
    float pi_q_target;
    float pi_q_output;
} MotorCurrentTelemetrySnapshot;

typedef enum
{
    MOTOR_ANGLE_SOURCE_ENCODER = 0,
    MOTOR_ANGLE_SOURCE_SENSORLESS,
    MOTOR_ANGLE_SOURCE_OPEN_LOOP
} MotorAngleSource;

// 电流环/FOC 全局状态。
typedef struct
{
    MotorCurrentParams params;   // 固定硬件参数
    MotorCurrentSample sample;   // ADC 采样结果
    MotorClarkeFrame   clarke;   // Clarke 变换结果 (α, β)
    MotorParkFrame     park;     // Park 变换结果 (d, q)
    
    PID_Controller     pi_d;     // d 轴电流 PID 控制器
    PID_Controller     pi_q;     // q 轴电流 PID 控制器
    
    float target_d;              // d 轴目标电流 (A)
    float target_q;              // q 轴目标电流 (A)
    
    // 闭环使能标志：0=闭环计算停止(PID复位并停止输出占空比)，1=执行全套电流闭环
    uint8_t closed_loop_enable; 
    
    float sin_theta;             // 当前电角度的正弦值
    float cos_theta;             // 当前电角度的余弦值
} MotorCurrentLoopState;

// 暴露全局状态以供其他模块读取/调试，或作为对外统一接口。
extern MotorCurrentLoopState g_foc_state;

// 初始化电流环模块。
void Motor_CurrentLoop_Init(void);
void Motor_CurrentLoop_SetCurrentSenseReady(uint8_t ready);
uint8_t Motor_CurrentLoop_IsCurrentSenseReady(void);
// 更新 PI 的母线电压上限，积分由快速环按可用的 d/q 电压余量反算。
void Motor_CurrentLoop_UpdateBusVoltageLimit(float bus_voltage);
// 设置所有参数。
void Motor_CurrentLoop_SetParams(MotorCurrentParams params);
// 设置电机辨识参数 (把 motor_identify 辨识出的参数灌入给 FOC)
void Motor_CurrentLoop_SetMotorIdentityParams(uint16_t pole_pairs, float zero_angle_offset, int8_t uvw_dir);
// FOC 闭环启停开关
void Motor_CurrentLoop_Enable(uint8_t enable);
uint8_t Motor_CurrentLoop_IsEnabled(void);
void Motor_CurrentLoop_SetAngleSource(MotorAngleSource source);
MotorAngleSource Motor_CurrentLoop_GetAngleSource(void);
/* 原子地切换无感坐标系并预置积分，首拍沿用交接前的定子电压指令。 */
MotorParkFrame Motor_CurrentLoop_HandoverToSensorless(float electrical_angle_rad);
void Motor_CurrentLoop_SetOpenLoopElectricalAngle(float angle_rad);
void Motor_CurrentLoop_SetOpenLoopElectricalSpeed(float speed_rad_s);
uint8_t Motor_CurrentLoop_TakeAngleSourceFault(void);
// 根据辨识出的 R/L 自动整定电流环 PID（辨识完成后调用）
void Motor_CurrentLoop_AutoTunePID(float resistance, float inductance, float bus_voltage);
void Motor_CurrentLoop_AutoTunePIDWithBandwidth(float resistance,
                                                float inductance,
                                                float bus_voltage,
                                                float bandwidth_hz);
// 获取当前参数。
MotorCurrentParams Motor_CurrentLoop_GetParams(void);
// 设置偏置电压。
void Motor_CurrentLoop_SetBiasVolts(float bias_volts);
void Motor_CurrentLoop_SetPhaseBiasVolts(float bias_u_volts,
                                         float bias_w_volts);
// 设置参考电压。
void Motor_CurrentLoop_SetVrefVolts(float vref_volts);
// 设置放大器增益。
void Motor_CurrentLoop_SetGain(float gain);
// 设置分流电阻值。
void Motor_CurrentLoop_SetShuntOhms(float shunt_ohms);
// 根据相电流（U/W）计算变换及控制。
void Motor_CurrentLoop_Run(uint16_t iu_raw, uint16_t iw_raw);

// 获取最近一次采样。
MotorCurrentSample Motor_CurrentLoop_GetLastSample(void);
MotorCurrentTelemetrySnapshot Motor_CurrentLoop_GetTelemetrySnapshot(void);

// Clarke 变换（两相电流输入，三相假设 iU + iV + iW = 0）。
MotorClarkeFrame Motor_CurrentLoop_Clarke(float iu_a, float iw_a);
// Park 变换（α-β 到 d-q）。
MotorParkFrame Motor_CurrentLoop_Park(MotorClarkeFrame ab, float sin_theta, float cos_theta);
// 逆 Park 变换（d-q 到 α-β）。
MotorClarkeFrame Motor_CurrentLoop_InvPark(MotorParkFrame dq, float sin_theta, float cos_theta);

#endif
