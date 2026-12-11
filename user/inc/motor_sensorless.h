#ifndef MOTOR_SENSORLESS_H
#define MOTOR_SENSORLESS_H

#include <stdint.h>

#define MOTOR_SENSORLESS_SAMPLE_TIME_SEC       0.00005f
#define MOTOR_SENSORLESS_DEFAULT_ENABLE        0U

typedef enum
{
    MOTOR_SENSORLESS_DISABLED = 0,
    MOTOR_SENSORLESS_SEARCHING,
    MOTOR_SENSORLESS_TRACKING,
    MOTOR_SENSORLESS_LOST
} MotorSensorlessStatus;

typedef struct
{
    float sample_time_sec;
    float resistance_ohm;
    float inductance_h;
    uint16_t pole_pairs;

    float bemf_filter_alpha; /* 兼容旧配置，磁链观测器不使用。 */
    float minimum_bemf_volts;
    float lock_bemf_volts;
    float pll_kp;
    float pll_ki;
    float maximum_electrical_speed_rad_s;
    float lock_phase_error;
    float unlock_phase_error;

    uint16_t lock_updates;
    uint16_t unlock_updates;
    uint16_t loss_updates;
    uint8_t pll_divider; /* 兼容旧配置，PLL 固定每拍更新。 */

    float nominal_flux_linkage_wb;
    float phase_comp_cycles; /* 0 到 3 拍，默认 1.5 拍。 */
} MotorSensorlessConfig;

typedef struct
{
    float electrical_angle_rad; /* 已补偿 PWM 更新延迟。 */
    float electrical_speed_rad_s;
    float mechanical_speed_rpm;
    float bemf_alpha_volts;
    float bemf_beta_volts;
    float bemf_magnitude_volts;
    float pll_phase_error;
    float pll_phase_alignment;
    MotorSensorlessStatus status;
    uint8_t valid;
} MotorSensorlessOutput;

typedef struct
{
    float observed_angle_rad; /* ADC 采样时刻，供电流 Park 变换。 */
    float flux_linkage_wb;
    float inductance_h;
} MotorSensorlessControlState;

void Motor_Sensorless_Init(void);
void Motor_Sensorless_GetDefaultConfig(MotorSensorlessConfig *config);
uint8_t Motor_Sensorless_Configure(const MotorSensorlessConfig *config);
uint8_t Motor_Sensorless_ConfigureMotor(float resistance_ohm,
                                        float inductance_h,
                                        uint16_t pole_pairs);
void Motor_Sensorless_Enable(uint8_t enable);
uint8_t Motor_Sensorless_IsEnabled(void);
void Motor_Sensorless_Reset(void);

/* Expected electrical direction (+1 or -1) used for initial lock. */
void Motor_Sensorless_SetDirection(int8_t direction);

/* 20 kHz: 上一采样区间的平均定子电压和当前采样电流。 */
void Motor_Sensorless_Update(float voltage_alpha,
                             float voltage_beta,
                             float current_alpha,
                             float current_beta);

MotorSensorlessOutput Motor_Sensorless_GetOutput(void);
MotorSensorlessControlState Motor_Sensorless_GetControlState(void);
float Motor_Sensorless_GetElectricalAngle(void);
float Motor_Sensorless_GetMechanicalSpeedRpm(void);
uint8_t Motor_Sensorless_IsValid(void);
uint8_t Motor_Sensorless_IsReadyForHandover(void);

#endif
