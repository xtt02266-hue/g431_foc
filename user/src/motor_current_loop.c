#include "motor_current_loop.h"
#include "motor_config.h"
#include "board_profile.h"
#include "adc.h"
#include "svpwm.h"
#include "motor_encoder.h"
#include "motor_music.h"
#include "motor_sensorless.h"
#include "user_io.h"
#include <math.h>

// 电流环/FOC 全局运行状态与参数。
MotorCurrentLoopState g_foc_state = {0};
static volatile MotorAngleSource g_angle_source = MOTOR_ANGLE_SOURCE_ENCODER;
static volatile uint8_t g_angle_source_fault = 0U;
static volatile float g_open_loop_electrical_angle_rad = 0.0f;
static volatile float g_open_loop_electrical_speed_rad_s = 0.0f;
static volatile uint8_t g_current_sense_ready = 0U;
static uint8_t g_sensorless_handover_pending;
static MotorClarkeFrame g_pwm_interval_voltage;

// SVPWM 线性调制区的最大相电压为 Vbus/√3，留 5% 余量。
static float Motor_CurrentLoop_VoltageLimit(float bus_voltage)
{
    return bus_voltage * 0.57735f * 0.95f;
}

static float Motor_CurrentLoop_ClampVoltage(float voltage, float limit)
{
    if (voltage > limit) return limit;
    if (voltage < -limit) return -limit;
    return voltage;
}

static MotorParkFrame Motor_CurrentLoop_Decouple(MotorParkFrame current,
                                                 float electrical_speed,
                                                 MotorSensorlessControlState observer)
{
    /* 只保留反电动势前馈，避免高速下电感误差与采样毛刺经交叉解耦项形成正反馈振荡。 */
    (void)current;
    return (MotorParkFrame){
        0.0f,
        electrical_speed * observer.flux_linkage_wb
    };
}

/* 限幅作用于 PI 与前馈之和。积分反算保留前馈占用后的电压余量。 */
static float Motor_CurrentLoop_RegulateAxis(PID_Controller *pi, float feedforward,
                                            float limit, float held_voltage, uint8_t preload)
{
    const float error = pi->target - pi->measure;
    float feedback = pi->kp * error;
    if (pi->kd != 0.0f && !preload) {
        feedback += pi->kd * (pi->prev_measure - pi->measure) / pi->dt;
    }
    const float base = feedback + feedforward;
    const float requested = preload ? held_voltage : base + pi->integral + pi->ki * error * pi->dt;
    pi->output = Motor_CurrentLoop_ClampVoltage(requested, limit);
    pi->integral = pi->output - base;
    pi->prev_error = error;
    pi->prev_measure = pi->measure;
    return pi->output;
}

void Motor_CurrentLoop_UpdateBusVoltageLimit(float bus_voltage)
{
    const float v_max = Motor_CurrentLoop_VoltageLimit(bus_voltage);
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_foc_state.pi_d.out_max = v_max;
    g_foc_state.pi_d.out_min = -v_max;
    g_foc_state.pi_q.out_max = v_max;
    g_foc_state.pi_q.out_min = -v_max;
    __set_PRIMASK(primask);
}

// 将 ADC 原始值转换为相电流（安培）。
static float Motor_CurrentLoop_RawToCurrent(uint16_t raw, float bias_volts)
{
    float v_in = ((float)raw * g_foc_state.params.vref_volts) / g_foc_state.params.adc_max;
    float v_shunt = v_in - bias_volts;
    return v_shunt / (g_foc_state.params.shunt_ohms * g_foc_state.params.gain);
}

// 更新电流采样并为后续控制环节预留入口。
void Motor_CurrentLoop_Run(uint16_t iu_raw, uint16_t iw_raw)
{
    // 1. 将 ADC 原始值转换为实际相电流（安培）
    float iu_a = Motor_CurrentLoop_RawToCurrent(
        iu_raw, g_foc_state.params.bias_u_volts);
    float iw_a = Motor_CurrentLoop_RawToCurrent(
        iw_raw, g_foc_state.params.bias_w_volts);

    // 记录采样值（用于调试或显示）
    g_foc_state.sample.iu_raw = iu_raw;
    g_foc_state.sample.iw_raw = iw_raw;
    g_foc_state.sample.iu_a = -iu_a;
    g_foc_state.sample.iw_a = iw_a;

    // ----------------------------------------------------
    // 以下为整个 FOC 电流环的调用骨架
    // ----------------------------------------------------

    // 2. 读取编码器抽象层的15位机械角度快照；本分支的sensorless配置使用AS5600。
    uint16_t raw_mech_angle = Motor_Encoder_GetRawAngle();
    
    float mech_angle = (float)raw_mech_angle * MOTOR_ENCODER_RAD_PER_COUNT;
    
    // 减去在辨识阶段标定好、并传进来的绝对机械零点偏置
    float mech_offset = mech_angle - g_foc_state.params.zero_angle_offset;
    
    // 计算电气角度：电角度 = 机械角度偏差 * 极对数 * 相序方向
    // 安全防护：极对数不能为 0（未辨识或辨识失败时兜底）
    uint16_t pp = g_foc_state.params.pole_pairs;
    if (pp == 0) pp = 1;
    float encoder_elec_angle = mech_offset * (float)pp * (float)g_foc_state.params.uvw_dir;
    
    // 将电角度限制在 0 ~ 2π 之间 (这步对某些三角函数硬件加速库不仅防止溢出，还能加速)
    // 替换为高效的边界限制逻辑
    while (encoder_elec_angle >= 6.2831853f) {
        encoder_elec_angle -= 6.2831853f;
    }

    while (encoder_elec_angle < 0.0f) {
        encoder_elec_angle += 6.2831853f;
    }

    // 3. Clarke 变换：将三相相电流（实际上只需两相，假设三相和为0）转换至两相静止坐标系 (Alpha-Beta)
    g_foc_state.clarke = Motor_CurrentLoop_Clarke(g_foc_state.sample.iu_a, g_foc_state.sample.iw_a);

    /* TIM1 在计数下溢时装载 CCR。ADC 在下溢附近采样，计算完成后写入的
     * 指令等到下一次下溢才生效。积分本采样区间时需使用再前一条指令。 */
    MotorClarkeFrame applied = {0};
    if (g_svpwm.enabled) {
        applied = g_pwm_interval_voltage;
        g_pwm_interval_voltage = (MotorClarkeFrame){g_svpwm.v_alpha, g_svpwm.v_beta};
    } else {
        g_pwm_interval_voltage = applied;
    }
    Motor_Sensorless_Update(applied.alpha,
                            applied.beta,
                            g_foc_state.clarke.alpha,
                            g_foc_state.clarke.beta);

    float elec_angle = encoder_elec_angle;
    float voltage_angle = encoder_elec_angle;
    float sensorless_speed = 0.0f;
    MotorSensorlessControlState observer = {0};
    if (g_angle_source == MOTOR_ANGLE_SOURCE_SENSORLESS) {
        MotorSensorlessOutput sensorless = Motor_Sensorless_GetOutput();
        if (sensorless.valid == 0U) {
            /* 无感运行期间失锁：立即撤销PWM，1ms系统任务随后进入STOPPED。 */
            g_angle_source_fault = 1U;
            g_angle_source = MOTOR_ANGLE_SOURCE_ENCODER;
            g_sensorless_handover_pending = 0U;
            g_foc_state.closed_loop_enable = 0U;
            g_foc_state.target_d = 0.0f;
            g_foc_state.target_q = 0.0f;
            PID_Reset(&g_foc_state.pi_d);
            PID_Reset(&g_foc_state.pi_q);
            SVPWM_Disable();
            return;
        }
        observer = Motor_Sensorless_GetControlState();
        sensorless_speed = sensorless.electrical_speed_rad_s;
        elec_angle = observer.observed_angle_rad;
        voltage_angle = sensorless.electrical_angle_rad;
    } else if (g_angle_source == MOTOR_ANGLE_SOURCE_OPEN_LOOP) {
        elec_angle = g_open_loop_electrical_angle_rad;
        voltage_angle = elec_angle;
        g_open_loop_electrical_angle_rad +=
            g_open_loop_electrical_speed_rad_s * MOTOR_SENSORLESS_SAMPLE_TIME_SEC;
        if (g_open_loop_electrical_angle_rad >= 6.2831853f) {
            g_open_loop_electrical_angle_rad -= 6.2831853f;
        } else if (g_open_loop_electrical_angle_rad < 0.0f) {
            g_open_loop_electrical_angle_rad += 6.2831853f;
        }
    }

    // 供后续 Park 和逆Park 坐标变换使用的正余弦值
    g_foc_state.sin_theta = sinf(elec_angle);
    g_foc_state.cos_theta = cosf(elec_angle);

    // 4. Park 变换：将静止坐标系转化为同步旋转坐标系 (D-Q)
    g_foc_state.park = Motor_CurrentLoop_Park(g_foc_state.clarke, g_foc_state.sin_theta, g_foc_state.cos_theta);

    // 5. 将 Park 算出来的实际 D-Q 轴电流传给 PID 作为测量值
    g_foc_state.pi_d.measure = g_foc_state.park.d;
    g_foc_state.pi_q.measure = g_foc_state.park.q;

    // 将外部期望的 D-Q 轴目标电流传给 PID (比如上层位置环/速度环计算出来的 target，通常 D轴目标为0)
    g_foc_state.pi_d.target = g_foc_state.target_d;
    g_foc_state.pi_q.target = Motor_Music_ProcessIqTarget(g_foc_state.target_q);

    if (g_foc_state.closed_loop_enable)
    {
        const uint8_t sensorless_active = (g_angle_source == MOTOR_ANGLE_SOURCE_SENSORLESS);
        const float sin_voltage = sensorless_active ? sinf(voltage_angle) : g_foc_state.sin_theta;
        const float cos_voltage = sensorless_active ? cosf(voltage_angle) : g_foc_state.cos_theta;
        const float bus_voltage = BusVoltage_GetControlVolts();
        const float v_max = g_foc_state.pi_d.out_max;
        MotorParkFrame feedforward = {0};
        if (sensorless_active) {
            feedforward = Motor_CurrentLoop_Decouple(g_foc_state.park, sensorless_speed, observer);
        }

        const uint8_t preload = g_sensorless_handover_pending;
        MotorParkFrame held = {0};
        if (preload) {
            /* 首个闭环采样重新投影上一拍电压，补偿本拍角度、电流与比例项的变化。 */
            held = Motor_CurrentLoop_Park((MotorClarkeFrame){g_svpwm.v_alpha, g_svpwm.v_beta},
                                          sin_voltage, cos_voltage);
            g_sensorless_handover_pending = 0U;
        }

        /* 常规运行优先分配 d 轴。交接首拍仅施加圆形总限幅，允许原矢量换坐标。 */
        const float vd_limit = preload ? v_max : 0.85f * v_max;
        MotorParkFrame v_dq;
        v_dq.d = Motor_CurrentLoop_RegulateAxis(&g_foc_state.pi_d, feedforward.d,
                                               vd_limit, held.d, preload);
        const float vq_limit = sqrtf(fmaxf(0.0f, v_max * v_max - v_dq.d * v_dq.d));
        v_dq.q = Motor_CurrentLoop_RegulateAxis(&g_foc_state.pi_q, feedforward.q,
                                               vq_limit, held.q, preload);

        // 逆 Park 使用 PWM 生效时刻的角度。
        MotorClarkeFrame v_ab = Motor_CurrentLoop_InvPark(v_dq, sin_voltage, cos_voltage);
        SVPWM_SetVoltage(v_ab.alpha, v_ab.beta, bus_voltage);
    } 
    else 
    {
        // 闭环未使能时，停止执行PID，防止积分跑飞，并不对外输出任何SVPWM修改。
        // 这时可以安全执行辨识流程（开环控制直接操作定时器CCR寄存器而不会与闭环打架）
    }
}

// 初始化电流环参数与缓存。
void Motor_CurrentLoop_Init(void)
{
    g_foc_state.params.vref_volts = MOTOR_CURRENT_VREF_VOLTS;
    g_foc_state.params.bias_volts = MOTOR_CURRENT_BIAS_VOLTS;
    g_foc_state.params.bias_u_volts = MOTOR_CURRENT_BIAS_VOLTS;
    g_foc_state.params.bias_w_volts = MOTOR_CURRENT_BIAS_VOLTS;
    g_foc_state.params.shunt_ohms = MOTOR_CURRENT_SHUNT_OHMS;
    g_foc_state.params.gain = MOTOR_CURRENT_GAIN;
    g_foc_state.params.adc_max = MOTOR_CURRENT_ADC_MAX;

    // 使用数据表极对数作为默认值；零偏和相序仍由板上标定提供。
    g_foc_state.params.pole_pairs = MOTOR_NOMINAL_POLE_PAIRS;
    g_foc_state.params.zero_angle_offset = 0.0f;
    g_foc_state.params.uvw_dir = 1;

    g_foc_state.sample.iu_raw = 0U;
    g_foc_state.sample.iw_raw = 0U;
    g_foc_state.sample.iu_a = 0.0f;
    g_foc_state.sample.iw_a = 0.0f;
    
    // 初始化 PID 参数（默认保守值，辨识完成后自动整定为最优值）
    // dt = 1/20000 = 50us (20kHz PWM 触发 ADC 采样频率)
    const float pid_dt = MOTOR_SENSORLESS_SAMPLE_TIME_SEC;
    const float v_max = Motor_CurrentLoop_VoltageLimit(BusVoltage_GetControlVolts());
    PID_Init(&g_foc_state.pi_d, 
             MOTOR_CURRENT_PID_D_KP, MOTOR_CURRENT_PID_D_KI, MOTOR_CURRENT_PID_D_KD, 
             v_max, -v_max, pid_dt);

    PID_Init(&g_foc_state.pi_q, 
             MOTOR_CURRENT_PID_Q_KP, MOTOR_CURRENT_PID_Q_KI, MOTOR_CURRENT_PID_Q_KD, 
             v_max, -v_max, pid_dt);
             
    g_foc_state.closed_loop_enable = 0; // 默认不上电闭环，等待辨识完成
    g_current_sense_ready = 0U;
    g_angle_source = MOTOR_ANGLE_SOURCE_ENCODER;
    g_angle_source_fault = 0U;
    g_sensorless_handover_pending = 0U;
    g_pwm_interval_voltage = (MotorClarkeFrame){0};
    g_open_loop_electrical_angle_rad = 0.0f;
    g_open_loop_electrical_speed_rad_s = 0.0f;
}

// 设置所有参数。
void Motor_CurrentLoop_SetParams(MotorCurrentParams params)
{
    g_foc_state.params = params;
}

// 专门接收并刷新电机辨识后的机械参数
void Motor_CurrentLoop_SetMotorIdentityParams(uint16_t pole_pairs, float zero_angle_offset, int8_t uvw_dir)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_foc_state.params.pole_pairs = pole_pairs;
    g_foc_state.params.zero_angle_offset = zero_angle_offset;
    g_foc_state.params.uvw_dir = uvw_dir;
    if (primask == 0U) {
        __enable_irq();
    }
}

// FOC 闭环启停开关
void Motor_CurrentLoop_Enable(uint8_t enable)
{
#if !BOARD_SENSORED_CONTROL_ENABLE
    enable = 0U;
#endif
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_foc_state.closed_loop_enable = (enable != 0U) ? 1U : 0U;
    g_sensorless_handover_pending = 0U;
    if (enable == 0U) {
        g_angle_source = MOTOR_ANGLE_SOURCE_ENCODER;
        g_open_loop_electrical_speed_rad_s = 0.0f;
        g_pwm_interval_voltage = (MotorClarkeFrame){0};
    }
    // 无论启用还是停用，都重置 PID 积分，确保从零开始
    PID_Reset(&g_foc_state.pi_d);
    PID_Reset(&g_foc_state.pi_q);
    if (primask == 0U) {
        __enable_irq();
    }
}

uint8_t Motor_CurrentLoop_IsEnabled(void)
{
    return g_foc_state.closed_loop_enable;
}

void Motor_CurrentLoop_SetCurrentSenseReady(uint8_t ready)
{
    g_current_sense_ready = (ready != 0U) ? 1U : 0U;
}

uint8_t Motor_CurrentLoop_IsCurrentSenseReady(void)
{
    return g_current_sense_ready;
}

void Motor_CurrentLoop_SetAngleSource(MotorAngleSource source)
{
    uint32_t primask;
    if ((source != MOTOR_ANGLE_SOURCE_ENCODER) &&
        (source != MOTOR_ANGLE_SOURCE_SENSORLESS) &&
        (source != MOTOR_ANGLE_SOURCE_OPEN_LOOP)) return;
    primask = __get_PRIMASK();
    __disable_irq();
    if (source != g_angle_source) g_sensorless_handover_pending = 0U;
    g_angle_source = source;
    if (source == MOTOR_ANGLE_SOURCE_ENCODER) g_angle_source_fault = 0U;
    if (primask == 0U) __enable_irq();
}

MotorAngleSource Motor_CurrentLoop_GetAngleSource(void)
{
    return g_angle_source;
}

MotorParkFrame Motor_CurrentLoop_HandoverToSensorless(float electrical_angle_rad)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    MotorParkFrame rotated_target = {g_foc_state.target_d, g_foc_state.target_q};
    const MotorSensorlessOutput sensorless = Motor_Sensorless_GetOutput();
    if (!isfinite(electrical_angle_rad) ||
        (sensorless.valid == 0U) ||
        (sensorless.status != MOTOR_SENSORLESS_TRACKING)) {
        __set_PRIMASK(primask);
        return rotated_target;
    }

    /* 使用同一拍观测快照，避免 1 ms 任务取角后被 ADC 中断抢占造成时序错配。 */
    const MotorSensorlessControlState observer = Motor_Sensorless_GetControlState();
    const float new_sin = sinf(observer.observed_angle_rad);
    const float new_cos = cosf(observer.observed_angle_rad);

    /* 保持物理定子电流指令不变，只改变描述它的旋转坐标系。 */
    MotorClarkeFrame stationary = Motor_CurrentLoop_InvPark(
        rotated_target, g_foc_state.sin_theta, g_foc_state.cos_theta);
    rotated_target = Motor_CurrentLoop_Park(stationary, new_sin, new_cos);

    /* 电压积分转到 PWM 角坐标系，再扣除新生效的解耦和反电动势前馈。 */
    const MotorParkFrame old_integral = {g_foc_state.pi_d.integral, g_foc_state.pi_q.integral};
    stationary = Motor_CurrentLoop_InvPark(
        old_integral, g_foc_state.sin_theta, g_foc_state.cos_theta);
    const MotorParkFrame new_integral = Motor_CurrentLoop_Park(
        stationary, sinf(sensorless.electrical_angle_rad), cosf(sensorless.electrical_angle_rad));
    const MotorParkFrame current = Motor_CurrentLoop_Park(g_foc_state.clarke, new_sin, new_cos);
    const MotorParkFrame feedforward = Motor_CurrentLoop_Decouple(
        current, sensorless.electrical_speed_rad_s, observer);

    g_foc_state.target_d = rotated_target.d;
    g_foc_state.target_q = rotated_target.q;
    g_foc_state.pi_d.integral = new_integral.d - feedforward.d;
    g_foc_state.pi_q.integral = new_integral.q - feedforward.q;
    g_sensorless_handover_pending = 1U;
    g_angle_source = MOTOR_ANGLE_SOURCE_SENSORLESS;
    g_angle_source_fault = 0U;

    if (primask == 0U) __enable_irq();
    return rotated_target;
}

void Motor_CurrentLoop_SetOpenLoopElectricalAngle(float angle_rad)
{
    const float two_pi = 6.28318530718f;
    if (!isfinite(angle_rad)) return;
    while (angle_rad >= two_pi) angle_rad -= two_pi;
    while (angle_rad < 0.0f) angle_rad += two_pi;
    g_open_loop_electrical_angle_rad = angle_rad;
}

void Motor_CurrentLoop_SetOpenLoopElectricalSpeed(float speed_rad_s)
{
    if (!isfinite(speed_rad_s)) speed_rad_s = 0.0f;
    g_open_loop_electrical_speed_rad_s = speed_rad_s;
}

uint8_t Motor_CurrentLoop_TakeAngleSourceFault(void)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t fault;
    __disable_irq();
    fault = g_angle_source_fault;
    g_angle_source_fault = 0U;
    if (primask == 0U) __enable_irq();
    return fault;
}

// 根据辨识出的电机 R/L 自动计算最优电流环 PI 参数。
// 应在辨识完成后调用，使 d/q 轴电流快速跟随目标。
// 
// 调参指南：
//   KI_DAMPING          — 积分阻尼系数 (0.5~1.0)，<1.0 可减少超调
#define KI_DAMPING           0.8f     // 积分阻尼 (0.3=柔和, 0.6=较快, 1.0=理论值)
#define KP_DAMPING           1.0f     

void Motor_CurrentLoop_AutoTunePIDWithBandwidth(float resistance, float inductance, float bus_voltage, float bandwidth_hz)
{
    uint32_t primask;

    if (resistance <= 0.0f || inductance <= 0.0f) return;
    if (bandwidth_hz < 50.0f) {
        bandwidth_hz = 50.0f;
    } else if (bandwidth_hz > 2000.0f) {
        bandwidth_hz = 2000.0f;
    }

    float dt = MOTOR_SENSORLESS_SAMPLE_TIME_SEC;
    float wc = 2.0f * 3.1415926f * bandwidth_hz;

    float kp = inductance * wc * KP_DAMPING;                      // 比例 (V/A)
    float ki = resistance * wc * KI_DAMPING;          // 积分 (V/(A·s))，阻尼抑制超调
    float kd = 0.0f;

    // SVPWM 线性调制区最大相电压幅值 = Vbus / √3
    // 留 5% 余量防止进入过调制导致削波 → PID 积分饱和
    float v_max = Motor_CurrentLoop_VoltageLimit(bus_voltage);
    float out_max =  v_max;
    float out_min = -v_max;

    primask = __get_PRIMASK();
    __disable_irq();
    PID_Init(&g_foc_state.pi_d, kp, ki, kd, out_max, out_min, dt);
    PID_Init(&g_foc_state.pi_q, kp, ki, kd, out_max, out_min, dt);
    if (primask == 0U) {
        __enable_irq();
    }
}

// 获取当前参数。
void Motor_CurrentLoop_AutoTunePID(float resistance, float inductance, float bus_voltage)
{
    Motor_CurrentLoop_AutoTunePIDWithBandwidth(resistance,
                                               inductance,
                                               bus_voltage,
                                               MOTOR_CURRENT_LOOP_CONTROL_BW_HZ);
}

MotorCurrentParams Motor_CurrentLoop_GetParams(void)
{
    MotorCurrentParams params;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    params = g_foc_state.params;
    if (primask == 0U) {
        __enable_irq();
    }

    return params;
}

// 设置电流采样偏置电压。
void Motor_CurrentLoop_SetBiasVolts(float bias_volts)
{
    g_foc_state.params.bias_volts = bias_volts;
    g_foc_state.params.bias_u_volts = bias_volts;
    g_foc_state.params.bias_w_volts = bias_volts;
}

void Motor_CurrentLoop_SetPhaseBiasVolts(float bias_u_volts,
                                         float bias_w_volts)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_foc_state.params.bias_u_volts = bias_u_volts;
    g_foc_state.params.bias_w_volts = bias_w_volts;
    g_foc_state.params.bias_volts = 0.5f * (bias_u_volts + bias_w_volts);
    if (primask == 0U) {
        __enable_irq();
    }
}

// 设置 ADC 参考电压。
void Motor_CurrentLoop_SetVrefVolts(float vref_volts)
{
    g_foc_state.params.vref_volts = vref_volts;
}

// 设置电流放大器增益。
void Motor_CurrentLoop_SetGain(float gain)
{
    g_foc_state.params.gain = gain;
}

// 设置采样电阻值。
void Motor_CurrentLoop_SetShuntOhms(float shunt_ohms)
{
    g_foc_state.params.shunt_ohms = shunt_ohms;
}

// 获取最近一次采样结果（临界区保护）。
MotorCurrentSample Motor_CurrentLoop_GetLastSample(void)
{
    MotorCurrentSample sample;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    sample = g_foc_state.sample;
    if (primask == 0U) {
        __enable_irq();
    }

    return sample;
}

MotorCurrentTelemetrySnapshot Motor_CurrentLoop_GetTelemetrySnapshot(void)
{
    MotorCurrentTelemetrySnapshot snapshot;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    snapshot.sample = g_foc_state.sample;
    snapshot.park = g_foc_state.park;
    snapshot.target_q = g_foc_state.target_q;
    snapshot.pi_q_target = g_foc_state.pi_q.target;
    snapshot.pi_q_output = g_foc_state.pi_q.output;
    if (primask == 0U) {
        __enable_irq();
    }

    return snapshot;
}

// Clarke 变换：两相电流（U/W）到 α-β（假设 iU + iV + iW = 0）。
MotorClarkeFrame Motor_CurrentLoop_Clarke(float iu_a, float iw_a)
{
    MotorClarkeFrame ab;
    float iv_a = -(iu_a + iw_a);

    ab.alpha = iu_a;
    ab.beta = (iu_a + 2.0f * iv_a) * (0.57735026919f); // 1/sqrt(3)

    return ab;
}

// Park 变换：α-β 到 d-q。
MotorParkFrame Motor_CurrentLoop_Park(MotorClarkeFrame ab, float sin_theta, float cos_theta)
{
    MotorParkFrame dq;

    dq.d = ab.alpha * cos_theta + ab.beta * sin_theta;
    dq.q = -ab.alpha * sin_theta + ab.beta * cos_theta;

    return dq;
}

// 逆 Park 变换：d-q 到 α-β。
MotorClarkeFrame Motor_CurrentLoop_InvPark(MotorParkFrame dq, float sin_theta, float cos_theta)
{
    MotorClarkeFrame ab;

    ab.alpha = dq.d * cos_theta - dq.q * sin_theta;
    ab.beta = dq.d * sin_theta + dq.q * cos_theta;

    return ab;
}

// ADC 注入通道转换完成回调。
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc != &hadc1)
    {
        return;
    }
    if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOS) == RESET)
    {
        return;
    }

    /* SPI由这个快速中断单点拥有；系统、辨识和遥测模块只读取缓存快照。 */
    Motor_Encoder_UpdateFast();

    // 读取注入通道 U/W 相电流原始值。
    uint16_t iu_raw = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    uint16_t iw_raw = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);

    if (MOTOR_CURRENT_ADC_FILTER_ALPHA == 1.0f) {
        Motor_CurrentLoop_Run(iu_raw, iw_raw);
        return;
    }

    static float iu_filtered = 0.0f;
    static float iw_filtered = 0.0f;
    static uint8_t filter_inited = 0;

    if (!filter_inited)
    {
        // 首次采样直接装入，避免从 0 爬坡
        iu_filtered = (float)iu_raw;
        iw_filtered = (float)iw_raw;
        filter_inited = 1;
    }
    else
    {
        iu_filtered += MOTOR_CURRENT_ADC_FILTER_ALPHA * ((float)iu_raw - iu_filtered);
        iw_filtered += MOTOR_CURRENT_ADC_FILTER_ALPHA * ((float)iw_raw - iw_filtered);
    }

    Motor_CurrentLoop_Run((uint16_t)(iu_filtered + 0.5f),
                          (uint16_t)(iw_filtered + 0.5f));
}
