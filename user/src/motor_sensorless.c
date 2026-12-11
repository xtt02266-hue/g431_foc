/* Ortega 磁链观测器与二阶 PLL，均在 20 kHz ADC 中断中运行。
 * 对应 VESC foc_math.c 的 FOC_OBSERVER_ORTEGA_LAMBDA_COMP。
 */
#include "motor_sensorless.h"
#include "motor_config.h"
#include "main.h"
#include <math.h>
#include <stddef.h>

#define SENSORLESS_PI                    3.141592654f
#define SENSORLESS_TWO_PI                6.283185307f
#define SENSORLESS_RAD_S_TO_RPM           9.549296586f
#define SENSORLESS_GAIN_MIN_PER_SEC       180.0f
#define SENSORLESS_GAIN_MAX_PER_SEC       750.0f
#define SENSORLESS_GAIN_FULL_SPEED_RAD_S 4000.0f
#define SENSORLESS_COMP_MAX_CYCLES        3.0f
#define SENSORLESS_PLL_CAPTURE_GAIN      4.0f

typedef struct
{
    MotorSensorlessConfig config;
    MotorSensorlessOutput output;
    float x1;
    float x2;
    float lambda_est;
    float observed_angle;
    float pll_phase;
    uint16_t lock_counter;
    uint16_t unlock_counter;
    uint16_t loss_counter;
    uint8_t flux_initialized;
    uint8_t phase_initialized;
    uint8_t enabled;
    int8_t direction;
} MotorSensorlessInternal;

static MotorSensorlessInternal g_sensorless;

static float Motor_Sensorless_Clamp(float value, float minimum, float maximum)
{
    if (value > maximum) return maximum;
    if (value < minimum) return minimum;
    return value;
}

/* 输入来自 atan2f 或一次有界相位增量，至多需要归一化一圈。 */
static float Motor_Sensorless_WrapAngle(float angle)
{
    if (angle < 0.0f) angle += SENSORLESS_TWO_PI;
    if (angle >= SENSORLESS_TWO_PI) angle -= SENSORLESS_TWO_PI;
    return angle;
}

static void Motor_Sensorless_ResetState(void)
{
    g_sensorless.output = (MotorSensorlessOutput){0};
    g_sensorless.output.status = g_sensorless.enabled
                                 ? MOTOR_SENSORLESS_SEARCHING
                                 : MOTOR_SENSORLESS_DISABLED;
    g_sensorless.x1 = 0.0f;
    g_sensorless.x2 = 0.0f;
    g_sensorless.lambda_est = g_sensorless.config.nominal_flux_linkage_wb;
    g_sensorless.observed_angle = 0.0f;
    g_sensorless.pll_phase = 0.0f;
    g_sensorless.lock_counter = 0U;
    g_sensorless.unlock_counter = 0U;
    g_sensorless.loss_counter = 0U;
    g_sensorless.flux_initialized = 0U;
    g_sensorless.phase_initialized = 0U;
}

void Motor_Sensorless_GetDefaultConfig(MotorSensorlessConfig *config)
{
    if (config == NULL) return;

    *config = (MotorSensorlessConfig){
        .sample_time_sec = MOTOR_SENSORLESS_SAMPLE_TIME_SEC,
        .resistance_ohm = MOTOR_NOMINAL_PHASE_RESISTANCE_OHM,
        .inductance_h = MOTOR_NOMINAL_PHASE_INDUCTANCE_H,
        .pole_pairs = MOTOR_NOMINAL_POLE_PAIRS,
        .bemf_filter_alpha = 1.0f,
        .minimum_bemf_volts = 0.09f,
        .lock_bemf_volts = 0.13f,
        .pll_kp = 220.0f,
        .pll_ki = 12100.0f,
        .maximum_electrical_speed_rad_s = 8000.0f,
        .lock_phase_error = 0.20f,
        .unlock_phase_error = 0.55f,
        .lock_updates = 400U,    /* 20 ms */
        .unlock_updates = 200U,  /* 10 ms */
        .loss_updates = 1000U,   /* 50 ms */
        .pll_divider = 1U,
        .nominal_flux_linkage_wb = MOTOR_NOMINAL_FLUX_LINKAGE_WB,
        .phase_comp_cycles = MOTOR_SENSORLESS_PHASE_COMP_CYCLES
    };
}

void Motor_Sensorless_Init(void)
{
    Motor_Sensorless_GetDefaultConfig(&g_sensorless.config);
    g_sensorless.direction = 1;
    g_sensorless.enabled = MOTOR_SENSORLESS_DEFAULT_ENABLE;
    Motor_Sensorless_ResetState();
}

uint8_t Motor_Sensorless_Configure(const MotorSensorlessConfig *config)
{
    if (config == NULL) return 0U;

    MotorSensorlessConfig next = *config;
    const float dt = MOTOR_SENSORLESS_SAMPLE_TIME_SEC;
    /* 旧版的指定初始化器没有磁链字段时沿用标称值与默认超前量。 */
    if (next.nominal_flux_linkage_wb == 0.0f) {
        next.nominal_flux_linkage_wb = MOTOR_NOMINAL_FLUX_LINKAGE_WB;
        next.phase_comp_cycles = MOTOR_SENSORLESS_PHASE_COMP_CYCLES;
    }
    if ((next.sample_time_sec != dt) ||
        !isfinite(next.resistance_ohm) || !(next.resistance_ohm > 0.0f) ||
        !isfinite(next.inductance_h) || !(next.inductance_h > 0.0f) ||
        (next.pole_pairs == 0U) ||
        !(next.nominal_flux_linkage_wb >= 1.0e-6f && next.nominal_flux_linkage_wb <= 1.0f) ||
        !(next.phase_comp_cycles >= 0.0f && next.phase_comp_cycles <= SENSORLESS_COMP_MAX_CYCLES) ||
        !(next.minimum_bemf_volts > 0.0f) ||
        !isfinite(next.lock_bemf_volts) || !(next.lock_bemf_volts >= next.minimum_bemf_volts) ||
        !(next.pll_kp > 0.0f && next.pll_kp * dt * SENSORLESS_PLL_CAPTURE_GAIN <= 0.25f) ||
        !(next.pll_ki > 0.0f && next.pll_ki * dt * SENSORLESS_PLL_CAPTURE_GAIN < next.pll_kp) ||
        !(next.maximum_electrical_speed_rad_s > 0.0f &&
          next.maximum_electrical_speed_rad_s * dt <= 1.0f) ||
        !(next.lock_phase_error > 0.0f) ||
        !(next.unlock_phase_error > next.lock_phase_error && next.unlock_phase_error < 1.0f) ||
        (next.lock_updates == 0U) || (next.unlock_updates == 0U) || (next.loss_updates == 0U)) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    g_sensorless.config = next;
    Motor_Sensorless_ResetState();
    if (primask == 0U) __enable_irq();
    return 1U;
}

uint8_t Motor_Sensorless_ConfigureMotor(float resistance_ohm,
                                        float inductance_h,
                                        uint16_t pole_pairs)
{
    MotorSensorlessConfig config = g_sensorless.config;
    config.resistance_ohm = resistance_ohm;
    config.inductance_h = inductance_h;
    config.pole_pairs = pole_pairs;
    return Motor_Sensorless_Configure(&config);
}

void Motor_Sensorless_Enable(uint8_t enable)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    g_sensorless.enabled = (enable != 0U);
    Motor_Sensorless_ResetState();
    if (primask == 0U) __enable_irq();
}

uint8_t Motor_Sensorless_IsEnabled(void)
{
    return g_sensorless.enabled;
}

void Motor_Sensorless_Reset(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Motor_Sensorless_ResetState();
    if (primask == 0U) __enable_irq();
}

void Motor_Sensorless_SetDirection(int8_t direction)
{
    if (direction != 0) g_sensorless.direction = (direction > 0) ? 1 : -1;
}

static void Motor_Sensorless_UpdateLock(uint8_t flux_valid)
{
    const MotorSensorlessConfig *config = &g_sensorless.config;
    MotorSensorlessOutput *output = &g_sensorless.output;
    const float phase_error = fabsf(output->pll_phase_error);
    const float bemf_threshold = output->valid ? config->minimum_bemf_volts
                                               : config->lock_bemf_volts;
    if (output->valid && flux_valid && output->pll_phase_alignment <= 0.0f) {
        /* 相位反转（误差超过 90°）时无论反电动势高低都立即撤锁，避免快环继续反向驱动。 */
        g_sensorless.lock_counter = 0U;
        g_sensorless.unlock_counter = 0U;
        g_sensorless.loss_counter = 0U;
        output->valid = 0U;
        output->status = MOTOR_SENSORLESS_LOST;
        return;
    }
    if (!flux_valid || output->bemf_magnitude_volts < bemf_threshold) {
        g_sensorless.lock_counter = 0U;
        g_sensorless.unlock_counter = 0U;
        if (g_sensorless.loss_counter < config->loss_updates) g_sensorless.loss_counter++;
        if (g_sensorless.loss_counter >= config->loss_updates && output->valid) {
            output->valid = 0U;
            output->status = MOTOR_SENSORLESS_LOST;
        }
        return;
    }
    g_sensorless.loss_counter = 0U;

    if (output->valid) {
        if (output->pll_phase_alignment <= 0.0f) {
            /* 相位反转（误差超过 90°）时立即撤锁，避免快环继续反向驱动。 */
            g_sensorless.lock_counter = 0U;
            g_sensorless.unlock_counter = 0U;
            output->valid = 0U;
            output->status = MOTOR_SENSORLESS_LOST;
        } else if (phase_error > config->unlock_phase_error) {
            if (++g_sensorless.unlock_counter >= config->unlock_updates) {
                g_sensorless.lock_counter = 0U;
                g_sensorless.unlock_counter = 0U;
                output->valid = 0U;
                output->status = MOTOR_SENSORLESS_LOST;
            }
        } else {
            g_sensorless.unlock_counter = 0U;
        }
    } else if (phase_error <= config->lock_phase_error && output->pll_phase_alignment > 0.0f &&
               output->electrical_speed_rad_s * (float)g_sensorless.direction > 0.0f) {
        if (++g_sensorless.lock_counter >= config->lock_updates) {
            g_sensorless.lock_counter = 0U;
            output->valid = 1U;
            output->status = MOTOR_SENSORLESS_TRACKING;
        }
    } else {
        g_sensorless.lock_counter = 0U;
    }
}

void Motor_Sensorless_Update(float voltage_alpha, float voltage_beta,
                             float current_alpha, float current_beta)
{
    const MotorSensorlessConfig *config = &g_sensorless.config;
    MotorSensorlessOutput *output = &g_sensorless.output;
    if (!g_sensorless.enabled) return;

    const float dt = MOTOR_SENSORLESS_SAMPLE_TIME_SEC;
    const float nominal = config->nominal_flux_linkage_wb;
    const float nominal_sq = nominal * nominal;
    const float l_ia = config->inductance_h * current_alpha;
    const float l_ib = config->inductance_h * current_beta;
    const float step_alpha = dt * (voltage_alpha - config->resistance_ohm * current_alpha);
    const float step_beta = dt * (voltage_beta - config->resistance_ohm * current_beta);
    /* 比较式也拒绝 NaN/Inf，避免其进入磁链状态或角度归一化。 */
    if (!(fabsf(l_ia) <= 16.0f * nominal && fabsf(l_ib) <= 16.0f * nominal) ||
        !(fabsf(step_alpha) <= 2.0f * nominal && fabsf(step_beta) <= 2.0f * nominal)) {
        Motor_Sensorless_ResetState();
        output->status = MOTOR_SENSORLESS_LOST;
        return;
    }

    if (!g_sensorless.flux_initialized) {
        g_sensorless.x1 = l_ia;
        g_sensorless.x2 = l_ib;
        g_sensorless.flux_initialized = 1U;
    }

    float psi_alpha = g_sensorless.x1 - l_ia;
    float psi_beta = g_sensorless.x2 - l_ib;
    const float lambda = g_sensorless.lambda_est;
    float err = lambda * lambda - (psi_alpha * psi_alpha + psi_beta * psi_beta);
    err = Motor_Sensorless_Clamp(err, -4.0f * nominal_sq, 4.0f * nominal_sq);
    const float speed_fraction = Motor_Sensorless_Clamp(
        fabsf(output->electrical_speed_rad_s) / SENSORLESS_GAIN_FULL_SPEED_RAD_S, 0.0f, 1.0f);
    const float gain_per_sec = SENSORLESS_GAIN_MIN_PER_SEC +
        (SENSORLESS_GAIN_MAX_PER_SEC - SENSORLESS_GAIN_MIN_PER_SEC) * speed_fraction;
    /* gamma = gain_per_sec / lambda_nominal^2。额定磁链下 gamma*lambda^2*dt <= 0.0375。 */
    const float gamma_half_dt = 0.5f * gain_per_sec * dt / nominal_sq;
    g_sensorless.lambda_est = Motor_Sensorless_Clamp(
        lambda - 0.2f * gamma_half_dt * lambda * err, 0.5f * nominal, 1.8f * nominal);

    if (err > 0.0f) err = 0.0f;
    const float correction = gamma_half_dt * err;
    psi_alpha += step_alpha + correction * psi_alpha;
    psi_beta += step_beta + correction * psi_beta;
    float flux_sq = psi_alpha * psi_alpha + psi_beta * psi_beta;
    /* 故障限幅用径向缩放，保持 atan2f 的方向。 */
    if (flux_sq > 9.0f * nominal_sq) {
        const float scale = 3.0f * nominal / sqrtf(flux_sq);
        psi_alpha *= scale;
        psi_beta *= scale;
        flux_sq = 9.0f * nominal_sq;
    }
    g_sensorless.x1 = l_ia + psi_alpha;
    g_sensorless.x2 = l_ib + psi_beta;

    float speed = output->electrical_speed_rad_s;
    const float lambda_sq = g_sensorless.lambda_est * g_sensorless.lambda_est;
    const uint8_t flux_valid = (flux_sq >= 0.16f * lambda_sq && flux_sq <= 2.56f * lambda_sq);
    if (flux_valid) {
        const float raw_angle = Motor_Sensorless_WrapAngle(atan2f(psi_beta, psi_alpha));
        if (!g_sensorless.phase_initialized) {
            g_sensorless.observed_angle = raw_angle;
            g_sensorless.pll_phase = raw_angle;
            g_sensorless.phase_initialized = 1U;
        }
        float error = raw_angle - g_sensorless.pll_phase;
        if (error > SENSORLESS_PI) error -= SENSORLESS_TWO_PI;
        if (error < -SENSORLESS_PI) error += SENSORLESS_TWO_PI;

        const float alignment = cosf(error);
        /* 保持旧遥测含义：单位向量叉积（sin）与点积（cos）。 */
        output->pll_phase_error = sinf(error);
        output->pll_phase_alignment = alignment;

        if (!(output->valid && alignment <= 0.0f)) {
            g_sensorless.observed_angle = raw_angle;
            /* 搜索时提高自然频率，锁定后恢复较低带宽以抑制测速噪声。 */
            const float capture_gain = output->valid ? 1.0f : SENSORLESS_PLL_CAPTURE_GAIN;
            g_sensorless.pll_phase = Motor_Sensorless_WrapAngle(
                g_sensorless.pll_phase + (speed + config->pll_kp * capture_gain * error) * dt);
            speed = Motor_Sensorless_Clamp(speed + config->pll_ki * capture_gain * capture_gain * error * dt,
                                           -config->maximum_electrical_speed_rad_s,
                                           config->maximum_electrical_speed_rad_s);
        }
    } else {
        /* 磁链太小，冻结角度量测，短时按上次估算速度外推。 */
        g_sensorless.pll_phase = Motor_Sensorless_WrapAngle(g_sensorless.pll_phase + speed * dt);
        g_sensorless.observed_angle = Motor_Sensorless_WrapAngle(g_sensorless.observed_angle + speed * dt);
        const float decay = 1.0f - config->pll_kp * dt;
        speed *= decay;
        output->pll_phase_error = 0.0f;
        output->pll_phase_alignment = 0.0f;
    }

    output->electrical_angle_rad = Motor_Sensorless_WrapAngle(
        g_sensorless.observed_angle + speed * dt * config->phase_comp_cycles);
    output->electrical_speed_rad_s = speed;
    output->mechanical_speed_rpm = speed * SENSORLESS_RAD_S_TO_RPM / (float)config->pole_pairs;
    output->bemf_alpha_volts = -speed * psi_beta;
    output->bemf_beta_volts = speed * psi_alpha;
    output->bemf_magnitude_volts = fabsf(speed) * g_sensorless.lambda_est;
    Motor_Sensorless_UpdateLock(flux_valid);
}

MotorSensorlessOutput Motor_Sensorless_GetOutput(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    MotorSensorlessOutput output = g_sensorless.output;
    if (primask == 0U) __enable_irq();
    return output;
}

MotorSensorlessControlState Motor_Sensorless_GetControlState(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    MotorSensorlessControlState state = {
        g_sensorless.observed_angle,
        g_sensorless.lambda_est,
        g_sensorless.config.inductance_h
    };
    if (primask == 0U) __enable_irq();
    return state;
}

float Motor_Sensorless_GetElectricalAngle(void)
{
    return Motor_Sensorless_GetOutput().electrical_angle_rad;
}

float Motor_Sensorless_GetMechanicalSpeedRpm(void)
{
    return Motor_Sensorless_GetOutput().mechanical_speed_rpm;
}

uint8_t Motor_Sensorless_IsValid(void)
{
    return Motor_Sensorless_GetOutput().valid;
}

uint8_t Motor_Sensorless_IsReadyForHandover(void)
{
    MotorSensorlessOutput output = Motor_Sensorless_GetOutput();
    return output.valid && output.status == MOTOR_SENSORLESS_TRACKING;
}
