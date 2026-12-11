#include "hardware_init.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "i2c.h"
#include "user_io.h"
#include "motor_current_loop.h"
#include "motor_identify.h"
#include "svpwm.h"
#include "pc_protocol.h"
#include "pc_transport.h"
#include "motor_encoder.h"
#include "motor_system.h"
#include "motor_parameters.h"
#include "board_profile.h"
#include "motor_angle_reference.h"

// OLED_Init 由显示驱动实现，这里做前置声明。
void OLED_Init(void);

// ---------------------------------------------------------
// 电流偏置(Bias)校准：在不施加任何电压时获取真正的零点电压偏移
// ---------------------------------------------------------
static uint8_t Hardware_CalibrateCurrentBias(void)
{
    uint32_t bias_sum_u = 0;
    uint32_t bias_sum_w = 0;
    uint16_t valid_count = 0;
    const uint16_t calibrate_count = 500;
    const uint16_t min_valid_count = 250;
    
    HAL_Delay(10); // 等待 ADC 稳妥上电

    // 此时 CH1~CH3 均未使能，仅开启 CH4/MOE 触发 ADC1 注入采样；启动一次后按 JEOS 成对采集。
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
    if (HAL_ADCEx_InjectedStart(&hadc1) == HAL_OK)
    {
        for (uint16_t i = 0; i < calibrate_count; i++)
        {
            uint32_t start_tick = HAL_GetTick();
            __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC | ADC_FLAG_JEOS);
            while (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOS) == RESET)
            {
                if ((HAL_GetTick() - start_tick) > 10U)
                {
                    break;
                }
            }
            if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOS) == RESET)
            {
                continue;
            }

            bias_sum_u += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
            bias_sum_w += HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
            valid_count++;
        }
    }

    if ((HAL_ADCEx_InjectedStop(&hadc1) != HAL_OK) || (valid_count < min_valid_count)) {
        return 0U;
    }

    // 计算平均原始值并求出基准电压
    float bias_raw_u = (float)bias_sum_u / (float)valid_count;
    float bias_raw_w = (float)bias_sum_w / (float)valid_count;
    // 两路运放零点并不完全相同，分别换算并保存，避免公共偏置制造相反零漂。
    MotorCurrentParams params = Motor_CurrentLoop_GetParams();
    float bias_u_volts = (bias_raw_u * params.vref_volts) / params.adc_max;
    float bias_w_volts = (bias_raw_w * params.vref_volts) / params.adc_max;
    Motor_CurrentLoop_SetPhaseBiasVolts(bias_u_volts, bias_w_volts);
    return 1U;
}

// 硬件外设初始化与启动时序。
void hardware_init(void)
{
    HAL_Delay(100); // 上电后等待外设稳定（尤其是 ADC 和 I2C）
    // 0. 执行 ADC 内部自校准以提高采样精度（必须在 ADC 启动前调用）
    const uint8_t adc1_cal_ok =
        (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) == HAL_OK) ? 1U : 0U;
    // ADC2 初始化失败时保持母线无效，上位机仍可读取故障状态。
    if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) == HAL_OK &&
        UserIO_StartDma() == HAL_OK) {
        HAL_Delay(1); // 等待 ADC2 完成首轮扫描。
        BusVoltage_Update1ms();
    }

    /* SPI1已由CubeMX初始化；先建立首个15位角度快照，再启动FOC采样中断。 */
#if BOARD_SENSORED_CONTROL_ENABLE
    Motor_Encoder_Init();
#endif
    Motor_AngleReference_Init();


    // 2. 启动 TIM1 通道 4（用作 ADC1 注入触发信号 CC4）。
    //    此时 CH1~CH3 均未使能输出，开启 CH4/MOE 仅用于触发偏置校准，不会驱动三相半桥。
    HAL_TIM_Base_Init(&htim1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    // 3. 首先配置并开启 ADC 注入通道，完成运放偏置校准
    Motor_CurrentLoop_Init();
    HAL_Delay(10);
    const uint8_t bias_cal_ok = (adc1_cal_ok != 0U) ? Hardware_CalibrateCurrentBias() : 0U;
    HAL_Delay(10);

    // 4. 校准完成后先关闭 MOE 并设置 50% 中点，再使能三相互补通道（MOE=0 保持高阻滑行）。
    SVPWM_Init();
    SET_BIT(htim1.Instance->CCER, TIM_CCER_CC1E | TIM_CCER_CC1NE |
                                TIM_CCER_CC2E | TIM_CCER_CC2NE |
                                TIM_CCER_CC3E | TIM_CCER_CC3NE);
    const uint8_t adc1_it_ok = (HAL_ADCEx_InjectedStart_IT(&hadc1) == HAL_OK) ? 1U : 0U;
    Motor_CurrentLoop_SetCurrentSenseReady((bias_cal_ok != 0U && adc1_it_ok != 0U) ? 1U : 0U);

    // 5. 启动 TIM2 (用于 1ms / 1000Hz 周期任务调度)

    // 6. 启动所选的上位机传输后端（UART DMA 或 USB CDC）。
    PC_Protocol_Init();
    PC_Transport_Init();

    OLED_Init();
    HAL_Delay(50);
    
    Motor_System_Init();

    // Load parameters from Flash, or schedule one identification if absent.
    Motor_Parameters_Init();
    HAL_TIM_Base_Start_IT(&htim2);
}
