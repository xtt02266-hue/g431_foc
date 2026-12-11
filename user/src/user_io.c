#include "user_io.h"
#include "adc.h"
#include "gpio.h"
#include "board_profile.h"
#include "motor_config.h"
#include <math.h>

// ADC2 序位 1 为电位器，序位 2 为 PB2。UINT16_MAX 表示尚未收到母线样本。
static volatile uint16_t g_adc2_dma_buf[2] = {0U, UINT16_MAX};
static uint8_t s_adc2_sampling_started;
static uint8_t s_adc2_restart_pending;
static volatile float s_bus_voltage_measured;
static volatile uint8_t s_bus_voltage_fresh;
static volatile uint8_t s_bus_voltage_sample_valid;
static uint32_t s_bus_voltage_last_sample_ms;

#define BUS_VOLTAGE_SAMPLE_TIMEOUT_MS 5U

#define BUTTON1_GPIO_PORT GPIOB
#define BUTTON1_PIN GPIO_PIN_10
#define BUTTON2_GPIO_PORT GPIOB
#define BUTTON2_PIN GPIO_PIN_11

#define LED_GPIO_PORT BOARD_STATUS_LED_GPIO_PORT
#define LED_PIN BOARD_STATUS_LED_GPIO_PIN

HAL_StatusTypeDef UserIO_StartDma(void)
{
    // 前台和 1 ms 任务直接读取 DMA 缓冲，逐次转换无需 DMA 中断。
    HAL_StatusTypeDef status =
        HAL_DMA_Start(hadc2.DMA_Handle,
                      (uint32_t)&hadc2.Instance->DR,
                      (uint32_t)g_adc2_dma_buf,
                      2U);

    if (status != HAL_OK) {
        return status;
    }

    SET_BIT(hadc2.Instance->CFGR, ADC_CFGR_DMACFG | ADC_CFGR_DMAEN);

    status = HAL_ADC_Start(&hadc2);
    if (status != HAL_OK) {
        CLEAR_BIT(hadc2.Instance->CFGR, ADC_CFGR_DMAEN);
        HAL_DMA_Abort(hadc2.DMA_Handle);
    } else {
        s_adc2_sampling_started = 1U;
    }
    return status;
}

uint16_t Pot_ReadRaw(void)
{
    return g_adc2_dma_buf[0];
}

uint16_t BusVoltage_ReadRaw(void)
{
    return g_adc2_dma_buf[1];
}

float BusVoltage_RawToVolts(uint16_t raw)
{
    return (float)raw * (BUS_VOLTAGE_VREF_VOLTS * BUS_VOLTAGE_DIVIDER_RATIO /
                         BUS_VOLTAGE_ADC_MAX);
}

static inline uint8_t BusVoltage_IsUsable(float voltage)
{
    return isfinite(voltage) && voltage >= BUS_VOLTAGE_MIN_VALID_V;
}

void BusVoltage_Update1ms(void)
{
    if (s_adc2_sampling_started == 0U) {
        return;
    }

    if (s_adc2_restart_pending != 0U) {
        if (READ_BIT(hadc2.Instance->CR, ADC_CR_ADSTART | ADC_CR_ADSTP) != 0U) {
            return;
        }

        DMA_HandleTypeDef *dma = hadc2.DMA_Handle;
        dma->Instance->CNDTR = 2U;
        __HAL_DMA_CLEAR_FLAG(dma, __HAL_DMA_GET_GI_FLAG_INDEX(dma));
        (void)hadc2.Instance->DR;
        __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_EOC | ADC_FLAG_EOS | ADC_FLAG_OVR);
        __HAL_DMA_ENABLE(dma);
        LL_ADC_REG_StartConversion(hadc2.Instance);
        s_adc2_restart_pending = 0U;
        return;
    }

    if (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_OVR) != 0U) {
        // OVR 可能丢失一个转换序位。恢复时让扫描和 DMA 一起从 Rank 1 开始。
        __HAL_DMA_DISABLE(hadc2.DMA_Handle);
        __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_OVR);
        if (LL_ADC_REG_IsConversionOngoing(hadc2.Instance) != 0U) {
            LL_ADC_REG_StopConversion(hadc2.Instance);
        }
        g_adc2_dma_buf[1] = UINT16_MAX;
        s_bus_voltage_fresh = 0U;
        s_adc2_restart_pending = 1U;
        return;
    }

    const uint32_t now_ms = HAL_GetTick();
    const uint32_t age_ms = now_ms - s_bus_voltage_last_sample_ms;
    const uint16_t raw = BusVoltage_ReadRaw();
    if (s_bus_voltage_fresh != 0U && age_ms > BUS_VOLTAGE_SAMPLE_TIMEOUT_MS) {
        // 任务间隔过长时先丢弃缓冲中的旧值，等待 DMA 再写入。
        g_adc2_dma_buf[1] = UINT16_MAX;
        s_bus_voltage_fresh = 0U;
        return;
    }

    if (raw > (uint16_t)BUS_VOLTAGE_ADC_MAX) {
        if (age_ms >= BUS_VOLTAGE_SAMPLE_TIMEOUT_MS) {
            s_bus_voltage_fresh = 0U;
        }
        return;
    }

    // 消费当前样本，下一次由 DMA 写入的值才更新采样时间。
    g_adc2_dma_buf[1] = UINT16_MAX;
    const float sample = BusVoltage_RawToVolts(raw);
    if (s_bus_voltage_fresh == 0U) {
        s_bus_voltage_measured = sample;
    } else {
        const float previous = s_bus_voltage_measured;
        s_bus_voltage_measured = previous + BUS_VOLTAGE_LPF_ALPHA * (sample - previous);
    }

    // 欠压保护同时检查最新样本，掉电时无需等待滤波值下降。
    s_bus_voltage_sample_valid = BusVoltage_IsUsable(sample);
    s_bus_voltage_last_sample_ms = now_ms;
    s_bus_voltage_fresh = 1U;
}

float BusVoltage_GetMeasuredVolts(void)
{
    return s_bus_voltage_measured;
}

static inline uint8_t BusVoltage_IsValidForControl(float voltage)
{
    return s_bus_voltage_fresh != 0U && s_bus_voltage_sample_valid != 0U &&
           BusVoltage_IsUsable(voltage);
}

float BusVoltage_GetControlVolts(void)
{
    const float voltage = BusVoltage_GetMeasuredVolts();
    return BusVoltage_IsValidForControl(voltage) ? voltage : SYSTEM_BUS_VOLTAGE;
}

uint8_t BusVoltage_IsValid(void)
{
    return BusVoltage_IsValidForControl(BusVoltage_GetMeasuredVolts());
}

uint8_t Button1_ReadLevel(void)
{
    return (HAL_GPIO_ReadPin(BUTTON1_GPIO_PORT, BUTTON1_PIN) == GPIO_PIN_SET) ? 1U : 0U;
}

uint8_t Button2_ReadLevel(void)
{
    return (HAL_GPIO_ReadPin(BUTTON2_GPIO_PORT, BUTTON2_PIN) == GPIO_PIN_SET) ? 1U : 0U;
}

void Led_Set(uint8_t on)
{
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_PIN, (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Led_Toggle(void)
{
    HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_PIN);
}
