/* Uses ADC registers directly: the ADC is not configured in the .ioc. */
#include "mcu_monitor.h"
#include "main.h"
#include "stm32g0xx_ll_adc.h"   /* VREFINT / temperature sensor calibration addresses */

#define ADC_CH_TEMP        12U
#define ADC_CH_VREFINT     13U
#define ADC_TIMEOUT_MS     5U
#define ADC_SAMPLES        8U
#define ADC_SMPR_160CYCLES 7U   /* the temperature sensor needs >= 5 us */

static int adc_ready;

static int wait_flag(volatile uint32_t *reg, uint32_t mask, int set)
{
    uint32_t t0 = HAL_GetTick();
    while (((*reg & mask) != 0) != set) {
        if (HAL_GetTick() - t0 > ADC_TIMEOUT_MS) return 0;
    }
    return 1;
}

static int read_average(uint32_t channel, uint32_t *out)
{
    uint32_t sum = 0;

    ADC1->ISR = ADC_ISR_CCRDY;
    ADC1->CHSELR = 1UL << channel;
    if (!wait_flag(&ADC1->ISR, ADC_ISR_CCRDY, 1)) return 0;

    for (uint32_t i = 0; i < ADC_SAMPLES; i++) {
        ADC1->CR |= ADC_CR_ADSTART;
        if (!wait_flag(&ADC1->ISR, ADC_ISR_EOC, 1)) return 0;
        sum += ADC1->DR;
    }
    *out = sum / ADC_SAMPLES;
    return 1;
}

void McuMonitor_Init(void)
{
    __HAL_RCC_ADC_CLK_ENABLE();
    ADC1->CR = 0;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0;             /* PCLK / 2 */
    ADC1->CR |= ADC_CR_ADVREGEN;
    HAL_Delay(1);
    ADC1->CR |= ADC_CR_ADCAL;
    if (!wait_flag(&ADC1->CR, ADC_CR_ADCAL, 0)) return;
    ADC1->SMPR = ADC_SMPR_160CYCLES;
    ADC1_COMMON->CCR |= ADC_CCR_TSEN | ADC_CCR_VREFEN;
    HAL_Delay(1);
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    adc_ready = wait_flag(&ADC1->ISR, ADC_ISR_ADRDY, 1);
}

int McuMonitor_Read(uint32_t *vdd_mv, float *temp_c)
{
    uint32_t vref, ts;

    if (!adc_ready || !read_average(ADC_CH_VREFINT, &vref) || !read_average(ADC_CH_TEMP, &ts) || vref == 0) {
        return 0;
    }
    *vdd_mv = VREFINT_CAL_VREF * (uint32_t)*VREFINT_CAL_ADDR / vref;

    /* The temperature sensor was calibrated at VDDA = 3.0 V. */
    const float ts_at_cal_vref = (float)ts * *vdd_mv / TEMPSENSOR_CAL_VREFANALOG;
    const float cal1 = *TEMPSENSOR_CAL1_ADDR, cal2 = *TEMPSENSOR_CAL2_ADDR;
    *temp_c = (ts_at_cal_vref - cal1) * (TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (cal2 - cal1)
              + TEMPSENSOR_CAL1_TEMP;
    return 1;
}
