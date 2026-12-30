/**
 ******************************************************************************
 * rc_battery.c
 *
 * Misst beide Zellen eines 2S-LiPo am Balancer-Stecker.
 *
 * Hardware:
 *   Balancer Pin 1 (Minus)     -> GND
 *   Balancer Pin 2 (Zelle 1)   -> 10k -> PA5 (A4) -> 10k -> GND
 *   Balancer Pin 3 (gesamt)    -> 22k -> PA4 (A3) -> 10k -> GND
 *   je 100 nF von PA4 und PA5 nach GND
 *
 * ADC1 wird direkt ueber die CMSIS-Register bedient. Dadurch sind weder der
 * HAL-ADC-Treiber noch Aenderungen in CubeMX noetig. PA4/PA5 duerfen in
 * CubeMX nicht anderweitig belegt werden.
 ******************************************************************************
 */
#include "stm32l4xx_hal.h"
#include "rc_battery.h"

#define ADC_CH_TOTAL    9U       /* PA4 = ADC1_IN9                            */
#define ADC_CH_CELL1    10U      /* PA5 = ADC1_IN10                           */
#define ADC_SAMPLES     16U
#define VDDA_MV         3300U    /* mit dem Multimeter pruefen                */
#define CELL_MIN_MV     3300U    /* Abschaltschwelle je Zelle                 */
#define PERIOD_MS       100U
#define LOW_COUNT_MAX   30U      /* 30 x 100 ms = 3 s                         */

static uint32_t cell1_mv;
static uint32_t cell2_mv;
static uint8_t  low_count;
static bool     critical;

/* Mittelwert aus ADC_SAMPLES Wandlungen. Bei ADC-Fehler 0 (= sicherer Fall). */
static uint32_t adc_read(uint32_t channel)
{
    uint32_t sum = 0;

    ADC1->SQR1 = channel << ADC_SQR1_SQ1_Pos;

    for (uint32_t i = 0; i < ADC_SAMPLES; i++) {
        uint32_t start = HAL_GetTick();
        ADC1->CR |= ADC_CR_ADSTART;
        while ((ADC1->ISR & ADC_ISR_EOC) == 0U) {
            if ((HAL_GetTick() - start) > 2U) return 0U;
        }
        sum += ADC1->DR;
    }
    return sum / ADC_SAMPLES;
}

void RC_Battery_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin  = GPIO_PIN_4 | GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    ADC1_COMMON->CCR |= ADC_CCR_CKMODE;          /* ADC-Takt = HCLK/4 = 20 MHz */

    ADC1->CR &= ~ADC_CR_DEEPPWD;                 /* Deep-Power-Down verlassen  */
    ADC1->CR |= ADC_CR_ADVREGEN;                 /* Spannungsregler ein        */
    HAL_Delay(1);

    ADC1->CR &= ~ADC_CR_ADCALDIF;                /* Kalibrierung single-ended  */
    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL) { }
    HAL_Delay(1);

    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    while ((ADC1->ISR & ADC_ISR_ADRDY) == 0U) { }

    ADC1->SMPR1 |= ADC_SMPR1_SMP9;               /* 640,5 Takte Abtastzeit     */
    ADC1->SMPR2 |= ADC_SMPR2_SMP10;
}

void RC_Battery_Task(void)
{
    static uint32_t last = 0;
    uint32_t now = HAL_GetTick();

    if ((now - last) < PERIOD_MS) return;
    last = now;

    uint32_t total = adc_read(ADC_CH_TOTAL) * VDDA_MV * 32U / (4095U * 10U);
    cell1_mv       = adc_read(ADC_CH_CELL1) * VDDA_MV * 2U / 4095U;
    cell2_mv       = (total > cell1_mv) ? (total - cell1_mv) : 0U;

    if (cell1_mv < CELL_MIN_MV || cell2_mv < CELL_MIN_MV) {
        if (low_count < LOW_COUNT_MAX) low_count++;
        if (low_count >= LOW_COUNT_MAX) critical = true;
    } else {
        low_count = 0;
    }
}

uint32_t RC_Battery_Cell1_mV(void)   { return cell1_mv; }
uint32_t RC_Battery_Cell2_mV(void)   { return cell2_mv; }
bool     RC_Battery_IsCritical(void) { return critical; }
