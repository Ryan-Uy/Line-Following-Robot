#include "RadarServo.h"
#include "stm32f4xx.h"

void RadarServo_Init(void)
{
    //enable GPIOC and TIM3 clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    //TIM3 50 Hz PWM, 1 us per count
    TIM3->CR1 = TIM_CR1_ARPE;
    TIM3->CCER = 0;
    TIM3->PSC = 89;
    TIM3->ARR = 19999;
    TIM3->CCR1 = RADAR_CENTER_US;
    TIM3->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0;

    //PC6 TIM3_CH1, AF2
    GPIOC->AFR[0] &= ~(0xFU << (6 * 4));
    GPIOC->AFR[0] |= (0x2U << (6 * 4));
    GPIOC->OTYPER &= ~(1U << 6);
    GPIOC->PUPDR &= ~(0x3U << (6 * 2));

    TIM3->CCER = TIM_CCER_CC1E;
    TIM3->CR1 |= TIM_CR1_CEN;

    GPIOC->MODER &= ~(0x3U << (6 * 2));
    GPIOC->MODER |= (0x2U << (6 * 2));
}

void RadarServo_SetPulse(uint16_t pulse_us)
{
    if (pulse_us < RADAR_MIN_US) {
        pulse_us = RADAR_MIN_US;
    }
    else if (pulse_us > RADAR_MAX_US) {
        pulse_us = RADAR_MAX_US;
    }
    TIM3->CCR1 = pulse_us;
}
