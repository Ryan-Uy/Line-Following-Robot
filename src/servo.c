#include "servo.h"
#include "stm32f4xx.h"

static uint16_t Servo_ClampPulse(uint16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_US) {
        return SERVO_MIN_US;
    }
    if (pulse_us > SERVO_MAX_US) {
        return SERVO_MAX_US;
    }
    return pulse_us;
}

void Servo_Init(void)
{
    //enable GPIOD and TIM4 clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    //TIM4 50 Hz PWM, 1 us per count
    TIM4->CR1 = TIM_CR1_ARPE;
    TIM4->CCER = 0;
    TIM4->PSC = 89;
    TIM4->ARR = 19999;
    TIM4->CCR1 = SERVO_STOP_US; //left servo stopped
    TIM4->CCR3 = SERVO_STOP_US; //right servo stopped

    TIM4->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE; //CH1 PWM mode 1
    TIM4->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE; //CH3 PWM mode 1
    TIM4->EGR = TIM_EGR_UG; //load prescaler and stopped pulse widths
    TIM4->SR = 0;

    //PD12 TIM4_CH1 and PD14 TIM4_CH3, AF2
    GPIOD->AFR[1] &= ~((0xFU << ((12 - 8) * 4)) | (0xFU << ((14 - 8) * 4)));
    GPIOD->AFR[1] |=  ((0x2U << ((12 - 8) * 4)) | (0x2U << ((14 - 8) * 4)));

    TIM4->CCER = TIM_CCER_CC1E | TIM_CCER_CC3E;
    TIM4->CR1 |= TIM_CR1_CEN;

    //connect pins only after both PWM channels are set to stop
    GPIOD->MODER &= ~((0x3U << (12 * 2)) | (0x3U << (14 * 2)));
    GPIOD->MODER |=  ((0x2U << (12 * 2)) | (0x2U << (14 * 2)));
}

void Servo_SetLeftPulse(uint16_t pulse_us)
{
    TIM4->CCR1 = Servo_ClampPulse(pulse_us);
}

void Servo_SetRightPulse(uint16_t pulse_us)
{
    TIM4->CCR3 = Servo_ClampPulse(pulse_us);
}

void Servo_Stop(void)
{
    Servo_SetLeftPulse(SERVO_STOP_US);
    Servo_SetRightPulse(SERVO_STOP_US);
}

uint16_t Servo_GetLeftPulse(void)
{
    return (uint16_t)TIM4->CCR1;
}

uint16_t Servo_GetRightPulse(void)
{
    return (uint16_t)TIM4->CCR3;
}