/*
 * HCSR04.c
 *  Author: Rick Martin
 *  Date: 07/31/2026     
 *  This file contains the implementation for the HCSR04 ultrasonic sensor functions.
 */

 #include "HCSR04.h"
 #include "stm32f446xx.h"

#define ECHO_PIN        1 // HC-SR04 ECHO pin is connected to PG1
#define ECHO_PORT       GPIOG
#define TRIG_PIN        3 // HC-SR04 TRIG pin is connected to PE3
#define TRIG_PORT       GPIOE
#define TIM7_INPUT_HZ    90000000UL
#define TIM7_TICK_HZ     1000000UL

void delay_us(uint32_t us);

#define ECHO_TIMEOUT_US 30000U
static uint8_t echoState = 0U;
static uint16_t echoStart = 0U;

void HCSR04_Init(void) {
    // Enable clock for GPIOE and GPIOG
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOGEN;
    // Set TRIG_PIN as output (GPIOE pin 3)
    GPIOE->MODER &= ~(0x3 << (TRIG_PIN * 2)); // Clear mode bits
    GPIOE->MODER |=  (0x1 << (TRIG_PIN * 2)); // Set to output mode
    GPIOE->BSRR = (1U << (TRIG_PIN + 16));
    // Set ECHO_PIN as input (GPIOG pin 1)
    GPIOG->MODER &= ~(0x3 << (ECHO_PIN * 2)); // Clear mode bits
    GPIOG->MODER |=  (0x0 << (ECHO_PIN * 2)); // Set to input mode
    // Configure TIM7 as a 1MHz free running timer for microsecond timing.
    RCC->APB1ENR |= RCC_APB1ENR_TIM7EN;
    TIM7->PSC = (uint16_t)((TIM7_INPUT_HZ / TIM7_TICK_HZ) - 1U); // Set prescaler for 1MHz timer
    TIM7->ARR = 0xFFFF; // 16-bit max period for free running timing
    TIM7->EGR = TIM_EGR_UG; // Generate an update event to load the prescaler value
    TIM7->CR1 = TIM_CR1_CEN; // Enable TIM7
 }
 void HCSR04_Trigger(void) { // Send a 10us pulse to the TRIG_PIN
    GPIOE->BSRR = (1 << TRIG_PIN);         // Set TRIG_PIN high
    delay_us(12);                          // Wait at least 10 microseconds
    GPIOE->BSRR = (1 << (TRIG_PIN + 16));  // Set TRIG_PIN low
 }

 void delay_us(uint32_t us) { // Delay for a specified number of microseconds using TIM7
     uint16_t start = (uint16_t)TIM7->CNT; // Record the start time of the delay
     while ((uint16_t)(TIM7->CNT - start) < us) {// Wait until the specified number of microseconds has elapsed
     }
 }

void HCSR04_Cancel(void)
{
    echoState = 0U;
}

void HCSR04_Start(void)
{
    echoState = 3U;
    if (ECHO_PORT->IDR & (1U << ECHO_PIN)) {
        return;
    }
    HCSR04_Trigger();
    echoStart = (uint16_t)TIM7->CNT;
    echoState = 1U;
}

uint8_t HCSR04_Poll(uint16_t *distance_x10)
{
    uint16_t now = (uint16_t)TIM7->CNT;
    uint8_t high = (ECHO_PORT->IDR & (1U << ECHO_PIN)) != 0U;
    uint16_t elapsed = (uint16_t)(now - echoStart);

    if (echoState == 0U || echoState == 3U || elapsed >= ECHO_TIMEOUT_US) {
        echoState = 0U;
        return HCSR04_TIMEOUT;
    }
    if (echoState == 1U && high) {
        echoStart = now;
        echoState = 2U;
    }
    else if (echoState == 2U && !high) {
        echoState = 0U;
        if (elapsed < 116U || elapsed > 23324U) {
            return HCSR04_TIMEOUT;
        }
        *distance_x10 = (uint16_t)(((uint32_t)elapsed * 343U + 1000U) / 2000U);
        return HCSR04_VALID;
    }
    return HCSR04_BUSY;
}
