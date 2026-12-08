
#include "adc.h"
#include "stm32f4xx.h"

void ADC_Init(void)
{
    //PC2 analog mode
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    GPIOC->MODER |= (0x3U << (2 * 2));

    //ADC3 clock
    RCC->APB2ENR |= RCC_APB2ENR_ADC3EN;
    (void)RCC->APB2ENR;

    ADC->CCR = (ADC->CCR & ~(0x3U << 16)) | (0x1U << 16); //PCLK2 divided by 4

    ADC3->CR1   = 0;               
    ADC3->CR2   = 0;     
    ADC3->SMPR1 = (0x7U << (3 * (12 - 10))); //channel 12
    ADC3->SQR1  = 0; 
    ADC3->SQR3  = 12; 

    ADC3->CR2  |= ADC_CR2_ADON; //turn on

    for (volatile uint32_t i = 0; i < 100; i++) { } //a little delay
}

static uint16_t ADC_ReadOnce(void)
{
    ADC3->CR2 |= ADC_CR2_SWSTART; //start conversion
    while (!(ADC3->SR & ADC_SR_EOC)) { } //wait for end of conversion
    return (uint16_t)ADC3->DR; 
}

uint16_t ADC_ReadAveraged(void)
{
    uint32_t sum = 0;

    for (uint8_t i = 0; i < 8; i++) {
        sum += ADC_ReadOnce();
    }
    return (uint16_t)(sum >> 3); //divide by 8 with a shift (2^3=8)
}
