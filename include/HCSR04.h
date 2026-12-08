#ifndef HCSR04_H
#define HCSR04_H

#include <stdint.h>

#define HCSR04_BUSY 0U
#define HCSR04_VALID 1U
#define HCSR04_TIMEOUT 2U

void HCSR04_Init(void);
void HCSR04_Start(void);
uint8_t HCSR04_Poll(uint16_t *distance_x10);
void HCSR04_Cancel(void);
void HCSR04_Trigger(void);
void delay_us(uint32_t us); // Busy-wait using TIM7 (1 us per count)

#endif // HCSR04_H