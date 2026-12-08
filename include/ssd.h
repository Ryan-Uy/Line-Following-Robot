#ifndef SSD_H
#define SSD_H

#include <stdint.h>
#include <stdbool.h>

#define SSD_SEG_A   (1U << 0)
#define SSD_SEG_B   (1U << 1)
#define SSD_SEG_C   (1U << 2)
#define SSD_SEG_D   (1U << 3)
#define SSD_SEG_E   (1U << 4)
#define SSD_SEG_F   (1U << 5)
#define SSD_SEG_G   (1U << 6)
#define SSD_SEG_DP  (1U << 7)

extern volatile uint8_t ssd_digits[4];

void SSD_Init(void);
void SSD_DisableAllDigits(void);
void SSD_SelectDigit(uint8_t digit_idx);
void SSD_SetSegmentsRaw(uint8_t segment_mask);
void SSD_SetValue(uint16_t hundredths);
void SSD_SetTenths(uint16_t tenths);
void SSD_SetInteger(uint16_t value);
void SSD_SetTemperature(int32_t centi);
void SSD_ShowDashes(void);
void SSD_ScanNext(void);

#endif