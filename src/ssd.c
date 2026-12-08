// src/ssd.c

#include "ssd.h"
#include "stm32f4xx.h"

volatile uint8_t ssd_digits[4] = {0x00, 0x00, 0x00, 0x00};
static uint8_t scan_index = 0;

static const uint8_t SEGMENT_LUT[10] = {
    0x3F, /* 0 */
    0x06, /* 1 */
    0x5B, /* 2 */
    0x4F, /* 3 */
    0x66, /* 4 */
    0x6D, /* 5 */
    0x7D, /* 6 */
    0x07, /* 7 */
    0x7F, /* 8 */
    0x6F  /* 9 */
};

#define SSD_CHAR_L   (SSD_SEG_D | SSD_SEG_E | SSD_SEG_F)
#define SSD_CHAR_o   (SSD_SEG_C | SSD_SEG_D | SSD_SEG_E | SSD_SEG_G)
#define SSD_CHAR_H   (SSD_SEG_B | SSD_SEG_C | SSD_SEG_E | SSD_SEG_F | SSD_SEG_G)
#define SSD_CHAR_I   (SSD_SEG_E | SSD_SEG_F)
#define SSD_CHAR_DASH SSD_SEG_G

static void ssd_store(uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ssd_digits[0] = d0;
    ssd_digits[1] = d1;
    ssd_digits[2] = d2;
    ssd_digits[3] = d3;
    __set_PRIMASK(primask);
}

void SSD_Init(void)
{
    //enable clocks
    RCC->AHB1ENR |= (RCC_AHB1ENR_GPIOBEN |
                     RCC_AHB1ENR_GPIOEEN |
                     RCC_AHB1ENR_GPIOFEN |
                     RCC_AHB1ENR_GPIOGEN);

    //segment outputs: PB4 (G), PE8 (E), PF12 (B), PF13 (C), PF14 (DP), PF15 (F), PG9 (A), PG14 (D)
    GPIOB->MODER &= ~(0x3U << (4 * 2));
    GPIOB->MODER |=  (0x1U << (4 * 2));

    GPIOE->MODER &= ~(0x3U << (8 * 2));
    GPIOE->MODER |=  (0x1U << (8 * 2));

    GPIOF->MODER &= ~((0x3U << (12 * 2)) |
                      (0x3U << (13 * 2)) |
                      (0x3U << (14 * 2)) |
                      (0x3U << (15 * 2)));
    GPIOF->MODER |=  ((0x1U << (12 * 2)) |
                      (0x1U << (13 * 2)) |
                      (0x1U << (14 * 2)) |
                      (0x1U << (15 * 2)));

    GPIOG->MODER &= ~((0x3U << (9 * 2)) |
                      (0x3U << (14 * 2)));
    GPIOG->MODER |=  ((0x1U << (9 * 2)) |
                      (0x1U << (14 * 2)));

    //common anode digit select outputs: PB3 (CA4), PB5 (CA3), PE7 (CA2), PE10 (CA1)
    GPIOB->MODER &= ~((0x3U << (3 * 2)) |
                      (0x3U << (5 * 2)));
    GPIOB->MODER |=  ((0x1U << (3 * 2)) |
                      (0x1U << (5 * 2)));

    GPIOE->MODER &= ~((0x3U << (7 * 2)) |
                      (0x3U << (10 * 2)));
    GPIOE->MODER |=  ((0x1U << (7 * 2)) |
                      (0x1U << (10 * 2)));

    SSD_DisableAllDigits();
    SSD_SetSegmentsRaw(0x00);
}

void SSD_DisableAllDigits(void)
{
    GPIOE->BSRR = (1U << 10) | (1U << 7);
    GPIOB->BSRR = (1U << 5)  | (1U << 3);
}

void SSD_SelectDigit(uint8_t digit_idx)
{
    SSD_DisableAllDigits();
    switch (digit_idx) {
        case 0:
            GPIOE->BSRR = (1U << (10 + 16));
            break;
        case 1:
            GPIOE->BSRR = (1U << (7 + 16));
            break;
        case 2:
            GPIOB->BSRR = (1U << (5 + 16));
            break;
        case 3:
            GPIOB->BSRR = (1U << (3 + 16));
            break;
        default:
            break;
    }
}

void SSD_SetSegmentsRaw(uint8_t segment_mask)
{
    //? and : is shorthand for if-else statement
    GPIOG->BSRR = (segment_mask & SSD_SEG_A)  ? (1U << (9 + 16))  : (1U << 9);
    GPIOF->BSRR = (segment_mask & SSD_SEG_B)  ? (1U << (12 + 16)) : (1U << 12);
    GPIOF->BSRR = (segment_mask & SSD_SEG_C)  ? (1U << (13 + 16)) : (1U << 13);
    GPIOG->BSRR = (segment_mask & SSD_SEG_D)  ? (1U << (14 + 16)) : (1U << 14);
    GPIOE->BSRR = (segment_mask & SSD_SEG_E)  ? (1U << (8 + 16))  : (1U << 8);
    GPIOF->BSRR = (segment_mask & SSD_SEG_F)  ? (1U << (15 + 16)) : (1U << 15);
    GPIOB->BSRR = (segment_mask & SSD_SEG_G)  ? (1U << (4 + 16))  : (1U << 4);
    GPIOF->BSRR = (segment_mask & SSD_SEG_DP) ? (1U << (14 + 16)) : (1U << 14);
}

void SSD_SetValue(uint16_t hundredths)
{
    if (hundredths > 9999) {
        hundredths = 9999;
    }

    uint8_t d0 = (hundredths / 1000) % 10;
    uint8_t d1 = (hundredths / 100)  % 10;
    uint8_t d2 = (hundredths / 10)   % 10;
    uint8_t d3 = hundredths % 10;

    //leading zero blanking when the value is below 10.00
    ssd_store((hundredths < 1000) ? 0x00 : SEGMENT_LUT[d0],
              SEGMENT_LUT[d1] | SSD_SEG_DP,
              SEGMENT_LUT[d2],
              SEGMENT_LUT[d3]);
}

void SSD_SetTenths(uint16_t tenths)
{
    if (tenths > 9999) {
        tenths = 9999;
    }

    uint8_t d0 = (tenths / 1000) % 10;
    uint8_t d1 = (tenths / 100)  % 10;
    uint8_t d2 = (tenths / 10)   % 10;
    uint8_t d3 = tenths % 10;

    ssd_store(SEGMENT_LUT[d0],
              SEGMENT_LUT[d1],
              SEGMENT_LUT[d2] | SSD_SEG_DP,
              SEGMENT_LUT[d3]);
}

void SSD_SetInteger(uint16_t value)
{
    if (value > 9999) {
        value = 9999;
    }

    uint8_t d0 = (value / 1000) % 10;
    uint8_t d1 = (value / 100)  % 10;
    uint8_t d2 = (value / 10)   % 10;
    uint8_t d3 = value % 10;

    //right aligned, no decimal point, leading zeros blanked (0 still shows a single 0)
    ssd_store((value >= 1000) ? SEGMENT_LUT[d0] : 0x00,
              (value >= 100)  ? SEGMENT_LUT[d1] : 0x00,
              (value >= 10)   ? SEGMENT_LUT[d2] : 0x00,
              SEGMENT_LUT[d3]);
}

void SSD_SetTemperature(int32_t centi)
{
    if ((centi >= 0) && (centi <= 9999)) {
        SSD_SetValue((uint16_t)centi);
    } else if ((centi < 0) && (centi >= -999)) {
        uint16_t m = (uint16_t)(-centi);
        ssd_store(SSD_SEG_G,
                  SEGMENT_LUT[(m / 100) % 10] | SSD_SEG_DP,
                  SEGMENT_LUT[(m / 10) % 10],
                  SEGMENT_LUT[m % 10]);
    } else if (centi > 9999) {
        int32_t tenths = (centi + 5) / 10;
        if (tenths > 9999) {
            ssd_store(0x00, SSD_CHAR_H, SSD_CHAR_I, 0x00);
        } else {
            ssd_store(SEGMENT_LUT[(tenths / 1000) % 10],
                      SEGMENT_LUT[(tenths / 100) % 10],
                      SEGMENT_LUT[(tenths / 10) % 10] | SSD_SEG_DP,
                      SEGMENT_LUT[tenths % 10]);
        }
    } else {
        ssd_store(0x00, 0x00, SSD_CHAR_L, SSD_CHAR_o);
    }
}

void SSD_ShowDashes(void)
{
    ssd_store(SSD_CHAR_DASH, SSD_CHAR_DASH, SSD_CHAR_DASH, SSD_CHAR_DASH);
}

void SSD_ScanNext(void)
{
    SSD_DisableAllDigits();
    scan_index = (scan_index + 1) & 0x03;
    SSD_SetSegmentsRaw(ssd_digits[scan_index]);
    SSD_SelectDigit(scan_index);
}