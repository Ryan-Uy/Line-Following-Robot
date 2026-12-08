#ifndef OLED_H
#define OLED_H

#include <stdint.h>
#include <stddef.h> //for size_t definition
void OLED_Init(void); //initialize the OLED display
void OLED_Clear(void); //clear the OLED display
void OLED_WriteCmd(uint8_t cmd); //write a command to the OLED display
void OLED_WriteData(const uint8_t *buf, size_t len); //write a buffer of data to the OLED display
void OLED_Print(uint8_t page, uint8_t col, const char *s); //print a string to the display at the specified page and column
#endif