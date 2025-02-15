#pragma once

void LCD_init(uint8_t addr, uint8_t dataPin, uint8_t clockPin, uint8_t cols, uint8_t rows,i2c_master_bus_handle_t bus_handle);
void LCD_setCursor(uint8_t col, uint8_t row);
void LCD_home(void);
void LCD_clearScreen(void);
void LCD_writeChar(char c);
void LCD_writeStr(char* str); 
void LCD_createCustomChar(uint8_t num, const uint8_t *data);
void LCD_writeCustomChar(uint8_t num);
void LCD_writeInt(int num);
void LCD_backlightOn(void);
void LCD_backlightOff(void);
void LCD_toggleBacklight(void);