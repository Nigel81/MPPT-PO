/*
 * lcd.h
 *
 * Created: 13/01/2026 9:12:01 am
 *  Author: Teacher
 */ 


#ifndef LCD_H_
#define LCD_H_
#define F_CPU 24000000UL

#include <avr/io.h>
//#include <avr/cpufunc.h>
#include <util/delay.h>
#include <avr/pgmspace.h>

/* ===== LCD CONFIG ===== */
// Try both addresses - most common are 0x27 and 0x3F
#define PCF8574_ADDR 0x27  // Try 0x3F if this doesn't work
#define LCD_BACKLIGHT 0x08

/* Control bits for PCF8574 */
#define LCD_RS  0x01
#define LCD_RW  0x02
#define LCD_E   0x04
#define LCD_BL  0x08

/* TWI helper macros */
#define TWI_ACKED    (!(TWI_RXACK_bm & TWI0.MSTATUS))
#define TWI_WIF      (TWI_WIF_bm & TWI0.MSTATUS)


void i2c_init();
uint8_t i2c_start(uint8_t);
void i2c_send(uint8_t );
void i2c_stop();
void pcf8574_write(uint8_t );
void lcd_send_nibble(uint8_t , uint8_t);
void lcd_send_byte(uint8_t, uint8_t);
void lcd_command(uint8_t);
void lcd_data(uint8_t );
void lcd_init();
void lcd_print(const char* );
void lcd_gotoxy(uint8_t, uint8_t);
void lcd_clear();
void lcd_nextline();

#endif /* LCD_H_ */