/*
 * lcd.c
 *
 * Created: 13/01/2026 9:12:42 am
 *  Author: Teacher
 */ 
#include "lcd.h"

/* ===== I2C LOW-LEVEL ===== */
void i2c_init() {
	PORTMUX.TWIROUTEA = PORTMUX_TWI0_DEFAULT_gc;
	
	PORTA.DIRCLR = PIN2_bm | PIN3_bm;
	PORTA.PIN2CTRL = PORT_PULLUPEN_bm;
	PORTA.PIN3CTRL = PORT_PULLUPEN_bm;
	
	TWI0.MBAUD = 230;  // 50kHz at 24MHz CPU
	TWI0.MCTRLA = TWI_ENABLE_bm;
	TWI0.MSTATUS = TWI_BUSSTATE_IDLE_gc;
}

uint8_t i2c_start(uint8_t addr) {
	TWI0.MADDR = (addr << 1) | 0;  // Write mode
	while (!(TWI0.MSTATUS & (TWI_WIF_bm | TWI_RXACK_bm)));
	return (TWI0.MSTATUS & TWI_RXACK_bm) == 0;
}

void i2c_send(uint8_t data) {
	TWI0.MDATA = data;
	while (!(TWI0.MSTATUS & TWI_WIF_bm));
}

void i2c_stop() {
	TWI0.MCTRLB = TWI_MCMD_STOP_gc;
}

/* ===== LCD LOW-LEVEL ===== */
void pcf8574_write(uint8_t data) {
	i2c_start(PCF8574_ADDR);
	i2c_send(data | LCD_BL);  // Always keep backlight on
	i2c_stop();
	_delay_us(100);
}

void lcd_send_nibble(uint8_t nibble, uint8_t mode) {
	uint8_t data = (nibble & 0xF0) | mode;
	
	// Enable pulse
	pcf8574_write(data | LCD_E);    // E = 1
	_delay_us(1);                   // >450ns pulse
	pcf8574_write(data & ~LCD_E);   // E = 0
	_delay_us(50);                  // >37us for commands
}

void lcd_send_byte(uint8_t byte, uint8_t mode) {
	lcd_send_nibble(byte, mode);
	lcd_send_nibble(byte << 4, mode);
}

void lcd_command(uint8_t cmd) {
	lcd_send_byte(cmd, 0);
	if (cmd == 0x01 || cmd == 0x02) {
		_delay_ms(2);  // Clear and home need longer delay
	}
}

void lcd_data(uint8_t data) {
	lcd_send_byte(data, LCD_RS);
}

void lcd_init() {
	_delay_ms(50);  // Wait for LCD power-up
	
	// Special 4-bit initialization sequence
	pcf8574_write(0x30 | LCD_BL);
	pcf8574_write(0x30 | LCD_BL | LCD_E);
	pcf8574_write(0x30 | LCD_BL);
	_delay_ms(5);
	
	pcf8574_write(0x30 | LCD_BL);
	pcf8574_write(0x30 | LCD_BL | LCD_E);
	pcf8574_write(0x30 | LCD_BL);
	_delay_us(150);
	
	pcf8574_write(0x30 | LCD_BL);
	pcf8574_write(0x30 | LCD_BL | LCD_E);
	pcf8574_write(0x30 | LCD_BL);
	_delay_us(150);
	
	// Switch to 4-bit mode
	pcf8574_write(0x20 | LCD_BL);
	pcf8574_write(0x20 | LCD_BL | LCD_E);
	pcf8574_write(0x20 | LCD_BL);
	_delay_ms(1);
	
	// Now we can use normal 4-bit commands
	lcd_command(0x28);  // 4-bit, 2 lines, 5x8 font
	_delay_ms(1);
	
	lcd_command(0x0C);  // Display on, cursor off, blink off
	_delay_ms(1);
	
	lcd_command(0x06);  // Entry mode: increment, no shift
	_delay_ms(1);
	
	lcd_command(0x01);  // Clear display
	_delay_ms(2);
}

/* ===== HIGH-LEVEL ===== */
void lcd_print(const char* str) {
	while (*str) {
		lcd_data(*str++);
	}
}

void lcd_gotoxy(uint8_t x, uint8_t y) {
	if(x < 1) x = 1;
	if(x > 20) x = 20;
	if(y < 1) y = 1;
	if(y > 4) y = 4;

	uint8_t addr = 0;
	switch(y) {
		case 1: addr = 0x00 + (x - 1); break;
		case 2: addr = 0x40 + (x - 1); break;
		case 3: addr = 0x14 + (x - 1); break;
		case 4: addr = 0x54 + (x - 1); break;
	}
	lcd_command(0x80 | addr);  // Set DDRAM address
}

void lcd_clear(){
	lcd_command(0x01);
}

void lcd_nextline(){
	lcd_command(0xC0);
}

