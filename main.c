/*
 * MPPT 3.c
 *
 * Created: 20/02/2026 5:22:23 pm
 * Author : Teacher
 */ 

#define F_CPU 24000000UL

#include <avr/io.h>
#include <avr/cpufunc.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdlib.h>
#include <avr/interrupt.h>
#include "lcd.h"

/* ===== CONFIG ===== */
#define SMALL_STEP       5
#define DUTY_MIN         5
#define DUTY_MAX         500
#define PWM_TOP          800
#define POWER_DEADBAND   200
#define BAUD_RATE 9600UL
#define USART_BAUD_VALUE ((F_CPU * 64)/(16 * BAUD_RATE))

/* ADC thresholds (12-bit, 5V ref) */
#define BUS_MAX_ADC  426 * 3 // 1638
#define BUS_HARD_MAX_ADC 512 * 3 // 1700
#define BUS_SOFT_MAX_ADC 450 * 3// 1638
#define BUS_RESUME_ADC  375 * 3// 1499
#define PANEL_MIN_ADC    256 * 1.9//297
#define PANEL_TRIP       204 * 1.9//185
#define PV_VREF_MIN PANEL_MIN_ADC
#define PV_VREF_MAX 358 * 1.9 //580
#define current_c 0.00163
#define voltage_c 0.045//0.0621
#define MPPT_AVG 20
#define MPPT_LOAD 40


/* ================= GLOBALS ================= */
uint16_t v_adc, i_adc, bus_adc, mains_i_adc;
uint32_t power, prevPower = 0;

uint8_t mppt_counter, mppt_counter_flag = 0;
volatile uint8_t pi_ticks, pi_ticks_flag = 0;
volatile uint8_t lcd_flag = 0;
volatile uint16_t timer = 0;
//volatile uint8_t clock = 0;

uint16_t duty = 0;
uint16_t v_ref = 0;
uint8_t dirr = 0;
uint8_t counter = 0;
uint8_t freeze_mppt = 0;

uint16_t capture = 0;
uint8_t start = 0;

uint16_t solar_I = 0;
uint16_t mains = 0;


/* ===== PI CONTROL ===== */
#define KP  1 // proportional gain
#define KI  1 // integral gain
#define KP_bus 10
#define I_LIMIT 5000 // anti-windup

int32_t pi_i = 0;
int32_t pi_bus = 0;

volatile uint8_t send_store, tx_add, rx_state, rx_cmd, rx_data = 0;

uint8_t buffer3[90];


char buffer[8];
char buffer2[20];

typedef enum {
	MPPT_OFF,
	MPPT_SOFT,
	MPPT_RUN,
} mppt_state_t;

mppt_state_t mppt_state = MPPT_OFF;

typedef enum {
	LCD_NOR,
	LCD_OVP,
	} lcd_mode;
	
lcd_mode lcd_status = LCD_NOR;

typedef struct {
	int32_t integral;  
	uint8_t kp;        
	uint8_t ki;
} pid_context_t;


pid_context_t panel_pid = {0, KP, KI};
pid_context_t bus_pid = {0, KP, KI};

/* ================= CLOCK ================= */
static void clock_init(void)
{
	CCP = CCP_IOREG_gc;
	CLKCTRL.OSCHFCTRLA = CLKCTRL_FRQSEL_24M_gc;
}

/* ================= ADC ================= */
static void adc_init(void)
{/* Select 5V internal reference for ADC0 */
	VREF.ADC0REF = VREF_REFSEL_VDD_gc;
	_delay_ms(1);
	ADC0.CTRLC = ADC_PRESC_DIV16_gc;
	//ADC0.CTRLB = ADC_SAMPNUM_ACC4_gc;
	ADC0.CTRLA = ADC_RESSEL_12BIT_gc | ADC_ENABLE_bm;
}

static uint16_t adc_read(uint8_t ch)
{
	ADC0.MUXPOS = ch;
	ADC0.COMMAND = ADC_STCONV_bm;
	while (!(ADC0.INTFLAGS & ADC_RESRDY_bm));
	ADC0.INTFLAGS = ADC_RESRDY_bm;
	return ADC0.RES;
}

/* ================= PWM (TCA0) ================= */
static void pwm_init(void)
{
	PORTMUX.TCAROUTEA = PORTMUX_TCA0_PORTB_gc;
	PORTB.DIRSET = PIN0_bm;  // PA0 = WO0
	PORTB.PIN0CTRL = PORT_INVEN_bm;

	TCA0.SINGLE.PER = PWM_TOP;
	TCA0.SINGLE.CMP0 = duty;

	TCA0.SINGLE.CTRLB =
	TCA_SINGLE_WGMODE_SINGLESLOPE_gc |
	TCA_SINGLE_CMP0EN_bm;

	TCA0.SINGLE.CTRLA =
	TCA_SINGLE_CLKSEL_DIV1_gc |
	TCA_SINGLE_ENABLE_bm;
}

void uart_init()
{
	PORTF.DIRSET = PIN4_bm;
	PORTF.DIRCLR = PIN5_bm;
	USART2.BAUD = USART_BAUD_VALUE;
	USART2.CTRLB = USART_TXEN_bm | USART_RXEN_bm;
	USART2.CTRLC = USART_CHSIZE_8BIT_gc;
	PORTMUX.USARTROUTEA = PORTMUX_USART2_ALT1_gc; 
	USART1.CTRLA |= USART_RXCIE_bm;
}

/*--------------duty-cycle------------------*/
void update_duty(uint16_t x)
{
	duty = x;
	TCA0_SINGLE_CMP0 = duty;
}

void PID(uint16_t Vr, uint16_t Vd,  pid_context_t *mode){
	int16_t error = (int16_t)Vd - (int16_t)Vr;
	mode-> integral += error;

	/* Anti-windup: Keep this tight so it can react quickly */
	if (mode-> integral > I_LIMIT)  mode-> integral = I_LIMIT;
	if (mode-> integral < -I_LIMIT) mode-> integral = -I_LIMIT;

	int32_t new_duty = ((int32_t)mode-> kp * error) + ((int32_t)(mode-> ki * mode-> integral) >> 7);
	//int32_t new_duty = (int32_t)out;

	if (new_duty > DUTY_MAX) new_duty = DUTY_MAX;
	if (new_duty < DUTY_MIN) new_duty = DUTY_MIN;
	
	update_duty((uint16_t)new_duty);
}

/* ================= TIMER (1 ms) ================= */
static void timer_init(void)
{
	TCB0.CCMP = 12000;   // 0.5 ms @ 24MHz
	TCB0.CTRLA = TCB_CLKSEL_DIV1_gc | TCB_ENABLE_bm;
	TCB0.INTCTRL = TCB_CAPT_bm;
}

ISR(TCB0_INT_vect)
{
	//pi_ticks++;
	static uint16_t lcd_tick = 0;

	if (++lcd_tick >= 2000) {
		lcd_tick = 0;
		lcd_flag = 1;
	}
	
	if (++pi_ticks >= 5) {
		pi_ticks = 0;
		pi_ticks_flag = 1;
	}
	TCB0.INTFLAGS = TCB_CAPT_bm;
}

ISR(USART1_DRE_vect) {
	if (send_store != tx_add) {
		uint8_t data = buffer[tx_add++];
		USART1.TXDATAL = data;
		} else {
		USART1.CTRLA &= ~USART_DREIE_bm;
		send_store = 0;
		tx_add = 0;
	}
}

void process_command(uint8_t cmd, uint8_t value)
{
	switch (cmd)
	{
		case 0x02:  
		break;

		case 0x03:   
		break;

		case 0x04:  
		break;
	}
}

ISR(USART1_RXC_vect)
{
	uint8_t b = USART1.RXDATAL;

	switch (rx_state)
	{
		case 0: // wait for %
		if (b == '%')
		rx_state = 1;
		break;

		case 1: // packet type
		if (b == 'C')
		rx_state = 2;
		else
		rx_state = 0;
		break;

		case 2: // command
		rx_cmd = b;
		rx_state = 3;
		break;

		case 3: // data
		rx_data = b;
		rx_state = 4;
		break;

		case 4: // CRC (ignored for now)
		rx_state = 0;

		process_command(rx_cmd, rx_data);
		break;
	}
}

void uart_tx_char(char c)
{
	while (!(USART2.STATUS & USART_DREIF_bm));
	USART2.TXDATAL = c;
}

void uart_tx_string(const char *s)
{
	while (*s)
	{
		uart_tx_char(*s++);
	}
}

static void softstart_run(void)
{
	duty++;
	update_duty(duty);
	if (duty >= DUTY_MIN) {
		v_ref       = v_adc;    /* anchor to present voltage         */
		prevPower   = power;    /* initialize for next MPPT cycle    */
		mppt_state  = MPPT_RUN;        /* hand off to closed-loop PI        */
		start = 0;
	}
}

void bus_voltage_clamp(void)
{
	if (freeze_mppt && (bus_adc < BUS_RESUME_ADC || capture - v_adc > 10)) {
		freeze_mppt = 0;
		mppt_state = MPPT_RUN;
		prevPower = power;
		//panel_pid.integral = (int32_t)duty << 7;
		bus_pid.integral = 0;
		
	}
	
	if (bus_adc >= BUS_HARD_MAX_ADC)
	{
		lcd_status = LCD_OVP;
		mppt_state = MPPT_OFF;
		panel_pid.integral = 0;                   // RESET integrator
		dirr = 1;
		freeze_mppt = 1;
		update_duty(0);
		return;
		/*mppt_state = MPPT_OFF;  
		update_duty(0);*/
	}
	
	else if (bus_adc >= BUS_SOFT_MAX_ADC)
	{
		v_ref -= 2;
		/*if (bus_adc > BUS_SOFT_MAX_ADC + 10)
		{
			v_ref += 2;
		}
		
		else v_ref += 1; */
		    capture = v_adc;
			/*int16_t bus_error = BUS_SOFT_MAX_ADC - bus_adc;
			int16_t step = bus_error * KP_bus;   // gentle correction*/

			/*if(step < 0) v_ref = PV_VREF_MAX;
			if (v_ref > PV_VREF_MAX) v_ref = PV_VREF_MAX;
			if (v_ref < PV_VREF_MIN) v_ref = PV_VREF_MIN;*/
			//pi_i = 0; // bleed integrator
			//bus_pid.integral = (int32_t)duty << 7;
			panel_pid.integral = 0; 
			freeze_mppt = 1;
		
	}
	
}

/* ================= MPPT ================= */

void MPPT_PO(void)
{
	
	/*int32_t dp = power - prevPower;
	if (dp < -POWER_DEADBAND) {
		dirr = -dirr;
	}*/

	if(power < prevPower) dirr ^= 1;
	if(!dirr) v_ref -= SMALL_STEP; else v_ref += SMALL_STEP;

	if (v_ref > PV_VREF_MAX) v_ref = PV_VREF_MAX;
	if (v_ref < PV_VREF_MIN) v_ref = PV_VREF_MIN;

	prevPower = power;
	power = 0;
}


float convert (uint16_t voltage, uint16_t current){
	float voltage_convert = voltage * voltage_c;
	float current_convert = current * current_c;
	return current_convert*voltage_convert;
}

void uart_tx_byte(uint8_t b)
{
	if (send_store < sizeof(buffer))
	{
		buffer3[send_store++] = b;
	}
	
}

void uart_tx_u32(uint32_t value) {
	for (uint8_t i = 0; i < 4; i++) {
		// Shift right by 0, 8, 16, 24 bits and mask
		uart_tx_byte((value >> (i * 8)) & 0xFF);
	}
}

void uart_tx_u16(uint16_t value) {
	uart_tx_byte(value & 0xFF);
	uart_tx_byte((value >> 8) & 0xFF);
}

void uart_start()
{
	USART1.CTRLA |= USART_DREIE_bm;
}

/* ================= MAIN ================= */
int main(void)
{
	clock_init();
	adc_init();
	pwm_init();
	timer_init();
	uart_init();

	i2c_init();
	lcd_init();

	sei();
	
	uint32_t solar_I_Cab = 0;
	uint32_t mains_Cab = 0;
	for (uint8_t i = 0; i < 32; i++)
	{
		solar_I_Cab += adc_read(ADC_MUXPOS_AIN1_gc);
		mains_Cab += adc_read(ADC_MUXPOS_AIN5_gc);
		_delay_us(5);
	}
	
	solar_I = (uint16_t)(solar_I_Cab >> 5);
	mains = (uint16_t)(mains_Cab >> 5);

	while (1)
	{
		/* ADC */
		v_adc   = adc_read(ADC_MUXPOS_AIN0_gc);
		int16_t i_adc_raw   = (int16_t) adc_read(ADC_MUXPOS_AIN1_gc) - (int16_t)solar_I;
		i_adc = (i_adc_raw < 0) ? 0: (uint16_t)i_adc_raw;
		bus_adc = adc_read(ADC_MUXPOS_AIN4_gc);
		int16_t mains_i_adc_raw = (int16_t)adc_read(ADC_MUXPOS_AIN5_gc) - (int16_t)mains;
		mains_i_adc = (mains_i_adc_raw < 0) ? 0: (uint16_t)mains_i_adc_raw;

		
		//bus_voltage_clamp();
		
		if (v_adc < PANEL_TRIP) {
			update_duty(0);
			prevPower = 0;
			dirr = 0;
			pi_i = 0;
			mppt_state = MPPT_OFF;
			pi_ticks = pi_ticks_flag = 0;
			mppt_counter = mppt_counter_flag = 0;
			panel_pid.integral = 0;
			bus_pid.integral = 0;
			
		}
		
		
		if (pi_ticks_flag)
		{
			pi_ticks_flag = 0;
			bus_voltage_clamp();
			switch (mppt_state){
				case MPPT_OFF:
					if (v_adc > PANEL_MIN_ADC) {
						update_duty(0);
						mppt_state = MPPT_SOFT;
					}
					break;
			
				case MPPT_SOFT:	
					start++;
				    if (start >= 128)
				    {
						softstart_run();
						start = 0;
				    }
					break;
				
				case MPPT_RUN:
					
					if (lcd_status == LCD_OVP) // in case of overvoltage protection.
					{
					lcd_status = LCD_NOR;
					}
					
					if(!freeze_mppt && mppt_counter) mppt_counter--;
					
					if (freeze_mppt)
					{
						PID(bus_adc, BUS_SOFT_MAX_ADC, &bus_pid);
					}
					else 
					{
						if (mppt_counter < MPPT_AVG)
						{
							power += v_adc * i_adc;
						}
						if(!mppt_counter)
						{
							MPPT_PO();
							mppt_counter = MPPT_LOAD;
						}
						PID(v_ref,v_adc, &panel_pid);
					}
					
								
				}
				
		  }
			
		
		
		/* LCD */
		if (lcd_flag) {
			lcd_flag = 0;
			
			uint32_t p = 0;
			uart_tx_byte('%');
			uart_tx_byte('S');
			uart_tx_u32(p);
			uart_tx_u16(v_adc);
			uart_tx_u16(i_adc);
			lcd_clear();
			
			switch(lcd_status){
				case LCD_NOR:
				lcd_gotoxy(1,1);
				lcd_print("P1:");
				if (1)
				{
					dtostrf(convert(v_adc,i_adc), 3, 2, buffer);
					lcd_print(buffer);
					lcd_gotoxy(10,1);
					lcd_print("C1:");
					dtostrf(i_adc * current_c, 3, 2, buffer);
					lcd_print(buffer);
				}
				else {
					lcd_print("OFF");
				}

				lcd_gotoxy(1,2);
				lcd_print("V1:");
				dtostrf(v_adc * voltage_c, 3, 2, buffer); //0.0605
				lcd_print(buffer);
				lcd_gotoxy(1,3);
				lcd_print("BUS:");
				dtostrf(bus_adc * voltage_c, 3, 2, buffer); //0.0605
				lcd_print(buffer);
				break;
				
				case LCD_OVP:
				lcd_gotoxy(1,1);
				lcd_print("OV Protection");
				break;
			}
		}
	}
}