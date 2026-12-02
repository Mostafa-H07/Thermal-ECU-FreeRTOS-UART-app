#ifndef PANDA_BOARD_H
#define PANDA_BOARD_H

#include "Gpio.h"
#include "Lcd.h"

/* Panda Rev1 manual p. 15 schematic and PCB labels; the p. 16 prose
 * contradicts these. Carrier LEDs are active high. Ports and pin numbers
 * follow the custom Gpio driver API. */
#define PANDA_RED1_PORT GPIO_A
#define PANDA_RED1_PIN  2U
#define PANDA_RED2_PORT GPIO_A
#define PANDA_RED2_PIN  1U
#define PANDA_GREEN_PORT GPIO_C
#define PANDA_GREEN_PIN  15U
#define PANDA_BLUE_PORT GPIO_C
#define PANDA_BLUE_PIN  14U
#define PANDA_YELLOW_PORT GPIO_C
#define PANDA_YELLOW_PIN  13U

#define PANDA_BUZZER_PORT GPIO_B
#define PANDA_BUZZER_PIN  4U
#define PANDA_RELAY1_PORT GPIO_B
#define PANDA_RELAY1_PIN  5U
#define PANDA_RELAY2_PORT GPIO_A
#define PANDA_RELAY2_PIN  3U

/* PA9/PA10 route USART1 to the CH340 through the TX/RX DIP switches. */
#define PANDA_UART_TX_PIN 9U
#define PANDA_UART_RX_PIN 10U

/* ---- Thermal ECU pin roles ---- */

/* Analog DIP on: PA0 = 10 k multi-turn pot, ADC1 channel 0. */
#define PANDA_POT_PORT        GPIO_A
#define PANDA_POT_PIN         0U
#define PANDA_POT_ADC_CHANNEL 0U

/* Cooling-demand PWM LED: Red2 = PA1 = TIM2_CH2 (no remap). */
#define PANDA_PWM_LED_PORT PANDA_RED2_PORT
#define PANDA_PWM_LED_PIN  PANDA_RED2_PIN

/* Fault LED: Red1 = PA2, plain GPIO. */
#define PANDA_FAULT_LED_PORT PANDA_RED1_PORT
#define PANDA_FAULT_LED_PIN  PANDA_RED1_PIN

/* HD44780 16x2 LCD, 4-bit, R/W tied to GND. Shares pins with the 7-segment
 * display: its DIP switches must be off. */
#define PANDA_LCD_RS_PORT GPIO_A
#define PANDA_LCD_RS_PIN  11U
#define PANDA_LCD_EN_PORT GPIO_A
#define PANDA_LCD_EN_PIN  8U
#define PANDA_LCD_D4_PORT GPIO_B
#define PANDA_LCD_D4_PIN  15U
#define PANDA_LCD_D5_PORT GPIO_B
#define PANDA_LCD_D5_PIN  14U
#define PANDA_LCD_D6_PORT GPIO_B
#define PANDA_LCD_D6_PIN  13U
#define PANDA_LCD_D7_PORT GPIO_B
#define PANDA_LCD_D7_PIN  12U

/* The pins above in the form the Lcd driver takes (Lcd_InitPins). */
extern const Lcd_ConfigType Panda_LcdConfig;

/* Urgent GPIO-header event: PB0 (keypad SW4 in direct mode, or a jumper from
 * header B0 to GND), input pull-up, EXTI0 falling edge. */
#define PANDA_URGENT_PORT     GPIO_B
#define PANDA_URGENT_PIN      0U
#define PANDA_URGENT_EXTI     0U

/* Scope/logic-analyzer probes on the OLED I2C pins (OLED DIP off).
 * PB6 toggles at each control release; PB7 goes high when the alarm outputs
 * are commanded. PB3/PA15 stay JTAG and PA12 has the USB pull-up. */
#define PANDA_PROBE_CTRL_PORT  GPIO_B
#define PANDA_PROBE_CTRL_PIN   6U
#define PANDA_PROBE_ALARM_PORT GPIO_B
#define PANDA_PROBE_ALARM_PIN  7U

/* Enable the required clocks, release PB4 from NJTRST and hold the buzzer low.
 * SWD remains available on PA13/PA14. Call once during startup. */
void Panda_DisableBuzzer(void);

/* Configure every Thermal ECU output push-pull and drive it low (relays,
 * fault and PWM LEDs, probes), PA0 as analog input and PB0 as pulled-up
 * input. Call after Panda_DisableBuzzer. */
void Panda_InitThermalIo(void);

#endif
