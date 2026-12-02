#ifndef LCD_H
#define LCD_H

#include "Std_Types.h"

/* HD44780 16x2 in 4-bit mode with R/W tied to GND. The pins come from the
 * board through Lcd_ConfigType; the driver itself knows no board. */
typedef struct {
    uint8 RsPort;
    uint8 RsPin;
    uint8 EnPort;
    uint8 EnPin;
    uint8 DataPort[4]; /* D4..D7 */
    uint8 DataPin[4];
} Lcd_ConfigType;

/* Millisecond wait used during Lcd_Init, e.g. a vTaskDelay wrapper. */
typedef void (*Lcd_DelayMsType)(uint32 Milliseconds);

/* Store the pin configuration (copied), configure the pins as push-pull
 * outputs and drive them low. Safe at boot. */
void Lcd_InitPins(const Lcd_ConfigType *Config);

/* HD44780 4-bit initialisation by instruction (datasheet figure 24). All
 * waits use DelayMs, so a task can block instead of spinning. Needs Dwt_Init
 * for the 1 us EN pulse and Lcd_InitPins. */
void Lcd_Init(Lcd_DelayMsType DelayMs);

/* One byte as two nibble strobes (about 4 us). These do NOT wait for the
 * controller: the caller must leave >= 50 us before the next byte (>= 2 ms
 * after a clear). The display task writes one byte per 1 ms tick. */
void Lcd_WriteCommand(uint8 Command);
void Lcd_WriteData(uint8 Data);

#endif
