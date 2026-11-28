#ifndef LCD_H
#define LCD_H

#include "Std_Types.h"

/* Millisecond wait used during Lcd_Init, e.g. a vTaskDelay wrapper. */
typedef void (*Lcd_DelayMsType)(uint32 Milliseconds);

/* Configure RS/EN/D4..D7 as push-pull outputs driven low. Safe at boot. */
void Lcd_InitPins(void);

/* HD44780 4-bit initialisation by instruction (datasheet figure 24). Needs
 * Dwt_Init for the short waits; the long waits use DelayMs so a task can
 * block instead of spinning. Lcd_InitPins must have run. */
void Lcd_Init(Lcd_DelayMsType DelayMs);

/* Byte writes: two nibble strobes, then a busy wait of about 50 us. */
void Lcd_WriteCommand(uint8 Command);
void Lcd_WriteData(uint8 Data);

/* Row 0..1, column 0..15. */
void Lcd_SetCursor(uint8 Row, uint8 Column);
void Lcd_WriteString(const char *Str);

/* Busy-waits about 2 ms. */
void Lcd_Clear(void);

#endif
