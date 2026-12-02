#ifndef LCD_PRIVATE_H
#define LCD_PRIVATE_H

/* HD44780U datasheet timings. R/W is grounded, so the busy flag cannot be
 * read; the caller spaces the bytes out instead (see Lcd.h). */
#define LCD_EN_PULSE_US        1U    /* PW_EH >= 230 ns */

#define LCD_CMD_CLEAR          0x01U
#define LCD_CMD_ENTRY_INC      0x06U /* I/D = 1, S = 0 */
#define LCD_CMD_DISPLAY_OFF    0x08U
#define LCD_CMD_DISPLAY_ON     0x0CU /* D = 1, cursor and blink off */
#define LCD_CMD_FUNCTION_4BIT  0x28U /* DL = 0, N = 1 (2 lines), F = 0 (5x8) */

#define LCD_DATA_LINES         4U

#endif
