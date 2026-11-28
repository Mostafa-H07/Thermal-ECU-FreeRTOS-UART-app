#ifndef LCD_PRIVATE_H
#define LCD_PRIVATE_H

/* Pin roles come from the board header (Panda Rev1: RS PA11, EN PA8,
 * D4..D7 PB15..PB12, R/W tied to GND). */
#include "board.h"

/* HD44780U datasheet timings. R/W is grounded, so the busy flag cannot be
 * read: wait the worst-case execution time instead. */
#define LCD_EN_PULSE_US        1U    /* PW_EH >= 230 ns */
#define LCD_EXEC_US            50U   /* most instructions: 37 us */
#define LCD_CLEAR_US           2000U /* clear display / return home: 1.52 ms */

#define LCD_CMD_CLEAR          0x01U
#define LCD_CMD_ENTRY_INC      0x06U /* I/D = 1, S = 0 */
#define LCD_CMD_DISPLAY_OFF    0x08U
#define LCD_CMD_DISPLAY_ON     0x0CU /* D = 1, cursor and blink off */
#define LCD_CMD_FUNCTION_4BIT  0x28U /* DL = 0, N = 1 (2 lines), F = 0 (5x8) */
#define LCD_CMD_SET_DDRAM      0x80U
#define LCD_ROW1_ADDRESS       0x40U

#define LCD_COLUMNS            16U
#define LCD_ROWS               2U

#endif
