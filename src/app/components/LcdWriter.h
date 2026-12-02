#ifndef LCD_WRITER_H
#define LCD_WRITER_H

#include "Std_Types.h"

/* Non-blocking 16x2 LCD refresh: Begin copies the two lines, then each Step
 * writes exactly one byte (a DDRAM address or a character) through the
 * callback and returns. A full refresh is 34 steps:
 *   0x80, 16 chars of line 1, 0xC0, 16 chars of line 2.
 * No clear command: all 32 cells are overwritten. Opaque; owned by Display. */
typedef struct LcdWriter LcdWriter;

/* IsData = FALSE for an instruction (RS = 0), TRUE for a character. */
typedef void (*LcdWriter_WriteFnType)(uint8 Byte, boolean IsData);

#define LCD_WRITER_COLUMNS   16U
#define LCD_WRITER_STEPS     34U

LcdWriter *LcdWriter_Create(LcdWriter_WriteFnType Write);

/* Shorter lines are padded with spaces, longer ones cut at 16. Returns FALSE
 * (and changes nothing) while a refresh is still in progress. */
boolean LcdWriter_Begin(LcdWriter *Writer, const char *Line1, const char *Line2);

/* Writes one byte. Returns TRUE while more steps remain. */
boolean LcdWriter_Step(LcdWriter *Writer);

boolean LcdWriter_IsBusy(const LcdWriter *Writer);

#endif
