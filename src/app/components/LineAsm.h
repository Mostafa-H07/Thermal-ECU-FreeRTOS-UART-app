#ifndef LINE_ASM_H
#define LINE_ASM_H

#include "Std_Types.h"

/* UART line assembly, one byte at a time (called from the USART1 RX ISR).
 * '\r' is ignored, '\n' ends a line. Lines longer than 32 characters are
 * reported TOO_LONG; a byte with a framing/noise/parity/overrun error marks
 * the whole line RX_ERROR. Empty lines are dropped. Opaque; owned by the ISR. */
typedef struct LineAsm LineAsm;

#define LINE_ASM_MAX        32U

/* PushByte results */
#define LINE_ASM_NONE       0U  /* no complete line yet */
#define LINE_ASM_OK         1U
#define LINE_ASM_TOO_LONG   2U
#define LINE_ASM_RX_ERROR   3U

/* A completed line, copied by value through the command queue. */
typedef struct {
    char Text[LINE_ASM_MAX + 1U];
    uint8 Status;                  /* LINE_ASM_OK / _TOO_LONG / _RX_ERROR */
} LineAsm_LineType;

LineAsm *LineAsm_Create(void);

/* Feed one byte. When a line completes, fills *Line and returns its status;
 * otherwise returns LINE_ASM_NONE and leaves *Line untouched. */
uint8 LineAsm_PushByte(LineAsm *Asm, uint8 Byte, boolean HasError, LineAsm_LineType *Line);

#endif
