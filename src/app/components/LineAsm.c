#include "LineAsm.h"
#include "Platform.h"

#ifndef LINE_ASM_POOL_SIZE
#define LINE_ASM_POOL_SIZE 1U
#endif

struct LineAsm {
    char Buffer[LINE_ASM_MAX + 1U];
    uint8 Length;
    boolean Overflow;
    boolean Error;
    boolean InUse;
};

static LineAsm LineAsm_Pool[LINE_ASM_POOL_SIZE];

LineAsm *LineAsm_Create(void)
{
    LineAsm *Result = NULL;
    uint32 Index;

    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < LINE_ASM_POOL_SIZE; ++Index) {
        if (LineAsm_Pool[Index].InUse == FALSE) {
            LineAsm_Pool[Index].InUse = TRUE;
            Result = &LineAsm_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->Length = 0U;
        Result->Overflow = FALSE;
        Result->Error = FALSE;
    }
    return Result;
}

uint8 LineAsm_PushByte(LineAsm *Asm, uint8 Byte, boolean HasError, LineAsm_LineType *Line)
{
    uint8 Status;
    uint8 Index;

    PLATFORM_ASSERT(Asm != NULL && Line != NULL);

    if (HasError == TRUE) {
        Asm->Error = TRUE; /* reject the whole line */
        return LINE_ASM_NONE;
    }
    if (Byte == (uint8)'\r') {
        return LINE_ASM_NONE;
    }
    if (Byte != (uint8)'\n') {
        if (Asm->Length < LINE_ASM_MAX) {
            Asm->Buffer[Asm->Length] = (char)Byte;
            ++Asm->Length;
        } else {
            Asm->Overflow = TRUE;
        }
        return LINE_ASM_NONE;
    }

    /* End of line. */
    if (Asm->Overflow == TRUE) {
        Status = LINE_ASM_TOO_LONG;
    } else if (Asm->Error == TRUE) {
        Status = LINE_ASM_RX_ERROR;
    } else {
        Status = LINE_ASM_OK;
    }
    if (Status == LINE_ASM_OK && Asm->Length == 0U) {
        return LINE_ASM_NONE; /* empty line */
    }

    for (Index = 0U; Index < Asm->Length; ++Index) {
        Line->Text[Index] = Asm->Buffer[Index];
    }
    Line->Text[Asm->Length] = '\0';
    Line->Status = Status;

    Asm->Length = 0U;
    Asm->Overflow = FALSE;
    Asm->Error = FALSE;
    return Status;
}
