#include "LcdWriter.h"
#include "Platform.h"

#ifndef LCD_WRITER_POOL_SIZE
#define LCD_WRITER_POOL_SIZE 1U
#endif

#define LCD_WRITER_ROW0_CMD  0x80U /* set DDRAM address 0x00 */
#define LCD_WRITER_ROW1_CMD  0xC0U /* set DDRAM address 0x40 */
#define LCD_WRITER_ROW1_STEP (LCD_WRITER_COLUMNS + 1U) /* step 17 */

struct LcdWriter {
    char Row0[LCD_WRITER_COLUMNS];
    char Row1[LCD_WRITER_COLUMNS];
    LcdWriter_WriteFnType Write;
    uint8 NextStep;
    boolean Busy;
    boolean InUse;
};

static LcdWriter LcdWriter_Pool[LCD_WRITER_POOL_SIZE];

LcdWriter *LcdWriter_Create(LcdWriter_WriteFnType Write)
{
    LcdWriter *Result = NULL;
    uint32 Index;

    PLATFORM_ASSERT(Write != NULL);
    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < LCD_WRITER_POOL_SIZE; ++Index) {
        if (LcdWriter_Pool[Index].InUse == FALSE) {
            LcdWriter_Pool[Index].InUse = TRUE;
            Result = &LcdWriter_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->Write = Write;
        Result->NextStep = 0U;
        Result->Busy = FALSE;
    }
    return Result;
}

static void LcdWriter_CopyLine(char *Row, const char *Line)
{
    uint8 Index;
    boolean Ended = FALSE;

    for (Index = 0U; Index < LCD_WRITER_COLUMNS; ++Index) {
        if (Ended == FALSE && Line[Index] == '\0') {
            Ended = TRUE;
        }
        Row[Index] = (Ended == TRUE) ? ' ' : Line[Index];
    }
}

boolean LcdWriter_Begin(LcdWriter *Writer, const char *Line1, const char *Line2)
{
    PLATFORM_ASSERT(Writer != NULL && Line1 != NULL && Line2 != NULL);
    if (Writer->Busy == TRUE) {
        return FALSE;
    }
    LcdWriter_CopyLine(Writer->Row0, Line1);
    LcdWriter_CopyLine(Writer->Row1, Line2);
    Writer->NextStep = 0U;
    Writer->Busy = TRUE;
    return TRUE;
}

boolean LcdWriter_Step(LcdWriter *Writer)
{
    uint8 Step;

    PLATFORM_ASSERT(Writer != NULL);
    if (Writer->Busy == FALSE) {
        return FALSE;
    }

    /* Exactly one byte per call. */
    Step = Writer->NextStep;
    if (Step == 0U) {
        Writer->Write(LCD_WRITER_ROW0_CMD, FALSE);
    } else if (Step < LCD_WRITER_ROW1_STEP) {
        Writer->Write((uint8)Writer->Row0[Step - 1U], TRUE);
    } else if (Step == LCD_WRITER_ROW1_STEP) {
        Writer->Write(LCD_WRITER_ROW1_CMD, FALSE);
    } else {
        Writer->Write((uint8)Writer->Row1[Step - LCD_WRITER_ROW1_STEP - 1U], TRUE);
    }

    Writer->NextStep = (uint8)(Step + 1U);
    if (Writer->NextStep >= LCD_WRITER_STEPS) {
        Writer->Busy = FALSE;
    }
    return Writer->Busy;
}

boolean LcdWriter_IsBusy(const LcdWriter *Writer)
{
    PLATFORM_ASSERT(Writer != NULL);
    return Writer->Busy;
}
