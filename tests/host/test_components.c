/* Host unit tests for src/app/components (built with -DTHERMAL_HOST_TEST).
 * Focus: independent instance state (interleaved calls give the same results
 * as isolated runs), bounded and wrap-safe AlarmSeq steps, and byte-exact
 * text output identical to the BASE firmware. */
#include <stdio.h>
#include <string.h>

#include "AlarmSeq.h"
#include "Command.h"
#include "CoolingCtrl.h"
#include "LcdWriter.h"
#include "LineAsm.h"
#include "ReleaseMon.h"
#include "SnapshotStore.h"
#include "TempFilter.h"
#include "TextFmt.h"
#include "ThermalConfig.h"
#include "ThermalModel.h"
#include "TimeUtil.h"

static unsigned g_pass;
static unsigned g_fail;

#define CHECK(Condition) \
    do { \
        if (Condition) { ++g_pass; } \
        else { ++g_fail; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #Condition); } \
    } while (0)

#define CHECK_STR(Actual, Expected) \
    do { \
        if (strcmp((Actual), (Expected)) == 0) { ++g_pass; } \
        else { ++g_fail; printf("FAIL %s:%d:\n  got  [%s]\n  want [%s]\n", \
                                __FILE__, __LINE__, (Actual), (Expected)); } \
    } while (0)

/* Pool accounting: instances created so far per component (pools are 16). */
#define HOST_POOL 16U
static unsigned g_filtersUsed;

/* ------------------------------------------------------------------------ */
/* TempFilter                                                               */
/* ------------------------------------------------------------------------ */

#define SEQ_LEN 30U

/* Two different input sequences, each with a 2-sample invalid burst (held)
 * and a 3+-sample invalid burst (output invalid, window restarts). */
static const sint16 SeqAValue[SEQ_LEN] = {
    100, 110, 120, 130, 140, 150, 160, 170, 180, 190,
    0, 0, 200, 210, 220, 0, 0, 0, 0, 300,
    310, 320, 330, 340, 350, 360, 370, 380, 390, 400 };
static const boolean SeqAValid[SEQ_LEN] = {
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    0, 0, 1, 1, 1, 0, 0, 0, 0, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
static const sint16 SeqBValue[SEQ_LEN] = {
    -50, -40, -30, 0, 0, 0, -20, -10, 0, 10,
    20, 30, 40, 50, 0, 0, 60, 70, 80, 90,
    0, 0, 0, 100, 110, 120, 130, 140, 150, 160 };
static const boolean SeqBValid[SEQ_LEN] = {
    1, 1, 1, 0, 0, 0, 1, 1, 1, 1,
    1, 1, 1, 1, 0, 0, 1, 1, 1, 1,
    0, 0, 0, 1, 1, 1, 1, 1, 1, 1 };

static TempFilter *NewFilter(void)
{
    TempFilter *Filter = TempFilter_Create();
    if (Filter != NULL) {
        ++g_filtersUsed;
    }
    return Filter;
}

static void RunFilterIsolated(const sint16 *Value, const boolean *Valid,
                              sint16 *Out, boolean *OutValid)
{
    TempFilter *Filter = NewFilter();
    uint32 Index;

    CHECK(Filter != NULL);
    for (Index = 0U; Index < SEQ_LEN; ++Index) {
        OutValid[Index] = TempFilter_Update(Filter, Value[Index], Valid[Index], &Out[Index]);
    }
}

static void TestTempFilter(void)
{
    sint16 OutA[SEQ_LEN], OutB[SEQ_LEN], OutA2[SEQ_LEN], OutB2[SEQ_LEN];
    boolean ValA[SEQ_LEN], ValB[SEQ_LEN], ValA2[SEQ_LEN], ValB2[SEQ_LEN];
    TempFilter *A;
    TempFilter *B;
    TempFilter *F;
    sint16 Out = 0;
    uint32 Index;
    unsigned Created;

    /* Isolated reference runs. */
    RunFilterIsolated(SeqAValue, SeqAValid, OutA, ValA);
    RunFilterIsolated(SeqBValue, SeqBValid, OutB, ValB);

    /* Two fresh instances, calls interleaved A, B, A, B, ... */
    A = NewFilter();
    B = NewFilter();
    CHECK(A != NULL && B != NULL && A != B);
    for (Index = 0U; Index < SEQ_LEN; ++Index) {
        ValA2[Index] = TempFilter_Update(A, SeqAValue[Index], SeqAValid[Index], &OutA2[Index]);
        ValB2[Index] = TempFilter_Update(B, SeqBValue[Index], SeqBValid[Index], &OutB2[Index]);
    }
    for (Index = 0U; Index < SEQ_LEN; ++Index) {
        CHECK(OutA2[Index] == OutA[Index] && ValA2[Index] == ValA[Index]);
        CHECK(OutB2[Index] == OutB[Index] && ValB2[Index] == ValB[Index]);
    }

    /* Spot checks on the reference run A. */
    CHECK(ValA[9] == TRUE && OutA[9] == 155);           /* mean of 120..190 */
    CHECK(ValA[10] == TRUE && ValA[11] == TRUE);        /* 2 invalid: held */
    CHECK(OutA[11] == 155);
    CHECK(ValA[15] == TRUE && ValA[16] == TRUE && ValA[17] == FALSE); /* 3rd invalid */
    CHECK(ValA[19] == TRUE && OutA[19] == 300);         /* window restarted */
    CHECK(ValB[3] == TRUE && ValB[4] == TRUE && ValB[5] == FALSE);
    CHECK(OutB[0] == -50 && OutB[1] == -45);            /* truncated toward zero */

    /* Explicit rule check on a fresh instance. */
    F = NewFilter();
    CHECK(F != NULL);
    CHECK(TempFilter_IsValid(F) == FALSE);
    for (Index = 0U; Index < 8U; ++Index) {
        (void)TempFilter_Update(F, (sint16)(100 + (sint16)Index), TRUE, &Out);
    }
    CHECK(Out == 103);                                   /* (100+..+107)/8 = 103.5 -> 103 */
    CHECK(TempFilter_Update(F, 0, FALSE, &Out) == TRUE && Out == 103);
    CHECK(TempFilter_Update(F, 0, FALSE, &Out) == TRUE && Out == 103);
    CHECK(TempFilter_Update(F, 0, FALSE, &Out) == FALSE);
    CHECK(TempFilter_Update(F, 500, TRUE, &Out) == TRUE && Out == 500);
    (void)TempFilter_Update(F, 600, TRUE, &Out);
    CHECK(Out == 550);                                   /* only fresh samples */

    /* Pool: exactly HOST_POOL instances, then NULL. */
    Created = g_filtersUsed;
    while (TempFilter_Create() != NULL) {
        ++Created;
    }
    CHECK(Created == HOST_POOL);
    CHECK(TempFilter_Create() == NULL);
}

/* ------------------------------------------------------------------------ */
/* ThermalModel                                                             */
/* ------------------------------------------------------------------------ */

#define MODEL_STEPS 2000U

static sint16 ModelInput(uint32 Step, sint16 First, sint16 Second)
{
    return (Step < 700U) ? First : Second;
}

static void TestThermalModel(void)
{
    static sint16 RefFast[MODEL_STEPS], RefSlow[MODEL_STEPS];
    ThermalModel *Fast = ThermalModel_Create(2000U, 10U, 200);
    ThermalModel *Slow = ThermalModel_Create(8000U, 10U, 200);
    ThermalModel *Fast2;
    ThermalModel *Slow2;
    ThermalModel *Settle;
    uint32 Step;
    boolean Same = TRUE;
    sint16 Value = 0;

    CHECK(Fast != NULL && Slow != NULL);
    for (Step = 0U; Step < MODEL_STEPS; ++Step) {
        RefFast[Step] = ThermalModel_Step(Fast, ModelInput(Step, 250, -100));
    }
    for (Step = 0U; Step < MODEL_STEPS; ++Step) {
        RefSlow[Step] = ThermalModel_Step(Slow, ModelInput(Step, 320, 1250));
    }
    CHECK(RefFast[199] >= 230 && RefFast[199] <= 233); /* ~63 % after one tau */

    /* Two new instances with different tau, interleaved. */
    Fast2 = ThermalModel_Create(2000U, 10U, 200);
    Slow2 = ThermalModel_Create(8000U, 10U, 200);
    CHECK(Fast2 != NULL && Slow2 != NULL);
    for (Step = 0U; Step < MODEL_STEPS; ++Step) {
        if (ThermalModel_Step(Slow2, ModelInput(Step, 320, 1250)) != RefSlow[Step]
                || ThermalModel_Step(Fast2, ModelInput(Step, 250, -100)) != RefFast[Step]) {
            Same = FALSE;
        }
    }
    CHECK(Same == TRUE);

    /* Settles exactly on the input, both directions. */
    CHECK(RefFast[MODEL_STEPS - 1U] >= -100 && RefFast[MODEL_STEPS - 1U] <= -98); /* 6.5 tau */
    Settle = ThermalModel_Create(8000U, 10U, 1250);
    CHECK(Settle != NULL);
    for (Step = 0U; Step < 20000U; ++Step) {
        Value = ThermalModel_Step(Settle, -400);
    }
    CHECK(Value == -400);
    for (Step = 0U; Step < 20000U; ++Step) {
        Value = ThermalModel_Step(Settle, 1250);
    }
    CHECK(Value == 1250);
}

/* ------------------------------------------------------------------------ */
/* AlarmSeq                                                                 */
/* ------------------------------------------------------------------------ */

/* Step every 10 ms from Start; the buzzer must be on exactly for offsets in
 * [0,300), [500,800), [1000,1300) and the sequence must end LATCHED at 1500. */
static void CheckAlarmPattern(uint32 Start)
{
    AlarmSeq *Seq = AlarmSeq_Create(300U, 200U, 3U);
    uint32 Offset;
    boolean Ok = TRUE;

    CHECK(Seq != NULL);
    if (Seq == NULL) {
        return;
    }
    CHECK(AlarmSeq_GetState(Seq) == ALARM_SEQ_IDLE);
    AlarmSeq_Start(Seq, Start);
    for (Offset = 0U; Offset <= 2000U; Offset += 10U) {
        boolean Buzzer = AlarmSeq_Step(Seq, Start + Offset);
        boolean Expected = (Offset < 1500U && (Offset % 500U) < 300U) ? TRUE : FALSE;
        if (Buzzer != Expected) {
            Ok = FALSE;
            printf("  alarm start=0x%08lX offset=%lu buzzer=%d expected=%d\n",
                   (unsigned long)Start, (unsigned long)Offset, Buzzer, Expected);
        }
        if (Offset < 1500U && AlarmSeq_IsActive(Seq) == FALSE) {
            Ok = FALSE;
        }
    }
    CHECK(Ok == TRUE);
    CHECK(AlarmSeq_GetState(Seq) == ALARM_SEQ_LATCHED);
    CHECK(AlarmSeq_IsActive(Seq) == FALSE);
}

static void TestAlarmSeq(void)
{
    AlarmSeq *Seq;
    uint32 Calls;

    CheckAlarmPattern(1000U);
    CheckAlarmPattern(0xFFFFFFFFUL - 700U);  /* tick wraps in the middle */
    CheckAlarmPattern(0xFFFFFFFFUL);         /* tick wraps right after Start */

    /* A single very late step makes exactly one transition. */
    Seq = AlarmSeq_Create(300U, 200U, 3U);
    CHECK(Seq != NULL);
    if (Seq == NULL) {
        return;
    }
    AlarmSeq_Start(Seq, 0U);
    CHECK(AlarmSeq_Step(Seq, 100000U) == FALSE);
    CHECK(AlarmSeq_GetState(Seq) == ALARM_SEQ_BEEP_OFF);
    CHECK(AlarmSeq_Step(Seq, 100000U) == TRUE);
    CHECK(AlarmSeq_GetState(Seq) == ALARM_SEQ_BEEP_ON);
    for (Calls = 2U; AlarmSeq_GetState(Seq) != ALARM_SEQ_LATCHED && Calls < 100U; ++Calls) {
        (void)AlarmSeq_Step(Seq, 100000U);
    }
    CHECK(Calls == 6U); /* 6 transitions = 6 calls: never more than one per call */

    /* No drift: the phase start advances by the duration, not to "now". */
    AlarmSeq_Start(Seq, 0U);
    CHECK(AlarmSeq_Step(Seq, 305U) == FALSE);  /* late by 5 ms */
    CHECK(AlarmSeq_Step(Seq, 499U) == FALSE);
    CHECK(AlarmSeq_Step(Seq, 500U) == TRUE);   /* 500, not 505 */

    /* Restart while latched, and Clear from any state. */
    while (AlarmSeq_GetState(Seq) != ALARM_SEQ_LATCHED) {
        (void)AlarmSeq_Step(Seq, 100000U);
    }
    AlarmSeq_Start(Seq, 200000U);
    CHECK(AlarmSeq_GetState(Seq) == ALARM_SEQ_BEEP_ON);
    CHECK(AlarmSeq_Step(Seq, 200000U) == TRUE);
    CHECK(AlarmSeq_Step(Seq, 200299U) == TRUE);
    CHECK(AlarmSeq_Step(Seq, 200300U) == FALSE);
    AlarmSeq_Start(Seq, 200310U);              /* restart mid-pattern */
    CHECK(AlarmSeq_Step(Seq, 200320U) == TRUE);
    AlarmSeq_Clear(Seq);
    CHECK(AlarmSeq_GetState(Seq) == ALARM_SEQ_IDLE);
    CHECK(AlarmSeq_Step(Seq, 300000U) == FALSE);
    CHECK(AlarmSeq_IsActive(Seq) == FALSE);
}

/* ------------------------------------------------------------------------ */
/* Command + ThermalConfig                                                  */
/* ------------------------------------------------------------------------ */

static void ExpectReject(const char *Line, Command_ReasonType Reason)
{
    Command_ParsedType Parsed;
    Command_Parse(Line, &Parsed);
    if (Parsed.Id != COMMAND_ERROR || Parsed.Reason != Reason) {
        printf("  line [%s] -> id %d reason %d, want reason %d\n",
               Line, (int)Parsed.Id, (int)Parsed.Reason, (int)Reason);
    }
    CHECK(Parsed.Id == COMMAND_ERROR && Parsed.Reason == Reason);
}

static void ExpectAccept(const char *Line, Command_IdType Id, uint8 Channel, sint32 Value)
{
    Command_ParsedType Parsed;
    Command_Parse(Line, &Parsed);
    if (Parsed.Id != Id || Parsed.Channel != Channel || Parsed.Value != Value) {
        printf("  line [%s] -> id %d ch %u value %ld reason %d\n", Line, (int)Parsed.Id,
               (unsigned)Parsed.Channel, (long)Parsed.Value, (int)Parsed.Reason);
    }
    CHECK(Parsed.Id == Id && Parsed.Channel == Channel && Parsed.Value == Value);
}

static void TestCommandAndConfig(void)
{
    ThermalConfig *Config = ThermalConfig_Create();
    Thermal_ConfigType Before;
    Thermal_ConfigType After;
    const char *Original = "set_low 45.5";
    Command_ParsedType Parsed;

    /* Accepted forms */
    ExpectAccept("SET_LOW 45", COMMAND_SET_LOW, 0U, 450);
    ExpectAccept(Original, COMMAND_SET_LOW, 0U, 455);
    CHECK_STR(Original, "set_low 45.5");                 /* input untouched */
    ExpectAccept("  Set_High   70.0  ", COMMAND_SET_HIGH, 0U, 700);
    ExpectAccept("SET_LOW +0", COMMAND_SET_LOW, 0U, 0);
    ExpectAccept("SET_HIGH 100.0", COMMAND_SET_HIGH, 0U, 1000);
    ExpectAccept("SET_SIM_CH 2 -40", COMMAND_SET_SIM_CH, 2U, -400);
    ExpectAccept("SET_SIM_CH 3 125.0", COMMAND_SET_SIM_CH, 3U, 1250);
    ExpectAccept("STRESS 80", COMMAND_STRESS, 0U, 80);
    ExpectAccept("inject_fault", COMMAND_INJECT_FAULT, 0U, 0);
    ExpectAccept("CLEAR_FAULT", COMMAND_CLEAR_FAULT, 0U, 0);
    ExpectAccept("GET_CFG", COMMAND_GET_CFG, 0U, 0);
    ExpectAccept("STATS", COMMAND_STATS, 0U, 0);
    ExpectAccept("STATS_RESET", COMMAND_STATS_RESET, 0U, 0);
    ExpectAccept("   ", COMMAND_NONE, 0U, 0);

    /* Every parser NACK reason */
    ExpectReject("FOO", COMMAND_REASON_UNKNOWN_CMD);
    ExpectReject("SET_LOW", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_LOW 1 2", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_LOW 4x", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_LOW 40.", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_LOW 40.25", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_LOW -", COMMAND_REASON_SYNTAX);
    ExpectReject("A B C D E", COMMAND_REASON_SYNTAX);
    ExpectReject("INJECT_FAULT 1", COMMAND_REASON_SYNTAX);
    ExpectReject("GET_CFG x", COMMAND_REASON_SYNTAX);
    ExpectReject("STRESS 1.5", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_SIM_CH x 25", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_SIM_CH 1", COMMAND_REASON_SYNTAX);
    ExpectReject("SET_LOW 100.1", COMMAND_REASON_RANGE);
    ExpectReject("SET_LOW -0.1", COMMAND_REASON_RANGE);
    ExpectReject("SET_LOW 1234567", COMMAND_REASON_RANGE);
    ExpectReject("SET_SIM_CH 3 125.1", COMMAND_REASON_RANGE);
    ExpectReject("STRESS 81", COMMAND_REASON_RANGE);
    ExpectReject("SET_SIM_CH 0 25", COMMAND_REASON_CHANNEL);
    ExpectReject("SET_SIM_CH 4 25", COMMAND_REASON_CHANNEL);
    ExpectReject("SET_SIM_CH 123456 25", COMMAND_REASON_CHANNEL);
    ExpectReject("SET_LOW 1.0 PLUS LOTS OF EXTRA TEXT", COMMAND_REASON_TOO_LONG);
    CHECK_STR(Command_ReasonText(COMMAND_REASON_LOW_NOT_BELOW_HIGH), "LOW_NOT_BELOW_HIGH");
    CHECK_STR(Command_ReasonText(COMMAND_REASON_RX_ERROR), "RX_ERROR");
    CHECK_STR(Command_ReasonText(COMMAND_REASON_TOO_LONG), "TOO_LONG");
    CHECK_STR(Command_Name(COMMAND_SET_SIM_CH), "SET_SIM_CH");

    /* ISR-side detection agrees with the parser. */
    CHECK(Command_IsInjectFault(" Inject_Fault ") == TRUE);
    CHECK(Command_IsInjectFault("INJECT_FAULTX") == FALSE);
    CHECK(Command_IsInjectFault("INJECT_FAULT 1") == FALSE);
    CHECK(Command_IsInjectFault("INJECT") == FALSE);
    Command_Parse("INJECT_FAULTX", &Parsed);
    CHECK(Parsed.Id == COMMAND_ERROR && Parsed.Reason == COMMAND_REASON_UNKNOWN_CMD);

    /* Config defaults */
    CHECK(Config != NULL);
    if (Config == NULL) {
        return;
    }
    ThermalConfig_Get(Config, &Before);
    CHECK(Before.Low == 400 && Before.High == 600 && Before.StressPercent == 0U);
    CHECK(Before.SimInput[1] == 250 && Before.SimInput[2] == 280 && Before.SimInput[3] == 320);

    /* Rejected setters leave the configuration byte-identical. */
    CHECK(ThermalConfig_SetLow(Config, 600) == THERMAL_CONFIG_ORDER);  /* low == high */
    CHECK(ThermalConfig_SetLow(Config, 700) == THERMAL_CONFIG_ORDER);
    CHECK(ThermalConfig_SetHigh(Config, 400) == THERMAL_CONFIG_ORDER); /* high == low */
    CHECK(ThermalConfig_SetHigh(Config, 100) == THERMAL_CONFIG_ORDER);
    CHECK(ThermalConfig_SetLow(Config, -1) == THERMAL_CONFIG_RANGE);
    CHECK(ThermalConfig_SetHigh(Config, 1001) == THERMAL_CONFIG_RANGE);
    CHECK(ThermalConfig_SetSimInput(Config, 0U, 250) == THERMAL_CONFIG_CHANNEL);
    CHECK(ThermalConfig_SetSimInput(Config, 4U, 250) == THERMAL_CONFIG_CHANNEL);
    CHECK(ThermalConfig_SetSimInput(Config, 1U, 1251) == THERMAL_CONFIG_RANGE);
    CHECK(ThermalConfig_SetStress(Config, 81U) == THERMAL_CONFIG_RANGE);
    ThermalConfig_Get(Config, &After);
    CHECK(memcmp(&Before, &After, sizeof Before) == 0);

    /* Ordering both ways. */
    CHECK(ThermalConfig_SetHigh(Config, 900) == THERMAL_CONFIG_OK);
    CHECK(ThermalConfig_SetLow(Config, 899) == THERMAL_CONFIG_OK);    /* raise low under high */
    CHECK(ThermalConfig_SetHigh(Config, 899) == THERMAL_CONFIG_ORDER); /* high may not drop to low */
    CHECK(ThermalConfig_SetLow(Config, 0) == THERMAL_CONFIG_OK);
    CHECK(ThermalConfig_SetHigh(Config, 1) == THERMAL_CONFIG_OK);
    ThermalConfig_Get(Config, &After);
    CHECK(After.Low == 0 && After.High == 1);
    CHECK(ThermalConfig_SetSimInput(Config, 2U, -400) == THERMAL_CONFIG_OK);
    CHECK(ThermalConfig_SetStress(Config, 80U) == THERMAL_CONFIG_OK);
    ThermalConfig_Get(Config, &After);
    CHECK(After.SimInput[2] == -400 && After.StressPercent == 80U);
}

/* ------------------------------------------------------------------------ */
/* LineAsm                                                                  */
/* ------------------------------------------------------------------------ */

/* Push a string; returns the status of the last completed line. */
static uint8 PushString(LineAsm *Asm, const char *Text, LineAsm_LineType *Line, unsigned *Lines)
{
    uint8 Last = LINE_ASM_NONE;
    while (*Text != '\0') {
        uint8 Status = LineAsm_PushByte(Asm, (uint8)*Text, FALSE, Line);
        if (Status != LINE_ASM_NONE) {
            Last = Status;
            ++*Lines;
        }
        ++Text;
    }
    return Last;
}

static void TestLineAsm(void)
{
    LineAsm *Asm = LineAsm_Create();
    LineAsm *A;
    LineAsm *B;
    LineAsm_LineType Line;
    LineAsm_LineType LineA;
    LineAsm_LineType LineB;
    unsigned Lines = 0U;
    const char *TextA = "SET_LOW 45\r\n";
    const char *TextB = "GET_CFG\n";
    uint32 Index;
    uint8 StatusA = LINE_ASM_NONE;
    uint8 StatusB = LINE_ASM_NONE;

    CHECK(Asm != NULL);
    if (Asm == NULL) {
        return;
    }
    CHECK(PushString(Asm, "SET_LOW 45\r\n", &Line, &Lines) == LINE_ASM_OK);
    CHECK_STR(Line.Text, "SET_LOW 45");
    CHECK(PushString(Asm, "STATS\n", &Line, &Lines) == LINE_ASM_OK);
    CHECK_STR(Line.Text, "STATS");
    CHECK(Lines == 2U);
    CHECK(PushString(Asm, "\r\n\n\r\r\n", &Line, &Lines) == LINE_ASM_NONE); /* empty lines */
    CHECK(Lines == 2U);
    CHECK(PushString(Asm, "01234567890123456789012345678901\n", &Line, &Lines) == LINE_ASM_OK);
    CHECK(strlen(Line.Text) == 32U);
    CHECK(PushString(Asm, "012345678901234567890123456789012\r\n", &Line, &Lines)
          == LINE_ASM_TOO_LONG);
    CHECK(PushString(Asm, "OK\n", &Line, &Lines) == LINE_ASM_OK);         /* recovered */
    CHECK_STR(Line.Text, "OK");
    CHECK(LineAsm_PushByte(Asm, (uint8)'A', TRUE, &Line) == LINE_ASM_NONE);
    CHECK(PushString(Asm, "BC\n", &Line, &Lines) == LINE_ASM_RX_ERROR);
    CHECK(LineAsm_PushByte(Asm, 0x55U, TRUE, &Line) == LINE_ASM_NONE);
    CHECK(PushString(Asm, "\n", &Line, &Lines) == LINE_ASM_RX_ERROR);      /* empty + error */
    CHECK(PushString(Asm, "GET_CFG\n", &Line, &Lines) == LINE_ASM_OK);

    /* Two instances interleaved byte by byte. */
    A = LineAsm_Create();
    B = LineAsm_Create();
    CHECK(A != NULL && B != NULL);
    if (A == NULL || B == NULL) {
        return;
    }
    for (Index = 0U; Index < 12U; ++Index) {
        uint8 Status;
        if (Index < strlen(TextA)) {
            Status = LineAsm_PushByte(A, (uint8)TextA[Index], FALSE, &LineA);
            if (Status != LINE_ASM_NONE) {
                StatusA = Status;
            }
        }
        if (Index < strlen(TextB)) {
            Status = LineAsm_PushByte(B, (uint8)TextB[Index], (Index == 2U) ? TRUE : FALSE, &LineB);
            if (Status != LINE_ASM_NONE) {
                StatusB = Status;
            }
        }
    }
    CHECK(StatusA == LINE_ASM_OK);
    CHECK_STR(LineA.Text, "SET_LOW 45");
    CHECK(StatusB == LINE_ASM_RX_ERROR); /* the error on B does not leak into A */
    CHECK(PushString(B, "GET_CFG\n", &LineB, &Lines) == LINE_ASM_OK);
    CHECK_STR(LineB.Text, "GET_CFG");
}

/* ------------------------------------------------------------------------ */
/* LcdWriter                                                                */
/* ------------------------------------------------------------------------ */

static char g_lcd[2][17];
static uint8 g_lcdAddress;
static unsigned g_lcdBytes;

static void FakeLcdWrite(uint8 Byte, boolean IsData)
{
    ++g_lcdBytes;
    if (IsData == FALSE) {
        g_lcdAddress = (uint8)(Byte & 0x7FU); /* set DDRAM address */
    } else {
        uint8 Row = (g_lcdAddress >= 0x40U) ? 1U : 0U;
        uint8 Col = (uint8)(g_lcdAddress & 0x3FU);
        if (Col < 16U) {
            g_lcd[Row][Col] = (char)Byte;
        }
        ++g_lcdAddress;
    }
}

static void TestLcdWriter(void)
{
    LcdWriter *Writer = LcdWriter_Create(FakeLcdWrite);
    unsigned Steps = 0U;
    boolean OneBytePerStep = TRUE;
    boolean Busy;

    CHECK(Writer != NULL);
    if (Writer == NULL) {
        return;
    }
    memset(g_lcd, '?', sizeof g_lcd);
    g_lcd[0][16] = '\0';
    g_lcd[1][16] = '\0';

    CHECK(LcdWriter_Step(Writer) == FALSE && g_lcdBytes == 0U); /* idle: no write */
    CHECK(LcdWriter_Begin(Writer, "M:COOL  Dem: 37%", "Tmax CH0") == TRUE);
    CHECK(LcdWriter_IsBusy(Writer) == TRUE);
    do {
        unsigned Before = g_lcdBytes;
        Busy = LcdWriter_Step(Writer);
        ++Steps;
        if (g_lcdBytes != Before + 1U) {
            OneBytePerStep = FALSE;
        }
        if (Steps == 5U) {
            CHECK(LcdWriter_Begin(Writer, "X", "Y") == FALSE); /* rejected while busy */
        }
    } while (Busy == TRUE && Steps < 100U);

    CHECK(Steps == LCD_WRITER_STEPS);
    CHECK(OneBytePerStep == TRUE);
    CHECK(LcdWriter_IsBusy(Writer) == FALSE);
    CHECK_STR(g_lcd[0], "M:COOL  Dem: 37%");
    CHECK_STR(g_lcd[1], "Tmax CH0        "); /* padded: all 32 cells overwritten */
    CHECK(LcdWriter_Step(Writer) == FALSE && g_lcdBytes == LCD_WRITER_STEPS);

    /* A second refresh with a longer line is cut at 16. */
    CHECK(LcdWriter_Begin(Writer, "0123456789ABCDEFGHIJ", "") == TRUE);
    while (LcdWriter_Step(Writer) == TRUE) {
    }
    CHECK_STR(g_lcd[0], "0123456789ABCDEF");
    CHECK_STR(g_lcd[1], "                ");
}

/* ------------------------------------------------------------------------ */
/* CoolingCtrl + SnapshotStore                                              */
/* ------------------------------------------------------------------------ */

static Thermal_SnapshotType MakeSnapshot(sint16 Tmax, uint32 Timestamp)
{
    Thermal_SnapshotType Snapshot;
    const sint16 Temp[THERMAL_CHANNELS] = { Tmax, 250, 280, 320 };
    SnapshotStore_Build(&Snapshot, Timestamp, Temp, 0x01U);
    Snapshot.Sequence = 1U;
    return Snapshot;
}

static CoolingCtrl_OutputType Control(CoolingCtrl *Ctrl, sint16 Tmax)
{
    CoolingCtrl_OutputType Out;
    Thermal_SnapshotType Snapshot = MakeSnapshot(Tmax, 1000U);
    CoolingCtrl_Update(Ctrl, &Snapshot, 1010U, 30U, 400, 600, &Out);
    return Out;
}

static void TestCoolingCtrl(void)
{
    CoolingCtrl *Ctrl = CoolingCtrl_Create();
    CoolingCtrl_OutputType Out;
    Thermal_SnapshotType Snapshot;

    CHECK(Ctrl != NULL);
    if (Ctrl == NULL) {
        return;
    }
    Out = Control(Ctrl, 300);
    CHECK(Out.Demand == 0U && Out.RelayRequest == FALSE && Out.SensorFault == FALSE);
    Out = Control(Ctrl, 400);                                   /* relay ON at LOW */
    CHECK(Out.Demand == 0U && Out.RelayRequest == TRUE);
    Out = Control(Ctrl, 401);
    CHECK(Out.Demand == 0U);                                    /* 0.5 % truncated */
    Out = Control(Ctrl, 499);
    CHECK(Out.Demand == 49U);                                   /* 49.5 % truncated */
    Out = Control(Ctrl, 500);
    CHECK(Out.Demand == 50U);
    Out = Control(Ctrl, 600);
    CHECK(Out.Demand == 100U);
    Out = Control(Ctrl, 1000);
    CHECK(Out.Demand == 100U);
    Out = Control(Ctrl, 395);                                   /* hysteresis band */
    CHECK(Out.RelayRequest == TRUE && Out.Demand == 0U);
    Out = Control(Ctrl, 394);
    CHECK(Out.RelayRequest == FALSE);
    Out = Control(Ctrl, 399);
    CHECK(Out.RelayRequest == FALSE);
    Out = Control(Ctrl, 400);
    CHECK(Out.RelayRequest == TRUE);

    /* Fail-safe: never published / stale / no valid channel. */
    Snapshot = MakeSnapshot(300, 1000U);
    Snapshot.Sequence = 0U;
    CoolingCtrl_Update(Ctrl, &Snapshot, 1000U, 30U, 400, 600, &Out);
    CHECK(Out.Demand == 100U && Out.RelayRequest == TRUE && Out.SensorFault == TRUE);
    Snapshot = MakeSnapshot(300, 1000U);
    CoolingCtrl_Update(Ctrl, &Snapshot, 1031U, 30U, 400, 600, &Out);
    CHECK(Out.SensorFault == TRUE);                             /* 31 ms old */
    CoolingCtrl_Update(Ctrl, &Snapshot, 1030U, 30U, 400, 600, &Out);
    CHECK(Out.SensorFault == FALSE && Out.RelayRequest == FALSE); /* 30 ms: fresh */
    Snapshot = MakeSnapshot(300, 0xFFFFFFF0UL);
    CoolingCtrl_Update(Ctrl, &Snapshot, 0x0000000AUL, 30U, 400, 600, &Out);
    CHECK(Out.SensorFault == FALSE);                            /* 26 ms across wrap */
    CoolingCtrl_Update(Ctrl, &Snapshot, 0x0000000FUL, 30U, 400, 600, &Out);
    CHECK(Out.SensorFault == TRUE);                             /* 31 ms across wrap */
    {
        const sint16 Temp[THERMAL_CHANNELS] = { 0, 0, 0, 0 };
        SnapshotStore_Build(&Snapshot, 1000U, Temp, 0x00U);
        Snapshot.Sequence = 5U;
    }
    CoolingCtrl_Update(Ctrl, &Snapshot, 1000U, 30U, 400, 600, &Out);
    CHECK(Out.Demand == 100U && Out.RelayRequest == TRUE && Out.SensorFault == TRUE);
}

static void TestSnapshotStore(void)
{
    SnapshotStore *Store = SnapshotStore_Create();
    Thermal_SnapshotType Snapshot;
    Thermal_SnapshotType Copy;
    const sint16 Temp[THERMAL_CHANNELS] = { 412, 500, 500, 320 };

    CHECK(Store != NULL);
    if (Store == NULL) {
        return;
    }
    SnapshotStore_Read(Store, &Copy);
    CHECK(Copy.Sequence == 0U && Copy.MaxChannel == THERMAL_NO_CHANNEL);

    SnapshotStore_Build(&Snapshot, 77U, Temp, 0x0FU);
    CHECK(Snapshot.MaxChannel == 1U && Snapshot.MaxTemp == 500); /* tie: lowest channel */
    SnapshotStore_Build(&Snapshot, 77U, Temp, 0x09U);
    CHECK(Snapshot.MaxChannel == 0U && Snapshot.MaxTemp == 412); /* only valid channels */
    SnapshotStore_Publish(Store, &Snapshot);
    SnapshotStore_Publish(Store, &Snapshot);
    SnapshotStore_Read(Store, &Copy);
    CHECK(Copy.Sequence == 2U && Copy.Timestamp == 77U && Copy.ValidMask == 0x09U);
}

/* ------------------------------------------------------------------------ */
/* ReleaseMon                                                               */
/* ------------------------------------------------------------------------ */

static void TestReleaseMon(void)
{
    ReleaseMon *Mon = ReleaseMon_Create(10000U, 72U);
    ReleaseMon_StatsType Stats;
    uint32 Stamp = 0xFFFFFFFFUL - 72U * 5000U; /* the counter wraps before the 2nd mark */

    CHECK(Mon != NULL);
    if (Mon == NULL) {
        return;
    }
    ReleaseMon_Mark(Mon, Stamp, FALSE);
    Stamp += 72U * 10000U;
    ReleaseMon_Mark(Mon, Stamp, FALSE);
    Stamp += 72U * 12000U;
    ReleaseMon_Mark(Mon, Stamp, TRUE);
    Stamp += 72U * 10U;
    ReleaseMon_Mark(Mon, Stamp, TRUE);
    ReleaseMon_Get(Mon, &Stats);
    CHECK(Stats.Releases == 4U);
    CHECK(Stats.GapMinUs == 10U && Stats.GapMaxUs == 12000U);
    CHECK(Stats.JitterMinUs == -9990 && Stats.JitterMaxUs == 2000);
    CHECK(Stats.Misses == 2U && Stats.TotalMisses == 2U);

    /* Reset request: visible at once, applied by the owner at its next mark. */
    ReleaseMon_RequestReset(Mon);
    ReleaseMon_Get(Mon, &Stats);
    CHECK(Stats.Releases == 0U && Stats.Misses == 0U && Stats.TotalMisses == 2U);
    Stamp += 72U * 10000U;
    ReleaseMon_Mark(Mon, Stamp, TRUE);
    ReleaseMon_Get(Mon, &Stats);
    CHECK(Stats.Releases == 1U && Stats.Misses == 1U && Stats.TotalMisses == 3U);
    Stamp += 72U * 10001U;
    ReleaseMon_Mark(Mon, Stamp, FALSE);
    ReleaseMon_Get(Mon, &Stats);
    CHECK(Stats.Releases == 2U && Stats.GapMinUs == 10001U && Stats.JitterMaxUs == 1);
}

/* ------------------------------------------------------------------------ */
/* TextFmt (byte-exact BASE strings)                                        */
/* ------------------------------------------------------------------------ */

static void TestTextFmt(void)
{
    TextFmt_BufType Text;
    TextFmt_TelemetryType Data;
    ReleaseMon_StatsType Stats;
    Thermal_ConfigType Config;
    char Line1[17];
    char Line2[17];
    const char *const Names[8] = { "Alarm", "Acq", "Ctrl", "Telem", "Cmd", "Lcd", "Stress", "Idle" };
    const uint8 Percent[8] = { 100, 70, 62, 58, 43, 46, 58, 82 };
    const sint16 Temp[THERMAL_CHANNELS] = { 412, 250, 280, 320 };
    uint32 Index;

    /* Telemetry */
    memset(&Data, 0, sizeof Data);
    SnapshotStore_Build(&Data.Snapshot, 0U, Temp, 0x0FU);
    Data.Mode = THERMAL_MODE_COOLING;
    Data.Demand = 7U;
    Data.Cpu = 9U;
    TextFmt_Telemetry(&Text, &Data);
    CHECK_STR(Text.Buf, "T,C,41.2,25.0,28.0,32.0,0,41.2,7,9,0,0,0,0\r\n");
    CHECK(Text.Overflow == FALSE && Text.Len == 44U);

    SnapshotStore_Build(&Data.Snapshot, 0U, Temp, 0x0EU);
    Data.Mode = THERMAL_MODE_NORMAL;
    TextFmt_Telemetry(&Text, &Data);
    CHECK_STR(Text.Buf, "T,N,--,25.0,28.0,32.0,3,32.0,7,9,0,0,0,0\r\n");

    SnapshotStore_Build(&Data.Snapshot, 0U, Temp, 0x00U);
    Data.Mode = THERMAL_MODE_SENSOR_FAULT;
    Data.Demand = 100U;
    Data.Cpu = 12U;
    Data.FaultSensor = 3U;
    Data.FaultDeadline = 4U;
    Data.FaultComm = 5U;
    Data.UrgentCount = 6U;
    TextFmt_Telemetry(&Text, &Data);
    CHECK_STR(Text.Buf, "T,F,--,--,--,--,-,--,100,12,3,4,5,6\r\n");

    {
        const sint16 Cold[THERMAL_CHANNELS] = { -5, -400, 1250, 0 };
        SnapshotStore_Build(&Data.Snapshot, 0U, Cold, 0x0FU);
    }
    Data.Mode = THERMAL_MODE_ALARM;
    TextFmt_Telemetry(&Text, &Data);
    CHECK_STR(Text.Buf, "T,A,-0.5,-40.0,125.0,0.0,2,125.0,100,12,3,4,5,6\r\n");

    /* Replies, CFG, STATS */
    TextFmt_Reply(&Text, "ACK ", "SET_LOW");
    CHECK_STR(Text.Buf, "ACK SET_LOW\r\n");
    TextFmt_Reply(&Text, "NACK ", "LOW_NOT_BELOW_HIGH");
    CHECK_STR(Text.Buf, "NACK LOW_NOT_BELOW_HIGH\r\n");

    Config.Low = 400;
    Config.High = 600;
    Config.SimInput[0] = 0;
    Config.SimInput[1] = 250;
    Config.SimInput[2] = -400;
    Config.SimInput[3] = 1250;
    Config.StressPercent = 0U;
    TextFmt_Config(&Text, &Config);
    CHECK_STR(Text.Buf, "CFG LOW=40.0 HIGH=60.0 SIM1=25.0 SIM2=-40.0 SIM3=125.0 STRESS=0\r\n");

    memset(&Stats, 0, sizeof Stats);
    TextFmt_StatsRelease(&Text, "ACQ", &Stats);
    CHECK_STR(Text.Buf, "STAT ACQ n=0 miss=0\r\n");
    Stats.Releases = 3U;
    Stats.GapMinUs = 10U;
    Stats.GapMaxUs = 1500123U;
    Stats.JitterMinUs = -9990;
    Stats.JitterMaxUs = 1490123;
    Stats.Misses = 150U;
    TextFmt_StatsRelease(&Text, "CTRL", &Stats);
    CHECK_STR(Text.Buf, "STAT CTRL n=3 gap=10..1500123us jit=-9990..1490123us miss=150\r\n");

    TextFmt_StatsCpu(&Text, 12U, 40U, 2U, 15U, 30U);
    CHECK_STR(Text.Buf, "STAT CPU now=12% peak=40% URG n=2 lat_last=15us lat_max=30us\r\n");
    TextFmt_StatsStack(&Text, Names, Percent, 8U);
    CHECK_STR(Text.Buf, "STAT STACK Alarm=100% Acq=70% Ctrl=62% Telem=58% Cmd=43% Lcd=46%"
                        " Stress=58% Idle=82%\r\n");
    CHECK(Text.Overflow == FALSE);
    TextFmt_StatsHeap(&Text, 1448U, 0U, 1U, 72000000U);
    CHECK_STR(Text.Buf, "STAT HEAP free=1448 txdrop=0 adcerr=1 sysclk=72000000\r\n");

    /* Overflow detection */
    TextFmt_Clear(&Text);
    for (Index = 0U; Index < 200U; ++Index) {
        TextFmt_AddChar(&Text, 'x');
    }
    CHECK(Text.Overflow == TRUE && Text.Len == TEXT_FMT_MAX - 1U);
    CHECK(strlen(Text.Buf) == TEXT_FMT_MAX - 1U);
    TextFmt_AddSint(&Text, -1);
    CHECK(Text.Len == TEXT_FMT_MAX - 1U);
    TextFmt_Clear(&Text);
    TextFmt_AddSint(&Text, (sint32)(-2147483647 - 1));
    CHECK_STR(Text.Buf, "-2147483648");

    /* LCD lines: exactly 16 characters */
    SnapshotStore_Build(&Data.Snapshot, 0U, Temp, 0x0FU);
    TextFmt_LcdLines(Line1, Line2, THERMAL_MODE_COOLING, 37U, &Data.Snapshot);
    CHECK_STR(Line1, "M:COOL  Dem: 37%");
    CHECK_STR(Line2, "Tmax CH0   41.2C");
    TextFmt_LcdLines(Line1, Line2, THERMAL_MODE_ALARM, 100U, &Data.Snapshot);
    CHECK_STR(Line1, "M:ALRM  Dem:100%");
    TextFmt_LcdLines(Line1, Line2, THERMAL_MODE_NORMAL, 0U, &Data.Snapshot);
    CHECK_STR(Line1, "M:NORM  Dem:  0%");
    SnapshotStore_Build(&Data.Snapshot, 0U, Temp, 0x00U);
    TextFmt_LcdLines(Line1, Line2, THERMAL_MODE_SENSOR_FAULT, 100U, &Data.Snapshot);
    CHECK_STR(Line1, "M:FALT  Dem:100%");
    CHECK_STR(Line2, "Tmax CH-     --C");
    {
        const sint16 Neg[THERMAL_CHANNELS] = { 0, 0, -400, 0 };
        SnapshotStore_Build(&Data.Snapshot, 0U, Neg, 0x04U);
    }
    TextFmt_LcdLines(Line1, Line2, THERMAL_MODE_NORMAL, 0U, &Data.Snapshot);
    CHECK_STR(Line2, "Tmax CH2  -40.0C");
    {
        const sint16 Hot[THERMAL_CHANNELS] = { 0, 0, 0, 1250 };
        SnapshotStore_Build(&Data.Snapshot, 0U, Hot, 0x08U);
    }
    TextFmt_LcdLines(Line1, Line2, THERMAL_MODE_NORMAL, 0U, &Data.Snapshot);
    CHECK_STR(Line2, "Tmax CH3  125.0C");
    CHECK(strlen(Line1) == 16U && strlen(Line2) == 16U);
}

static void TestTimeUtil(void)
{
    CHECK(Time_Elapsed(5U, 0xFFFFFFFBUL) == 10U);
    CHECK(Time_HasElapsed(5U, 0xFFFFFFFBUL, 10U) == TRUE);
    CHECK(Time_HasElapsed(4U, 0xFFFFFFFBUL, 10U) == FALSE);
}

int main(void)
{
    TestTimeUtil();
    TestTempFilter();
    TestThermalModel();
    TestAlarmSeq();
    TestCommandAndConfig();
    TestLineAsm();
    TestLcdWriter();
    TestCoolingCtrl();
    TestSnapshotStore();
    TestReleaseMon();
    TestTextFmt();

    printf("host tests: %u passed, %u failed\n", g_pass, g_fail);
    return (g_fail == 0U) ? 0 : 1;
}
