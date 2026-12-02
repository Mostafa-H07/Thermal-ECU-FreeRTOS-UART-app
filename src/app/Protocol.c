/* =============================================================================
 * Protocol.c - UART protocol, configuration and all text output
 *
 * Pure C: no FreeRTOS, no hardware; tested on the PC. LineAsm runs in the
 * USART1 ISR, everything else in tasks.
 *
 * Contents
 *   SECTION 1  Line assembly (LineAsm), ISR side
 *   SECTION 2  Command parser (Command)
 *   SECTION 3  Configuration store (ThermalConfig), validated
 *   SECTION 4  Text output (TextFmt): telemetry, CFG, STATS, LCD
 *   SECTION 5  LCD writer (LcdWriter): one byte per step
 * ============================================================================= */
#include "Protocol.h"

#include <string.h>

/* =============================================================================
 * SECTION 1: LINE ASSEMBLY (LineAsm)
 * What:  builds command lines byte by byte: '\r' ignored, '\n' ends a line; >
 *        32 characters is TOO_LONG, a UART error marks the line RX_ERROR;
 *        empty lines are dropped.
 * Why:   the ISR hands complete lines (by value) to the Command task.
 * Owner: USART1 RX ISR only.
 * ============================================================================= */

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

/* =============================================================================
 * SECTION 2: COMMAND PARSER (Command)
 * What:  case-insensitive keywords, syntax and range checks, NACK reasons;
 *        also spots INJECT_FAULT for the ISR.
 * Why:   no static state, so the same parser is safe in a task and in the ISR.
 * Owner: Command task and USART1 RX ISR (re-entrant).
 * ============================================================================= */

#define COMMAND_MAX_TOKENS 4U

#define PARSE_OK      0U
#define PARSE_SYNTAX  1U
#define PARSE_RANGE   2U

static char Command_ToUpper(char Character)
{
    return (Character >= 'a' && Character <= 'z') ? (char)(Character - 'a' + 'A') : Character;
}

static boolean Command_IsSpace(char Character)
{
    return (Character == ' ' || Character == '\t') ? TRUE : FALSE;
}

boolean Command_IsInjectFault(const char *Line)
{
    static const char Keyword[] = "INJECT_FAULT";
    uint8 Index = 0U;

    while (Command_IsSpace(*Line) == TRUE) {
        ++Line;
    }
    while (Keyword[Index] != '\0') {
        if (Command_ToUpper(Line[Index]) != Keyword[Index]) {
            return FALSE;
        }
        ++Index;
    }
    Line += Index;
    while (Command_IsSpace(*Line) == TRUE) {
        ++Line;
    }
    return (*Line == '\0') ? TRUE : FALSE;
}

/* Split Line in place on blanks. Returns the token count, or MaxTokens + 1
 * when there are more tokens than fit. */
static uint8 Command_Tokenize(char *Line, char *Tokens[], uint8 MaxTokens)
{
    uint8 Count = 0U;

    for (;;) {
        while (Command_IsSpace(*Line) == TRUE) {
            *Line = '\0';
            ++Line;
        }
        if (*Line == '\0') {
            return Count;
        }
        if (Count == MaxTokens) {
            return (uint8)(MaxTokens + 1U);
        }
        Tokens[Count] = Line;
        ++Count;
        while (*Line != '\0' && Command_IsSpace(*Line) == FALSE) {
            ++Line;
        }
    }
}

/* "[+|-]digits[.digit]" -> tenths. More than 5 integer digits is RANGE. */
static uint8 Command_ParseTenths(const char *Str, sint32 *Tenths)
{
    boolean Negative = FALSE;
    uint8 IntDigits = 0U;
    sint32 Value = 0;

    if (*Str == '+' || *Str == '-') {
        Negative = (*Str == '-') ? TRUE : FALSE;
        ++Str;
    }
    while (*Str >= '0' && *Str <= '9') {
        if (IntDigits < 5U) {
            Value = Value * 10 + (sint32)(*Str - '0');
        }
        ++IntDigits;
        ++Str;
    }
    if (IntDigits == 0U) {
        return PARSE_SYNTAX;
    }
    Value *= 10;
    if (*Str == '.') {
        ++Str;
        if (*Str < '0' || *Str > '9') {
            return PARSE_SYNTAX; /* "40." */
        }
        Value += (sint32)(*Str - '0');
        ++Str;
    }
    if (*Str != '\0') {
        return PARSE_SYNTAX; /* trailing junk or a second fractional digit */
    }
    if (IntDigits > 5U) {
        return PARSE_RANGE;
    }
    *Tenths = (Negative == TRUE) ? -Value : Value;
    return PARSE_OK;
}

/* Plain unsigned decimal integer, at most 5 digits. */
static uint8 Command_ParseUint(const char *Str, uint32 *Value)
{
    uint8 Digits = 0U;
    uint32 Result = 0U;

    while (*Str >= '0' && *Str <= '9') {
        if (Digits < 5U) {
            Result = Result * 10U + (uint32)(*Str - '0');
        }
        ++Digits;
        ++Str;
    }
    if (Digits == 0U || *Str != '\0') {
        return PARSE_SYNTAX;
    }
    if (Digits > 5U) {
        return PARSE_RANGE;
    }
    *Value = Result;
    return PARSE_OK;
}

static void Command_Reject(Command_ParsedType *Parsed, Command_ReasonType Reason)
{
    Parsed->Id = COMMAND_ERROR;
    Parsed->Reason = Reason;
}

static Command_ReasonType Command_ParseReason(uint8 Result)
{
    return (Result == PARSE_RANGE) ? COMMAND_REASON_RANGE : COMMAND_REASON_SYNTAX;
}

static void Command_ParseThreshold(char *Tokens[], uint8 Count, Command_IdType Id,
                                   Command_ParsedType *Parsed)
{
    sint32 Value = 0;
    uint8 Result;

    if (Count != 2U) {
        Command_Reject(Parsed, COMMAND_REASON_SYNTAX);
        return;
    }
    Result = Command_ParseTenths(Tokens[1], &Value);
    if (Result != PARSE_OK) {
        Command_Reject(Parsed, Command_ParseReason(Result));
        return;
    }
    if (Value < THERMAL_THRESHOLD_MIN || Value > THERMAL_THRESHOLD_MAX) {
        Command_Reject(Parsed, COMMAND_REASON_RANGE);
        return;
    }
    Parsed->Id = Id;
    Parsed->Value = Value;
}

static void Command_ParseSimChannel(char *Tokens[], uint8 Count, Command_ParsedType *Parsed)
{
    uint32 Channel = 0U;
    sint32 Value = 0;
    uint8 Result;

    if (Count != 3U) {
        Command_Reject(Parsed, COMMAND_REASON_SYNTAX);
        return;
    }
    Result = Command_ParseUint(Tokens[1], &Channel);
    if (Result == PARSE_SYNTAX) {
        Command_Reject(Parsed, COMMAND_REASON_SYNTAX);
        return;
    }
    if (Result != PARSE_OK || Channel < THERMAL_FIRST_SIM_CHANNEL
            || Channel >= THERMAL_CHANNELS) {
        Command_Reject(Parsed, COMMAND_REASON_CHANNEL);
        return;
    }
    Result = Command_ParseTenths(Tokens[2], &Value);
    if (Result != PARSE_OK) {
        Command_Reject(Parsed, Command_ParseReason(Result));
        return;
    }
    if (Value < THERMAL_SIM_MIN || Value > THERMAL_SIM_MAX) {
        Command_Reject(Parsed, COMMAND_REASON_RANGE);
        return;
    }
    Parsed->Id = COMMAND_SET_SIM_CH;
    Parsed->Channel = (uint8)Channel;
    Parsed->Value = Value;
}

static void Command_ParseStress(char *Tokens[], uint8 Count, Command_ParsedType *Parsed)
{
    uint32 Percent = 0U;
    uint8 Result;

    if (Count != 2U) {
        Command_Reject(Parsed, COMMAND_REASON_SYNTAX);
        return;
    }
    Result = Command_ParseUint(Tokens[1], &Percent);
    if (Result != PARSE_OK) {
        Command_Reject(Parsed, Command_ParseReason(Result));
        return;
    }
    if (Percent > THERMAL_STRESS_MAX) {
        Command_Reject(Parsed, COMMAND_REASON_RANGE);
        return;
    }
    Parsed->Id = COMMAND_STRESS;
    Parsed->Value = (sint32)Percent;
}

/* Commands without arguments. */
static const struct {
    const char *Keyword;
    Command_IdType Id;
} Command_NoArgTable[] = {
    { "INJECT_FAULT", COMMAND_INJECT_FAULT },
    { "CLEAR_FAULT",  COMMAND_CLEAR_FAULT },
    { "GET_CFG",      COMMAND_GET_CFG },
    { "STATS",        COMMAND_STATS },
    { "STATS_RESET",  COMMAND_STATS_RESET }
};

void Command_Parse(const char *Line, Command_ParsedType *Parsed)
{
    char Buffer[COMMAND_LINE_MAX + 1U];
    char *Tokens[COMMAND_MAX_TOKENS];
    uint8 Count;
    uint8 Index;

    Parsed->Id = COMMAND_NONE;
    Parsed->Reason = COMMAND_REASON_NONE;
    Parsed->Channel = 0U;
    Parsed->Value = 0;

    /* Local upper-case copy: re-entrant, the caller's line is not modified. */
    for (Index = 0U; Line[Index] != '\0'; ++Index) {
        if (Index >= COMMAND_LINE_MAX) {
            Command_Reject(Parsed, COMMAND_REASON_TOO_LONG);
            return;
        }
        Buffer[Index] = Command_ToUpper(Line[Index]);
    }
    Buffer[Index] = '\0';

    Count = Command_Tokenize(Buffer, Tokens, COMMAND_MAX_TOKENS);
    if (Count == 0U) {
        return; /* blank line */
    }
    if (Count > COMMAND_MAX_TOKENS) {
        Command_Reject(Parsed, COMMAND_REASON_SYNTAX);
        return;
    }

    if (strcmp(Tokens[0], "SET_LOW") == 0) {
        Command_ParseThreshold(Tokens, Count, COMMAND_SET_LOW, Parsed);
        return;
    }
    if (strcmp(Tokens[0], "SET_HIGH") == 0) {
        Command_ParseThreshold(Tokens, Count, COMMAND_SET_HIGH, Parsed);
        return;
    }
    if (strcmp(Tokens[0], "SET_SIM_CH") == 0) {
        Command_ParseSimChannel(Tokens, Count, Parsed);
        return;
    }
    if (strcmp(Tokens[0], "STRESS") == 0) {
        Command_ParseStress(Tokens, Count, Parsed);
        return;
    }
    for (Index = 0U; Index < (uint8)(sizeof(Command_NoArgTable) / sizeof(Command_NoArgTable[0]));
            ++Index) {
        if (strcmp(Tokens[0], Command_NoArgTable[Index].Keyword) == 0) {
            if (Count == 1U) {
                Parsed->Id = Command_NoArgTable[Index].Id;
            } else {
                Command_Reject(Parsed, COMMAND_REASON_SYNTAX);
            }
            return;
        }
    }
    Command_Reject(Parsed, COMMAND_REASON_UNKNOWN_CMD);
}

const char *Command_Name(Command_IdType Id)
{
    switch (Id) {
        case COMMAND_SET_LOW:      return "SET_LOW";
        case COMMAND_SET_HIGH:     return "SET_HIGH";
        case COMMAND_SET_SIM_CH:   return "SET_SIM_CH";
        case COMMAND_INJECT_FAULT: return "INJECT_FAULT";
        case COMMAND_CLEAR_FAULT:  return "CLEAR_FAULT";
        case COMMAND_GET_CFG:      return "GET_CFG";
        case COMMAND_STATS:        return "STATS";
        case COMMAND_STATS_RESET:  return "STATS_RESET";
        case COMMAND_STRESS:       return "STRESS";
        case COMMAND_NONE:
        case COMMAND_ERROR:
        default:                   return "";
    }
}

const char *Command_ReasonText(Command_ReasonType Reason)
{
    switch (Reason) {
        case COMMAND_REASON_UNKNOWN_CMD:        return "UNKNOWN_CMD";
        case COMMAND_REASON_SYNTAX:             return "SYNTAX";
        case COMMAND_REASON_RANGE:              return "RANGE";
        case COMMAND_REASON_LOW_NOT_BELOW_HIGH: return "LOW_NOT_BELOW_HIGH";
        case COMMAND_REASON_CHANNEL:            return "CHANNEL";
        case COMMAND_REASON_TOO_LONG:           return "TOO_LONG";
        case COMMAND_REASON_RX_ERROR:           return "RX_ERROR";
        case COMMAND_REASON_NONE:
        default:                                return "";
    }
}

/* =============================================================================
 * SECTION 3: CONFIGURATION STORE (ThermalConfig)
 * What:  thresholds, simulation inputs and stress level, with validated
 *        setters.
 * Why:   each setter checks and applies in one critical section, so a rejected
 *        command changes nothing and nobody sees low >= high.
 * Owner: Command task writes; Acquisition, Control and Stress read copies.
 * ============================================================================= */

#ifndef THERMAL_CONFIG_POOL_SIZE
#define THERMAL_CONFIG_POOL_SIZE 1U
#endif

struct ThermalConfig {
    Thermal_ConfigType Data;
    boolean InUse;
};

static ThermalConfig ThermalConfig_Pool[THERMAL_CONFIG_POOL_SIZE];

ThermalConfig *ThermalConfig_Create(void)
{
    ThermalConfig *Result = NULL;
    uint32 Index;

    PLATFORM_CRITICAL_ENTER();
    for (Index = 0U; Index < THERMAL_CONFIG_POOL_SIZE; ++Index) {
        if (ThermalConfig_Pool[Index].InUse == FALSE) {
            ThermalConfig_Pool[Index].InUse = TRUE;
            Result = &ThermalConfig_Pool[Index];
            break;
        }
    }
    PLATFORM_CRITICAL_EXIT();

    if (Result != NULL) {
        Result->Data.Low = THERMAL_LOW_DEFAULT;
        Result->Data.High = THERMAL_HIGH_DEFAULT;
        Result->Data.SimInput[0] = 0;
        Result->Data.SimInput[1] = 250;
        Result->Data.SimInput[2] = 280;
        Result->Data.SimInput[3] = 320;
        Result->Data.StressPercent = 0U;
    }
    return Result;
}

void ThermalConfig_Get(const ThermalConfig *Config, Thermal_ConfigType *Copy)
{
    PLATFORM_ASSERT(Config != NULL && Copy != NULL);
    PLATFORM_CRITICAL_ENTER();
    *Copy = Config->Data;
    PLATFORM_CRITICAL_EXIT();
}

ThermalConfig_ResultType ThermalConfig_SetLow(ThermalConfig *Config, sint32 Tenths)
{
    ThermalConfig_ResultType Result = THERMAL_CONFIG_ORDER;

    PLATFORM_ASSERT(Config != NULL);
    if (Tenths < THERMAL_THRESHOLD_MIN || Tenths > THERMAL_THRESHOLD_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    /* Compare with the other threshold and apply in one step. */
    PLATFORM_CRITICAL_ENTER();
    if (Tenths < Config->Data.High) {
        Config->Data.Low = (sint16)Tenths;
        Result = THERMAL_CONFIG_OK;
    }
    PLATFORM_CRITICAL_EXIT();
    return Result;
}

ThermalConfig_ResultType ThermalConfig_SetHigh(ThermalConfig *Config, sint32 Tenths)
{
    ThermalConfig_ResultType Result = THERMAL_CONFIG_ORDER;

    PLATFORM_ASSERT(Config != NULL);
    if (Tenths < THERMAL_THRESHOLD_MIN || Tenths > THERMAL_THRESHOLD_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    PLATFORM_CRITICAL_ENTER();
    if (Tenths > Config->Data.Low) {
        Config->Data.High = (sint16)Tenths;
        Result = THERMAL_CONFIG_OK;
    }
    PLATFORM_CRITICAL_EXIT();
    return Result;
}

ThermalConfig_ResultType ThermalConfig_SetSimInput(ThermalConfig *Config, uint8 Channel,
                                                   sint32 Tenths)
{
    PLATFORM_ASSERT(Config != NULL);
    if (Channel < THERMAL_FIRST_SIM_CHANNEL || Channel >= THERMAL_CHANNELS) {
        return THERMAL_CONFIG_CHANNEL;
    }
    if (Tenths < THERMAL_SIM_MIN || Tenths > THERMAL_SIM_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    PLATFORM_CRITICAL_ENTER();
    Config->Data.SimInput[Channel] = (sint16)Tenths;
    PLATFORM_CRITICAL_EXIT();
    return THERMAL_CONFIG_OK;
}

ThermalConfig_ResultType ThermalConfig_SetStress(ThermalConfig *Config, uint32 Percent)
{
    PLATFORM_ASSERT(Config != NULL);
    if (Percent > THERMAL_STRESS_MAX) {
        return THERMAL_CONFIG_RANGE;
    }
    PLATFORM_CRITICAL_ENTER();
    Config->Data.StressPercent = (uint8)Percent;
    PLATFORM_CRITICAL_EXIT();
    return THERMAL_CONFIG_OK;
}

/* =============================================================================
 * SECTION 4: TEXT OUTPUT (TextFmt)
 * What:  every string the ECU sends: telemetry, ACK/NACK, CFG, STATS lines and
 *        the two LCD lines, without printf.
 * Why:   one place for the output format; byte-exact with the first version.
 * Owner: caller-owned buffers, no shared state.
 * ============================================================================= */

uint8 TextFmt_Uint(char *Out, uint32 Value)
{
    char Digits[10];
    uint8 Count = 0U;
    uint8 Index;

    do {
        Digits[Count] = (char)('0' + (char)(Value % 10U));
        ++Count;
        Value /= 10U;
    } while (Value != 0U);

    for (Index = 0U; Index < Count; ++Index) {
        Out[Index] = Digits[Count - 1U - Index];
    }
    return Count;
}

static uint8 TextFmt_Sint(char *Out, sint32 Value)
{
    if (Value < 0) {
        Out[0] = '-';
        /* -(Value + 1) + 1 avoids overflow for INT32_MIN. */
        return (uint8)(1U + TextFmt_Uint(&Out[1], (uint32)(-(Value + 1)) + 1U));
    }
    return TextFmt_Uint(Out, (uint32)Value);
}

uint8 TextFmt_Tenths(char *Out, sint32 Tenths)
{
    uint8 Len = 0U;
    uint32 Magnitude;

    if (Tenths < 0) {
        Out[Len] = '-';
        ++Len;
        Magnitude = (uint32)(-(Tenths + 1)) + 1U;
    } else {
        Magnitude = (uint32)Tenths;
    }
    Len = (uint8)(Len + TextFmt_Uint(&Out[Len], Magnitude / 10U));
    Out[Len] = '.';
    ++Len;
    Out[Len] = (char)('0' + (char)(Magnitude % 10U));
    ++Len;
    return Len;
}

void TextFmt_Clear(TextFmt_BufType *Text)
{
    Text->Len = 0U;
    Text->Overflow = FALSE;
    Text->Buf[0] = '\0';
}

void TextFmt_AddRaw(TextFmt_BufType *Text, const char *Src, uint8 Len)
{
    uint8 Index;

    for (Index = 0U; Index < Len; ++Index) {
        if (Text->Len >= (TEXT_FMT_MAX - 1U)) {
            Text->Overflow = TRUE;
            break;
        }
        Text->Buf[Text->Len] = Src[Index];
        ++Text->Len;
    }
    Text->Buf[Text->Len] = '\0';
}

void TextFmt_AddStr(TextFmt_BufType *Text, const char *Str)
{
    size_t Len = strlen(Str);
    TextFmt_AddRaw(Text, Str, (uint8)((Len > 0xFFU) ? 0xFFU : Len));
}

void TextFmt_AddChar(TextFmt_BufType *Text, char Character)
{
    TextFmt_AddRaw(Text, &Character, 1U);
}

void TextFmt_AddUint(TextFmt_BufType *Text, uint32 Value)
{
    char Tmp[12];
    TextFmt_AddRaw(Text, Tmp, TextFmt_Uint(Tmp, Value));
}

void TextFmt_AddSint(TextFmt_BufType *Text, sint32 Value)
{
    char Tmp[12];
    TextFmt_AddRaw(Text, Tmp, TextFmt_Sint(Tmp, Value));
}

void TextFmt_AddTenths(TextFmt_BufType *Text, sint32 Tenths)
{
    char Tmp[12];
    TextFmt_AddRaw(Text, Tmp, TextFmt_Tenths(Tmp, Tenths));
}

void TextFmt_AddPadded(TextFmt_BufType *Text, const char *Src, uint8 Len, uint8 Width)
{
    while (Width > Len) {
        TextFmt_AddChar(Text, ' ');
        --Width;
    }
    TextFmt_AddRaw(Text, Src, Len);
}

void TextFmt_Reply(TextFmt_BufType *Text, const char *Prefix, const char *Word)
{
    TextFmt_Clear(Text);
    TextFmt_AddStr(Text, Prefix);
    TextFmt_AddStr(Text, Word);
    TextFmt_AddStr(Text, "\r\n");
}

void TextFmt_Telemetry(TextFmt_BufType *Text, const TextFmt_TelemetryType *Data)
{
    const Thermal_SnapshotType *Snapshot = &Data->Snapshot;
    uint8 Channel;

    TextFmt_Clear(Text);
    TextFmt_AddStr(Text, "T,");
    TextFmt_AddChar(Text, (char)Data->Mode);
    for (Channel = 0U; Channel < THERMAL_CHANNELS; ++Channel) {
        TextFmt_AddChar(Text, ',');
        if ((Snapshot->ValidMask & (1U << Channel)) != 0U) {
            TextFmt_AddTenths(Text, Snapshot->Temp[Channel]);
        } else {
            TextFmt_AddStr(Text, "--");
        }
    }
    TextFmt_AddChar(Text, ',');
    if (Snapshot->MaxChannel != THERMAL_NO_CHANNEL) {
        TextFmt_AddUint(Text, Snapshot->MaxChannel);
        TextFmt_AddChar(Text, ',');
        TextFmt_AddTenths(Text, Snapshot->MaxTemp);
    } else {
        TextFmt_AddStr(Text, "-,--");
    }
    TextFmt_AddChar(Text, ',');
    TextFmt_AddUint(Text, Data->Demand);
    TextFmt_AddChar(Text, ',');
    TextFmt_AddUint(Text, Data->Cpu);
    TextFmt_AddChar(Text, ',');
    TextFmt_AddUint(Text, Data->FaultSensor);
    TextFmt_AddChar(Text, ',');
    TextFmt_AddUint(Text, Data->FaultDeadline);
    TextFmt_AddChar(Text, ',');
    TextFmt_AddUint(Text, Data->FaultComm);
    TextFmt_AddChar(Text, ',');
    TextFmt_AddUint(Text, Data->UrgentCount);
    TextFmt_AddStr(Text, "\r\n");
}

void TextFmt_Config(TextFmt_BufType *Text, const Thermal_ConfigType *Config)
{
    uint8 Channel;

    TextFmt_Clear(Text);
    TextFmt_AddStr(Text, "CFG LOW=");
    TextFmt_AddTenths(Text, Config->Low);
    TextFmt_AddStr(Text, " HIGH=");
    TextFmt_AddTenths(Text, Config->High);
    for (Channel = THERMAL_FIRST_SIM_CHANNEL; Channel < THERMAL_CHANNELS; ++Channel) {
        TextFmt_AddStr(Text, " SIM");
        TextFmt_AddUint(Text, Channel);
        TextFmt_AddChar(Text, '=');
        TextFmt_AddTenths(Text, Config->SimInput[Channel]);
    }
    TextFmt_AddStr(Text, " STRESS=");
    TextFmt_AddUint(Text, Config->StressPercent);
    TextFmt_AddStr(Text, "\r\n");
}

void TextFmt_StatsRelease(TextFmt_BufType *Text, const char *Name,
                          const ReleaseMon_StatsType *Stats)
{
    TextFmt_Clear(Text);
    TextFmt_AddStr(Text, "STAT ");
    TextFmt_AddStr(Text, Name);
    TextFmt_AddStr(Text, " n=");
    TextFmt_AddUint(Text, Stats->Releases);
    if (Stats->Releases > 1U) {
        TextFmt_AddStr(Text, " gap=");
        TextFmt_AddUint(Text, Stats->GapMinUs);
        TextFmt_AddStr(Text, "..");
        TextFmt_AddUint(Text, Stats->GapMaxUs);
        TextFmt_AddStr(Text, "us jit=");
        TextFmt_AddSint(Text, Stats->JitterMinUs);
        TextFmt_AddStr(Text, "..");
        TextFmt_AddSint(Text, Stats->JitterMaxUs);
        TextFmt_AddStr(Text, "us");
    }
    TextFmt_AddStr(Text, " miss=");
    TextFmt_AddUint(Text, Stats->Misses);
    TextFmt_AddStr(Text, "\r\n");
}

void TextFmt_StatsCpu(TextFmt_BufType *Text, uint8 CpuNow, uint8 CpuPeak,
                      uint32 UrgentCount, uint32 LatencyLastUs, uint32 LatencyMaxUs)
{
    TextFmt_Clear(Text);
    TextFmt_AddStr(Text, "STAT CPU now=");
    TextFmt_AddUint(Text, CpuNow);
    TextFmt_AddStr(Text, "% peak=");
    TextFmt_AddUint(Text, CpuPeak);
    TextFmt_AddStr(Text, "% URG n=");
    TextFmt_AddUint(Text, UrgentCount);
    TextFmt_AddStr(Text, " lat_last=");
    TextFmt_AddUint(Text, LatencyLastUs);
    TextFmt_AddStr(Text, "us lat_max=");
    TextFmt_AddUint(Text, LatencyMaxUs);
    TextFmt_AddStr(Text, "us\r\n");
}

void TextFmt_StatsStack(TextFmt_BufType *Text, const char *const Names[],
                        const uint8 FreePercent[], uint8 Count)
{
    uint8 Index;

    TextFmt_Clear(Text);
    TextFmt_AddStr(Text, "STAT STACK");
    for (Index = 0U; Index < Count; ++Index) {
        TextFmt_AddChar(Text, ' ');
        TextFmt_AddStr(Text, Names[Index]);
        TextFmt_AddChar(Text, '=');
        TextFmt_AddUint(Text, FreePercent[Index]);
        TextFmt_AddChar(Text, '%');
    }
    TextFmt_AddStr(Text, "\r\n");
}

void TextFmt_StatsHeap(TextFmt_BufType *Text, uint32 FreeBytes, uint32 TxDropped,
                       uint32 AdcErrors, uint32 SysClockHz)
{
    TextFmt_Clear(Text);
    TextFmt_AddStr(Text, "STAT HEAP free=");
    TextFmt_AddUint(Text, FreeBytes);
    TextFmt_AddStr(Text, " txdrop=");
    TextFmt_AddUint(Text, TxDropped);
    TextFmt_AddStr(Text, " adcerr=");
    TextFmt_AddUint(Text, AdcErrors);
    TextFmt_AddStr(Text, " sysclk=");
    TextFmt_AddUint(Text, SysClockHz);
    TextFmt_AddStr(Text, "\r\n");
}

static void TextFmt_CopyLcdLine(char *Line, const TextFmt_BufType *Text)
{
    uint8 Index;

    /* Exactly 16 cells: pad with spaces, cut anything longer. */
    for (Index = 0U; Index < TEXT_FMT_LCD_COLUMNS; ++Index) {
        Line[Index] = (Index < Text->Len) ? Text->Buf[Index] : ' ';
    }
    Line[TEXT_FMT_LCD_COLUMNS] = '\0';
}

void TextFmt_LcdLines(char Line1[TEXT_FMT_LCD_COLUMNS + 1U], char Line2[TEXT_FMT_LCD_COLUMNS + 1U],
                      Thermal_ModeType Mode, uint8 Demand, const Thermal_SnapshotType *Snapshot)
{
    TextFmt_BufType Text;
    const char *ModeText;
    char Tmp[12];

    switch (Mode) {
        case THERMAL_MODE_ALARM:        ModeText = "ALRM"; break;
        case THERMAL_MODE_SENSOR_FAULT: ModeText = "FALT"; break;
        case THERMAL_MODE_COOLING:      ModeText = "COOL"; break;
        case THERMAL_MODE_NORMAL:
        default:                        ModeText = "NORM"; break;
    }

    /* "M:COOL  Dem: 37%" */
    TextFmt_Clear(&Text);
    TextFmt_AddStr(&Text, "M:");
    TextFmt_AddStr(&Text, ModeText);
    TextFmt_AddStr(&Text, "  Dem:");
    TextFmt_AddPadded(&Text, Tmp, TextFmt_Uint(Tmp, Demand), 3U);
    TextFmt_AddChar(&Text, '%');
    TextFmt_CopyLcdLine(Line1, &Text);

    /* "Tmax CH0   41.2C" */
    TextFmt_Clear(&Text);
    TextFmt_AddStr(&Text, "Tmax CH");
    if (Snapshot->MaxChannel != THERMAL_NO_CHANNEL) {
        TextFmt_AddChar(&Text, (char)('0' + (char)Snapshot->MaxChannel));
        TextFmt_AddPadded(&Text, Tmp, TextFmt_Tenths(Tmp, Snapshot->MaxTemp), 7U);
    } else {
        TextFmt_AddChar(&Text, '-');
        TextFmt_AddPadded(&Text, "--", 2U, 7U);
    }
    TextFmt_AddChar(&Text, 'C');
    TextFmt_CopyLcdLine(Line2, &Text);
}

/* =============================================================================
 * SECTION 5: LCD WRITER (LcdWriter)
 * What:  copies two 16-character lines, then each step writes exactly one LCD
 *        byte (0x80, 16 chars, 0xC0, 16 chars = 34 steps).
 * Why:   replaces a ~2 ms busy refresh with short, bounded steps.
 * Owner: Display task only.
 * ============================================================================= */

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
