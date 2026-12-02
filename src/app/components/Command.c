#include "Command.h"
#include "ThermalTypes.h"

#include <string.h>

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
