#ifndef COMMAND_H
#define COMMAND_H

#include "Std_Types.h"

/* Pure, re-entrant command parser (no static state): safe from any task and
 * from the USART1 ISR. Checks syntax and value ranges; the relational
 * check low < high needs the current configuration and is done by
 * ThermalConfig. Keywords are case-insensitive. */

typedef enum {
    COMMAND_NONE = 0,     /* blank line: no reply */
    COMMAND_ERROR,        /* rejected: see Reason */
    COMMAND_SET_LOW,
    COMMAND_SET_HIGH,
    COMMAND_SET_SIM_CH,
    COMMAND_INJECT_FAULT,
    COMMAND_CLEAR_FAULT,
    COMMAND_GET_CFG,
    COMMAND_STATS,
    COMMAND_STATS_RESET,
    COMMAND_STRESS
} Command_IdType;

typedef enum {
    COMMAND_REASON_NONE = 0,
    COMMAND_REASON_UNKNOWN_CMD,
    COMMAND_REASON_SYNTAX,
    COMMAND_REASON_RANGE,
    COMMAND_REASON_LOW_NOT_BELOW_HIGH,
    COMMAND_REASON_CHANNEL,
    COMMAND_REASON_TOO_LONG,
    COMMAND_REASON_RX_ERROR
} Command_ReasonType;

typedef struct {
    Command_IdType Id;
    Command_ReasonType Reason; /* set when Id == COMMAND_ERROR */
    uint8 Channel;             /* SET_SIM_CH: 1..3 */
    sint32 Value;              /* tenths for SET_*, percent for STRESS */
} Command_ParsedType;

#define COMMAND_LINE_MAX 32U

void Command_Parse(const char *Line, Command_ParsedType *Parsed);

/* TRUE if Line is exactly INJECT_FAULT (any case, surrounding blanks). The
 * ISR uses it for the urgent path; Command_Parse agrees with it. */
boolean Command_IsInjectFault(const char *Line);

/* Keyword used in "ACK <name>" and the text used in "NACK <reason>". */
const char *Command_Name(Command_IdType Id);
const char *Command_ReasonText(Command_ReasonType Reason);

#endif
