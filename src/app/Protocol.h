/* =============================================================================
 * Protocol.h - UART protocol, configuration and all text output
 *
 * Pure C: no FreeRTOS, no hardware; tested on the PC.
 *
 * Contents
 *   SECTION 1  Line assembly (LineAsm), ISR side
 *   SECTION 2  Command parser (Command)
 *   SECTION 3  Configuration store (ThermalConfig), validated
 *   SECTION 4  Text output (TextFmt): telemetry, CFG, STATS, LCD
 *   SECTION 5  LCD writer (LcdWriter): one byte per step
 * ============================================================================= */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "App.h"

/* =============================================================================
 * SECTION 1: LINE ASSEMBLY (LineAsm)
 * ============================================================================= */

/* UART line assembly, one byte at a time (called from the USART1 RX ISR).
 * '\r' is ignored, '\n' ends a line. Lines longer than 32 characters are
 * reported TOO_LONG; a byte with a framing/noise/parity/overrun error marks
 * the whole line RX_ERROR. Empty lines are dropped. Opaque; owned by the ISR. */
typedef struct LineAsm LineAsm;

LineAsm *LineAsm_Create(void);

/* Feed one byte. When a line completes, fills *Line and returns its status;
 * otherwise returns LINE_ASM_NONE and leaves *Line untouched. */
uint8 LineAsm_PushByte(LineAsm *Asm, uint8 Byte, boolean HasError, LineAsm_LineType *Line);

/* =============================================================================
 * SECTION 2: COMMAND PARSER (Command)
 * ============================================================================= */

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

/* =============================================================================
 * SECTION 3: CONFIGURATION STORE (ThermalConfig)
 * ============================================================================= */

/* FR6 configuration: thresholds, simulation inputs and stress level.
 * Opaque. Single writer: the Command task. Readers take a whole-struct copy
 * with ThermalConfig_Get. Every setter validates and applies inside one
 * critical section, so a rejected value changes nothing and readers never
 * see low >= high. */
typedef struct ThermalConfig ThermalConfig;

typedef enum {
    THERMAL_CONFIG_OK = 0,
    THERMAL_CONFIG_RANGE,     /* value outside its allowed range */
    THERMAL_CONFIG_ORDER,     /* would break low < high */
    THERMAL_CONFIG_CHANNEL    /* not a simulated channel (1..3) */
} ThermalConfig_ResultType;

/* Defaults: low 40.0, high 60.0, sim inputs 25.0 / 28.0 / 32.0, stress 0. */
ThermalConfig *ThermalConfig_Create(void);

void ThermalConfig_Get(const ThermalConfig *Config, Thermal_ConfigType *Copy);

ThermalConfig_ResultType ThermalConfig_SetLow(ThermalConfig *Config, sint32 Tenths);
ThermalConfig_ResultType ThermalConfig_SetHigh(ThermalConfig *Config, sint32 Tenths);
ThermalConfig_ResultType ThermalConfig_SetSimInput(ThermalConfig *Config, uint8 Channel,
                                                   sint32 Tenths);
ThermalConfig_ResultType ThermalConfig_SetStress(ThermalConfig *Config, uint32 Percent);

/* =============================================================================
 * SECTION 4: TEXT OUTPUT (TextFmt)
 * ============================================================================= */

/* All text the ECU produces (telemetry, replies, STATS, GET_CFG, LCD), with
 * no printf. Pure functions on a caller-owned buffer value. Output strings
 * are identical to the BASE version. */

#define TEXT_FMT_MAX 112U

typedef struct {
    char Buf[TEXT_FMT_MAX];
    uint8 Len;
    boolean Overflow;   /* TRUE if anything was cut off */
} TextFmt_BufType;

/* Building blocks */
void TextFmt_Clear(TextFmt_BufType *Text);
void TextFmt_AddRaw(TextFmt_BufType *Text, const char *Src, uint8 Len);
void TextFmt_AddStr(TextFmt_BufType *Text, const char *Str);
void TextFmt_AddChar(TextFmt_BufType *Text, char Character);
void TextFmt_AddUint(TextFmt_BufType *Text, uint32 Value);
void TextFmt_AddSint(TextFmt_BufType *Text, sint32 Value);
void TextFmt_AddTenths(TextFmt_BufType *Text, sint32 Tenths); /* 412 -> "41.2" */
void TextFmt_AddPadded(TextFmt_BufType *Text, const char *Src, uint8 Len, uint8 Width);

/* Raw formatters into Out (>= 12 chars); return the length. */
uint8 TextFmt_Uint(char *Out, uint32 Value);
uint8 TextFmt_Tenths(char *Out, sint32 Tenths);

/* "ACK <word>\r\n" / "NACK <word>\r\n" */
void TextFmt_Reply(TextFmt_BufType *Text, const char *Prefix, const char *Word);

typedef struct {
    Thermal_SnapshotType Snapshot;
    Thermal_ModeType Mode;
    uint8 Demand;
    uint8 Cpu;
    uint32 FaultSensor;
    uint32 FaultDeadline;
    uint32 FaultComm;
    uint32 UrgentCount;
} TextFmt_TelemetryType;

/* T,<mode>,<t0>,<t1>,<t2>,<t3>,<maxCh>,<maxT>,<demand%>,<cpu%>,
 *   <fSensor>,<fDeadline>,<fComm>,<nUrgent>\r\n   ("--" / "-,--" if invalid) */
void TextFmt_Telemetry(TextFmt_BufType *Text, const TextFmt_TelemetryType *Data);

/* "CFG LOW=.. HIGH=.. SIM1=.. SIM2=.. SIM3=.. STRESS=..\r\n" */
void TextFmt_Config(TextFmt_BufType *Text, const Thermal_ConfigType *Config);

/* STATS lines */
void TextFmt_StatsRelease(TextFmt_BufType *Text, const char *Name,
                          const ReleaseMon_StatsType *Stats);
void TextFmt_StatsCpu(TextFmt_BufType *Text, uint8 CpuNow, uint8 CpuPeak,
                      uint32 UrgentCount, uint32 LatencyLastUs, uint32 LatencyMaxUs);
void TextFmt_StatsStack(TextFmt_BufType *Text, const char *const Names[],
                        const uint8 FreePercent[], uint8 Count);
void TextFmt_StatsHeap(TextFmt_BufType *Text, uint32 FreeBytes, uint32 TxDropped,
                       uint32 AdcErrors, uint32 SysClockHz);

/* LCD: two exactly-16-character lines (+ NUL).
 *   "M:COOL  Dem: 37%"   /   "Tmax CH0   41.2C" */
#define TEXT_FMT_LCD_COLUMNS 16U
void TextFmt_LcdLines(char Line1[TEXT_FMT_LCD_COLUMNS + 1U], char Line2[TEXT_FMT_LCD_COLUMNS + 1U],
                      Thermal_ModeType Mode, uint8 Demand, const Thermal_SnapshotType *Snapshot);

/* =============================================================================
 * SECTION 5: LCD WRITER (LcdWriter)
 * ============================================================================= */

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
