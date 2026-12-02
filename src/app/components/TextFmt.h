#ifndef TEXT_FMT_H
#define TEXT_FMT_H

#include "Std_Types.h"
#include "ThermalTypes.h"
#include "ReleaseMon.h"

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

#endif
