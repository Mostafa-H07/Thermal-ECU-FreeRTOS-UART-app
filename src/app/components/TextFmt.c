#include "TextFmt.h"
#include "Platform.h"

#include <string.h>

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
