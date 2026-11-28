/* Thermal ECU - BASE version (Task 3, before refactoring).
 *
 * Deliberate BASE limitations, fixed by the later refactor:
 *  - writable state is module-level globals shared between tasks;
 *  - one filter implementation works on global arrays indexed by channel;
 *  - the buzzer alarm pattern is a blocking busy-wait sequence in the
 *    highest-priority task.
 *
 * Temperatures are sint16 in 0.1 degC units throughout. No floats, no printf.
 * Do not include Bit_Math.h here: FreeRTOS.h pulls in CMSIS stm32f1xx.h. */
#include "thermal_app.h"
#include "thermal_stats.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "Adc.h"
#include "board.h"
#include "Dwt.h"
#include "Exti.h"
#include "Gpio.h"
#include "Lcd.h"
#include "Pwm.h"
#include "Rcc.h"
#include "Usart.h"

#include <string.h>

/* ------------------------------------------------------------------------ */
/* Configuration                                                            */
/* ------------------------------------------------------------------------ */

#define THERMAL_CHANNELS          4U
#define THERMAL_NO_CHANNEL        0xFFU

#define ACQ_PERIOD_MS             10U
#define CTRL_PERIOD_MS            50U
#define TELEM_PERIOD_MS           100U
#define LCD_PERIOD_MS             250U
#define STRESS_PERIOD_MS          10U
#define SNAPSHOT_MAX_AGE_MS       (3U * ACQ_PERIOD_MS) /* older = not fresh */

/* Channel 0: raw 0..4095 maps to 0.0..100.0 degC; the ends mean open/short. */
#define ADC_FULL_SCALE            4095U
#define ADC_RAW_MIN_VALID         20U
#define ADC_RAW_MAX_VALID         4075U
#define CH0_SPAN_TENTHS           1000U

/* Channels 1..3: first-order lag T += (u - T) * dt / tau. The state uses
 * 0.1 degC << 16 so small differences still move the model. */
#define MODEL_ONE                 65536L
#define MODEL_INITIAL_TENTHS      200 /* 20.0 degC ambient at boot */

#define FILTER_WINDOW             8U
#define FILTER_HOLD_SAMPLES       2U /* the 3rd consecutive invalid one invalidates */

#define THRESHOLD_MIN_TENTHS      0
#define THRESHOLD_MAX_TENTHS      1000
#define THRESHOLD_LOW_DEFAULT     400
#define THRESHOLD_HIGH_DEFAULT    600
#define RELAY_HYSTERESIS_TENTHS   5   /* relay off below low - 0.5 degC */
#define SIM_MIN_TENTHS            (-400)
#define SIM_MAX_TENTHS            1250
#define STRESS_MAX_PERCENT        80U

/* Command line limits and TX budget. */
#define CMD_LINE_MAX              32U
#define CMD_QUEUE_LENGTH          4U
#define CMD_MAX_TOKENS            4U
#define TX_REPLY_RESERVE          64U  /* telemetry leaves this much ring free */
#define TX_REPLY_RETRY_MS         10U
#define TX_REPLY_RETRIES          50U
#define TEXT_MAX                  112U

/* Alarm pattern (BASELINE: blocking). */
#define ALARM_BEEPS               3U
#define ALARM_ON_US               300000UL
#define ALARM_OFF_US              200000UL

/* Task-notification bits for the alarm task. */
#define ALARM_SRC_UART            0x01UL
#define ALARM_SRC_GPIO            0x02UL

/* NVIC: both ISRs call FromISR APIs, so their numerical priority must be
 * >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5). */
#define NVIC_PRIO_EXTI0           5U
#define NVIC_PRIO_USART1          6U

/* Tasks */
#define PRIO_ALARM                (tskIDLE_PRIORITY + 4U)
#define PRIO_ACQ                  (tskIDLE_PRIORITY + 3U)
#define PRIO_CTRL                 (tskIDLE_PRIORITY + 2U)
#define PRIO_LOW                  (tskIDLE_PRIORITY + 1U)

/* Stack sizes in words. Worst-case call chains from -fcallgraph-info=su at
 * -O0, plus about 72 B for the context-switch frame:
 * Alarm 236 B, Acq 232 B, Ctrl 244 B, Telem 376 B, Cmd 660 B, Lcd 412 B,
 * Stress 212 B -> every task keeps >= 40 % free (QA4 asks for 25 %). */
#define STACK_ALARM               160U
#define STACK_ACQ                 192U
#define STACK_CTRL                160U
#define STACK_TELEM               224U
#define STACK_CMD                 288U
#define STACK_LCD                 192U
#define STACK_STRESS              128U

/* ------------------------------------------------------------------------ */
/* Types                                                                    */
/* ------------------------------------------------------------------------ */

/* FR2: one coherent snapshot, copied as a whole inside a critical section. */
typedef struct {
    uint32 Sequence;                 /* 0 = nothing published yet */
    TickType_t Timestamp;            /* tick count at publication */
    sint16 Temp[THERMAL_CHANNELS];   /* 0.1 degC */
    uint8 ValidMask;                 /* bit n = channel n valid */
    uint8 MaxChannel;                /* THERMAL_NO_CHANNEL if none valid */
    sint16 MaxTemp;
} Thermal_SnapshotType;

/* Status attached to a received line by the RX ISR. */
#define LINE_OK                   0U
#define LINE_TOO_LONG             1U
#define LINE_RX_ERROR             2U

typedef struct {
    char Text[CMD_LINE_MAX + 1U];
    uint8 Status;
} Thermal_LineType;

typedef struct {
    char Buf[TEXT_MAX];
    uint8 Len;
} Thermal_TextType;

#define PARSE_OK                  0U
#define PARSE_SYNTAX              1U
#define PARSE_RANGE               2U

/* ------------------------------------------------------------------------ */
/* Shared state - BASELINE: module-level globals                            */
/*                                                                          */
/* Writer -> readers, protection:                                           */
/*  thresholds, sim inputs, stress : Command -> Acq/Ctrl/Telem/LCD,         */
/*                                   validate+write in one critical section */
/*  g_snapshot                     : Acq -> Ctrl/Telem/LCD, critical copy   */
/*  g_demand, g_ctrlRelayRequest,                                           */
/*  g_sensorFault                  : Ctrl -> Telem/LCD/relay arbitration,   */
/*                                   written together in a critical section */
/*  g_alarmLatched                 : Alarm (set) / Command (clear) ->       */
/*                                   relay arbitration, critical section    */
/*  g_urgent* event stamp/pending  : EXTI0 + USART1 ISRs -> Alarm,          */
/*                                   ISR critical / task critical           */
/*  fault counters                 : several writers, increments in a       */
/*                                   critical section                       */
/*  filter and model arrays        : Acq only, no lock                      */
/* ------------------------------------------------------------------------ */

/* Configuration (FR6). */
static volatile sint16 g_thresholdLow = THRESHOLD_LOW_DEFAULT;
static volatile sint16 g_thresholdHigh = THRESHOLD_HIGH_DEFAULT;
static volatile sint16 g_simInput[THERMAL_CHANNELS] = { 0, 250, 280, 320 };
static volatile uint8 g_stressPercent;

/* Acquisition-owned model and filter state (one implementation, global arrays). */
static const uint32 g_modelTauMs[THERMAL_CHANNELS] = { 0U, 2000U, 4000U, 8000U };
static sint32 g_modelState[THERMAL_CHANNELS];
static sint16 g_filterWindow[THERMAL_CHANNELS][FILTER_WINDOW];
static sint32 g_filterSum[THERMAL_CHANNELS];
static uint8 g_filterCount[THERMAL_CHANNELS];
static uint8 g_filterIndex[THERMAL_CHANNELS];
static uint8 g_filterInvalidRun[THERMAL_CHANNELS];
static sint16 g_filterOutput[THERMAL_CHANNELS];
static boolean g_filterValid[THERMAL_CHANNELS];
static uint32 g_snapshotSequence;

/* Published snapshot. */
static Thermal_SnapshotType g_snapshot;

/* Control outputs. */
static volatile uint8 g_demand;
static volatile boolean g_ctrlRelayRequest;
static volatile boolean g_sensorFault;

/* Alarm. */
static volatile boolean g_alarmLatched;
static volatile boolean g_urgentPending;
static volatile uint32 g_urgentEventStamp;
static volatile uint32 g_urgentCount;
static volatile uint32 g_urgentLatencyLastUs;
static volatile uint32 g_urgentLatencyMaxUs;

/* Fault counters (telemetry). */
static volatile uint32 g_faultSensor;   /* channel filter became invalid */
static volatile uint32 g_faultDeadline; /* ACQ + CTRL missed releases */
static volatile uint32 g_faultComm;     /* RX errors, long lines, RX queue full, TX drops */
static volatile uint32 g_txDropped;     /* telemetry lines dropped */
static volatile uint32 g_adcErrors;     /* EOC timeouts */

/* Release monitors (instrumentation). */
static ThermalStats_ReleaseType g_acqRelease;
static ThermalStats_ReleaseType g_ctrlRelease;

/* RX line assembly (USART1 ISR only). */
static char g_rxLine[CMD_LINE_MAX + 1U];
static uint8 g_rxLength;
static boolean g_rxOverflow;
static boolean g_rxError;

/* RTOS objects. */
static QueueHandle_t g_cmdQueue;
static TaskHandle_t g_alarmTask;

#define TASK_COUNT 7U
static TaskHandle_t g_taskHandles[TASK_COUNT];
static const char *const g_taskNames[TASK_COUNT] = {
    "Alarm", "Acq", "Ctrl", "Telem", "Cmd", "Lcd", "Stress"
};
static const uint16 g_taskStackWords[TASK_COUNT] = {
    STACK_ALARM, STACK_ACQ, STACK_CTRL, STACK_TELEM, STACK_CMD, STACK_LCD, STACK_STRESS
};

/* ------------------------------------------------------------------------ */
/* Small text helpers (no printf)                                           */
/* ------------------------------------------------------------------------ */

static uint8 Fmt_Uint(char *Out, uint32 Value)
{
    char Digits[10];
    uint8 Count = 0U;
    uint8 Index;

    do {
        Digits[Count++] = (char)('0' + (Value % 10U));
        Value /= 10U;
    } while (Value != 0U);

    for (Index = 0U; Index < Count; ++Index) {
        Out[Index] = Digits[Count - 1U - Index];
    }
    return Count;
}

static uint8 Fmt_Sint(char *Out, sint32 Value)
{
    if (Value < 0) {
        Out[0] = '-';
        return (uint8)(1U + Fmt_Uint(&Out[1], (uint32)(-(Value + 1)) + 1U));
    }
    return Fmt_Uint(Out, (uint32)Value);
}

/* Tenths as "d.d", e.g. 412 -> "41.2", -5 -> "-0.5". */
static uint8 Fmt_Tenths(char *Out, sint32 Tenths)
{
    uint8 Len = 0U;
    uint32 Magnitude;

    if (Tenths < 0) {
        Out[Len++] = '-';
        Magnitude = (uint32)(-(Tenths + 1)) + 1U;
    } else {
        Magnitude = (uint32)Tenths;
    }
    Len = (uint8)(Len + Fmt_Uint(&Out[Len], Magnitude / 10U));
    Out[Len++] = '.';
    Out[Len++] = (char)('0' + (Magnitude % 10U));
    return Len;
}

static void Text_Clear(Thermal_TextType *Text)
{
    Text->Len = 0U;
    Text->Buf[0] = '\0';
}

static void Text_AddRaw(Thermal_TextType *Text, const char *Src, uint8 Len)
{
    uint8 Index;
    for (Index = 0U; Index < Len && Text->Len < (TEXT_MAX - 1U); ++Index) {
        Text->Buf[Text->Len++] = Src[Index];
    }
    Text->Buf[Text->Len] = '\0';
}

static void Text_AddStr(Thermal_TextType *Text, const char *Str)
{
    Text_AddRaw(Text, Str, (uint8)strlen(Str));
}

static void Text_AddChar(Thermal_TextType *Text, char Character)
{
    Text_AddRaw(Text, &Character, 1U);
}

static void Text_AddUint(Thermal_TextType *Text, uint32 Value)
{
    char Tmp[12];
    Text_AddRaw(Text, Tmp, Fmt_Uint(Tmp, Value));
}

static void Text_AddSint(Thermal_TextType *Text, sint32 Value)
{
    char Tmp[12];
    Text_AddRaw(Text, Tmp, Fmt_Sint(Tmp, Value));
}

static void Text_AddTenths(Thermal_TextType *Text, sint32 Tenths)
{
    char Tmp[12];
    Text_AddRaw(Text, Tmp, Fmt_Tenths(Tmp, Tenths));
}

/* Right-align Src in a field of Width characters. */
static void Text_AddPadded(Thermal_TextType *Text, const char *Src, uint8 Len, uint8 Width)
{
    while (Width > Len) {
        Text_AddChar(Text, ' ');
        --Width;
    }
    Text_AddRaw(Text, Src, Len);
}

/* ------------------------------------------------------------------------ */
/* Shared-state helpers                                                     */
/* ------------------------------------------------------------------------ */

static void Thermal_CountFault(volatile uint32 *Counter)
{
    taskENTER_CRITICAL();
    ++(*Counter);
    taskEXIT_CRITICAL();
}

static void Thermal_CountFaultFromIsr(volatile uint32 *Counter)
{
    UBaseType_t Saved = taskENTER_CRITICAL_FROM_ISR();
    ++(*Counter);
    taskEXIT_CRITICAL_FROM_ISR(Saved);
}

static void Thermal_ReadSnapshot(Thermal_SnapshotType *Copy)
{
    taskENTER_CRITICAL();
    *Copy = g_snapshot;
    taskEXIT_CRITICAL();
}

/* The single place that drives Relay 1: control request OR latched alarm. */
static void Thermal_ApplyRelay(void)
{
    taskENTER_CRITICAL();
    Gpio_WritePin(PANDA_RELAY1_PORT, PANDA_RELAY1_PIN,
                  (g_ctrlRelayRequest == TRUE || g_alarmLatched == TRUE) ? HIGH : LOW);
    taskEXIT_CRITICAL();
}

/* Mode letter: A alarm latched, F sensor fault, C cooling, N normal. */
static char Thermal_GetMode(void)
{
    if (g_alarmLatched == TRUE) {
        return 'A';
    }
    if (g_sensorFault == TRUE) {
        return 'F';
    }
    if (g_ctrlRelayRequest == TRUE) {
        return 'C';
    }
    return 'N';
}

/* Record the urgent event time once per alarm activation (ISR context). */
static void Thermal_RecordUrgentFromIsr(uint32 Sources, BaseType_t *Woken)
{
    UBaseType_t Saved = taskENTER_CRITICAL_FROM_ISR();
    if (g_urgentPending == FALSE) {
        g_urgentPending = TRUE;
        g_urgentEventStamp = Dwt_Now();
    }
    taskEXIT_CRITICAL_FROM_ISR(Saved);

    if (g_alarmTask != NULL) {
        (void)xTaskNotifyFromISR(g_alarmTask, Sources, eSetBits, Woken);
    }
}

/* ------------------------------------------------------------------------ */
/* Command-line helpers                                                     */
/* ------------------------------------------------------------------------ */

static char Thermal_ToUpper(char Character)
{
    return (Character >= 'a' && Character <= 'z') ? (char)(Character - 'a' + 'A') : Character;
}

static boolean Thermal_IsSpace(char Character)
{
    return (Character == ' ' || Character == '\t') ? TRUE : FALSE;
}

/* TRUE if Line is exactly "INJECT_FAULT" (any case, surrounding blanks).
 * Shared by the RX ISR (urgent path) and the command parser (ACK), so both
 * always agree on what an injection is. */
static boolean Thermal_IsInjectFaultLine(const char *Line)
{
    static const char Keyword[] = "INJECT_FAULT";
    uint8 Index = 0U;

    while (Thermal_IsSpace(*Line) == TRUE) {
        ++Line;
    }
    while (Keyword[Index] != '\0') {
        if (Thermal_ToUpper(Line[Index]) != Keyword[Index]) {
            return FALSE;
        }
        ++Index;
    }
    Line += Index;
    while (Thermal_IsSpace(*Line) == TRUE) {
        ++Line;
    }
    return (*Line == '\0') ? TRUE : FALSE;
}

/* Split Line in place on blanks. Returns the token count, or MaxTokens + 1
 * when there are more tokens than fit. */
static uint8 Thermal_Tokenize(char *Line, char *Tokens[], uint8 MaxTokens)
{
    uint8 Count = 0U;

    for (;;) {
        while (Thermal_IsSpace(*Line) == TRUE) {
            *Line = '\0';
            ++Line;
        }
        if (*Line == '\0') {
            return Count;
        }
        if (Count == MaxTokens) {
            return (uint8)(MaxTokens + 1U);
        }
        Tokens[Count++] = Line;
        while (*Line != '\0' && Thermal_IsSpace(*Line) == FALSE) {
            ++Line;
        }
    }
}

/* "[+|-]digits[.digit]" -> tenths. More than 5 integer digits is RANGE. */
static uint8 Thermal_ParseTenths(const char *Str, sint32 *Tenths)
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
            Value = Value * 10 + (*Str - '0');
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
        Value += *Str - '0';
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
static uint8 Thermal_ParseUint(const char *Str, uint32 *Value)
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

/* Command task output: replies may wait for ring space (never dropped by
 * telemetry because telemetry keeps TX_REPLY_RESERVE free). */
static void Thermal_SendText(const Thermal_TextType *Text)
{
    uint8 Tries = 0U;

    while (Usart1_WriteBuffered((const uint8 *)Text->Buf, Text->Len, 0U) != OK) {
        if (++Tries > TX_REPLY_RETRIES) {
            Thermal_CountFault(&g_faultComm);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(TX_REPLY_RETRY_MS));
    }
}

static void Thermal_Reply(const char *Prefix, const char *Word)
{
    Thermal_TextType Text;
    Text_Clear(&Text);
    Text_AddStr(&Text, Prefix);
    Text_AddStr(&Text, Word);
    Text_AddStr(&Text, "\r\n");
    Thermal_SendText(&Text);
}

static void Thermal_Ack(const char *Command)
{
    Thermal_Reply("ACK ", Command);
}

static void Thermal_Nack(const char *Reason)
{
    Thermal_Reply("NACK ", Reason);
}

static const char *Thermal_ParseReason(uint8 Result)
{
    return (Result == PARSE_RANGE) ? "RANGE" : "SYNTAX";
}

/* ------------------------------------------------------------------------ */
/* Command handlers (Command task)                                          */
/* ------------------------------------------------------------------------ */

static void Thermal_CmdSetThreshold(char *Tokens[], uint8 Count, boolean IsLow)
{
    const char *Name = (IsLow == TRUE) ? "SET_LOW" : "SET_HIGH";
    sint32 Value = 0;
    uint8 Result;
    boolean Accepted;

    if (Count != 2U) {
        Thermal_Nack("SYNTAX");
        return;
    }
    Result = Thermal_ParseTenths(Tokens[1], &Value);
    if (Result != PARSE_OK) {
        Thermal_Nack(Thermal_ParseReason(Result));
        return;
    }
    if (Value < THRESHOLD_MIN_TENTHS || Value > THRESHOLD_MAX_TENTHS) {
        Thermal_Nack("RANGE");
        return;
    }

    /* Validate against the other threshold and apply in one step, so the
     * control task never sees low >= high and a reject changes nothing. */
    taskENTER_CRITICAL();
    if (IsLow == TRUE) {
        Accepted = (Value < g_thresholdHigh) ? TRUE : FALSE;
        if (Accepted == TRUE) {
            g_thresholdLow = (sint16)Value;
        }
    } else {
        Accepted = (Value > g_thresholdLow) ? TRUE : FALSE;
        if (Accepted == TRUE) {
            g_thresholdHigh = (sint16)Value;
        }
    }
    taskEXIT_CRITICAL();

    if (Accepted == TRUE) {
        Thermal_Ack(Name);
    } else {
        Thermal_Nack("LOW_NOT_BELOW_HIGH");
    }
}

static void Thermal_CmdSetSimChannel(char *Tokens[], uint8 Count)
{
    uint32 Channel = 0U;
    sint32 Value = 0;
    uint8 Result;

    if (Count != 3U) {
        Thermal_Nack("SYNTAX");
        return;
    }
    Result = Thermal_ParseUint(Tokens[1], &Channel);
    if (Result == PARSE_SYNTAX) {
        Thermal_Nack("SYNTAX");
        return;
    }
    if (Result != PARSE_OK || Channel < 1U || Channel > 3U) {
        Thermal_Nack("CHANNEL");
        return;
    }
    Result = Thermal_ParseTenths(Tokens[2], &Value);
    if (Result != PARSE_OK) {
        Thermal_Nack(Thermal_ParseReason(Result));
        return;
    }
    if (Value < SIM_MIN_TENTHS || Value > SIM_MAX_TENTHS) {
        Thermal_Nack("RANGE");
        return;
    }
    g_simInput[Channel] = (sint16)Value; /* 16-bit store is atomic */
    Thermal_Ack("SET_SIM_CH");
}

static void Thermal_CmdStress(char *Tokens[], uint8 Count)
{
    uint32 Percent = 0U;
    uint8 Result;

    if (Count != 2U) {
        Thermal_Nack("SYNTAX");
        return;
    }
    Result = Thermal_ParseUint(Tokens[1], &Percent);
    if (Result != PARSE_OK) {
        Thermal_Nack(Thermal_ParseReason(Result));
        return;
    }
    if (Percent > STRESS_MAX_PERCENT) {
        Thermal_Nack("RANGE");
        return;
    }
    g_stressPercent = (uint8)Percent;
    Thermal_Ack("STRESS");
}

static void Thermal_CmdClearFault(void)
{
    taskENTER_CRITICAL();
    g_alarmLatched = FALSE;
    taskEXIT_CRITICAL();
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, LOW);
    Thermal_ApplyRelay();
    Thermal_Ack("CLEAR_FAULT");
}

static void Thermal_CmdGetConfig(void)
{
    Thermal_TextType Text;
    sint16 Low;
    sint16 High;
    sint16 Sim[THERMAL_CHANNELS];
    uint8 Channel;

    taskENTER_CRITICAL();
    Low = g_thresholdLow;
    High = g_thresholdHigh;
    for (Channel = 0U; Channel < THERMAL_CHANNELS; ++Channel) {
        Sim[Channel] = g_simInput[Channel];
    }
    taskEXIT_CRITICAL();

    Text_Clear(&Text);
    Text_AddStr(&Text, "CFG LOW=");
    Text_AddTenths(&Text, Low);
    Text_AddStr(&Text, " HIGH=");
    Text_AddTenths(&Text, High);
    for (Channel = 1U; Channel < THERMAL_CHANNELS; ++Channel) {
        Text_AddStr(&Text, " SIM");
        Text_AddUint(&Text, Channel);
        Text_AddChar(&Text, '=');
        Text_AddTenths(&Text, Sim[Channel]);
    }
    Text_AddStr(&Text, " STRESS=");
    Text_AddUint(&Text, g_stressPercent);
    Text_AddStr(&Text, "\r\n");
    Thermal_SendText(&Text);
    Thermal_Ack("GET_CFG");
}

static void Thermal_AddReleaseStats(Thermal_TextType *Text, const char *Name,
                                    const ThermalStats_ReleaseType *Release)
{
    Text_Clear(Text);
    Text_AddStr(Text, "STAT ");
    Text_AddStr(Text, Name);
    Text_AddStr(Text, " n=");
    Text_AddUint(Text, Release->Releases);
    if (Release->Releases > 1U) {
        Text_AddStr(Text, " gap=");
        Text_AddUint(Text, Release->GapMinUs);
        Text_AddStr(Text, "..");
        Text_AddUint(Text, Release->GapMaxUs);
        Text_AddStr(Text, "us jit=");
        Text_AddSint(Text, Release->JitterMinUs);
        Text_AddStr(Text, "..");
        Text_AddSint(Text, Release->JitterMaxUs);
        Text_AddStr(Text, "us");
    }
    Text_AddStr(Text, " miss=");
    Text_AddUint(Text, Release->Misses);
    Text_AddStr(Text, "\r\n");
}

static void Thermal_AddStackPercent(Thermal_TextType *Text, const char *Name,
                                    TaskHandle_t Task, uint32 StackWords)
{
    uint32 FreeWords = (Task != NULL) ? (uint32)uxTaskGetStackHighWaterMark(Task) : 0U;
    Text_AddChar(Text, ' ');
    Text_AddStr(Text, Name);
    Text_AddChar(Text, '=');
    Text_AddUint(Text, (FreeWords * 100U) / StackWords);
    Text_AddChar(Text, '%');
}

static void Thermal_CmdStats(void)
{
    Thermal_TextType Text;
    ThermalStats_ReleaseType Acq;
    ThermalStats_ReleaseType Ctrl;
    uint8 Index;

    taskENTER_CRITICAL();
    Acq = g_acqRelease;
    Ctrl = g_ctrlRelease;
    taskEXIT_CRITICAL();

    Thermal_AddReleaseStats(&Text, "ACQ", &Acq);
    Thermal_SendText(&Text);
    Thermal_AddReleaseStats(&Text, "CTRL", &Ctrl);
    Thermal_SendText(&Text);

    Text_Clear(&Text);
    Text_AddStr(&Text, "STAT CPU now=");
    Text_AddUint(&Text, ThermalStats_GetCpuLoadNow());
    Text_AddStr(&Text, "% peak=");
    Text_AddUint(&Text, ThermalStats_GetCpuLoadPeak());
    Text_AddStr(&Text, "% URG n=");
    Text_AddUint(&Text, g_urgentCount);
    Text_AddStr(&Text, " lat_last=");
    Text_AddUint(&Text, g_urgentLatencyLastUs);
    Text_AddStr(&Text, "us lat_max=");
    Text_AddUint(&Text, g_urgentLatencyMaxUs);
    Text_AddStr(&Text, "us\r\n");
    Thermal_SendText(&Text);

    /* Stack free = high-water mark / stack size. */
    Text_Clear(&Text);
    Text_AddStr(&Text, "STAT STACK");
    for (Index = 0U; Index < TASK_COUNT; ++Index) {
        Thermal_AddStackPercent(&Text, g_taskNames[Index], g_taskHandles[Index],
                                g_taskStackWords[Index]);
    }
    Thermal_AddStackPercent(&Text, "Idle", xTaskGetIdleTaskHandle(), configMINIMAL_STACK_SIZE);
    Text_AddStr(&Text, "\r\n");
    Thermal_SendText(&Text);

    Text_Clear(&Text);
    Text_AddStr(&Text, "STAT HEAP free=");
    Text_AddUint(&Text, (uint32)xPortGetFreeHeapSize());
    Text_AddStr(&Text, " txdrop=");
    Text_AddUint(&Text, g_txDropped);
    Text_AddStr(&Text, " adcerr=");
    Text_AddUint(&Text, g_adcErrors);
    Text_AddStr(&Text, " sysclk=");
    Text_AddUint(&Text, Rcc_GetSysClockHz());
    Text_AddStr(&Text, "\r\n");
    Thermal_SendText(&Text);

    Thermal_Ack("STATS");
}

static void Thermal_CmdStatsReset(void)
{
    taskENTER_CRITICAL();
    ThermalStats_ResetRelease(&g_acqRelease, ACQ_PERIOD_MS * 1000U);
    ThermalStats_ResetRelease(&g_ctrlRelease, CTRL_PERIOD_MS * 1000U);
    g_urgentLatencyLastUs = 0U;
    g_urgentLatencyMaxUs = 0U;
    taskEXIT_CRITICAL();
    ThermalStats_ResetCpuPeak();
    Thermal_Ack("STATS_RESET");
}

static void Thermal_HandleLine(Thermal_LineType *Line)
{
    char *Tokens[CMD_MAX_TOKENS];
    uint8 Count;
    uint8 Index;

    if (Line->Status == LINE_TOO_LONG) {
        Thermal_Nack("TOO_LONG");
        return;
    }
    if (Line->Status == LINE_RX_ERROR) {
        Thermal_Nack("RX_ERROR");
        return;
    }

    /* Keywords are case-insensitive; values are numeric, so upper-case all. */
    for (Index = 0U; Line->Text[Index] != '\0'; ++Index) {
        Line->Text[Index] = Thermal_ToUpper(Line->Text[Index]);
    }

    Count = Thermal_Tokenize(Line->Text, Tokens, CMD_MAX_TOKENS);
    if (Count == 0U) {
        return; /* blank line */
    }
    if (Count > CMD_MAX_TOKENS) {
        Thermal_Nack("SYNTAX");
        return;
    }

    if (strcmp(Tokens[0], "SET_LOW") == 0) {
        Thermal_CmdSetThreshold(Tokens, Count, TRUE);
    } else if (strcmp(Tokens[0], "SET_HIGH") == 0) {
        Thermal_CmdSetThreshold(Tokens, Count, FALSE);
    } else if (strcmp(Tokens[0], "SET_SIM_CH") == 0) {
        Thermal_CmdSetSimChannel(Tokens, Count);
    } else if (strcmp(Tokens[0], "INJECT_FAULT") == 0) {
        /* The RX ISR already raised the alarm; this only confirms it. */
        if (Count == 1U) {
            Thermal_Ack("INJECT_FAULT");
        } else {
            Thermal_Nack("SYNTAX");
        }
    } else if (strcmp(Tokens[0], "CLEAR_FAULT") == 0 && Count == 1U) {
        Thermal_CmdClearFault();
    } else if (strcmp(Tokens[0], "GET_CFG") == 0 && Count == 1U) {
        Thermal_CmdGetConfig();
    } else if (strcmp(Tokens[0], "STATS") == 0 && Count == 1U) {
        Thermal_CmdStats();
    } else if (strcmp(Tokens[0], "STATS_RESET") == 0 && Count == 1U) {
        Thermal_CmdStatsReset();
    } else if (strcmp(Tokens[0], "STRESS") == 0) {
        Thermal_CmdStress(Tokens, Count);
    } else if (strcmp(Tokens[0], "CLEAR_FAULT") == 0 || strcmp(Tokens[0], "GET_CFG") == 0
            || strcmp(Tokens[0], "STATS") == 0 || strcmp(Tokens[0], "STATS_RESET") == 0) {
        Thermal_Nack("SYNTAX"); /* known keyword with unexpected arguments */
    } else {
        Thermal_Nack("UNKNOWN_CMD");
    }
}

/* ------------------------------------------------------------------------ */
/* Interrupt handlers                                                       */
/* ------------------------------------------------------------------------ */

/* USART1 RX byte (ISR context, priority 6): assemble one line. '\r' is
 * ignored, '\n' ends the line. Complete lines go to the command queue. */
static void Thermal_UartRxCallback(uint8 Byte, uint8 HasError)
{
    BaseType_t Woken = pdFALSE;
    Thermal_LineType Message;

    if (HasError == TRUE) {
        g_rxError = TRUE; /* PE/FE/NE/ORE: reject the whole line */
        return;
    }
    if (Byte == (uint8)'\r') {
        return;
    }
    if (Byte != (uint8)'\n') {
        if (g_rxLength < CMD_LINE_MAX) {
            g_rxLine[g_rxLength++] = (char)Byte;
        } else {
            g_rxOverflow = TRUE;
        }
        return;
    }

    /* End of line. */
    g_rxLine[g_rxLength] = '\0';
    if (g_rxOverflow == TRUE) {
        Message.Status = LINE_TOO_LONG;
    } else if (g_rxError == TRUE) {
        Message.Status = LINE_RX_ERROR;
    } else {
        Message.Status = LINE_OK;
    }

    if (Message.Status == LINE_OK && g_rxLength == 0U) {
        return; /* empty line, e.g. the LF of a CR LF pair after CR-only */
    }

    (void)memcpy(Message.Text, g_rxLine, (size_t)g_rxLength + 1U);
    g_rxLength = 0U;
    g_rxOverflow = FALSE;
    g_rxError = FALSE;

    /* FR4 urgent path: recognise INJECT_FAULT here, not in the command task. */
    if (Message.Status == LINE_OK && Thermal_IsInjectFaultLine(Message.Text) == TRUE) {
        Thermal_RecordUrgentFromIsr(ALARM_SRC_UART, &Woken);
    }
    if (Message.Status != LINE_OK) {
        Thermal_CountFaultFromIsr(&g_faultComm);
    }
    if (g_cmdQueue == NULL || xQueueSendFromISR(g_cmdQueue, &Message, &Woken) != pdPASS) {
        Thermal_CountFaultFromIsr(&g_faultComm);
    }
    portYIELD_FROM_ISR(Woken);
}

/* PB0 falling edge (priority 5). Masked here as anti-bounce; the alarm task
 * re-arms it after the alarm sequence. */
void EXTI0_IRQHandler(void)
{
    BaseType_t Woken = pdFALSE;

    Exti_ClearPending(PANDA_URGENT_EXTI);
    Exti_Mask(PANDA_URGENT_EXTI);
    Thermal_RecordUrgentFromIsr(ALARM_SRC_GPIO, &Woken);
    portYIELD_FROM_ISR(Woken);
}

/* ------------------------------------------------------------------------ */
/* Acquisition: ADC channel 0, models 1..3, filters, snapshot               */
/* ------------------------------------------------------------------------ */

/* One filter implementation on global arrays indexed by channel (BASELINE).
 * 8-sample moving average; holds the last output through up to 2 invalid
 * samples; the 3rd consecutive invalid sample makes the output invalid. */
static void Filter_Update(uint8 Channel, sint16 Sample, boolean SampleValid)
{
    if (SampleValid == TRUE) {
        g_filterInvalidRun[Channel] = 0U;
        if (g_filterCount[Channel] == FILTER_WINDOW) {
            g_filterSum[Channel] -= g_filterWindow[Channel][g_filterIndex[Channel]];
        } else {
            ++g_filterCount[Channel];
        }
        g_filterWindow[Channel][g_filterIndex[Channel]] = Sample;
        g_filterSum[Channel] += Sample;
        g_filterIndex[Channel] = (uint8)((g_filterIndex[Channel] + 1U) % FILTER_WINDOW);
        g_filterOutput[Channel] = (sint16)(g_filterSum[Channel] / (sint32)g_filterCount[Channel]);
        g_filterValid[Channel] = TRUE;
        return;
    }

    if (g_filterInvalidRun[Channel] < 0xFFU) {
        ++g_filterInvalidRun[Channel];
    }
    if (g_filterInvalidRun[Channel] > FILTER_HOLD_SAMPLES) {
        if (g_filterValid[Channel] == TRUE) {
            g_filterValid[Channel] = FALSE;
            Thermal_CountFault(&g_faultSensor);
        }
        /* Restart the average from fresh samples after recovery. */
        g_filterCount[Channel] = 0U;
        g_filterIndex[Channel] = 0U;
        g_filterSum[Channel] = 0;
    }
}

/* T += (u - T) * dt / tau, in 0.1 degC << 16 fixed point. */
static sint16 Model_Step(uint8 Channel)
{
    sint32 Input = (sint32)g_simInput[Channel] * MODEL_ONE;
    sint64 Delta = ((sint64)Input - g_modelState[Channel]) * (sint64)ACQ_PERIOD_MS;
    sint32 State;

    g_modelState[Channel] += (sint32)(Delta / (sint64)g_modelTauMs[Channel]);
    State = g_modelState[Channel];
    /* Round to the nearest tenth. */
    return (sint16)((State >= 0) ? ((State + MODEL_ONE / 2) / MODEL_ONE)
                                 : ((State - MODEL_ONE / 2) / MODEL_ONE));
}

static void Thermal_PublishSnapshot(void)
{
    Thermal_SnapshotType Snapshot;
    uint8 Channel;

    Snapshot.Sequence = ++g_snapshotSequence;
    Snapshot.Timestamp = xTaskGetTickCount();
    Snapshot.ValidMask = 0U;
    Snapshot.MaxChannel = THERMAL_NO_CHANNEL;
    Snapshot.MaxTemp = 0;

    for (Channel = 0U; Channel < THERMAL_CHANNELS; ++Channel) {
        Snapshot.Temp[Channel] = g_filterOutput[Channel];
        if (g_filterValid[Channel] == TRUE) {
            Snapshot.ValidMask |= (uint8)(1U << Channel);
            if (Snapshot.MaxChannel == THERMAL_NO_CHANNEL
                    || g_filterOutput[Channel] > Snapshot.MaxTemp) {
                Snapshot.MaxChannel = Channel;
                Snapshot.MaxTemp = g_filterOutput[Channel];
            }
        }
    }

    taskENTER_CRITICAL();
    g_snapshot = Snapshot;
    taskEXIT_CRITICAL();
}

static void Thermal_AcquisitionTask(void *Argument)
{
    TickType_t LastWake = xTaskGetTickCount();
    (void)Argument;

    for (;;) {
        BaseType_t Delayed = xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(ACQ_PERIOD_MS));
        uint16 Raw = 0U;
        boolean Valid;
        uint8 Channel;

        ThermalStats_RecordRelease(&g_acqRelease, Dwt_Now(), Delayed);
        if (Delayed == pdFALSE) {
            Thermal_CountFault(&g_faultDeadline);
        }

        /* FR1: channel 0 from ADC1; out-of-range raw means open/short. */
        if (Adc_ReadChannel(PANDA_POT_ADC_CHANNEL, &Raw) == OK) {
            Valid = (Raw >= ADC_RAW_MIN_VALID && Raw <= ADC_RAW_MAX_VALID) ? TRUE : FALSE;
        } else {
            Valid = FALSE;
            ++g_adcErrors;
        }
        Filter_Update(0U, (sint16)(((uint32)Raw * CH0_SPAN_TENTHS + ADC_FULL_SCALE / 2U)
                                   / ADC_FULL_SCALE), Valid);

        /* FR1: channels 1..3 from the deterministic lag models. */
        for (Channel = 1U; Channel < THERMAL_CHANNELS; ++Channel) {
            Filter_Update(Channel, Model_Step(Channel), TRUE);
        }

        /* FR2 */
        Thermal_PublishSnapshot();
    }
}

/* ------------------------------------------------------------------------ */
/* Control: demand, PWM LED, relay request (50 ms)                          */
/* ------------------------------------------------------------------------ */

static void Thermal_ControlTask(void *Argument)
{
    TickType_t LastWake = xTaskGetTickCount();
    (void)Argument;

    for (;;) {
        BaseType_t Delayed = xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
        Thermal_SnapshotType Snapshot;
        sint32 Low;
        sint32 High;
        uint8 Demand;
        boolean RelayRequest;
        boolean SensorFault;

        ThermalStats_RecordRelease(&g_ctrlRelease, Dwt_Now(), Delayed);
        Gpio_TogglePin(PANDA_PROBE_CTRL_PORT, PANDA_PROBE_CTRL_PIN);
        if (Delayed == pdFALSE) {
            Thermal_CountFault(&g_faultDeadline);
        }

        Thermal_ReadSnapshot(&Snapshot);
        taskENTER_CRITICAL();
        Low = g_thresholdLow;
        High = g_thresholdHigh;
        RelayRequest = g_ctrlRelayRequest;
        taskEXIT_CRITICAL();

        /* Wrap-safe age check: unsigned tick difference. */
        if (Snapshot.Sequence == 0U
                || (TickType_t)(xTaskGetTickCount() - Snapshot.Timestamp)
                       > pdMS_TO_TICKS(SNAPSHOT_MAX_AGE_MS)
                || Snapshot.MaxChannel == THERMAL_NO_CHANNEL) {
            /* Fail-safe: no valid or fresh data -> full cooling. */
            Demand = 100U;
            RelayRequest = TRUE;
            SensorFault = TRUE;
        } else {
            SensorFault = FALSE;
            if (Snapshot.MaxTemp <= Low) {
                Demand = 0U;
            } else if (Snapshot.MaxTemp >= High) {
                Demand = 100U;
            } else {
                Demand = (uint8)(((Snapshot.MaxTemp - Low) * 100) / (High - Low));
            }
            /* FR3 with hysteresis: ON at >= low, OFF below low - 0.5 degC. */
            if (Snapshot.MaxTemp >= Low) {
                RelayRequest = TRUE;
            } else if (Snapshot.MaxTemp < Low - RELAY_HYSTERESIS_TENTHS) {
                RelayRequest = FALSE;
            }
        }

        Pwm_SetDutyPermille((uint16)(Demand * 10U));

        taskENTER_CRITICAL();
        g_demand = Demand;
        g_ctrlRelayRequest = RelayRequest;
        g_sensorFault = SensorFault;
        taskEXIT_CRITICAL();
        Thermal_ApplyRelay();
    }
}

/* ------------------------------------------------------------------------ */
/* Alarm (highest priority, event driven)                                   */
/* ------------------------------------------------------------------------ */

static void Thermal_AlarmTask(void *Argument)
{
    (void)Argument;

    for (;;) {
        uint32 Sources = 0U;
        uint32 EventStamp;
        uint32 LatencyUs;
        uint8 Beep;

        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &Sources, portMAX_DELAY);

        /* FR4: command the outputs first, without waiting for control. */
        taskENTER_CRITICAL();
        g_alarmLatched = TRUE;
        EventStamp = g_urgentEventStamp;
        g_urgentPending = FALSE;
        taskEXIT_CRITICAL();
        Thermal_ApplyRelay();
        Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, HIGH);
        Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, HIGH);
        LatencyUs = Dwt_CyclesToUs((uint32)(Dwt_Now() - EventStamp));
        Gpio_WritePin(PANDA_PROBE_ALARM_PORT, PANDA_PROBE_ALARM_PIN, HIGH);

        taskENTER_CRITICAL();
        ++g_urgentCount;
        g_urgentLatencyLastUs = LatencyUs;
        if (LatencyUs > g_urgentLatencyMaxUs) {
            g_urgentLatencyMaxUs = LatencyUs;
        }
        taskEXIT_CRITICAL();

        /* BASELINE: blocking sequence — replaced in refactor.
         * 3 x (buzzer ON 300 ms, OFF 200 ms) as busy waits at the highest
         * task priority: acquisition and control cannot run for ~1.5 s, so
         * their release gaps and deadline misses grow (see STATS). */
        for (Beep = 0U; Beep < ALARM_BEEPS; ++Beep) {
            Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, HIGH);
            Dwt_DelayUs(ALARM_ON_US);
            Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);
            Dwt_DelayUs(ALARM_OFF_US);
        }
        Gpio_WritePin(PANDA_PROBE_ALARM_PORT, PANDA_PROBE_ALARM_PIN, LOW);
        /* Fault LED and relay stay on until CLEAR_FAULT. */

        if ((Sources & ALARM_SRC_GPIO) != 0U) {
            /* Re-arm PB0; the 1.5 s sequence acted as debounce. */
            Exti_ClearPending(PANDA_URGENT_EXTI);
            Exti_Unmask(PANDA_URGENT_EXTI);
        }
    }
}

/* ------------------------------------------------------------------------ */
/* Telemetry (100 ms)                                                       */
/* ------------------------------------------------------------------------ */

static void Thermal_TelemetryTask(void *Argument)
{
    TickType_t LastWake = xTaskGetTickCount();
    Thermal_TextType Text;
    (void)Argument;

    for (;;) {
        Thermal_SnapshotType Snapshot;
        uint8 Cpu;
        uint8 Demand;
        char Mode;
        uint32 Sensor;
        uint32 Deadline;
        uint32 Comm;
        uint32 Urgent;
        uint8 Channel;

        (void)xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(TELEM_PERIOD_MS));
        Cpu = ThermalStats_UpdateCpuLoad();

        Thermal_ReadSnapshot(&Snapshot);
        taskENTER_CRITICAL();
        Demand = g_demand;
        Mode = Thermal_GetMode();
        Sensor = g_faultSensor;
        Deadline = g_faultDeadline;
        Comm = g_faultComm;
        Urgent = g_urgentCount;
        taskEXIT_CRITICAL();

        /* T,<mode>,<t0>,<t1>,<t2>,<t3>,<maxCh>,<maxT>,<demand%>,<cpu%>,
         * <fSensor>,<fDeadline>,<fComm>,<nUrgent> */
        Text_Clear(&Text);
        Text_AddStr(&Text, "T,");
        Text_AddChar(&Text, Mode);
        for (Channel = 0U; Channel < THERMAL_CHANNELS; ++Channel) {
            Text_AddChar(&Text, ',');
            if ((Snapshot.ValidMask & (1U << Channel)) != 0U) {
                Text_AddTenths(&Text, Snapshot.Temp[Channel]);
            } else {
                Text_AddStr(&Text, "--");
            }
        }
        Text_AddChar(&Text, ',');
        if (Snapshot.MaxChannel != THERMAL_NO_CHANNEL) {
            Text_AddUint(&Text, Snapshot.MaxChannel);
            Text_AddChar(&Text, ',');
            Text_AddTenths(&Text, Snapshot.MaxTemp);
        } else {
            Text_AddStr(&Text, "-,--");
        }
        Text_AddChar(&Text, ',');
        Text_AddUint(&Text, Demand);
        Text_AddChar(&Text, ',');
        Text_AddUint(&Text, Cpu);
        Text_AddChar(&Text, ',');
        Text_AddUint(&Text, Sensor);
        Text_AddChar(&Text, ',');
        Text_AddUint(&Text, Deadline);
        Text_AddChar(&Text, ',');
        Text_AddUint(&Text, Comm);
        Text_AddChar(&Text, ',');
        Text_AddUint(&Text, Urgent);
        Text_AddStr(&Text, "\r\n");

        /* Drop (and count) rather than block; keep room for ACK/NACK. */
        if (Usart1_WriteBuffered((const uint8 *)Text.Buf, Text.Len, TX_REPLY_RESERVE) != OK) {
            taskENTER_CRITICAL();
            ++g_txDropped;
            ++g_faultComm;
            taskEXIT_CRITICAL();
        }
    }
}

/* ------------------------------------------------------------------------ */
/* Command (event driven)                                                   */
/* ------------------------------------------------------------------------ */

static void Thermal_CommandTask(void *Argument)
{
    Thermal_LineType Line;
    (void)Argument;

    for (;;) {
        if (xQueueReceive(g_cmdQueue, &Line, portMAX_DELAY) == pdTRUE) {
            Thermal_HandleLine(&Line);
        }
    }
}

/* ------------------------------------------------------------------------ */
/* LCD (250 ms)                                                             */
/* ------------------------------------------------------------------------ */

static void Thermal_LcdDelayMs(uint32 Milliseconds)
{
    /* +1 tick: vTaskDelay(n) can return up to one tick early. */
    vTaskDelay(pdMS_TO_TICKS(Milliseconds) + 1U);
}

static void Thermal_DisplayTask(void *Argument)
{
    TickType_t LastWake;
    Thermal_TextType Line;
    (void)Argument;

    Lcd_Init(Thermal_LcdDelayMs);
    LastWake = xTaskGetTickCount();

    for (;;) {
        Thermal_SnapshotType Snapshot;
        uint8 Demand;
        char Mode;
        const char *ModeText;
        char Tmp[12];

        Thermal_ReadSnapshot(&Snapshot);
        taskENTER_CRITICAL();
        Demand = g_demand;
        Mode = Thermal_GetMode();
        taskEXIT_CRITICAL();

        switch (Mode) {
            case 'A': ModeText = "ALRM"; break;
            case 'F': ModeText = "FALT"; break;
            case 'C': ModeText = "COOL"; break;
            default:  ModeText = "NORM"; break;
        }

        /* "M:COOL  Dem: 37%" */
        Text_Clear(&Line);
        Text_AddStr(&Line, "M:");
        Text_AddStr(&Line, ModeText);
        Text_AddStr(&Line, "  Dem:");
        Text_AddPadded(&Line, Tmp, Fmt_Uint(Tmp, Demand), 3U);
        Text_AddChar(&Line, '%');
        Lcd_SetCursor(0U, 0U);
        Lcd_WriteString(Line.Buf);

        /* "Tmax CH0   41.2C" */
        Text_Clear(&Line);
        Text_AddStr(&Line, "Tmax CH");
        if (Snapshot.MaxChannel != THERMAL_NO_CHANNEL) {
            Text_AddChar(&Line, (char)('0' + Snapshot.MaxChannel));
            Text_AddPadded(&Line, Tmp, Fmt_Tenths(Tmp, Snapshot.MaxTemp), 7U);
        } else {
            Text_AddChar(&Line, '-');
            Text_AddPadded(&Line, "--", 2U, 7U);
        }
        Text_AddChar(&Line, 'C');
        Lcd_SetCursor(1U, 0U);
        Lcd_WriteString(Line.Buf);

        (void)xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(LCD_PERIOD_MS));
    }
}

/* ------------------------------------------------------------------------ */
/* Stress (lab extra): busy-burn STRESS % of each 10 ms                     */
/* ------------------------------------------------------------------------ */

static void Thermal_StressTask(void *Argument)
{
    TickType_t LastWake = xTaskGetTickCount();
    (void)Argument;

    for (;;) {
        uint32 Percent;
        (void)xTaskDelayUntil(&LastWake, pdMS_TO_TICKS(STRESS_PERIOD_MS));
        Percent = g_stressPercent;
        if (Percent > 0U) {
            Dwt_DelayUs(Percent * STRESS_PERIOD_MS * 10U); /* % of 10 ms in us */
        }
    }
}

/* ------------------------------------------------------------------------ */
/* Init                                                                     */
/* ------------------------------------------------------------------------ */

static void Thermal_Halt(void)
{
    taskDISABLE_INTERRUPTS();
    ThermalApp_FailSafeOutputs();
    for (;;) {
    }
}

static void Thermal_CreateTask(TaskFunction_t Function, uint8 Index, UBaseType_t Priority)
{
    if (xTaskCreate(Function, g_taskNames[Index], g_taskStackWords[Index], NULL,
                    Priority, &g_taskHandles[Index]) != pdPASS) {
        Thermal_Halt();
    }
}

void ThermalApp_Init(void)
{
    uint8 Channel;

    for (Channel = 1U; Channel < THERMAL_CHANNELS; ++Channel) {
        g_modelState[Channel] = (sint32)MODEL_INITIAL_TENTHS * MODEL_ONE;
    }
    ThermalStats_ResetRelease(&g_acqRelease, ACQ_PERIOD_MS * 1000U);
    ThermalStats_ResetRelease(&g_ctrlRelease, CTRL_PERIOD_MS * 1000U);

    g_cmdQueue = xQueueCreate(CMD_QUEUE_LENGTH, sizeof(Thermal_LineType));
    if (g_cmdQueue == NULL) {
        Thermal_Halt();
    }

    /* Index order matches g_taskNames / g_taskStackWords. */
    Thermal_CreateTask(Thermal_AlarmTask, 0U, PRIO_ALARM);
    g_alarmTask = g_taskHandles[0];
    Thermal_CreateTask(Thermal_AcquisitionTask, 1U, PRIO_ACQ);
    Thermal_CreateTask(Thermal_ControlTask, 2U, PRIO_CTRL);
    Thermal_CreateTask(Thermal_TelemetryTask, 3U, PRIO_LOW);
    Thermal_CreateTask(Thermal_CommandTask, 4U, PRIO_LOW);
    Thermal_CreateTask(Thermal_DisplayTask, 5U, PRIO_LOW);
    Thermal_CreateTask(Thermal_StressTask, 6U, PRIO_LOW);

    /* Interrupt sources. The kernel keeps BASEPRI raised from the first API
     * call until vTaskStartScheduler, so neither ISR runs before then. */
    (void)Exti_Init(PANDA_URGENT_PORT, PANDA_URGENT_EXTI, EXTI_FALLING);
    Usart1_EnableRxInterrupt(Thermal_UartRxCallback);
    NVIC_SetPriority(EXTI0_IRQn, NVIC_PRIO_EXTI0);
    NVIC_SetPriority(USART1_IRQn, NVIC_PRIO_USART1);
    NVIC_ClearPendingIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
}

void ThermalApp_SendBanner(uint8 AdcStatus)
{
    Thermal_TextType Text;

    Text_Clear(&Text);
    Text_AddStr(&Text, "# Thermal ECU BASE sysclk=");
    Text_AddUint(&Text, Rcc_GetSysClockHz());
    Text_AddStr(&Text, (AdcStatus == OK) ? " adc=ok\r\n" : " adc=CAL_FAIL\r\n");
    (void)Usart1_WriteBuffered((const uint8 *)Text.Buf, Text.Len, 0U);

    Text_Clear(&Text);
    Text_AddStr(&Text, "# T,mode,t0,t1,t2,t3,maxCh,maxT,dem%,cpu%,"
                       "fSensor,fDeadline,fComm,nUrgent\r\n");
    (void)Usart1_WriteBuffered((const uint8 *)Text.Buf, Text.Len, 0U);
}

void ThermalApp_FailSafeOutputs(void)
{
    Gpio_WritePin(PANDA_RELAY1_PORT, PANDA_RELAY1_PIN, HIGH);
    Gpio_WritePin(PANDA_BUZZER_PORT, PANDA_BUZZER_PIN, LOW);
    Gpio_WritePin(PANDA_FAULT_LED_PORT, PANDA_FAULT_LED_PIN, HIGH);
}
