# Task 3 Thermal ECU: BASE version (before refactoring)

> **Historical document.** This describes the first version (commit `56e3049`,
> files `src/thermal_app.c` / `thermal_stats.c`, since replaced by `src/app/`).
> The board setup, UART commands, telemetry format and test procedures below
> still apply to the current firmware. For the current structure see
> [Task3_Refactor.md](Task3_Refactor.md).

This is the first working FreeRTOS version of the Thermal ECU on the Panda
STM32F103C8T6 board. It meets L1-FR1 to L1-FR6 and already includes the timing
instrumentation. Three weaknesses are kept on purpose so the refactor can be
measured against them:

| BASE limitation (kept on purpose) | Where | Fixed by the refactor |
|---|---|---|
| Writable state is module-level globals shared between tasks | `src/thermal_app.c`, "Shared state" block | Opaque per-component contexts |
| One filter implementation on global arrays `g_filter*[4][...]` | `Filter_Update()` | One filter instance per channel |
| The buzzer pattern is a 1.5 s busy-wait in the highest-priority task | `Thermal_AlarmTask()`, marked `BASELINE: blocking sequence` | Bounded run-to-completion state machine with wrap-safe timing |

## 1. Architecture

Clock: HSE 8 MHz × 9 = **72 MHz** SYSCLK/HCLK, APB2 72 MHz, APB1 36 MHz
(TIM2 kernel clock 72 MHz), ADC 12 MHz, flash 2 wait states with prefetch
enabled. If the crystal fails, the clock falls back to HSI/2 × 16 = 64 MHz,
and the banner reports `sysclk=64000000`.

### Tasks

| Task | Prio | Period | Stack (words) | Job |
|---|---|---|---|---|
| Alarm | 4 (highest) | event (task notification) | 160 | Relay/buzzer/fault-LED ON, latency, **blocking** beep pattern |
| Acq | 3 | 10 ms (`xTaskDelayUntil`) | 192 | ADC ch0, lag models ch1–3, filters, publish snapshot |
| Ctrl | 2 | 50 ms | 160 | Demand, TIM2 PWM duty, relay request + arbitration, PB6 probe |
| Telem | 1 | 100 ms | 224 | CPU-load window, CSV telemetry line |
| Cmd | 1 | event (queue) | 288 | Parse commands, ACK/NACK |
| Lcd | 1 | 250 ms | 192 | HD44780 init (with `vTaskDelay`), two-line refresh |
| Stress | 1 | 10 ms | 128 | Busy-burns `STRESS` % of each 10 ms (lab extra) |
| Idle | 0 | — | 128 | CPU-load reference |

The worst-case stack use was computed from `-fcallgraph-info=su` at `-O0`,
plus about 72 B for the context-switch frame. Every task keeps at least 40 %
free. Confirm the real figures with `STATS` (QA4).

### Interrupts

| ISR | NVIC prio | Does |
|---|---|---|
| `EXTI0_IRQHandler` (PB0 falling edge) | 5 | Clear pending, **mask EXTI0** (anti-bounce), record DWT event time, `xTaskNotifyFromISR(Alarm, GPIO)` + `portYIELD_FROM_ISR` |
| `USART1_IRQHandler` → `Thermal_UartRxCallback` | 6 | Builds the line (max 32 chars, `\r` ignored, `\n` ends it). If the line is exactly `INJECT_FAULT`, records the event time and notifies Alarm directly. Posts every complete line to the command queue. |
| `USART1_IRQHandler` TXE part | 6 | Drains the 256 B TX ring and clears TXEIE when it is empty |
| SysTick / PendSV / SVC | 15 (kernel) | FreeRTOS |

Both application ISRs call `FromISR` APIs, so their priority must be ≥
`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (5). The alarm task re-arms
EXTI0 (clear pending, unmask) after its sequence.

### Pins

| Function | Pin | Notes |
|---|---|---|
| Temperature ch0 | PA0 / ADC1_IN0 | Pot, Analog DIP on. 239.5-cycle sample time, about 21 µs per conversion |
| Cooling PWM LED | PA1 = Red2 = TIM2_CH2 | 1 kHz, duty = demand × 10 ‰ |
| Fault LED | PA2 = Red1 | GPIO |
| Relay 1 | PB5 | Driven only by `Thermal_ApplyRelay()` |
| Buzzer | PB4 | Released from NJTRST by `Panda_DisableBuzzer()` (SWJ_CFG = 001, SWD kept) |
| Urgent input | PB0 / EXTI0 | Pull-up, falling edge |
| LCD | RS PA11, EN PA8, D4–D7 PB15–PB12 | 4-bit, R/W on GND |
| UART | PA9 TX, PA10 RX | 9600 8N1, CH340 |
| Probe: control release | PB6 | Toggles at every control release, so 10 Hz square wave |
| Probe: alarm outputs | PB7 | High from "outputs commanded" to the end of the beep pattern |

## 2. Shared state: writers, readers, protection

All shared variables are file-scope globals in `src/thermal_app.c` (the BASE
style).

| Variable(s) | Written by | Read by | Protection |
|---|---|---|---|
| `g_thresholdLow`, `g_thresholdHigh` | Cmd | Ctrl, `GET_CFG` | Validation against the other threshold **and** the write happen in one `taskENTER_CRITICAL` section. A rejected command changes nothing. Ctrl reads both inside one critical section. |
| `g_simInput[1..3]` | Cmd | Acq | Single 16-bit store or load (atomic on Cortex-M3) |
| `g_stressPercent` | Cmd | Stress, `GET_CFG` | Single byte |
| `g_modelState[]`, `g_filter*[][]`, `g_snapshotSequence` | Acq | Acq only | Owned by one task, no lock |
| `g_snapshot` (FR2 struct) | Acq | Ctrl, Telem, Lcd | Built locally, then **copied whole inside a critical section**. Readers copy it out the same way, so every reader gets a coherent snapshot. |
| `g_demand`, `g_ctrlRelayRequest`, `g_sensorFault` | Ctrl | Telem, Lcd, relay arbitration | Written together in one critical section |
| `g_alarmLatched` | Alarm (set), Cmd `CLEAR_FAULT` (clear) | Relay arbitration, mode letter | Critical section |
| Relay 1 GPIO | `Thermal_ApplyRelay()` (called from Ctrl, Alarm, Cmd) | — | Computes `control request OR alarm latched` and writes the pin inside one critical section. This is the single arbitration point. |
| `g_urgentPending`, `g_urgentEventStamp` | EXTI0 ISR, USART1 ISR | Alarm | `taskENTER_CRITICAL_FROM_ISR` in the ISRs, critical section in Alarm. Only the first event of an activation is timestamped. |
| `g_urgentCount`, `g_urgentLatency*` | Alarm | Telem, `STATS` | Critical section, cleared by `STATS_RESET` |
| `g_faultSensor`, `g_faultDeadline`, `g_faultComm`, `g_txDropped` | Acq/Ctrl/Telem/Cmd and the USART1 ISR | Telem, `STATS` | Increments in a critical section (the ISR uses the `FROM_ISR` variant) |
| `g_acqRelease`, `g_ctrlRelease` (release monitors) | Acq / Ctrl | `STATS`, `STATS_RESET` | Owner writes without a lock (Cmd cannot preempt it). Cmd copies or clears inside a critical section. |
| `g_rxLine`, `g_rxLength`, … | USART1 ISR | USART1 ISR only | Interrupt-owned |
| TX ring (`Usart.c`) | Telem, Cmd, banner | USART1 ISR | `Usart1_WriteBuffered` checks free space and copies under PRIMASK (all-or-nothing) |
| Idle-cycle accumulator (`thermal_stats.c`) | `traceTASK_SWITCHED_IN` hook | Telem | Telem reads it in a critical section; idle is never running while Telem runs |

## 3. Task communication

```mermaid
flowchart LR
    PB0((PB0 falling)) --> EXTI[EXTI0 ISR<br/>prio 5]
    RX((UART RX)) --> UISR[USART1 ISR<br/>prio 6<br/>line assembly]
    EXTI -- "xTaskNotifyFromISR (GPIO bit)" --> ALARM[Alarm task P4]
    UISR -- "xTaskNotifyFromISR (UART bit)<br/>only for INJECT_FAULT" --> ALARM
    UISR -- "xQueueSendFromISR<br/>line + status, depth 4" --> CMD[Cmd task P1]
    ACQ[Acq task P3, 10 ms] -- "critical-section copy<br/>g_snapshot" --> CTRL[Ctrl task P2, 50 ms]
    ACQ -- "critical-section copy" --> TEL[Telem task P1, 100 ms]
    ACQ -- "critical-section copy" --> LCD[Lcd task P1, 250 ms]
    CMD -- "validated write in critical section<br/>thresholds / sim inputs / stress" --> CTRL
    CMD -- "g_simInput" --> ACQ
    CTRL -- "g_demand, relay request, sensor fault" --> TEL
    CTRL -- "same" --> LCD
    CTRL & ALARM & CMD --> RELAY{{Thermal_ApplyRelay<br/>control OR alarm}}
    RELAY --> PB5((Relay 1 PB5))
    TEL -- "Usart1_WriteBuffered (keep 64 B free)" --> RING[(TX ring 256 B)]
    CMD -- "Usart1_WriteBuffered (waits for room)" --> RING
    RING --> TXISR[USART1 TXE ISR] --> TX((UART TX))
```

The urgent path does not wait for the control release or the command task.
The ISR notifies the highest-priority task, which writes relay, buzzer and
fault LED as its first action. The command task only sends `ACK INJECT_FAULT`
afterwards.

## 4. UART formats

The CH340 port runs at 9600 baud, 8N1, no flow control. Lines end with CRLF,
and LF alone is also accepted (`\r` is ignored). Keywords are
case-insensitive. A line can be at most 32 characters.

### Required commands

| Command | Accepts | Reply |
|---|---|---|
| `SET_LOW <v>` | 0.0..100.0, at most one decimal digit, `v < high` | `ACK SET_LOW` |
| `SET_HIGH <v>` | 0.0..100.0, at most one decimal digit, `v > low` | `ACK SET_HIGH` |
| `SET_SIM_CH <ch> <v>` | ch 1..3, v −40.0..125.0 | `ACK SET_SIM_CH` |
| `INJECT_FAULT` | no arguments | `ACK INJECT_FAULT` (the alarm is already active) |

NACK reasons: `UNKNOWN_CMD`, `SYNTAX` (wrong argument count, bad number such
as `4x`, `40.` or `40.25`), `RANGE`, `LOW_NOT_BELOW_HIGH`, `CHANNEL`,
`TOO_LONG` (more than 32 characters), `RX_ERROR` (framing, noise, parity or
overrun on any byte of the line). After any NACK the configuration is
unchanged.

### Lab extras (not required by Task 3)

| Command | Effect |
|---|---|
| `CLEAR_FAULT` | Releases the latched alarm: fault LED off, buzzer off, relay back to the control request |
| `GET_CFG` | `CFG LOW=40.0 HIGH=60.0 SIM1=25.0 SIM2=28.0 SIM3=32.0 STRESS=0`, then `ACK GET_CFG` |
| `STATS` | Measurement report (below), then `ACK STATS` |
| `STATS_RESET` | Clears release monitors, urgent latency and CPU peak |
| `STRESS <0..80>` | Busy-waits that percentage of each 10 ms in a priority-1 task |

`STATS` output:

```
STAT ACQ n=<releases> gap=<min>..<max>us jit=<min>..<max>us miss=<n>
STAT CTRL n=<releases> gap=<min>..<max>us jit=<min>..<max>us miss=<n>
STAT CPU now=<%>% peak=<%>% URG n=<count> lat_last=<us>us lat_max=<us>us
STAT STACK Alarm=<%> Acq=<%> Ctrl=<%> Telem=<%> Cmd=<%> Lcd=<%> Stress=<%> Idle=<%>
STAT HEAP free=<bytes> txdrop=<n> adcerr=<n> sysclk=<Hz>
ACK STATS
```

`gap` is the time between two consecutive wake-ups, measured with DWT. `jit` is
`gap − nominal period`. `miss` counts `xTaskDelayUntil` returning `pdFALSE`.
`STACK` is the high-water mark as a percentage of the stack size (free).

### Telemetry (every 100 ms)

```
T,<mode>,<t0>,<t1>,<t2>,<t3>,<maxCh>,<maxT>,<demand%>,<cpu%>,<fSensor>,<fDeadline>,<fComm>,<nUrgent>
T,N,41.2,25.0,28.0,32.0,0,41.2,7,9,0,0,0,0
```

| Field | Meaning |
|---|---|
| mode | `A` alarm latched, `F` sensor fault (fail-safe), `C` cooling (relay requested), `N` normal |
| t0..t3 | Filtered temperatures in °C with one decimal; `--` when invalid |
| maxCh, maxT | Hottest valid channel and its value; `-,--` if none is valid |
| demand% | 0..100 cooling demand (PWM duty) |
| cpu% | CPU load over the last 100 ms window (100 − idle share) |
| fSensor | Number of times a channel filter became invalid |
| fDeadline | ACQ + CTRL missed releases (cumulative, not cleared by `STATS_RESET`) |
| fComm | RX errors + overlong lines + RX queue full + dropped telemetry/replies |
| nUrgent | Urgent events handled |

A typical line is about 45 B, which is about 47 % of the 96 B that 9600 baud
can carry in 100 ms. If the TX ring would drop below 64 B free, the telemetry
line is dropped and counted (`txdrop`, `fComm`). That way ACK/NACK replies
always find room. The boot banner is two `#` lines: clock/ADC status and the
field list.

### Control law

- `demand = clamp((Tmax − low) × 100 / (high − low), 0, 100)`.
- Relay 1 is requested at `Tmax ≥ low` and released below `low − 0.5 °C`.
- The fail-safe (100 % demand, relay ON, mode `F`) applies when no snapshot
  has been published, when it is older than 30 ms (3 acquisition periods,
  wrap-safe tick difference), or when no channel is valid.
- While the alarm is latched, Relay 1 stays ON whatever the control request is.

### Sensors

- **ch0:** raw 0..4095 maps to 0.0..100.0 °C. A raw value < 20 or > 4075
  (open/short) or an EOC timeout (100 µs) makes the sample invalid.
- **ch1–3:** `T += (u − T)·dt/τ` with dt = 10 ms and τ = 2 / 4 / 8 s.
  Default u = 25.0 / 28.0 / 32.0 °C. The models start at 20.0 °C so the lag is
  visible after boot. The state is fixed point (0.1 °C × 65536).
- **Filter:** 8-sample moving average per channel. The last output is held
  through up to 2 invalid samples. The 3rd consecutive invalid sample makes
  the channel invalid and restarts the average.

## 5. Board setup (Panda Rev1)

| DIP group | Setting |
|---|---|
| Analog (pot on PA0) | **ON** |
| UART TX / RX | **ON** |
| LEDs (Red1 fault, Red2 PWM) | **ON** |
| Relays | **ON** |
| Buzzer | **ON** |
| 7-segment | **OFF** (it shares PA8/PA11/PB12–PB15 with the LCD) |
| OLED | **OFF** (PB6/PB7 are the probe pins) |
| Keypad | **Direct mode**, so SW4 pulls PB0 low. Alternative: jumper from header B0 to GND. |

ST-Link: SWDIO PA13, SWCLK PA14, GND. BOOT0 = 0. Serial: Panda USB-B (CH340).
Build and flash as in `README_CLION.md` (`cmake --preset debug`,
`cmake --build cmake-build-debug --target flash`).

After reset you should see:

```
# Thermal ECU BASE sysclk=72000000 adc=ok
# T,mode,t0,t1,t2,t3,maxCh,maxT,dem%,cpu%,fSensor,fDeadline,fComm,nUrgent
T,N,...
```

## 6. Acceptance-test procedure

Use a terminal that timestamps received lines (CLion Serial Monitor, PuTTY
with logging, or `python -m serial.tools.miniterm`). A 2-channel scope or a
logic analyzer is needed for QA1, QA2 and QA5.

### L1-QA2: 60 s normal run (do this first)

1. Reset the board and wait 2 s. Send `STATS_RESET`.
2. Leave it running for at least 60 s without commands or PB0 presses.
3. Send `STATS`.
4. Pass: `ACQ … miss=0`, `CTRL … miss=0`, and the CTRL `jit=` range within
   −2000..+2000 µs. A good run is expected to be within tens of µs.
5. Scope check: PB6 is a 10 Hz square wave. Each edge is a control release, and
   the edge-to-edge period should stay at 50 ms ± 2 ms (scope "period
   min/max" statistics).

### L1-QA3: CPU load at 72 MHz

1. Check that the banner reads `sysclk=72000000`.
2. Normal: read the `cpu%` field for about 30 s, then `STATS` → `CPU peak`.
   Pass: ≤ 70 %.
3. Stress: send `STRESS 60` (or the load your instructor specifies). Run some
   commands and keep the LCD refreshing, then `STATS` → `CPU now/peak`.
   Pass: ≤ 85 %. Send `STRESS 0` afterwards.
4. Note: `cmake --preset debug` builds at `-O0`, which is the pessimistic
   case. Record which build you measured.

### L1-QA1: urgent event ≤ 5 ms, under load, during LCD refresh

1. Send `CLEAR_FAULT`, then `STATS_RESET`. Set the highest approved load
   (for example `STRESS` so that `cpu%` ≈ 85).
2. GPIO source: scope CH1 on PB0, CH2 on PB7 (alarm outputs commanded). Add
   CH3/CH4 on PB5 and PA2 if available. Trigger on the PB0 falling edge and
   press SW4.
3. The LCD task refreshes for about 2 ms every 250 ms at priority 1. The alarm
   task (priority 4) preempts it, so any press is valid. To show the overlap
   explicitly, probe LCD EN (PA8) on a spare channel and repeat until the PB0
   edge falls inside an EN burst.
4. Measure PB0↓ → PB7↑. The relay, buzzer and fault-LED writes happen just
   before PB7 goes high.
5. UART source: send `INJECT_FAULT`. On the scope, measure from the stop bit
   of the final `\n` on PA10 to PB7↑.
6. `STATS` → `URG n=… lat_max=…us` is the firmware's own measurement: from the
   ISR timestamp to just after the last output write.
7. Pass: ≤ 5000 µs (expected: tens of µs). Send `CLEAR_FAULT` between events.
   PB0 re-arms automatically after the 1.5 s beep sequence.

### L1-QA4: stack and SRAM

1. Run the worst case: `STRESS 60`, then `INJECT_FAULT`, `GET_CFG`, `STATS`,
   several `NACK` commands, a 40-character line and a PB0 press. Wait for the
   LCD to refresh a few times.
2. Send `STATS`. Pass: every `STAT STACK` entry ≥ 25 %.
3. SRAM: the linker prints `RAM: 10644 B` (Debug) / `10640 B` (Release) of
   20 KB. That is .data 36 B + .bss 9072 B (including the 8192 B FreeRTOS
   heap) + 1536 B reserved MSP stack and newlib heap. Pass: ≤ 16384 B.
   `STAT HEAP free=` shows the unused part of the FreeRTOS heap (about
   1.4 KB).

### L1-QA5: invalid configuration → NACK ≤ 200 ms

1. `GET_CFG` → note LOW/HIGH.
2. Send each of the following and check the NACK reason:
   `SET_LOW 150` → `NACK RANGE`; `SET_LOW 70` (with high = 60) →
   `NACK LOW_NOT_BELOW_HIGH`; `SET_HIGH 4x` → `NACK SYNTAX`;
   `SET_SIM_CH 5 30` → `NACK CHANNEL`; `HELLO` → `NACK UNKNOWN_CMD`.
3. `GET_CFG` → LOW/HIGH unchanged.
4. Timing: scope CH1 on PA10 (RX), CH2 on PA9 (TX). Measure from the end of
   the `\n` stop bit to the start bit of `N`. The reply waits behind at most
   one telemetry line (≈ 45 ms) plus command parsing. Pass: < 200 ms.

### "Before" measurement for the refactor: release gaps during the blocking sequence

1. Normal run of at least 5 s, then `STATS_RESET`.
2. Send `INJECT_FAULT` (or press SW4). Wait until the beeping stops (≈ 1.5 s).
3. Send `STATS` and record the `ACQ` and `CTRL` lines. Also record the jump in
   the telemetry `fDeadline` field.
4. Send `CLEAR_FAULT`. Repeat 3 times and keep the worst values.

Expected BASE result: the alarm task busy-waits for 1.5 s at the highest
priority, so:

- ACQ `gap` max ≈ 1 500 000 µs.
- CTRL `gap` max ≈ 1 500 000 µs.
- About 150 ACQ and about 30 CTRL misses per event.
- `gap` min near 0: `xTaskDelayUntil` returns immediately while each task
  catches up on the missed releases back to back.

On the scope, PB6 stops toggling for 1.5 s, then bursts. Telemetry pauses for
the same time. A second urgent event during the sequence is only serviced
after it finishes, which breaks QA1 for back-to-back events.

QA2 is still met in a normal run without an alarm. The refactored version
must show gaps ≈ nominal and `miss=0` for the same procedure.

### Tick-wrap check

Build with `cmake --preset debug -DTHERMAL_TEST_TICK_WRAP=ON`, then flash. The
FreeRTOS tick starts at `0xFFFFFFFF − 30000`, so it wraps 30 s after boot. Run
for at least 60 s, then `STATS`: `miss=0` and normal gaps for ACQ and CTRL,
mode never `F`, and telemetry continuous across t ≈ 30 s. Reconfigure with
`-DTHERMAL_TEST_TICK_WRAP=OFF` afterwards; the CMake cache keeps the option.

## 7. Files

| File | Content |
|---|---|
| `src/main.c` | Boot order: Rcc → SystemCoreClock → Dwt → buzzer/IO safe-low → drivers → app → banner → scheduler. Fatal hooks drive fail-safe outputs. |
| `src/thermal_app.c/.h` | BASE application: globals, tasks, ISRs, parser, formatters |
| `src/thermal_stats.c/.h` | CPU-load trace hook and release-gap monitor |
| `Drivers/Rcc` | 72 MHz clock tree, bounded waits, HSI fallback, clock getters, `RCC_ADC1`/`RCC_TIM2` |
| `Drivers/Dwt` | Cycle counter, µs conversion, wrap-safe busy delay |
| `Drivers/Adc` | ADC1 calibration, software-triggered single conversion with timeout |
| `Drivers/Pwm` | TIM2_CH2 PWM mode 1, 1 kHz, duty in ‰ |
| `Drivers/Exti` | AFIO routing, edge select, pending/mask control |
| `Drivers/Lcd` | HD44780 4-bit driver |
| `Drivers/Usart` | Polling API kept; RXNE callback; TXE-driven 256 B TX ring |
| `BSP/Panda/board.*` | Thermal ECU pin roles and safe-low I/O init |
| `include/FreeRTOSConfig.h` | Trace hook, `INCLUDE_*`, tick-wrap option, clock comment |
| `cmake/IncludeList.cmake`, `cmake/Device.cmake` | New include dirs, `THERMAL_TEST_TICK_WRAP` option |
