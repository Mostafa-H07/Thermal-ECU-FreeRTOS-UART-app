# Thermal ECU: design

FreeRTOS firmware for a Thermal ECU on the Panda STM32F103C8T6 board at 72 MHz.
This document describes the current code (`src/app/`, six source files plus
`App.h`). It replaces the earlier `Task3_Base.md` and `Task3_Refactor.md`.

How the code got here, in three steps:

| Step | Commit | What it was |
|---|---|---|
| Base | `56e3049` | First working version: global shared state, global filter arrays, a blocking 1.5 s alarm sequence |
| Refactor | `5d0a309` | Opaque per-instance contexts, non-blocking alarm and LCD state machines, host and board tests (about 40 small files) |
| Restructure | `restructure` branch | The same code moved into 11 files with numbered sections; no behaviour change |

## 1. Requirements and where they live

| ID | Requirement (short) | Code |
|---|---|---|
| L1-FR1 | Every 10 ms: ADC channel 0 + three simulated channels | `Tasks.c` §5 Acquisition task; `Sensors.c` §1 TempFilter, §2 ThermalModel |
| L1-FR2 | Every 10 ms: one coherent snapshot | `Sensors.c` §3 SnapshotStore |
| L1-FR3 | Every 50 ms: demand, PWM LED, Relay 1 at/above the threshold | `Tasks.c` §6 Control task; `Control.c` §1 CoolingCtrl; `Io.c` §1 Actuators |
| L1-FR4 | Urgent UART/GPIO event: relay, buzzer, fault LED at once | `Tasks.c` §3 ISRs, §4 Alarm task; `Control.c` §2 AlarmSeq |
| L1-FR5 | Telemetry every 100 ms, LCD every 250 ms | `Tasks.c` §7 Telemetry, §9 Display; `Protocol.c` §4 TextFmt, §5 LcdWriter |
| L1-FR6 | UART commands, reject invalid values | `Tasks.c` §8 Command task; `Protocol.c` §2 Command, §3 ThermalConfig |
| L1-QA1 | Outputs within 5 ms of the event | Measured: 24–50 µs (`STATS lat_max`) |
| L1-QA2 | No missed deadline, jitter ±2 ms | `Io.c` §4 ReleaseMon; measured jitter ±7 µs, 0 misses |
| L1-QA3 | CPU ≤ 70 % normal, ≤ 85 % stress | `Io.c` §3 CPU load; measured 2–4 % normal, 62 % at `STRESS 60` |
| L1-QA4 | ≥ 25 % stack free, ≤ 16 KB SRAM | Section 9 of this document |
| L1-QA5 | Invalid command: NACK < 200 ms, config unchanged | Measured 31–93 ms on the PC (upper bound) |

Refactoring requirements (Task3.pdf):

| # | Requirement | Where |
|---|---|---|
| 1 | Hide writable state in opaque contexts | Every type in `Sensors.h`, `Control.h`, `Protocol.h` and `ReleaseMon` in `Io.h` is `typedef struct X X;`; the struct is defined only in the `.c` file, instances come from a static pool |
| 2 | One filter instance per channel | `App_Init` (`Tasks.c` §2.2) creates 4 TempFilter and 3 ThermalModel instances |
| 3 | Test two instances with interleaved calls | `tests/host/test_app.c`: TempFilter, ThermalModel and LineAsm |
| 4 | Bounded run-to-completion steps, tick-wrap-safe timing | `Control.c` §2 AlarmSeq, `Protocol.c` §5 LcdWriter, `App.h` §3 `Time_HasElapsed` |
| 5 | Compare release gaps during the sequence | Section 10 (before/after table) |
| 6 | Document state ownership and task communication | Sections 4 and 5 |

## 2. Code structure

```
src/main.c       boot order: clock, DWT, board I/O, drivers, App_Init, banner, scheduler
src/app/
  App.h          shared types, limits, wrap-safe time helpers, critical-section/assert
                 macros, the task table, notification bits and the queue item
  Tasks.c        App_Init, the UART RX and EXTI0 ISRs, all seven task loops
  Sensors.c/.h   TempFilter, ThermalModel, SnapshotStore          (pure C)
  Control.c/.h   CoolingCtrl, AlarmSeq                            (pure C)
  Protocol.c/.h  LineAsm, Command, ThermalConfig, TextFmt, LcdWriter   (pure C)
  Io.c/.h        Actuators, UART send helpers, CPU load, ReleaseMon    (hardware/RTOS glue)
Drivers/         Rcc, Gpio, Usart, Dwt, Adc, Pwm, Exti, Lcd (register level)
BSP/Panda/       pin roles and safe I/O init
tests/host/      PC unit tests for Sensors, Control and Protocol
tools/           hil_test.py (board test over UART), pb0_probe.py (PB0/EXTI over SWD)
```

Every file starts with a header listing its numbered sections, and every
section starts with a banner saying what it does, why, and who owns it.

| File | Sections |
|---|---|
| `App.h` | 1 Build options · 2 Types and limits · 3 Time helpers (wrap-safe) · 4 Critical section / assert · 5 Task table · 6 Notification bits and queue item |
| `Tasks.c` | 1 Shared contexts and handles · 2 App_Init · 3 Interrupts: UART RX line, EXTI0 · 4 Alarm task · 5 Acquisition · 6 Control · 7 Telemetry · 8 Command · 9 Display · 10 Stress |
| `Sensors.c` | 1 Temperature filter · 2 Thermal model · 3 Snapshot store |
| `Control.c` | 1 Cooling controller · 2 Alarm sequence |
| `Protocol.c` | 1 Line assembly · 2 Command parser · 3 Configuration store · 4 Text output · 5 LCD writer |
| `Io.c` | 1 Actuators · 2 UART send helpers · 3 CPU load · 4 Release-gap monitor |

**Pure vs target code.** `Sensors`, `Control` and `Protocol` never include
FreeRTOS or hardware headers, so they compile on the PC. Their critical
sections go through `PLATFORM_CRITICAL_ENTER/EXIT` and `PLATFORM_ASSERT`
(`App.h` §4): FreeRTOS on the target, no-ops and `abort()` with
`-DTHERMAL_HOST_TEST`.

**Opaque-context pattern** (example from `Sensors.c` §1):

```c
/* Sensors.h */
typedef struct TempFilter TempFilter;              /* fields hidden */
TempFilter *TempFilter_Create(void);               /* NULL when the pool is exhausted */
boolean TempFilter_Update(TempFilter *Filter, sint16 Sample, boolean SampleValid, sint16 *Output);

/* Sensors.c */
struct TempFilter { sint16 Window[8]; sint32 Sum; uint8 Count, Next, InvalidStreak;
                    boolean OutputValid; sint16 Output; boolean InUse; };
#ifndef TEMP_FILTER_POOL_SIZE
#define TEMP_FILTER_POOL_SIZE 4U
#endif
static TempFilter TempFilter_Pool[TEMP_FILTER_POOL_SIZE];
```

| Type | File | Pool | Owner |
|---|---|---|---|
| TempFilter | Sensors.c | 4 | Acquisition |
| ThermalModel | Sensors.c | 3 | Acquisition |
| SnapshotStore | Sensors.c | 1 | Acquisition writes, others read copies |
| CoolingCtrl | Control.c | 1 | Control |
| AlarmSeq | Control.c | 1 | Alarm |
| LineAsm | Protocol.c | 1 | USART1 RX ISR |
| ThermalConfig | Protocol.c | 1 | Command writes, others read copies |
| LcdWriter | Protocol.c | 1 | Display |
| ReleaseMon | Io.c | 2 | Acquisition / Control |

Pools are claimed in `App_Init` before the scheduler starts. If one is too
small, `App_Init` halts with fail-safe outputs. No component uses the heap.

## 3. Tasks and interrupts

The task table is `App.h` §5.

| Task | Prio | Period / trigger | Stack (words) | Code |
|---|---|---|---|---|
| Alarm | 4 | task notification; every 10 ms while beeping | 160 | `Tasks.c` §4 |
| Acq | 3 | 10 ms (`xTaskDelayUntil`) | 192 | `Tasks.c` §5 |
| Ctrl | 2 | 50 ms | 160 | `Tasks.c` §6 |
| Telem | 1 | 100 ms | 224 | `Tasks.c` §7 |
| Cmd | 1 | command queue | 288 | `Tasks.c` §8 |
| Lcd | 1 | 250 ms; 34 one-byte steps, ≥ 1 tick apart | 192 | `Tasks.c` §9 |
| Stress | 1 | 10 ms (lab extra) | 128 | `Tasks.c` §10 |
| Idle | 0 | – | 128 | FreeRTOS |

| ISR | NVIC prio | Does |
|---|---|---|
| `EXTI0_IRQHandler` (PB0 falling edge) | 5 | Clear pending, mask EXTI0 (debounce), timestamp, notify Alarm, yield |
| USART1 RX → `Comms_RxCallback` | 6 | Feed LineAsm; complete line → command queue; `INJECT_FAULT` → timestamp + notify Alarm directly |
| USART1 TXE (driver) | 6 | Drain the 256 B TX ring |

Both application ISRs call `FromISR` APIs, so their priority must be ≥
`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (5). The Alarm task re-arms
EXTI0 50 ms after a GPIO event.

## 4. State ownership

Every context has exactly one writer.

| State | Single writer | Readers | How readers get it |
|---|---|---|---|
| 4 × TempFilter, 3 × ThermalModel | Acquisition | – | not shared |
| SnapshotStore | Acquisition (`SnapshotStore_Publish`) | Control, Telemetry, Display | `SnapshotStore_Read` copies the whole snapshot in a critical section |
| ThermalConfig | Command (validated setters) | Acquisition, Control, Stress, Command | `ThermalConfig_Get` copies the struct; setters check and apply in one critical section, so a rejected command changes nothing |
| CoolingCtrl | Control | – | Control publishes demand/relay/fault through `Actuators_SetControl` |
| AlarmSeq | Alarm | – | Alarm publishes the latch through `Actuators_AlarmAssert/Release` |
| Actuator status and Relay 1 | Control (demand, request, fault) and Alarm (latch): separate fields | Telemetry, Display | Relay 1 = request OR latched, computed and written in one critical section (`Io.c` §1) |
| LineAsm | USART1 RX ISR | – | completed lines go by value through the queue |
| ReleaseMon ACQ / CTRL | the owning task (`ReleaseMon_Mark`) | Telemetry, Command | `ReleaseMon_Get` copies; Command only requests a reset, the owner applies it |
| CPU-load window and peak | Telemetry | Command | peak reset by request counter |
| Alarm latency statistics | Alarm | Telemetry, Command | critical-section copy, reset by request |
| Urgent-event timestamps | one per source: EXTI0 ISR, USART1 ISR | Alarm | 32-bit reads, one writer each |
| Fault counters | Acquisition (sensor, ADC), USART1 ISR (RX), Telemetry (TX drops), Command (reply drops), each ReleaseMon (misses) | Telemetry, Command | summed when read, so no counter has two writers |
| Task wiring and handles | `App_Init`, before the scheduler | all tasks | `static` in `Tasks.c` §1, read-only afterwards |

No externally visible mutable variable exists in the app, driver or BSP
objects (checked with `nm`) apart from CMSIS's `SystemCoreClock`.

## 5. Task communication

```mermaid
flowchart LR
    PB0((PB0 falling)) --> EXTI[EXTI0 ISR p5]
    RX((UART RX)) --> UISR[USART1 ISR p6<br/>LineAsm]
    EXTI -- "stamp + notify GPIO" --> ALARM[Alarm task P4<br/>AlarmSeq]
    UISR -- "INJECT_FAULT: stamp + notify UART" --> ALARM
    UISR -- "line by value (queue, depth 4)" --> CMD[Command task P1]
    CMD -- "notify CLEAR" --> ALARM
    CMD -- "validated setters" --> CFG[(ThermalConfig)]
    CMD -- "reset requests" --> MON[(ReleaseMon x2)]
    CFG -- "copy" --> ACQ[Acquisition task P3, 10 ms<br/>4 TempFilter, 3 ThermalModel]
    CFG -- "copy" --> CTRL[Control task P2, 50 ms<br/>CoolingCtrl]
    ACQ -- "Publish" --> SNAP[(SnapshotStore)]
    SNAP -- "copy" --> CTRL
    SNAP -- "copy" --> TEL[Telemetry task P1, 100 ms]
    SNAP -- "copy" --> LCD[Display task P1, 250 ms<br/>LcdWriter]
    ACQ -- Mark --> MON
    CTRL -- Mark --> MON
    CTRL -- "SetControl" --> ACT{{Actuators<br/>relay = request OR latched}}
    ALARM -- "AlarmAssert / Release / SetBuzzer" --> ACT
    ACT -- "status copy" --> TEL
    ACT -- "status copy" --> LCD
    TEL -- "SendTelemetry (keeps 64 B free)" --> RING[(TX ring 256 B)]
    CMD -- "SendReply (waits)" --> RING
    RING --> TX((UART TX))
```

The urgent path never waits for a control release: the ISR timestamps the
event and notifies the highest-priority task, which commands relay, buzzer and
fault LED as its first action. The Command task only sends `ACK INJECT_FAULT`
afterwards.

## 6. State machines

### AlarmSeq (`Control.c` §2)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> BEEP_ON: Start(now)
    BEEP_ON --> BEEP_OFF: elapsed >= 300 ms / phaseStart += 300
    BEEP_OFF --> BEEP_ON: elapsed >= 200 ms and beeps < 3 / phaseStart += 200
    BEEP_OFF --> LATCHED: elapsed >= 200 ms and beeps == 3
    BEEP_ON --> BEEP_ON: Start (restart)
    BEEP_OFF --> BEEP_ON: Start (restart)
    LATCHED --> BEEP_ON: Start (new event)
    IDLE --> IDLE: Clear
    BEEP_ON --> IDLE: Clear
    BEEP_OFF --> IDLE: Clear
    LATCHED --> IDLE: Clear
```

- `AlarmSeq_Step` is one `switch` with no loop: one comparison, at most one
  transition. A very late call advances one phase; the next calls catch up one
  phase at a time.
- `phaseStart += duration` keeps the pattern on its 500 ms grid instead of
  drifting by the lateness of a step.
- The Alarm task (`Tasks.c` §4.3) waits for a notification (10 ms timeout while
  beeping), handles `CLEAR` before `URGENT` so a new fault is never cleared by
  accident, commands the outputs, steps the machine once, and re-arms EXTI0
  50 ms after a GPIO event.
- `-DTHERMAL_BLOCKING_ALARM=ON` compiles the old busy-wait loop instead
  (marked `BASELINE` in `Tasks.c` §4.3), only for the before/after measurement.

### LcdWriter (`Protocol.c` §5)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> BUSY: Begin(line1, line2) / copy, step = 0
    BUSY --> BUSY: Step / write byte[step], step++ (step < 34)
    BUSY --> IDLE: Step writes byte 33
    BUSY --> BUSY: Begin -> rejected
```

A refresh is 34 steps: `0x80`, 16 characters, `0xC0`, 16 characters. All 32
cells are overwritten, so no clear command is needed. Each step is about 4 µs
(two nibble strobes). The Display task waits `vTaskDelay(2)` between steps,
which guarantees at least one full tick and therefore the HD44780's 37 µs
instruction time.

## 7. Tick-wrap safety

```c
static inline uint32 Time_Elapsed(uint32 Now, uint32 Start) { return (uint32)(Now - Start); }
static inline boolean Time_HasElapsed(uint32 Now, uint32 Start, uint32 Duration)
{ return (Time_Elapsed(Now, Start) >= Duration) ? TRUE : FALSE; }
```

Never write `Now >= Start + Duration`: it fails when `Start + Duration` wraps
past zero before `Now` does.

| Where | Counter |
|---|---|
| AlarmSeq phases (300 / 200 ms) | FreeRTOS tick at 1 kHz (`#error` if not 1000 Hz) |
| EXTI0 re-arm after 50 ms (`Tasks.c` §4) | FreeRTOS tick |
| Snapshot age > 30 ms = stale (`Control.c` §1) | FreeRTOS tick |
| Release gaps (`Io.c` §4), CPU load, alarm latency, `Dwt_DelayUs`, ADC timeouts | DWT cycles (wrap every 59.6 s) |

Checked by the host tests (AlarmSeq patterns started at 1000,
`0xFFFFFFFF − 700` and `0xFFFFFFFF`; snapshot age across the tick wrap) and on
the board with the `-DTHERMAL_TEST_TICK_WRAP=ON` build, which starts the tick
at `0xFFFFFFFF − 30000` so it wraps 30 s after boot.

## 8. Behaviour reference

### UART (CH340, 9600 8N1, no flow control; lines end with CRLF or LF)

| Command | Accepts | Reply |
|---|---|---|
| `SET_LOW <v>` | 0.0..100.0, at most one decimal, `v < high` | `ACK SET_LOW` |
| `SET_HIGH <v>` | 0.0..100.0, at most one decimal, `v > low` | `ACK SET_HIGH` |
| `SET_SIM_CH <ch> <v>` | ch 1..3, v −40.0..125.0 | `ACK SET_SIM_CH` |
| `INJECT_FAULT` | no arguments | `ACK INJECT_FAULT` (the alarm is already active) |
| `CLEAR_FAULT` (lab extra) | – | releases the latched alarm |
| `GET_CFG` (lab extra) | – | `CFG LOW=40.0 HIGH=60.0 SIM1=25.0 SIM2=28.0 SIM3=32.0 STRESS=0`, then `ACK GET_CFG` |
| `STATS` / `STATS_RESET` (lab extras) | – | measurement report / reset |
| `STRESS <0..80>` (lab extra) | – | busy-burns that % of every 10 ms |

NACK reasons: `UNKNOWN_CMD`, `SYNTAX`, `RANGE`, `LOW_NOT_BELOW_HIGH`,
`CHANNEL`, `TOO_LONG` (> 32 characters), `RX_ERROR` (framing, noise, parity
or overrun). After any NACK the configuration is unchanged.

Telemetry, every 100 ms:

```
T,<mode>,<t0>,<t1>,<t2>,<t3>,<maxCh>,<maxT>,<demand%>,<cpu%>,<fSensor>,<fDeadline>,<fComm>,<nUrgent>
T,N,41.2,25.0,28.0,32.0,0,41.2,7,9,0,0,0,0
```

Mode: `A` alarm latched, `F` sensor fault (fail-safe), `C` cooling, `N` normal.
An invalid temperature prints `--`; no valid channel prints `-,--`.
`fDeadline` = ACQ + CTRL missed releases, `fComm` = RX errors + overlong lines +
queue full + dropped telemetry/replies. When a reply needs the room, telemetry
lines are dropped and counted (the TX ring keeps 64 B free for replies).

STATS:

```
STAT ACQ n=<releases> gap=<min>..<max>us jit=<min>..<max>us miss=<n>
STAT CTRL n=<releases> gap=<min>..<max>us jit=<min>..<max>us miss=<n>
STAT CPU now=<%>% peak=<%>% URG n=<count> lat_last=<us>us lat_max=<us>us
STAT STACK Alarm=<%> Acq=<%> Ctrl=<%> Telem=<%> Cmd=<%> Lcd=<%> Stress=<%> Idle=<%>
STAT HEAP free=<bytes> txdrop=<n> adcerr=<n> sysclk=<Hz>
ACK STATS
```

LCD: `M:COOL  Dem: 37%` and `Tmax CH0   41.2C` (16 characters each).

### Control law and sensors

- **Demand:** `demand = clamp((Tmax − low) × 100 / (high − low), 0, 100)`, truncated.
- **Relay 1:** requested at `Tmax ≥ low`, released below `low − 0.5 °C`.
- **Fail-safe** (100 %, relay ON, mode `F`): no snapshot yet, snapshot older
  than 30 ms, or no valid channel.
- **Alarm latch:** while it's set, Relay 1 stays ON regardless of the control request.
- **ch0:** raw 0..4095 maps to 0.0..100.0 °C. Raw < 20 or > 4075, or an
  ADC timeout, means invalid. The pot is a 10-turn pot: at either end it
  reads invalid, and the hottest *valid* channel becomes the max (for example
  CH3 at 32.0).
- **ch1–3:** `T += (u − T)·dt/τ`, dt = 10 ms, τ = 2 / 4 / 8 s, defaults
  25.0 / 28.0 / 32.0 °C, start at 20.0 °C.
- **Filter:** 8-sample mean, hold 2 invalid samples, invalid on the 3rd.

### Pins and board setup (Panda Rev1)

| Function | Pin |
|---|---|
| ch0 pot | PA0 / ADC1_IN0 (Analog DIP on) |
| PWM LED | PA1 = Red2 = TIM2_CH2, 1 kHz |
| Fault LED | PA2 = Red1 |
| Relay 1 | PB5 |
| Buzzer | PB4 (released from NJTRST, SWD kept) |
| Urgent input | PB0 / EXTI0, pull-up, falling edge: keypad SW4 in direct mode, or a wire from header B0 to GND touched briefly |
| LCD | RS PA11, EN PA8, D4–D7 PB15–PB12 (7-segment DIPs off) |
| UART | PA9 TX, PA10 RX (TX/RX DIPs on) |
| Probes | PB6 toggles at every control release, PB7 high while the alarm pattern runs (OLED DIP off) |

ST-Link: SWDIO PA13, SWCLK PA14, GND, BOOT0 = 0. Keypad MODE jumper on the
`direct` pair. Never leave B0 wired to GND: EXTI0 only sees a falling edge.

## 9. Memory and stacks

| | Base | Refactor | Restructure |
|---|---|---|---|
| Linker SRAM, Debug (QA4 ≤ 16 384 B) | 10 644 B | 10 928 B | 10 928 B |
| .data / .bss / MSP + newlib reserve | 36 / 9 072 / 1 536 | 24 / 9 368 / 1 536 | 24 / 9 368 / 1 536 |
| Linker SRAM, Release | 10 640 B | 10 928 B | 10 928 B |
| Flash, Debug / Release | 24 572 / 15 196 B | 30 540 / 17 924 B | 30 468 / 17 840 B |
| FreeRTOS heap used (8 tasks + queue) | 6 736 B of 8 184 | 6 736 B of 8 184 | 6 736 B of 8 184 |

The restructure saves 72–84 B of flash because the functions used only inside
`Tasks.c` are now `static`. Worst-case stack, from `-fcallgraph-info=su` at
`-O0` plus about 72 B for the context-switch frame (the same figures before
and after the restructure):

| Task | Stack (words) | Worst case | Free |
|---|---|---|---|
| Alarm | 160 | 244 B (blocking build: 228 B) | 62 % |
| Acq | 192 | 296 B | 61 % |
| Ctrl | 160 | 284 B | 56 % |
| Telem | 224 | 456 B | 49 % |
| Cmd | 288 | 676 B | 41 % |
| Lcd | 192 | ≈ 492 B (Lcd_Init → vTaskDelay through the callback) | ≈ 36 % |
| Stress | 128 | 228 B | 55 % |

On the board (`STATS` under `STRESS 60` + alarm) every task showed ≥ 48 % free.

Busy-waits left: LCD EN pulse (2 × 1 µs per nibble), ADC EOC poll (~21 µs,
100 µs timeout), ADC power-up (2 µs, init only), the Stress task (the injected
load itself) and the blocking alarm loop (only with `THERMAL_BLOCKING_ALARM`).

## 10. Before/after (refactoring requirement 5)

Measured on the board with `tools/hil_test.py --section beforeafter`, worst of
3 runs, on the `THERMAL_BLOCKING_ALARM=ON` build (before) and the default build
(after):

| Metric during alarm sequence | Before (blocking) | After (state machine) |
|---|---|---|
| ACQ gap min..max (µs) | 78..1505380 | 9993..10006 |
| CTRL gap min..max (µs) | 33..1547228 | 49993..50006 |
| ACQ / CTRL misses per event | 150 / 29 | 0 / 0 |
| Telemetry gap on host (ms) | 1594 | 110 |
| 2nd urgent event during sequence: latency (µs) | 998981 | 38 |
| CPU peak (%) | 100 | 4 |

Procedure:
1. Flash the `-DTHERMAL_BLOCKING_ALARM=ON` build. The banner reads
   `# Thermal ECU REFACTOR alarm=blocking ...`.
2. Run `python tools/hil_test.py --port COM7 --section beforeafter --build blocking`.
3. Flash the default build (`alarm=state-machine`) and run the same command
   with `--build state-machine`.

When both results exist, the script refills this table from
`docs/before_after.json`. On a scope, PB6 freezes for 1.5 s in the blocking
build and keeps toggling every 50 ms in the default build.

## 11. Tests

**Host** (`tests/host/test_app.c`, compiles `Sensors.c`, `Control.c` and
`Protocol.c`):
- Flags: `-DTHERMAL_HOST_TEST -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Werror`,
  plus ASan + UBSan when the compiler supports them.
- Covers: TempFilter, ThermalModel and LineAsm two-instance interleaving;
  the AlarmSeq exact pattern, tick wrap, late steps and restart; every NACK
  reason; rejected config byte-identical; LcdWriter 34 steps; CoolingCtrl
  truncation, hysteresis and fail-safe; byte-exact TextFmt output.
- ReleaseMon has no host test any more: it moved into the target-only `Io.c`.

```bash
cmake -S tests/host -B build-host && cmake --build build-host
ctest --test-dir build-host --output-on-failure        # 280 checks
```

**Board** (`tools/hil_test.py`, results in `docs/test_report.md`):
- Sections: automatic (48 checks), manual (operator at the board), SW4
  diagnostic, before/after.
- `tools/pb0_probe.py` reads PB0 and EXTI over SWD while the firmware runs.
  It showed that the board's SW4 key misses presses (12 of 20) while a wire
  from B0 to GND registers every touch.

**Build variants**, all with zero compiler warnings (the newlib
`_close/_lseek/_read/_write` linker notes predate Task 3):

| Command | Purpose |
|---|---|
| `cmake --preset debug` | default: state-machine alarm |
| `… -DTHERMAL_BLOCKING_ALARM=ON` | before measurement (busy-wait alarm) |
| `… -DTHERMAL_TEST_TICK_WRAP=ON` | tick wraps 30 s after boot |
| `cmake --preset release` | `-Os` |
