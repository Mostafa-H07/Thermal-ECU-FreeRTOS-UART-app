# Task 3 Thermal ECU: refactoring

The refactor keeps the board behaviour of the base version
([Task3_Base.md](Task3_Base.md), commit `56e3049` on `main`) and changes three
things: how state is owned, how the alarm sequence and LCD refresh run, and
what can be tested on a PC. All L1-FR1..FR6 functions, commands, telemetry
fields, STATS lines and LCD texts are unchanged. The few deliberate
differences are listed in §8.

## 1. What changed, per refactoring requirement

| # | Requirement (Task3.pdf) | Where | How |
|---|---|---|---|
| 1 | Hide writable component state in opaque C contexts | `src/app/components/*.h` / `*.c` | Each header declares only `typedef struct X X;` and functions. The struct definition is in the `.c` file. Instances come from a static pool (`X_Create`, size `X_POOL_SIZE`), never from the heap. |
| 2 | One filter instance per channel | `TempFilter.c`, `App_Init()` in `tasks/App.c`, `Task_Acq.c` | 4 × `TempFilter_Create()` and 3 × `ThermalModel_Create(tau)`. Each has its own window, sum, streak, τ and state. The base `g_filterWindow[4][8]`-style arrays are gone. |
| 3 | Test two instances with interleaved calls | `tests/host/test_components.c` | `TestTempFilter`, `TestThermalModel` and `TestLineAsm` run two instances A, B, A, B, … and compare against isolated runs. |
| 4 | Bounded run-to-completion steps, tick-wrap-safe timing | `AlarmSeq.c`, `LcdWriter.c`, `TimeUtil.h`, `Task_Alarm.c`, `Task_Display.c` | `AlarmSeq_Step` is O(1) with at most one transition per call. `LcdWriter_Step` writes exactly one byte. All elapsed-time tests use `Time_HasElapsed` (§5). |
| 5 | Compare release gaps during the sequence, before and after | CMake option `THERMAL_BLOCKING_ALARM`, `STATS` | The same code base builds either the base busy-wait (before) or the state machine (after). Procedure and results table in §6. |
| 6 | Document state ownership and task communication | this file, §3 and §4 | Ownership table and communication diagram |

## 2. Structure

```
src/main.c                    boot order (unchanged from the base)
src/app/components/           pure C: no FreeRTOS, no hardware -> host-testable
  Platform.h                  PLATFORM_CRITICAL_ENTER/EXIT, PLATFORM_ASSERT (target vs host)
  TimeUtil.h                  Time_Elapsed / Time_HasElapsed (wrap-safe)
  ThermalTypes.h              snapshot, config, mode enum, limits
  TempFilter  ThermalModel  CoolingCtrl  AlarmSeq  LcdWriter  LineAsm
  Command  ThermalConfig  SnapshotStore  ReleaseMon  TextFmt
src/app/services/             target glue
  Actuators                   single owner of relay arbitration, PWM, buzzer, fault LED, probes
  CpuLoad                     traceTASK_SWITCHED_IN idle accounting (was thermal_stats.c)
  Comms                       USART1 RX callback (ISR) -> LineAsm -> queue; TX writes; comm counters
src/app/tasks/
  App.c/.h                    creates contexts, queue, tasks; holds the handles
  Tasks.h                     task wiring structs, periods, notification bits
  Task_Acq  Task_Control  Task_Alarm  Task_Telemetry  Task_Command  Task_Display  Task_Stress
tests/host/                   separate CMake project for the PC
```

The base files `src/thermal_app.c/.h` and `src/thermal_stats.c/.h` are
deleted. Their logic was moved into the files above without being rewritten.
`SourceList.cmake` already globs `src/**/*.c` recursively. The three new
include folders are registered in `IncludeList.cmake`.

### Driver changes

- **`Lcd`:**
  - Takes its pins through `Lcd_ConfigType` (`Lcd_InitPins(&Panda_LcdConfig)`) instead of including `board.h`.
  - `Lcd_WriteCommand/Data` no longer busy-wait 50 µs. The caller spaces the bytes out, and the display task leaves at least one tick between bytes.
  - Init waits go through the `DelayMs` callback (`vTaskDelay`).
  - The unused `SetCursor/WriteString/Clear` helpers were removed.
- **Board:** `board.h/.c` now provide the `Panda_LcdConfig` constant.
- **Other drivers:** unchanged.

### Opaque-context pattern

```c
/* TempFilter.h */
typedef struct TempFilter TempFilter;              /* fields hidden */
TempFilter *TempFilter_Create(void);               /* NULL when the pool is exhausted */
boolean TempFilter_Update(TempFilter *Filter, sint16 Sample, boolean SampleValid, sint16 *Output);

/* TempFilter.c */
struct TempFilter { sint16 Window[8]; sint32 Sum; uint8 Count, Next, InvalidStreak;
                    boolean OutputValid; sint16 Output; boolean InUse; };
#ifndef TEMP_FILTER_POOL_SIZE
#define TEMP_FILTER_POOL_SIZE 4U
#endif
static TempFilter TempFilter_Pool[TEMP_FILTER_POOL_SIZE];
```

| Component | Pool (target) | Owner |
|---|---|---|
| TempFilter | 4 | Acq |
| ThermalModel | 3 | Acq |
| CoolingCtrl, AlarmSeq, LcdWriter, LineAsm, ThermalConfig, SnapshotStore | 1 each | see §3 |
| ReleaseMon | 2 (ACQ, CTRL) | Acq / Control |

Pools are claimed in `App_Init()` before the scheduler starts, inside
`PLATFORM_CRITICAL_ENTER/EXIT`. If any pool is too small, `App_Init` halts with
fail-safe outputs. The host tests raise every pool to 16.

The components use the repo types from `Std_Types.h` (`sint16`, `boolean`,
`uint32`). That header is plain C and builds on the PC.

## 3. State ownership

Every context has exactly one writer.

| Context / state | Single writer | Readers | How readers get it |
|---|---|---|---|
| 4 × TempFilter, 3 × ThermalModel | Acq task | — | Not shared |
| SnapshotStore | Acq task (`SnapshotStore_Publish`) | Control, Telemetry, Display | `SnapshotStore_Read` copies the whole snapshot under a critical section |
| ThermalConfig | Command task (setters) | Acq (sim inputs), Control (thresholds), Stress, Command (`GET_CFG`) | `ThermalConfig_Get` copies the whole struct. Each setter validates and applies inside one critical section, so a rejected command changes nothing. |
| CoolingCtrl (hysteresis memory) | Control task | — | Control publishes demand, relay request and fault through `Actuators_SetControl` |
| AlarmSeq | Alarm task | — | Alarm publishes "latched" through `Actuators_AlarmAssert/Release` |
| Actuators status + Relay 1 pin | Control (demand/request/fault) and Alarm (latch): separate fields, one module | Telemetry, Display (`Actuators_GetStatus`) | Relay 1 = request OR latched, computed and written inside one critical section in `Actuators.c` |
| LineAsm | USART1 ISR | — | Completed lines go by value through the command queue |
| ReleaseMon ACQ / CTRL | Acq / Control (`ReleaseMon_Mark`) | Telemetry, Command (`STATS`) | `ReleaseMon_Get` copies. Command only *requests* a reset (request counter). The owner applies it at its next mark, and `Get` already reports reset values while a request is pending. |
| CPU load window and peak | Telemetry (`CpuLoad_Update`) | Command | Peak reset uses the same request/apply counter pair |
| Idle-cycle accumulator | `traceTASK_SWITCHED_IN` hook | Telemetry | Read in a critical section |
| Alarm latency stats | Alarm task | Telemetry, Command | Critical-section copy, reset by request |
| Urgent event timestamps | One per source: EXTI0 ISR (GPIO), USART1 ISR (UART) | Alarm | 32-bit atomic reads; each slot has one writer |
| Fault counters | `TaskAcq_SensorFaults`, `TaskAcq_AdcErrors` (Acq), `Comms_IsrFaults` (USART1 ISR), `Comms_TelemetryDrops` (Telemetry), `Comms_ReplyDrops` (Command), `TotalMisses` in each ReleaseMon (owner) | Telemetry, Command | Summed when read (`fComm`, `fDeadline`). No counter has two writers, so no read-modify-write races. |
| Task handles, task wiring | `App_Init` (before the scheduler), then read-only | All tasks | `static` in `App.c`, accessors `App_GetAlarmTask()` and `App_GetStackReport()` |

Mutable globals left: none outside module-private `static` variables. `nm`
on the app, driver and BSP objects shows no externally visible `B`/`D`
symbol except CMSIS's `SystemCoreClock`. The only `extern` is the `const`
`Panda_LcdConfig`.

## 4. Task communication

```mermaid
flowchart LR
    PB0((PB0 falling)) --> EXTI[EXTI0 ISR p5]
    RX((UART RX)) --> UISR[USART1 ISR p6<br/>LineAsm]
    EXTI -- "stamp + xTaskNotifyFromISR GPIO" --> ALARM[Alarm task P4<br/>AlarmSeq]
    UISR -- "INJECT_FAULT: stamp + notify UART" --> ALARM
    UISR -- "xQueueSendFromISR (line by value)" --> CMD[Command task P1]
    CMD -- "xTaskNotify CLEAR" --> ALARM
    CMD -- "validated setters" --> CFG[(ThermalConfig)]
    CMD -- "reset requests" --> MON[(ReleaseMon x2)]
    CFG -- "Get copy" --> ACQ[Acq task P3, 10 ms<br/>4 TempFilter, 3 ThermalModel]
    CFG -- "Get copy" --> CTRL[Control task P2, 50 ms<br/>CoolingCtrl]
    ACQ -- "Publish" --> SNAP[(SnapshotStore)]
    SNAP -- "Read copy" --> CTRL
    SNAP -- "Read copy" --> TEL[Telemetry task P1, 100 ms]
    SNAP -- "Read copy" --> LCD[Display task P1, 250 ms<br/>LcdWriter]
    ACQ -- Mark --> MON
    CTRL -- Mark --> MON
    CTRL -- "SetControl" --> ACT{{Actuators<br/>relay = request OR latched}}
    ALARM -- "AlarmAssert / Release / SetBuzzer" --> ACT
    ACT -- "GetStatus copy" --> TEL
    ACT -- "GetStatus copy" --> LCD
    TEL -- "Comms_SendTelemetry (keeps 64 B free)" --> RING[(TX ring 256 B)]
    CMD -- "Comms_SendReply (waits)" --> RING
    RING --> TX((UART TX))
```

The urgent path is unchanged in principle. The ISR timestamps the event and
notifies the highest-priority task, and that task commands relay, buzzer and
fault LED before anything else. What is new: the Alarm task never blocks the
CPU any more, so Acq and Control keep running while the pattern plays, and a
second event is serviced as soon as it arrives.

## 5. Bounded steps and tick-wrap safety

### AlarmSeq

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

**Why each step is bounded:**
- `AlarmSeq_Step` is one `switch` with no loop: one comparison, at most one
  transition, then return. A very late call (for example after a debugger halt)
  advances only one phase, and the next calls catch up one phase at a time.
- `phaseStart += duration` keeps the pattern on its original 500 ms grid
  instead of drifting by the step lateness.

**Alarm task loop:**
1. Wait up to 10 ms while the pattern runs (otherwise forever) for a
   notification.
2. Handle `CLEAR` first, then `URGENT`, so an urgent event that arrives in the
   same wake-up is never cleared by accident.
3. `URGENT`: `Actuators_AlarmAssert()` (relay, buzzer, LED), record the
   latency, PB7 high, `AlarmSeq_Start`.
4. `Actuators_SetBuzzer(AlarmSeq_Step(...))`.
5. Re-arm EXTI0 once 50 ms have passed since a GPIO event.

Every pass does a fixed, small amount of work.

### LcdWriter

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> BUSY: Begin(line1, line2) / copy, step = 0
    BUSY --> BUSY: Step / write byte[step], step++ (step < 34)
    BUSY --> IDLE: Step writes byte 33
    BUSY --> BUSY: Begin -> rejected (FALSE)
```

A refresh is 34 steps: `0x80`, 16 characters, `0xC0`, 16 characters. There is
no clear command, because all 32 cells are overwritten. Each step is one
`Lcd_Write*` call: two nibble strobes with 1 µs EN pulses, about 4 µs.

Between steps the display task calls `vTaskDelay(2)`, which guarantees at
least one full 1 ms tick. `vTaskDelay(1)` could return a few µs later when
called just before a tick, which is shorter than the HD44780's 37 µs
instruction time. A refresh therefore takes about 68 ms, spread out, well
inside the 250 ms period. The base did it in one ~2 ms burst of busy-waits.

### The elapsed-time rule

```c
static inline uint32 Time_Elapsed(uint32 Now, uint32 Start) { return (uint32)(Now - Start); }
static inline boolean Time_HasElapsed(uint32 Now, uint32 Start, uint32 Duration)
{ return (Time_Elapsed(Now, Start) >= Duration) ? TRUE : FALSE; }
```

Never write `Now >= Start + Duration`: it fails when `Start + Duration` wraps
past zero before `Now` does.

| Where | Counter |
|---|---|
| `AlarmSeq_Step` (300/200 ms phases) | FreeRTOS tick, 1 kHz (`#error` if `configTICK_RATE_HZ != 1000`) |
| `Task_Alarm` EXTI0 re-arm after 50 ms | FreeRTOS tick |
| `CoolingCtrl_Update` snapshot age (> 30 ms = stale) | FreeRTOS tick |
| `ReleaseMon_Mark` gaps | DWT cycles (wraps every 59.6 s) |
| `CpuLoad`, alarm latency, `Dwt_DelayUs`, ADC timeouts | DWT cycles |

**How it is checked:**
- **Host tests:**
  - AlarmSeq runs its full pattern starting at `1000`, `0xFFFFFFFF − 700` (wrap mid-pattern) and `0xFFFFFFFF` (wrap right after start), with identical results.
  - CoolingCtrl checks a 26 ms (fresh) and a 31 ms (stale) snapshot across the tick wrap.
  - ReleaseMon measures gaps across a DWT wrap.
  - `Time_HasElapsed` is tested directly.
- **On target:** `-DTHERMAL_TEST_TICK_WRAP=ON` starts the tick at
  `0xFFFFFFFF − 30000`. Run 60 s, then `STATS`: misses 0, normal gaps, no `F`
  mode at t ≈ 30 s. Also send `INJECT_FAULT` at about 29.5 s so the beep
  pattern spans the wrap; it must still be 3 × 300/200 ms.

## 6. Before/after measurement (requirement 5)

1. **Before:** build and flash the blocking variant:
   ```
   cmake --preset debug -DTHERMAL_BLOCKING_ALARM=ON
   cmake --build cmake-build-debug --target flash
   ```
   The banner must read `# Thermal ECU REFACTOR alarm=blocking …`.
   Run 5 s, then `STATS_RESET`, `INJECT_FAULT`, wait 2 s, `STATS`. Note the
   ACQ and CTRL lines and the telemetry `fDeadline` jump. Then `CLEAR_FAULT`.
   Repeat 3 times and keep the worst values.
2. **After:** reconfigure with `-DTHERMAL_BLOCKING_ALARM=OFF` (the option is
   cached), flash, and check that the banner reads `alarm=state-machine`. Run
   exactly the same sequence.
3. **Scope:** probe PB6 (control release, 10 Hz square wave) and PB7 (alarm
   active) in both builds during the beep pattern.
   - Before: PB6 freezes for about 1.5 s while PB7 is high, then bursts.
   - After: PB6 keeps toggling every 50 ms.
4. **Telemetry gap:** read it from the terminal's line timestamps around the
   event; look for the largest gap between two `T,` lines.
5. **Second urgent event:** `STATS_RESET`, `INJECT_FAULT`, then about 0.5 s
   later a second `INJECT_FAULT` (or press SW4), wait 2 s, `STATS`. Record
   `lat_max`. Before: up to about 1.5 s. After: tens of µs.
6. **CPU peak:** `STATS` → `CPU peak` from the same run.

| Metric during alarm sequence | Before (blocking) | After (state machine) |
|---|---|---|
| ACQ gap min..max (µs) | 78..1505380 | 9993..10006 |
| CTRL gap min..max (µs) | 33..1547228 | 49993..50006 |
| ACQ / CTRL misses per event | 150 / 29 | 0 / 0 |
| Telemetry gap on host (ms) | 1594 | 110 |
| 2nd urgent event during sequence: latency (µs) | 998981 | 38 |
| CPU peak (%) | 100 | 4 |

**Expected:**
- **Before:**
  - ACQ and CTRL gap max ≈ 1 500 000 µs.
  - About 150 ACQ and about 30 CTRL misses per event.
  - Gap min near 0, from the catch-up releases.
  - Telemetry gap ≈ 1.5 s.
  - Second-event latency up to ≈ 1.5 s.
  - CPU peak 100 %, because the busy-wait counts as load.
- **After:**
  - ACQ gaps ≈ 10 000 ± a few µs, CTRL ≈ 50 000 ± a few µs.
  - 0 misses.
  - Telemetry gap ≈ 100 ms.
  - Second-event latency of tens of µs.
  - CPU peak close to the normal load.

## 7. Host tests

Built separately from the firmware with the PC compiler. Flags:
`-DTHERMAL_HOST_TEST -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Werror`,
plus AddressSanitizer and UBSan when the compiler supports them (Linux/WSL gcc
or clang; MinGW has no ASan, so CMake falls back automatically).

```bash
# WSL / Linux (with sanitizers)
cmake -S tests/host -B build-host
cmake --build build-host
ctest --test-dir build-host --output-on-failure     # or ./build-host/test_components

# Windows MinGW (no sanitizers)
cmake -S tests/host -B build-host -G Ninja -DCMAKE_C_COMPILER=gcc
cmake --build build-host && ctest --test-dir build-host
```

Result (WSL Ubuntu gcc 13.3, ASan + UBSan): `host tests: 288 passed, 0 failed`.
The MinGW build also passes.

| Area | Checks |
|---|---|
| TempFilter | Two sequences with 2-sample and 4-sample invalid bursts, isolated vs interleaved A/B (identical); hold 2, invalid on the 3rd, window restarts; truncating mean; pool gives exactly N, then NULL |
| ThermalModel | τ = 2 s and 8 s interleaved vs isolated (identical over 2000 steps); 63 % after one τ; settles exactly on −40.0 and 125.0 °C |
| AlarmSeq | Exact buzzer pattern stepped every 10 ms from 1000, 0xFFFFFFFF−700, 0xFFFFFFFF; one late step = one transition (6 calls for 6 transitions); no drift; restart while latched and mid-pattern; Clear |
| Command / ThermalConfig | Every NACK reason; input not modified; ISR detection agrees with the parser; defaults; all rejected setters leave the config `memcmp`-identical; low/high ordering both ways |
| LineAsm | CRLF and LF, empty lines, 32 OK / 33 TOO_LONG and recovery, RX error (also on an empty line), two instances interleaved byte by byte with an error on only one |
| LcdWriter | Exactly 34 steps, one byte per step, idle step writes nothing, Begin rejected while busy, correct 2 × 16 screen (padding and cutting) |
| CoolingCtrl | Demand truncation (401 → 0, 499 → 49), relay at LOW, hysteresis band 39.5..40.0, every fail-safe case, snapshot age across the tick wrap |
| SnapshotStore | Max over valid channels only, lowest channel wins a tie, sequence numbering |
| ReleaseMon | Gaps and jitter across a DWT wrap, miss counters, reset request visible at once and applied at the next mark |
| TextFmt | Byte-exact telemetry (`--`, `-,--`, negative values), ACK/NACK, CFG, all STATS lines, overflow flag, exact 16-character LCD lines |

## 8. Behaviour: preserved and deliberately changed

**Preserved byte for byte:**
- Telemetry, ACK/NACK, CFG, all STATS lines and both LCD lines.
- An automated check found all 65 string literals of the base `thermal_app.c`
  verbatim in `src/app`, except the banner. The host tests compare the
  assembled strings.
- Control law, hysteresis, fail-safe rules, filter (8-sample truncating mean,
  hold 2), models (same fixed point, τ, inputs, 20.0 °C start), command
  syntax and validation order.

**Deliberately changed:**

| Change | Why |
|---|---|
| Banner: `# Thermal ECU REFACTOR alarm=state-machine …` (or `alarm=blocking`) instead of `BASE` | Shows which build is flashed for the before/after measurement |
| A 2nd urgent event during the pattern restarts it at once, and is counted and latency-measured | The base serviced it only after 1.5 s (QA1 broken) |
| PB0 is re-armed 50 ms after its event | The base re-armed only after the 1.5 s sequence |
| `CLEAR_FAULT` is a notification to the Alarm task | Alarm owns the alarm state. Alarm has a higher priority, so the clear happens before the Command task even sends `ACK CLEAR_FAULT`. |
| LCD refresh: one byte per tick (about 68 ms) instead of one ~2 ms busy burst | Non-blocking display. The text is identical. |
| `STATS_RESET` is applied by each owner at its next release | Single writer. Getters report the reset values immediately, so `STATS_RESET` followed by `STATS` looks the same as before. |
| The snapshot before the first publish reports `maxCh` = none | The base reported channel 0 for the first ~10 ms; telemetry and LCD never showed it |

## 9. Memory and timing budget

| | Base | Refactor |
|---|---|---|
| Linker SRAM, Debug (QA4 ≤ 16 384 B) | 10 644 B | 10 928 B |
| .data / .bss / MSP+newlib reserve | 36 / 9 072 / 1 536 | 24 / 9 368 / 1 536 |
| Linker SRAM, Release | 10 640 B | 10 928 B |
| Flash, Debug / Release | 24 572 / 15 196 B | 30 540 / 17 924 B |
| FreeRTOS heap used (8 tasks + queue) | 6 736 B of 8 184 | 6 736 B of 8 184 (unchanged) |

The extra 296 B of .bss are the static component pools and task wiring. The
heap use is unchanged: same tasks, stack sizes and 34-byte queue item. TCB is
76 B and `Queue_t` is 72 B (read from the ELF). `configTOTAL_HEAP_SIZE`
stays 8 KB.

Worst-case stack, from `-fcallgraph-info=su` at `-O0`, with about 72 B added
for the context-switch frame:

| Task | Stack (words) | Worst case | Free |
|---|---|---|---|
| Alarm | 160 | 244 B (blocking build: 228 B) | 62 % |
| Acq | 192 | 296 B | 61 % |
| Ctrl | 160 | 284 B | 56 % |
| Telem | 224 | 456 B | 49 % |
| Cmd | 288 | 676 B | 41 % |
| Lcd | 192 | ≈ 492 B (Lcd_Init → vTaskDelay chain through the callback) | ≈ 36 % |
| Stress | 128 | 228 B | 55 % |

Confirm on the board with `STATS` (QA4 requires at least 25 %).

**Busy-waits left:**

| Busy-wait | Length |
|---|---|
| LCD EN pulse | 2 × 1 µs per nibble |
| ADC EOC poll | ~21 µs, 100 µs timeout |
| ADC power-up | 2 µs, init only |
| Stress task | The injected load itself (`STRESS`) |
| Blocking alarm loop | 1.5 s, compiled only with `THERMAL_BLOCKING_ALARM` |

The base LCD driver's 50 µs per-byte waits are gone.

## 10. Build variants

| Command | Purpose |
|---|---|
| `cmake --preset debug` | Default: state-machine alarm |
| `… -DTHERMAL_BLOCKING_ALARM=ON` | Before measurement (base busy-wait) |
| `… -DTHERMAL_TEST_TICK_WRAP=ON` | Tick wraps 30 s after boot |
| `cmake --preset release` | `-Os` |

All of these build with zero compiler warnings. The newlib
`_close/_lseek/_read/_write` linker notes predate Task 3.
