# Embedded Task3 Thermal ECU

FreeRTOS firmware for a Thermal ECU on the Panda trainer board
(**STM32F103C8T6**: Cortex-M3, 64 KB Flash, 20 KB RAM, **72 MHz** from the
8 MHz HSE crystal). The CMake target and output files are named
`Embedded_Task3_Thermal_ECU` (`.elf`, `.hex`, `.bin`, `.map`).

The ECU samples one ADC channel and three simulated channels every 10 ms,
publishes a coherent snapshot, drives a PWM cooling LED and Relay 1 every
50 ms, raises an urgent alarm (relay, buzzer, fault LED) from a UART command
or the PB0 header pin, sends CSV telemetry every 100 ms and shows mode, demand
and the hottest channel on the 16x2 LCD.

| Document | Content |
| --- | --- |
| [docs/Task3_Base.md](docs/Task3_Base.md) | The first working version (commit `56e3049` on `main`), board setup, UART commands and telemetry format, acceptance-test procedures |
| [docs/Task3_Refactor.md](docs/Task3_Refactor.md) | The refactoring: opaque per-instance contexts, non-blocking alarm and LCD state machines, state ownership, host tests, before/after measurement |
| [README_CLION.md](README_CLION.md) | Build, flash and debug from CLion or the terminal |

UART: CH340 port at **9600 baud, 8N1**, no flow control, lines end with CRLF
or LF. Commands: `SET_LOW`, `SET_HIGH`, `SET_SIM_CH`, `INJECT_FAULT` (plus lab
extras `CLEAR_FAULT`, `GET_CFG`, `STATS`, `STATS_RESET`, `STRESS`).

Build options (CMake cache, default OFF):

| Option | Effect |
| --- | --- |
| `-DTHERMAL_BLOCKING_ALARM=ON` | Compiles the base blocking alarm sequence, for the "before" measurement |
| `-DTHERMAL_TEST_TICK_WRAP=ON` | Starts the FreeRTOS tick 30 s before the 32-bit wrap |

Host unit tests for the pure components: see
[docs/Task3_Refactor.md](docs/Task3_Refactor.md#host-tests).

Board test (hardware in the loop): `tools/hil_test.py`, results in
[docs/test_report.md](docs/test_report.md).

## Required tools

Use **OpenOCD** for both flashing and debugging through an **ST-Link V2**.

| Tool | Purpose |
| --- | --- |
| Arm GNU Toolchain (`arm-none-eabi`) | Compile the firmware and supply ARM GDB |
| CMake 3.30+ and Ninja | Configure and build; available with CLion |
| OpenOCD 0.12+ | Program the STM32 and provide the GDB server |
| CLion | Build, flash and debug from the IDE |

Install the Windows ST-Link USB driver. Set these paths for your installation:

| Setting | File | Example |
| --- | --- | --- |
| `ARM_DIR` | [cmake/ArmToolchain.cmake](cmake/ArmToolchain.cmake) | `C:/Tools/arm-gnu-toolchain-15.3.rel2` |
| `OPENOCD_BIN_DIR` | [cmake/Programming.cmake](cmake/Programming.cmake) | `C:/Tools/xpack-openocd-0.12.0-7/bin` |

On first opening the project, use **Reset Cache and Reload Project** in CLion.
Repeat this after changing a previously cached path. See the
[initial setup screenshots](README_CLION.md#initial-setup-reset-cache-and-reload-project).
OpenOCD uses [debug/panda-stlink.cfg](debug/panda-stlink.cfg) for the ST-Link/SWD
connection.

## FreeRTOS integration: `FreeRTOS.cmake`

[CMakeLists.txt](CMakeLists.txt) includes the added
[cmake/FreeRTOS.cmake](cmake/FreeRTOS.cmake), which adds the kernel source files
and include paths to the firmware target.

FreeRTOS Kernel **V11.3.1**, from **FreeRTOSv202604.01-LTS**, is stored under:

```text
FreeRTOSv202604.01/FreeRTOS-Kernel/
```

The CMake source list contains:

| File relative to the kernel folder | Purpose |
| --- | --- |
| `tasks.c` | Task creation, scheduling and delays |
| `list.c` | Internal lists used by the kernel |
| `queue.c` | Queues and semaphore support |
| `timers.c` | Software timers |
| `event_groups.c` | Event groups |
| `stream_buffer.c` | Stream and message buffers |
| `croutine.c` | Co-routines |
| `portable/GCC/ARM_CM3/port.c` | GCC Cortex-M3 context switching and tick setup |
| `portable/MemMang/heap_1.c` | RTOS memory allocation |

The include paths are `include/` and `portable/GCC/ARM_CM3/` inside the kernel
folder, plus the project's `include/` directory.

[include/FreeRTOSConfig.h](include/FreeRTOSConfig.h) sets a **1 kHz tick**, an
**8 KB heap**, preemption and time slicing. It maps the FreeRTOS interrupt
handlers to the existing `SVC_Handler`, `PendSV_Handler` and `SysTick_Handler`.
Optional features such as software timers, event groups, stream buffers and
co-routines are currently disabled in the configuration, even though their
source files are listed in CMake.

**`heap_1` cannot free allocated memory**, so task deletion is disabled. Only
`heap_1.c` is selected for compilation from the available heap implementations.

`main()` sets `SystemCoreClock` from `Rcc_GetSysClockHz()` before starting the
scheduler. Tasks block with `vTaskDelay()` / `xTaskDelayUntil()`;
`Dwt_DelayUs()` is a busy-wait meant only for microsecond delays in drivers.

## Project files

| Folder | Contents |
| --- | --- |
| `src/` | `main.c` (boot order) and `app/` (components, services, tasks) |
| `include/` | `FreeRTOSConfig.h` (CPU-load trace hook, tick-wrap option) |
| `tests/host/` | PC unit tests for `src/app/components` |
| `BSP/Panda/` | Board pin roles, buzzer release, safe I/O init, LCD pin config |
| `Drivers/` | GPIO, RCC, USART, DWT, ADC, PWM, EXTI and LCD drivers |
| `Lib/` | Shared types (`Std_Types.h`) and bit macros (`Bit_Math.h`) |
| `cmake/` | Toolchain, sources, FreeRTOS and programming targets |
| `debug/` | OpenOCD configuration and GDB scripts |
| `STM32-base/`, `STM32-base-STM32Cube/` | Startup, linker scripts and device headers |

Third-party license information is in [THIRD_PARTY.md](THIRD_PARTY.md).

## Flash and debug

Connect ST-Link **SWDIO to PA13**, **SWCLK to PA14**, and **GND to GND** on the
Blue Pill SWD header. Set **BOOT0 = 0**. Power the board and connect the probe's
voltage reference as required by its pin labels; avoid connecting two power
outputs together. The Panda USB Type-B port provides the CH340 serial connection.

Follow [README_CLION.md](README_CLION.md) for **Panda Run (HEX)**,
**Panda Debug (ELF)** and [equivalent terminal commands](README_CLION.md#equivalent-terminal-commands).
To view USART output, follow the
[CLion Serial Connections steps](README_CLION.md#view-usart-characters-in-clion).
