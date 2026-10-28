# STM32F1 FreeRTOS Task 1 submission

Video: https://drive.google.com/file/d/1hLy1NnUprP9g7JD7oVF53yzjVlFU6mFU/view?usp=sharing

A CMake project for the **STM32F103C8T6**: Cortex-M3, **64 KB Flash**, **20 KB
RAM**, using the internal **8 MHz HSI** clock. The firmware target is
`stm32f103-rtos-template`. This repository implements the Task 1 UART message
protocol with FreeRTOS.

[src/main.c](src/main.c) initializes the board, starts the FreeRTOS receive and
send tasks. The receive task polls USART1, assembles complete CR/LF-terminated
commands, validates them, and copies requests into a FreeRTOS queue. The send
task owns the sampling period, handles queued command replies, and generates
periodic samples. RED1 indicates transmitted samples and RED2 indicates valid
commands accepted by the receive task. Enable the corresponding LED DIP
switches and the UART TX/RX switches on the Panda board.

## UART protocol

USART1 uses **9600 baud, 8 data bits, no parity, one stop bit**, with no
hardware flow control. Commands and responses are ASCII lines terminated by
`\r\n`.

| Direction | Message | Result |
| --- | --- | --- |
| Linux to MCU | `GET_STATUS` | MCU replies `STATUS RUNNING` |
| Linux to MCU | `SET_PERIOD <milliseconds>` | Accepts 100–5000 ms and replies `ACK SET_PERIOD` |
| Linux to MCU | Invalid command or period | MCU replies `ERR <reason>` |
| MCU to Linux | `SAMPLE <sequence> <value>` | One sample per configured interval |

Sampling starts at **1000 ms**. The sequence starts at 1 and increments for
each sample; the simulated value is `sequence % 100`. The receive task passes
requests by value through the queue, while only the send task writes to USART,
so complete outgoing lines are not interleaved between application tasks.

The current USART driver uses polling reception rather than an interrupt-driven
receive queue. The receive task therefore continuously polls for incoming
bytes while the higher-priority send task handles queued commands and periodic
sampling.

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

Call `SystemCoreClockUpdate()` after setting the clock and before starting the
scheduler. `DelayMs()` is an approximate busy-wait that leaves SysTick untouched;
use `vTaskDelay()` or `xTaskDelayUntil()` when a task should block.

## Project files

| Folder | Contents |
| --- | --- |
| `src/` | Application tasks and startup in `main.c` |
| `include/` | Application configuration, including `FreeRTOSConfig.h` |
| `BSP/Panda/` | Board pins and buzzer setup |
| `Drivers/` | GPIO, RCC and USART drivers |
| `Lib/` | Shared types and delay utility |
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
