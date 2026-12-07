# Project: CubeMX, clocks, building

Main sources:
[CubeMX manual UM1718](https://www.st.com/resource/en/user_manual/um1718-stm32cubemx-for-stm32-configuration-and-initialization-c-code-generation-stmicroelectronics.pdf)
and [HAL manual UM1725](https://www.st.com/resource/en/user_manual/um1725-description-of-stm32f4-hal-and-lowlayer-drivers-stmicroelectronics.pdf).

Offline work needs these installed beforehand: CubeMX with the STM32CubeF4 package downloaded, a compiler and a
flashing tool.

## CubeMX settings to check on every new project

| Where | Setting | Why |
|---|---|---|
| part selector | exact part, such as STM32F411CEUx | memory size and clock limits |
| System Core, SYS, Debug | Serial Wire | keeps PA13 and PA14 for the debugger |
| System Core, RCC, HSE | Crystal/Ceramic Resonator | 25 MHz crystal, needed for USB |
| Clock Configuration | input 25, source HSE | see the clock tree below |
| Project Manager, Code Generator | separate `.c`/`.h` per peripheral | readable `main.c` |
| Project Manager, Code Generator | keep user code when regenerating | preserves `USER CODE` blocks |
| Project Manager, Toolchain | STM32CubeIDE, CMake or Makefile | choose one and commit it with the `.ioc` |

## Clock tree

SYSCLK = HSE / PLLM x PLLN / PLLP. USB needs 48 MHz from VCO / PLLQ.

| Part, goal | PLLM | PLLN | PLLP | PLLQ | SYSCLK | APB1 divider | Flash wait states at 3.3 V |
|---|---|---|---|---|---|---|---|
| F411, with USB | 25 | 192 | 2 | 4 | 96 MHz | 2 | 3 |
| F411, full speed, USB off | 25 | 200 | 2 | 5 | 100 MHz | 2 | 3 |
| F401, with USB | 25 | 336 | 4 | 7 | 84 MHz | 2 | 2 |

- A timer on an APB bus whose divider is above 1 runs at twice that bus clock. With the rows above, every timer
  runs at SYSCLK.
- The internal 16 MHz RC (HSI) can be off by several percent over temperature. Use the crystal for UART links, USB
  and timing.
- A wrong input frequency scales every clock, so baud rates and PWM frequencies come out wrong. Check that
  `HSE_VALUE` in `stm32f4xx_hal_conf.h` is `25000000U`.

`SystemClock_Config()` is generated from these values. Change them in the `.ioc`.

## USER CODE blocks

```c
/* USER CODE BEGIN Includes */
#include "app.h"               /* own files: app_t, app_init(), app_poll() */
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
static app_t app;
/* USER CODE END PV */
```

Regeneration deletes lines outside the markers in generated files. Keep logic in own files and call it from the
blocks, as laid out in [code:structure, firmware](../../../../code/skills/structure/references/firmware.md).
Add a new own source folder to the build too: CubeIDE source locations, `CMakeLists.txt` or the Makefile's
`C_SOURCES`.

## Generated files

| File | Holds |
|---|---|
| `Core/Src/main.c` | init order, main loop |
| `Core/Src/stm32f4xx_it.c` | interrupt handlers that call HAL |
| `Core/Src/stm32f4xx_hal_msp.c` and peripheral files | clocks, pins, DMA, NVIC per peripheral |
| `startup_stm32f4*.s` | vector table, handler names, stack setup |
| `*.ld` | flash and RAM sizes, minimum heap and stack |

Call `MX_DMA_Init()` before the init of any peripheral that uses DMA. If DMA stays silent, check this order first.

## Building

CubeIDE: Project, Build. CMake projects:

```bash
cmake --preset Debug
cmake --build --preset Debug
```

Makefile projects:

```bash
make -j8
make clean
```

Both command line routes need `arm-none-eabi-gcc` on the PATH. The core flags for these parts:

```text
-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F411xE
```

The FPU handles `float`, while `double` runs in software. Write constants as `1.5f`.

## Inspecting a build

```bash
arm-none-eabi-size build/app.elf                          # text + data = flash, data + bss = static RAM
arm-none-eabi-objcopy -O binary build/app.elf app.bin     # image for DFU
arm-none-eabi-objcopy -O ihex build/app.elf app.hex
arm-none-eabi-addr2line -f -e build/app.elf 0x08001234    # address to function and line
arm-none-eabi-nm --size-sort -S build/app.elf             # largest symbols last
arm-none-eabi-objdump -d -S build/app.elf > app.lst
```

With newlib-nano, `printf` of `%f` needs the linker flag `-u _printf_float`.
