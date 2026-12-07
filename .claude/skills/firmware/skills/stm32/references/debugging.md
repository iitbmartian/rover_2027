# Debugging

Main sources:
[CubeProgrammer manual UM2237](https://www.st.com/resource/en/user_manual/um2237-stm32cubeprogrammer-software-description-stmicroelectronics.pdf)
and [AN4989, debug toolbox](https://www.st.com/resource/en/application_note/an4989-stm32-microcontroller-debug-toolbox-stmicroelectronics.pdf).

**Warning: flashing, resetting or halting a powered board can move a motor.** PWM can continue while the core is
halted, and the rover or a joint can cause injury or damage. A person does these steps with the wheels off the
ground, other actuators unloaded or unpowered, and the power stop in reach.

## ST-LINK with CubeProgrammer

```bash
STM32_Programmer_CLI -c port=SWD mode=UR                          # connect under reset (wire NRST)
STM32_Programmer_CLI -c port=SWD -w build/app.elf -v -rst         # write, verify, reset
STM32_Programmer_CLI -c port=SWD -r32 0x40023874 1                # read RCC_CSR (reset flags)
STM32_Programmer_CLI -c port=SWD -e all                           # erases the whole flash
```

## gdb with OpenOCD

Terminal 1:

```bash
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg
```

Terminal 2:

```text
arm-none-eabi-gdb build/app.elf
(gdb) target extended-remote :3333
(gdb) monitor reset halt
(gdb) load
(gdb) break main
(gdb) continue
(gdb) bt
(gdb) info registers
(gdb) x/8wx $sp
(gdb) watch limit.hits
```

Build with `-Og -g3` for readable stepping. CubeIDE offers the same through Debug, with live expressions and the
SFR view for peripheral registers.

## printf over UART

Adapter RX goes to the board's TX, with common ground, at 3.3 V logic. In CubeIDE projects `syscalls.c` provides a
weak `_write`, so this definition replaces it.

```c
#include "main.h"
#include <stdio.h>

extern UART_HandleTypeDef huart1;

typedef struct { UART_HandleTypeDef *uart; uint32_t timeout_ms; } log_port_t;

static const log_port_t log_port = {&huart1, 20};

int log_port_write(const log_port_t *self, const char *buf, int len)
{
    HAL_UART_Transmit(self->uart, (uint8_t *)buf, (uint16_t)len, self->timeout_ms);
    return len;
}

int _write(int fd, char *buf, int len)
{
    (void)fd;
    return log_port_write(&log_port, buf, len);
}
```

This blocks for about 87 us per character at 115200 baud, and the 20 ms timeout cuts messages past about 230
characters. Print short lines from the main loop at a low rate, ending in `\n` so the buffer flushes. For high
rates, log into a ring buffer sent by DMA. An ST-LINK with SWO wired to PB3 can carry `ITM_SendChar` output instead.

## Reading a HardFault

The core stacks R0 to R3, R12, LR, PC and xPSR on entry. The stacked PC points at or near the failing instruction.
In CubeMX, turn off generation of `HardFault_Handler` (NVIC, Code generation) before defining this one.

```c
#include "main.h"

void board_safe_state(void);

typedef struct { uint32_t pc, lr, cfsr, hfsr, mmfar, bfar; } fault_report_t;

volatile fault_report_t fault;                              /* read it in the debugger */

static void fault_report_capture(volatile fault_report_t *self, const uint32_t *frame)
{
    self->lr = frame[5];
    self->pc = frame[6];
    self->cfsr = SCB->CFSR;
    self->hfsr = SCB->HFSR;
    self->mmfar = SCB->MMFAR;
    self->bfar = SCB->BFAR;
}

__attribute__((used)) static void fault_record(const uint32_t *frame)
{
    board_safe_state();
    fault_report_capture(&fault, frame);
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) __BKPT(0);
    for (;;) {
    }
}

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile("tst lr, #4      \n"
                   "ite eq          \n"
                   "mrseq r0, msp   \n"
                   "mrsne r0, psp   \n"
                   "b fault_record  \n");
}
```

Turn `fault.pc` into a line with `arm-none-eabi-addr2line -f -e build/app.elf <pc>`.

| CFSR bit | Meaning | Usual cause |
|---|---|---|
| 1 `DACCVIOL` | data access violation | access to a protected region |
| 9 `PRECISERR` | bus error, address in BFAR | wild pointer to an address that does not exist |
| 10 `IMPRECISERR` | bus error from a buffered write | the faulting write is somewhat before PC |
| 16 `UNDEFINSTR` | undefined instruction | jump into data, corrupted function pointer |
| 17 `INVSTATE` | wrong execution state | function pointer with bit 0 clear |
| 18 `INVPC` | bad exception return | stack corruption |
| 24 `UNALIGNED` | unaligned access | wide access through a cast byte pointer |

MMFAR and BFAR hold a valid address only while bit 7 or bit 15 of CFSR is set.

## Symptom, check, fix

| Symptom | Check | Fix |
|---|---|---|
| debugger cannot connect | SYS Debug setting, wiring | connect under reset, set Serial Wire, or use DFU |
| runs only under the debugger | BOOT0, semihosting calls | BOOT0 low, remove semihosting |
| stops before the main loop | `Error_Handler` from clock init | HSE enabled, 25 MHz, PLL values |
| baud or PWM rate wrong by a ratio | `HSE_VALUE`, APB timer doubling | match the clock tree |
| `HAL_Delay` never returns | called inside an interrupt | move it to the loop |
| resets repeatedly | RCC reset flags | watchdog feed, supply dips, NRST noise |
| values freeze in a release build | shared variable | `volatile` or critical section |
| UART receive stops | error callback | restart reception |
| UART garbage | common ground, baud, voltage level | wire ground, 3.3 V logic |
| I2C `HAL_BUSY` or `HAL_ERROR` | `HAL_I2C_GetError`, address shift, pull-ups | recover the bus, shift the address |
| SPI reads 0x00 or 0xFF | chip select, mode, MISO wiring | scope the lines |
| DMA silent | init order, stream mode | `MX_DMA_Init` first |
| ADC channels swapped or noisy | rank order, sampling time | longer sampling, averaging |
| CAN controller sends nothing | CANSTAT mode, crystal, second node, termination | loopback test, correct CNF values |
| random crashes | stack size, array bounds | raise minimum stack, watchpoint the damaged variable |
