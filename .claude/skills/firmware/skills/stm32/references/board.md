# Board and chips

Main sources: [F411 datasheet](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf) and the board maker's
[WeAct Black Pill repository](https://github.com/WeActStudio/WeActStudio.MiniSTM32F4x1) (schematics, pinout).

## F401 and F411

| Item | F401CC | F401CE | F411CE |
|---|---|---|---|
| core clock, max | 84 MHz | 84 MHz | 100 MHz |
| flash | 256 KB | 512 KB | 512 KB |
| SRAM | 64 KB | 96 KB | 128 KB |
| APB1 / APB2, max | 42 / 84 MHz | 42 / 84 MHz | 50 / 100 MHz |
| HAL part define | `STM32F401xC` | `STM32F401xE` | `STM32F411xE` |
| CAN peripheral | none | none | none |

Shared by all three: Cortex-M4 with single-precision FPU, one 12-bit ADC, DMA1 and DMA2, USB full speed, 3 USARTs
(1, 2, 6), 3 I2C, timers TIM1 to TIM5 and TIM9 to TIM11, IWDG and WWDG. The F411 adds SPI5.

Firmware set up for 100 MHz overclocks an F401. Build for the part fitted.

## Black Pill (WeAct style)

Clone boards differ, so check the one in hand against its schematic.

| Item | Connection |
|---|---|
| high speed crystal (HSE) | 25 MHz |
| low speed crystal (LSE) | 32.768 kHz on PC14, PC15 |
| LED | PC13, lights when the pin is low |
| KEY button | PA0 to ground, enable the internal pull-up |
| BOOT0 | button |
| BOOT1 | PB2 |
| SWD header | 3V3, SWDIO (PA13), SWCLK (PA14), GND |
| USB connector | PA11 (D-), PA12 (D+) |
| optional SPI flash footprint | PA4 to PA7 (SPI1) |

## Pins worth knowing

| Function | Pins |
|---|---|
| ADC channels 0 to 9 | PA0 to PA7, PB0, PB1 |
| USART1 TX, RX | PA9, PA10 or PB6, PB7 |
| USART2 TX, RX | PA2, PA3 |
| I2C1 SCL, SDA | PB6, PB7 or PB8, PB9 |
| SPI1 SCK, MISO, MOSI | PA5, PA6, PA7 or PB3, PB4, PB5 |
| SPI2 SCK, MISO, MOSI | PB13, PB14, PB15 |
| debug, keep for SWD | PA13, PA14 (PB3 is SWO) |

CubeMX shows every alternate function of a pin. The datasheet's alternate function table is the authority.

## Electrical limits

**Warning: motors, relays and 12 V or 24 V signals exceed the pin ratings.** A direct connection destroys the chip.
Drive loads through a driver, and level-shift or divide higher voltages.

| Limit | Value |
|---|---|
| chip supply | 1.7 to 3.6 V (the board regulates 5 V to 3.3 V) |
| current per pin, absolute maximum | 25 mA |
| current of all I/O pins together, absolute maximum | 120 mA |
| PC13, PC14, PC15 | 3 mA, slow, sink only |
| 5 V tolerant inputs | pins marked FT in the pin table, in digital mode |
| analog input | 0 V to VDDA |

Use one 5 V source at a time: USB or the 5V pin. Two sources can feed each other.

## Boot modes

| BOOT0 at reset | BOOT1 (PB2) | Starts from |
|---|---|---|
| low | any | flash (normal) |
| high | low | system bootloader (USB DFU, UART and others) |
| high | high | SRAM |

## USB DFU

The ROM bootloader needs no debugger. Source:
[AN2606](https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf).
The warning in [debugging](debugging.md) applies to flashing.

1. Connect USB. Hold BOOT0, press and release reset, then release BOOT0 after half a second.
2. List the device: `STM32_Programmer_CLI -l usb` or `dfu-util -l`.
3. Write with one of these:

```bash
STM32_Programmer_CLI -c port=USB1 -w firmware.bin 0x08000000 -v
dfu-util -a 0 -s 0x08000000:leave -D firmware.bin
```

4. Press reset.

USB DFU runs from the external crystal, which the 25 MHz part satisfies. UART bootloading uses USART1 (PA9, PA10)
at 8 data bits, even parity. If the board stays absent over DFU, disconnect whatever is wired to PA9 and PA10 and
try a cable known to carry data.

## SWD

An ST-LINK needs SWDIO, SWCLK, GND and 3V3 (target voltage sense). Wire NRST too when firmware remaps PA13 or PA14
or sleeps early: "connect under reset" then recovers the board. Commands are in [debugging](debugging.md).
