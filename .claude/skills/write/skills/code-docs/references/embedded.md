# Embedded C and C++

Doxygen with `@` commands in headers, as ESP-IDF and the STM32 HAL write them.

## Format

| Part | Form |
|---|---|
| File | `/** @file` and `@brief` at the top of a main file or header with global items |
| Summary | `/** @brief One sentence.` |
| Parameters, result | `@param[in]`, `@param[out]`, `@return` |
| Status codes | `@retval CODE meaning` |
| Example | `@code{c}` to `@endcode` |
| Field, macro | `/**< unit, meaning */` after it |

C++ firmware classes follow [cpp.md](cpp.md), written with `@` commands.

## What a board comment states

- Unit, scale and byte order of every value sent or received.
- Timing: period, timeout, and what the board does when it expires.
- Whether a function is safe to call from an interrupt.
- The safe state after reset, and after a lost bus, link or sensor.

Values sit in the board's
[configuration header](../../../../code/skills/structure/references/firmware.md#configuration), each with its unit. Frame layouts and ids also have a
[home on the ROS side](../../../../../../docs/structure/parameters.md#where-the-shared-values-live): keep the two
sides equal and name the matching file in the header.

In CubeMX files, put comments between `USER CODE BEGIN` and `USER CODE END`, so regeneration keeps them.

## Struct and function

A struct and its functions [play the part of a class](../../../../code/skills/principles/references/oop.md#c-firmware),
so the struct's example creates one and uses it. This board reads a battery through an ADC and a voltage divider.

```c
/** @brief One ADC reading of the battery divider.
 *  @code{c}
 *  const battery_sample_t sample = {.counts = 2048, .full_scale_mv = 26400};
 *  uint32_t mv = battery_millivolts(&sample);  // 13200
 *  @endcode */
typedef struct {
  uint16_t counts;        /**< 12 bit ADC reading, 0 to 4095 */
  uint32_t full_scale_mv; /**< mV, battery voltage at 4096 counts */
} battery_sample_t;

/** @brief Battery voltage of one sample.
 *  @param[in] sample Reading and scale.
 *  @return Voltage in mV, rounded down. */
uint32_t battery_millivolts(const battery_sample_t *sample);
```

Take field widths and scales sent on the bus from the board's settings.

## Prove the examples

Keep hardware-free logic in its own source and header. Then the example compiles on a laptop:

1. Copy the example lines into a `main` that asserts the stated value.
2. Compile it with the logic source, for example `gcc -std=c11 -Wall -Werror main.c battery.c`, and run it.
3. Where the board project has a host test, keep the same lines there and compare them by eye after each change.

For an example that touches registers or a peripheral, build the board project to prove that it compiles. A person
flashes, powers and moves real hardware, so write "unverified on the board" until that has happened.
