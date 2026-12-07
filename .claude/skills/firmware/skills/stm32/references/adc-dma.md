# ADC and DMA

Main source:
[HAL ADC driver](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/blob/master/Src/stm32f4xx_hal_adc.c)
(usage notes at the top). Accuracy:
[AN2834](https://www.st.com/resource/en/application_note/an2834-how-to-get-the-best-adc-accuracy-in-stm32-microcontrollers-stmicroelectronics.pdf).

## Limits

| Item | Value |
|---|---|
| converter | one ADC, 12 bit, 0 to 4095 across 0 V to VDDA |
| ADC clock, VDDA 2.4 to 3.6 V | 36 MHz maximum, from PCLK2 / 2, 4, 6 or 8 |
| conversion time at 12 bit | (sampling cycles + 12) / ADC clock |
| external pins on the Black Pill | channels 0 to 9: PA0 to PA7, PB0, PB1 |

A high source impedance (a large divider) needs a long sampling time or a buffer. Start with 84 cycles or more and
add a small capacitor at the pin.

**Warning: a voltage above 3.3 V on an analog input can damage the chip.** The board then reads wrong or dies.
Size the divider or amplifier on battery and current sense signals for the highest voltage, spikes included.

## One reading, polled

```c
#include "main.h"
#include <stdbool.h>

typedef struct { ADC_HandleTypeDef *adc; } analog_t;

bool analog_read(const analog_t *self, uint16_t *out)
{
    bool ok = false;
    if (HAL_ADC_Start(self->adc) == HAL_OK &&
        HAL_ADC_PollForConversion(self->adc, 2) == HAL_OK) {    /* timeout in ms */
        *out = (uint16_t)HAL_ADC_GetValue(self->adc);
        ok = true;
    }
    HAL_ADC_Stop(self->adc);
    return ok;
}
```

## Several channels, continuous with DMA

CubeMX settings:

| Setting | Value |
|---|---|
| Scan Conversion Mode | enabled |
| Continuous Conversion Mode | enabled |
| DMA Continuous Requests | enabled |
| Number Of Conversion | 3, one rank per channel |
| DMA | ADC1, circular, half word on both sides |

```c
#include "main.h"
#include <stdbool.h>

extern ADC_HandleTypeDef hadc1;

#define ADC_CHANNELS 3
#define ADC_SETS     16

typedef struct {
    ADC_HandleTypeDef *adc;
    volatile uint16_t buf[ADC_SETS * ADC_CHANNELS];
} adc_scan_t;

static adc_scan_t scan = {.adc = &hadc1};

bool adc_scan_start(adc_scan_t *self)
{
    return HAL_ADC_Start_DMA(self->adc, (uint32_t *)self->buf, ADC_SETS * ADC_CHANNELS) == HAL_OK;
}

uint16_t adc_scan_average(const adc_scan_t *self, unsigned rank)    /* rank counts from 0 */
{
    uint32_t sum = 0;
    for (unsigned i = 0; i < ADC_SETS; i++) {
        sum += self->buf[i * ADC_CHANNELS + rank];
    }
    return (uint16_t)(sum / ADC_SETS);
}

void adc_scan_on_error(adc_scan_t *self, const ADC_HandleTypeDef *adc)
{
    if (adc != self->adc) return;
    HAL_ADC_Stop_DMA(self->adc);                            /* overrun stops the stream */
    adc_scan_start(self);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    adc_scan_on_error(&scan, adc);
}
```

For samples at an exact rate, turn continuous mode off and trigger conversions from a timer's TRGO output. Process
blocks in `HAL_ADC_ConvHalfCpltCallback` (first half) and `HAL_ADC_ConvCpltCallback` (second half).

## Volts

`volts = raw * VDDA / 4095`. VDDA is the board's 3.3 V rail and moves a little. To measure it, convert the internal
reference (`ADC_CHANNEL_VREFINT`): `VDDA = 3.3 * VREFINT_CAL / raw_vrefint`. `VREFINT_CAL` is the factory value at
the address given in the datasheet's reference voltage section. The internal temperature sensor needs at least 10 us of sampling.
Use `ADC_CHANNEL_TEMPSENSOR`: HAL maps it to channel 16 on the F401, and to channel 18, shared with VBAT, on the F411.

## DMA

There are two controllers with eight streams each. Each peripheral request is wired to fixed stream and channel
pairs (request mapping table in the reference manual). CubeMX offers the valid ones.

| Request | Controller, stream, channel |
|---|---|
| ADC1 | DMA2 stream 0 or 4, channel 0 |
| USART1 RX | DMA2 stream 2 or 5, channel 4 |
| USART1 TX | DMA2 stream 7, channel 4 |
| USART2 RX, TX | DMA1 stream 5, stream 6, channel 4 |

- Buffers used by DMA must outlive the transfer: `static` or global.
- The length counts data items of the peripheral width, up to 65535.
- Circular mode runs until stopped. Normal mode ends after one block and needs a restart.
- These parts have no data cache, so buffers need no cache maintenance.
