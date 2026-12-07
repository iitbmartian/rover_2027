# External CAN

These chips have no CAN peripheral. Wiring: STM32 to MCP2515 over SPI, MCP2515 `TXCAN`/`RXCAN` to a transceiver,
transceiver to CANH/CANL, with 120 ohm at each of the two bus ends. Frame ids and scales:
[firmware:can-protocol](../../can-protocol/SKILL.md). The bus and its bit rate:
[docs/can](../../../../../../docs/can/README.md).

| Point | Fact |
|---|---|
| SPI | mode 0,0 or 1,1, MSB first, 10 MHz maximum |
| supply | 2.7 to 5.5 V. At 5 V an input high needs 3.5 V, above the STM32's 3.3 V: level-shift, or power it at 3.3 V |
| transceiver | check its supply: many modules carry a 5 V part such as the TJA1050 |
| crystal | read it off the module (commonly 8 or 16 MHz) and set the timing to match |
| INT pin | active low: EXTI falling edge, or poll it |

| Crystal | Bit rate | CNF1, CNF2, CNF3 | Sample point |
|---|---|---|---|
| 8 MHz | 250 kbit/s | `0x00, 0xB5, 0x01` | 87.5 % |
| 8 MHz | 500 kbit/s | `0x00, 0x91, 0x01` | 75 % |
| 16 MHz | 250 kbit/s | `0x01, 0xB5, 0x01` | 87.5 % |
| 16 MHz | 500 kbit/s | `0x00, 0xB5, 0x01` | 87.5 % |

Source:
[MCP2515 datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/MCP2515-Stand-Alone-CAN-Controller-with-SPI-20001801J.pdf).
The code below configures the chip and sends an 11-bit id frame. For receiving, read `CANINTF` (0x2C) and use the
READ RX BUFFER instructions (0x90, 0x94). Read `EFLG` (0x2D) to detect bus off and overflow.

```c
#include "main.h"
#include <string.h>
#include <stdbool.h>

typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
} mcp2515_t;

static bool mcp2515_xfer(const mcp2515_t *self, uint8_t *tx, uint8_t *rx, uint16_t n)
{
    HAL_GPIO_WritePin(self->cs_port, self->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef s = HAL_SPI_TransmitReceive(self->spi, tx, rx, n, 2);
    HAL_GPIO_WritePin(self->cs_port, self->cs_pin, GPIO_PIN_SET);
    return s == HAL_OK;
}

static bool mcp2515_write(const mcp2515_t *self, uint8_t reg, uint8_t val)
{
    uint8_t tx[3] = {0x02, reg, val}, rx[3];
    return mcp2515_xfer(self, tx, rx, 3);
}

static bool mcp2515_read(const mcp2515_t *self, uint8_t reg, uint8_t *val)
{
    uint8_t tx[3] = {0x03, reg, 0}, rx[3] = {0};
    bool ok = mcp2515_xfer(self, tx, rx, 3);
    *val = rx[2];
    return ok;
}

bool mcp2515_init(const mcp2515_t *self, uint8_t cnf1, uint8_t cnf2, uint8_t cnf3)
{
    uint8_t cmd = 0xC0, dummy, stat;                        /* RESET: enters configuration mode */
    if (!mcp2515_xfer(self, &cmd, &dummy, 1)) return false;
    HAL_Delay(2);
    if (!mcp2515_read(self, 0x0E, &stat) || (stat & 0xE0) != 0x80) return false;    /* absent */
    if (!mcp2515_write(self, 0x2A, cnf1) || !mcp2515_write(self, 0x29, cnf2) ||
        !mcp2515_write(self, 0x28, cnf3)) return false;
    if (!mcp2515_write(self, 0x60, 0x60) || !mcp2515_write(self, 0x70, 0x60)) return false; /* all */
    if (!mcp2515_write(self, 0x0F, 0x00)) return false;     /* normal mode, 0x40 = loopback */
    HAL_Delay(2);
    return mcp2515_read(self, 0x0E, &stat) && (stat & 0xE0) == 0x00;
}

bool mcp2515_send(const mcp2515_t *self, uint16_t id, const uint8_t *data, uint8_t len)
{
    uint8_t ctrl, tx[14] = {0x40}, rx[14];                  /* LOAD TX BUFFER 0 */
    if (len > 8 || id > 0x7FF) return false;
    if (!mcp2515_read(self, 0x30, &ctrl) || (ctrl & 0x08)) return false;    /* still pending */
    tx[1] = (uint8_t)(id >> 3);
    tx[2] = (uint8_t)(id << 5);
    tx[5] = len;
    memcpy(&tx[6], data, len);
    if (!mcp2515_xfer(self, tx, rx, (uint16_t)(6 + len))) return false;
    uint8_t rts = 0x81;                                     /* request to send buffer 0 */
    return mcp2515_xfer(self, &rts, rx, 1);
}
```

A frame stays pending while no other node acknowledges it. Test the SPI side alone in loopback mode first.
`mcp2515_init` uses `HAL_Delay`: call it at start up, and when retrying a lost controller with the actuators in their
safe state.
