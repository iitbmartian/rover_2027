# UART, I2C, SPI, USB CDC

Main source:
[HAL manual UM1725](https://www.st.com/resource/en/user_manual/um1725-description-of-stm32f4-hal-and-lowlayer-drivers-stmicroelectronics.pdf).
Boards that talk to each other need a common ground.

## UART with DMA and idle line

CubeMX: USART RX DMA in circular mode, USART global interrupt on. The callback runs on half buffer, full buffer and
idle line. `size` is the write position in the buffer.

```c
#include "main.h"
#include <stdbool.h>

extern UART_HandleTypeDef huart1;

#define RX_LEN 128

typedef struct {
    UART_HandleTypeDef *uart;
    void (*on_byte)(void *ctx, uint8_t byte);       /* parser: store, return fast */
    void *ctx;
    uint8_t dma[RX_LEN];
    uint16_t tail;
    volatile bool restart;
} uart_rx_t;

static uart_rx_t rx_link = {.uart = &huart1};          /* start up sets on_byte and ctx */

void uart_rx_start(uart_rx_t *self)
{
    self->tail = 0;
    self->restart = HAL_UARTEx_ReceiveToIdle_DMA(self->uart, self->dma, RX_LEN) != HAL_OK;
}

void uart_rx_on_event(uart_rx_t *self, const UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart != self->uart) return;
    uint16_t head = size % RX_LEN;
    while (self->tail != head) {
        self->on_byte(self->ctx, self->dma[self->tail]);
        self->tail = (uint16_t)((self->tail + 1) % RX_LEN);
    }
}

void uart_rx_on_error(uart_rx_t *self, const UART_HandleTypeDef *uart)  /* noise, overrun */
{
    if (uart == self->uart) self->restart = true;   /* main loop calls uart_rx_start() */
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    uart_rx_on_event(&rx_link, uart, size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    uart_rx_on_error(&rx_link, uart);
}
```

Sending: `HAL_UART_Transmit_DMA` returns `HAL_BUSY` while a transfer runs. Keep the buffer unchanged until
`HAL_UART_TxCpltCallback`. Frame messages with a length and checksum, since an idle gap can fall mid message.

## I2C

HAL takes the 7-bit address shifted left by one. Bus lines need pull-ups to 3.3 V (often 4.7 kohm).

```c
#include "main.h"

typedef struct { I2C_HandleTypeDef *i2c; uint8_t addr7; } i2c_dev_t;

HAL_StatusTypeDef i2c_dev_read(const i2c_dev_t *self, uint8_t reg, uint8_t *buf, uint16_t n)
{
    return HAL_I2C_Mem_Read(self->i2c, (uint16_t)(self->addr7 << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, buf, n, 5);
}
```

### Stuck bus recovery

A reset in mid transfer can leave a device holding SDA low, and HAL then returns `HAL_BUSY`. Clock SCL until SDA
releases, send a STOP, then reset the peripheral. This version resets I2C1.

```c
#include "main.h"

typedef struct {
    I2C_HandleTypeDef *i2c;                                 /* I2C1 */
    GPIO_TypeDef *port;
    uint16_t scl, sda;
} i2c_bus_t;

static void i2c_bus_line(const i2c_bus_t *self, uint16_t pin, GPIO_PinState level)
{
    HAL_GPIO_WritePin(self->port, pin, level);
    HAL_Delay(1);
}

void i2c_bus_recover(const i2c_bus_t *self)                 /* takes up to about 30 ms */
{
    GPIO_InitTypeDef g = {0};

    HAL_I2C_DeInit(self->i2c);
    HAL_GPIO_WritePin(self->port, self->scl | self->sda, GPIO_PIN_SET);
    g.Pin = self->scl | self->sda;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(self->port, &g);

    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(self->port, self->sda) == GPIO_PIN_RESET; i++) {
        i2c_bus_line(self, self->scl, GPIO_PIN_RESET);
        i2c_bus_line(self, self->scl, GPIO_PIN_SET);
    }
    i2c_bus_line(self, self->scl, GPIO_PIN_RESET);          /* STOP: SDA rises while SCL is high */
    i2c_bus_line(self, self->sda, GPIO_PIN_RESET);
    i2c_bus_line(self, self->scl, GPIO_PIN_SET);
    i2c_bus_line(self, self->sda, GPIO_PIN_SET);

    __HAL_RCC_I2C1_FORCE_RESET();                           /* clears a latched BUSY flag */
    __HAL_RCC_I2C1_RELEASE_RESET();
    HAL_I2C_Init(self->i2c);                                /* MSP init restores the pins */
}
```

## SPI

CPOL and CPHA come from the device datasheet. The prescaler divides the APB clock. Drive chip select as a plain
GPIO output, high when idle.

## USB CDC (virtual serial port)

CubeMX: USB_OTG_FS "Device_Only", USB_DEVICE class "Communication Device Class", and a 48 MHz USB clock
([project](project.md#clock-tree)). If the PC reports an unknown device, check the clock and raise the minimum heap
(0x600 is a common choice).

```c
#include "usbd_cdc_if.h"
#include <string.h>

typedef struct {
    USBD_HandleTypeDef *usb;                                /* &hUsbDeviceFS */
    uint8_t tx[256];                                        /* must stay valid during transfer */
} cdc_port_t;

uint8_t cdc_port_send(cdc_port_t *self, const uint8_t *data, uint16_t n)
{
    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)self->usb->pClassData;
    if (cdc == NULL || cdc->TxState != 0 || n > sizeof self->tx) return USBD_BUSY;
    memcpy(self->tx, data, n);
    return CDC_Transmit_FS(self->tx, n);
}
```

Reception arrives in `CDC_Receive_FS` in `usbd_cdc_if.c`, in interrupt context, in packets of up to 64 bytes. Copy
the bytes out and keep the generated re-arm calls. Treat `USBD_BUSY` as "drop or retry later": a closed port on the
PC can stay busy.

## CAN

CAN needs a controller chip on SPI: [external CAN](can-controller.md).
