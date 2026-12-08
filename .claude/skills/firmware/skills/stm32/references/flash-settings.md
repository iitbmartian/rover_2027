# Saving settings in flash

Values measured on one board (zero offsets, sensor scales) survive power off here. Values shared by every copy of a
board stay in its [configuration header](../../../../code/skills/structure/references/firmware.md#configuration).

Sources:
[RM0368 (F401)](https://www.st.com/resource/en/reference_manual/rm0368-stm32f401xbc-and-stm32f401xde-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
and [RM0383 (F411)](https://www.st.com/resource/en/reference_manual/rm0383-stm32f411xce-advanced-armbased-32bit-mcus-stmicroelectronics.pdf),
chapter 3. Times and endurance:
[F401xB/C datasheet](https://www.st.com/resource/en/datasheet/stm32f401cc.pdf),
[F401xD/E datasheet](https://www.st.com/resource/en/datasheet/stm32f401ce.pdf) and
[F411 datasheet](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf), tables 45 and 47. ST's variable-store
method:
[AN3969](https://www.st.com/resource/en/application_note/an3969-eeprom-emulation-in-stm32f40xstm32f41x-microcontrollers-stmicroelectronics.pdf)
(written for F40x and F41x).

## Sectors

| Sector | Address | Size | F401xC (256 KB) | F401xE, F411xE (512 KB) |
|---|---|---|---|---|
| 0 | `0x08000000` | 16 KB | vector table | vector table |
| 1, 2, 3 | `0x08004000`, `0x08008000`, `0x0800C000` | 16 KB each | yes | yes |
| 4 | `0x08010000` | 64 KB | yes | yes |
| 5 | `0x08020000` | 128 KB | last | yes |
| 6, 7 | `0x08040000`, `0x08060000` | 128 KB each | absent | yes |

Sizes follow the address ranges and RM0368 table 5. The size column of RM0383 table 4 disagrees with its own
addresses for sectors 3, 4 and 7. Erasing works on a whole sector.

Use **sectors 1 and 2**: they erase fastest and exist on every part. Code then starts at sector 3, with the vector
table alone in sector 0. In the CubeMX linker script (`*.ld`), for a 512 KB part:

```ld
MEMORY
{
  RAM      (xrw) : ORIGIN = 0x20000000, LENGTH = 128K   /* keep the generated RAM line of your part */
  VECTORS  (rx)  : ORIGIN = 0x08000000, LENGTH = 16K
  SETTINGS (r)   : ORIGIN = 0x08004000, LENGTH = 32K
  FLASH    (rx)  : ORIGIN = 0x0800C000, LENGTH = 464K   /* 208K on a 256 KB part */
}
```

Then change the `>FLASH` of the `.isr_vector` section to `>VECTORS`. Regenerating can rewrite the script: check it
after each regeneration.

Flash the `.elf` or `.hex`. A `.bin` is one block: [`objcopy`](https://sourceware.org/binutils/docs/binutils/objcopy.html)
fills the gap, so writing it replaces the saved settings.
A mass erase removes them too.

## Erase stalls the chip

While flash is erased or programmed, any read of it stalls the bus, including instruction fetches (RM chapter 3.5).
Code in flash, interrupt handlers included, waits. Timers keep generating their PWM and counting the encoder.

| Operation at 2.7 to 3.6 V, 32 bit | Typical | Maximum |
|---|---|---|
| word program | 16 µs | 100 µs |
| 16 KB sector erase | 250 ms | 500 ms |
| 128 KB sector erase | 1 s | 2 s |

**Warning: saving while the robot moves freezes the control loop and the command timeout, with PWM still running.**
A wheel or joint keeps its last duty for the whole erase. Accept a save only with every actuator disabled and its
driver enable off, and refuse it otherwise.

Also during an erase:

- Received bytes survive only where hardware or DMA buffers them. An MCP2515 holds two frames, so expect lost CAN
  frames.
- A 16-bit encoder counter can wrap unseen if the shaft moves.
- Set the watchdog so its shortest timeout exceeds the longest erase, and refresh just before. With the LSI at its
  fastest (47 kHz), prescaler 64 and reload 1249 give 1.7 s.

## Power loss

The reference manual states that flash contents are not guaranteed if a reset occurs during a flash operation. So
the newest good copy must stay untouched while the next one is written.

The scheme: two sectors, records appended one after another. Each record has a magic number, a layout version, a
sequence number and a CRC written last. Loading takes the valid record with the highest sequence. When a sector is
full, the **other** one is erased and written, and the last good record stays where it is.

Endurance is 10 000 erase cycles for each sector. A 16 KB sector holds many records, so wear stays low when saves
happen on request, for example after a calibration. Keep periodic saving out of the loop.

## Portable store

Free of chip calls, so a PC test can cut power at any word with a fake flash. Change `SETTINGS_VERSION` whenever the
struct changes: an old record is then ignored and defaults apply.

File `settings_store.h`:

```c
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SETTINGS_VERSION 1u
#define SETTINGS_MAGIC 0x53455431u

typedef struct { float zero_offset_rad; float sensor_scale; } settings_t;     /* 4-byte members only */

typedef struct {
    uint32_t magic, version, sequence;
    settings_t data;
    uint32_t crc;                               /* over everything before it, written last */
} record_t;

typedef struct {
    const record_t *(*slots)(void *ctx, int sector);        /* sector 0 or 1, memory mapped */
    bool (*erase)(void *ctx, int sector);
    bool (*write)(void *ctx, const record_t *slot, const record_t *record);
    void *ctx;
    uint32_t slot_count;                        /* records that fit one sector */
} flash_port_t;

typedef struct {
    const flash_port_t *port;
    uint32_t sequence;
    int sector;                                 /* holds the newest record */
    bool found;
} settings_store_t;

bool settings_store_load(settings_store_t *self, settings_t *out);   /* false: use defaults */
bool settings_store_save(settings_store_t *self, const settings_t *data);
```

File `settings_store.c`:

```c
#include "settings_store.h"

#include <stddef.h>
#include <string.h>

static uint32_t crc32_of(const void *data, size_t length)
{
    const uint8_t *byte = data;
    uint32_t crc = 0xFFFFFFFFu;
    while (length--) {
        crc ^= *byte++;
        for (int bit = 0; bit < 8; bit++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static bool valid(const record_t *r)
{
    return r->magic == SETTINGS_MAGIC && r->version == SETTINGS_VERSION &&
           r->crc == crc32_of(r, offsetof(record_t, crc));
}

static bool blank(const record_t *r)
{
    const uint8_t *byte = (const uint8_t *)r;
    for (size_t i = 0; i < sizeof *r; i++) {
        if (byte[i] != 0xFFu) return false;
    }
    return true;
}

bool settings_store_load(settings_store_t *self, settings_t *out)
{
    self->found = false;
    self->sector = 0;
    self->sequence = 0;
    for (int sector = 0; sector < 2; sector++) {
        const record_t *slot = self->port->slots(self->port->ctx, sector);
        for (uint32_t i = 0; i < self->port->slot_count; i++) {
            if (!valid(&slot[i])) continue;
            if (self->found && (int32_t)(slot[i].sequence - self->sequence) <= 0) continue;
            self->found = true;
            self->sector = sector;
            self->sequence = slot[i].sequence;
            *out = slot[i].data;
        }
    }
    return self->found;
}

static const record_t *free_slot(const settings_store_t *self, int sector)
{
    const record_t *slot = self->port->slots(self->port->ctx, sector);
    for (uint32_t i = 0; i < self->port->slot_count; i++) {
        if (blank(&slot[i])) return &slot[i];
    }
    return NULL;
}

bool settings_store_save(settings_store_t *self, const settings_t *data)  /* call load first */
{
    record_t record;
    memset(&record, 0, sizeof record);
    record.magic = SETTINGS_MAGIC;
    record.version = SETTINGS_VERSION;
    record.sequence = self->sequence + 1u;
    record.data = *data;
    record.crc = crc32_of(&record, offsetof(record_t, crc));

    int sector = self->sector;
    const record_t *slot = free_slot(self, sector);
    if (slot == NULL) {
        sector = 1 - sector;                    /* the newest record stays in the full one */
        if (!self->port->erase(self->port->ctx, sector)) return false;
        slot = self->port->slots(self->port->ctx, sector);
    }
    if (!self->port->write(self->port->ctx, slot, &record) || !valid(slot)) return false;
    self->sector = sector;
    self->sequence = record.sequence;
    self->found = true;
    return true;
}
```

After a version change the old records stay in place and loading returns false. The store then fills the free slots and
erases as usual.

## HAL port

```c
#include "main.h"
#include "settings_store.h"

#define SECTOR_BYTES (16u * 1024u)

static const record_t *port_slots(void *ctx, int sector)
{
    (void)ctx;
    return (const record_t *)(0x08004000u + (uint32_t)sector * SECTOR_BYTES);
}

static bool port_erase(void *ctx, int sector)
{
    IWDG_HandleTypeDef *iwdg = ctx;
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .Sector = sector == 0 ? FLASH_SECTOR_1 : FLASH_SECTOR_2,
        .NbSectors = 1,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,          /* 32 bit: needs 2.7 to 3.6 V */
    };
    uint32_t bad_sector = 0;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    (void)HAL_IWDG_Refresh(iwdg);
    HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &bad_sector);   /* also flushes the caches */
    (void)HAL_FLASH_Lock();
    return status == HAL_OK;
}

static bool port_write(void *ctx, const record_t *slot, const record_t *record)
{
    (void)ctx;
    const uint32_t *words = (const uint32_t *)record;
    bool ok = HAL_FLASH_Unlock() == HAL_OK;
    for (uint32_t i = 0; ok && i < sizeof *record / 4u; i++) {
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, (uint32_t)slot + 4u * i, words[i]) == HAL_OK;
    }
    (void)HAL_FLASH_Lock();
    return ok;
}

flash_port_t flash_port_make(IWDG_HandleTypeDef *iwdg)
{
    flash_port_t port = {port_slots, port_erase, port_write, iwdg, SECTOR_BYTES / sizeof(record_t)};
    return port;
}
```

PVD and brown-out settings decide how the chip behaves as the supply falls. See the PWR chapter of the reference
manual and the BOR option bytes before relying on a save during power down.

## External EEPROM

An I2C EEPROM such as the
[M24C64](https://www.st.com/resource/en/datasheet/m24c64-r.pdf) (8 KB, 32-byte pages) writes while the core keeps
running, so the loop continues.

| | Internal flash | M24C64 |
|---|---|---|
| write unit | word, after a sector erase | byte or up to a 32-byte page |
| time | erase up to 500 ms, core stalled | write cycle up to 5 ms, core free |
| endurance | 10 000 cycles for each sector | over 4 million write cycles (datasheet front page) |
| cost | linker change | part, wiring, I2C code |

Keep the same record with sequence and CRC in two places, because power can fail during a write there too. A write
that crosses a page boundary wraps inside the page, so split writes at 32 bytes. Poll `HAL_I2C_IsDeviceReady` with a
limit after each write.

## Status

The C code compiles for F401 and F411. The store passes a PC test of load, save, sector swap and a cut write. Erase
timing, the linker layout on a board and power loss on hardware are untested.
