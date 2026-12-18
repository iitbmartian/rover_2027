# Wheel board firmware (STM32F401 Black Pill), one project for the four wheels.
#   make BOARD=fl          builds build/fl/wheel_board_fl.elf and .bin
#   make BOARD=fr OUT=/tmp/x   builds into another folder
# BOARD picks boards/board_config_<BOARD>.h through -DBOARD_<BOARD> (Core/Inc/board_config.h).
# A person flashes the .bin; nothing here flashes.
BOARDS := fr fl br bl
BOARD ?=
ifeq ($(filter $(BOARD),$(BOARDS)),)
$(error Set BOARD to one of: $(BOARDS))
endif

OUT ?= build/$(BOARD)
TARGET := wheel_board_$(BOARD)
PREFIX ?= arm-none-eabi-
CC := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE := $(PREFIX)size

HAL := Drivers/STM32F4xx_HAL_Driver
COMMON := ../common

C_SOURCES := $(wildcard Core/Src/*.c) $(wildcard $(HAL)/Src/stm32f4xx_hal*.c) \
  $(COMMON)/motor_frame.c $(COMMON)/motor_calibration.c $(COMMON)/command_rules.c \
  $(COMMON)/heartbeat_reply.c $(COMMON)/motor_command.c $(COMMON)/steer_end.c
# CubeMX templates the HAL drivers that are not in use as _template files: leave them out
C_SOURCES := $(filter-out %_template.c,$(C_SOURCES))
ASM_SOURCES := Core/Startup/startup_stm32f401ceux.s

CPU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS := -DUSE_HAL_DRIVER -DSTM32F401xC -DBOARD_$(shell echo $(BOARD) | tr a-z A-Z)
INCS := -ICore/Inc -I$(HAL)/Inc -I$(HAL)/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
  -IDrivers/CMSIS/Include -I$(COMMON)
CFLAGS := $(CPU) $(DEFS) $(INCS) -std=gnu11 -Os -g -Wall -ffunction-sections -fdata-sections
LDFLAGS := $(CPU) -TSTM32F401CCUX_FLASH.ld --specs=nano.specs -Wl,--gc-sections \
  -Wl,-Map=$(OUT)/$(TARGET).map -lc -lm -lnosys

OBJECTS := $(addprefix $(OUT)/,$(notdir $(C_SOURCES:.c=.o))) $(addprefix $(OUT)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

all: $(OUT)/$(TARGET).bin

$(OUT)/%.o: %.c | $(OUT)
	$(CC) -c $(CFLAGS) $< -o $@
$(OUT)/%.o: %.s | $(OUT)
	$(CC) -c $(CPU) -x assembler-with-cpp $< -o $@
$(OUT)/$(TARGET).elf: $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SIZE) $@
$(OUT)/$(TARGET).bin: $(OUT)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@
$(OUT):
	mkdir -p $@

clean:
	rm -rf build
.PHONY: all clean
