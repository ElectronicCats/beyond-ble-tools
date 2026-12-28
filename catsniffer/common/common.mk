# SPDX-FileCopyrightText: 2026 Electronic Cats
# SPDX-License-Identifier: MIT
#
# Shared build for CatSniffer v3 (CC1352P7) bare-metal apps.
# An app Makefile sets APP, APP_SRCS (its own .c files) and optionally
# APP_RF_PATCHES (extra TI rf_patches/*.c by name) and APP_DEFS, then
# includes this.
#
#   make                 build build/$(APP).hex
#   make flash-catnip    program over the ROM serial bootloader with catnip
#                        (official RP2040 firmware; mass erase: also wipes
#                        fm_tx's audio clip); several boards: DEV=<n> as
#                        numbered by `catnip devices`
#   make flash           program over the RP2040 free_dap probe (OpenOCD)
#   make reset           JTAG reset into the app (free_dap only: there the
#                        CC1352 lands in the ROM bootloader at power-up)
#   make debug           OpenOCD GDB server on :3333 (free_dap only)
#
# SDK: a makefile assignment overrides exported env vars, so pass a different
# SDK on the command line:  make SIMPLELINK_SDK_PATH=/path/to/sdk

COMMON              := $(dir $(lastword $(MAKEFILE_LIST)))
SIMPLELINK_SDK_PATH ?= $(HOME)/ti/simplelink_cc13xx_cc26xx_sdk_8_31_00_11
DEVICE              := cc13x2x7_cc26x2x7
DEVDIR              := $(SIMPLELINK_SDK_PATH)/source/ti/devices/$(DEVICE)
ifeq ($(wildcard $(DEVDIR)/driverlib),)
$(error SDK not found at $(SIMPLELINK_SDK_PATH) - pass SIMPLELINK_SDK_PATH=...)
endif

CC       := arm-none-eabi-gcc
OBJCOPY  := arm-none-eabi-objcopy
OPENOCD  := openocd
UART_BAUD ?= 921600

# CCFG: keep the TI serial bootloader with the factory backdoor (BOOT button
# = DIO_15, active low) - TI's default CCFG disables it and kills serial
# recovery. 0xC1 = CatSniffer crystal cap-array delta.
CCFG_DEFS := -DSET_CCFG_BL_CONFIG_BOOTLOADER_ENABLE=0xC5 \
             -DSET_CCFG_BL_CONFIG_BL_LEVEL=0x0 \
             -DSET_CCFG_BL_CONFIG_BL_PIN_NUMBER=0x0F \
             -DSET_CCFG_BL_CONFIG_BL_ENABLE=0xC5 \
             -DSET_CCFG_MODE_CONF_XOSC_CAP_MOD=0x0 \
             -DSET_CCFG_MODE_CONF_XOSC_CAPARRAY_DELTA=0xC1

CFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 \
          -g3 -std=c11 -Os -Wall -Wextra -ffreestanding -fno-builtin \
          -ffunction-sections -fdata-sections \
          -DDeviceFamily_CC13X2X7 -DUART_BAUD=$(UART_BAUD) $(CCFG_DEFS) $(APP_DEFS) \
          -I. -I$(COMMON) \
          -I$(DEVDIR)/inc -I$(DEVDIR)/driverlib -I$(DEVDIR)/rf_patches \
          -I$(SIMPLELINK_SDK_PATH)/source
LDFLAGS := -nostdlib -nostartfiles -Wl,--gc-sections,-zmax-page-size=4096 \
           -T $(COMMON)cc13x2x7_cc26x2x7_nortos.lds

SDK_SRCS := $(DEVDIR)/startup_files/ccfg.c \
            $(DEVDIR)/rf_patches/rf_patch_cpe_prop.c \
            $(addprefix $(DEVDIR)/driverlib/, setup.c sys_ctrl.c cpu.c chipinfo.c \
                aux_sysif.c prcm.c ioc.c uart.c gpio.c) \
            $(addprefix $(DEVDIR)/rf_patches/, $(APP_RF_PATCHES))
COMMON_SRCS := $(addprefix $(COMMON), startup.c console.c rfcore.c)

SRCS  := $(APP_SRCS) $(COMMON_SRCS) $(SDK_SRCS)
OBJS  := $(addprefix build/, $(notdir $(SRCS:.c=.o)))
VPATH := $(sort $(dir $(SRCS)))

all: build/$(APP).hex

build/%.o: %.c $(wildcard $(COMMON)*.h) | build
	$(CC) $(CFLAGS) -c $< -o $@

build/$(APP).out: $(OBJS) $(COMMON)cc13x2x7_cc26x2x7_nortos.lds
	$(CC) $(CFLAGS) $(LDFLAGS) $(OBJS) -o $@

build/$(APP).hex: build/$(APP).out
	$(OBJCOPY) -O ihex $< $@
	@echo "== built $@ =="

build:
	mkdir -p build

# .hex, not the ELF: the ELF's .data lives in RAM and confuses write_image.
flash: build/$(APP).hex
	$(OPENOCD) -f $(COMMON)openocd_catsniffer.cfg -c "program $< verify reset exit"

# catnip mass-erases, writes the whole .hex (app + CCFG) and checks a CRC.
flash-catnip: build/$(APP).hex
	catnip flash $(if $(DEV),-d $(DEV)) $(abspath $<) </dev/null

reset:
	$(OPENOCD) -f $(COMMON)openocd_catsniffer.cfg -c "init; reset run; shutdown"

debug:
	$(OPENOCD) -f $(COMMON)openocd_catsniffer.cfg

clean:
	rm -rf build

.PHONY: all flash flash-catnip reset debug clean
.DELETE_ON_ERROR:
