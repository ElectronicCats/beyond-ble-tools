# CPE patch test app for LP-CC1352P7-4 (bare metal, arm-none-eabi-gcc)
#
# Builds the CPE patch first (if needed), then the test application that
# loads it and exercises its custom radio commands.
#
# NOTE: this Makefile hard-defaults SIMPLELINK_SDK_PATH (a makefile assignment
# overrides any exported env var). To use another SDK, pass it on the command
# line:  make SIMPLELINK_SDK_PATH=/path/to/sdk

SIMPLELINK_SDK_PATH := $(HOME)/ti/simplelink_cc13xx_cc26xx_sdk_8_31_00_17
SDK_8_31            := $(HOME)/ti/simplelink_cc13xx_cc26xx_sdk_8_31_00_11

# Pick whichever 8.x SDK is installed (driverlib/device headers for cc13x2x7)
ifeq ($(wildcard $(SDK_8_31)/source/ti/devices/cc13x2x7_cc26x2x7),)
SDK_8_31 := $(SIMPLELINK_SDK_PATH)
endif

DEVICE     := cc13x2x7_cc26x2x7
DEVDIR     := $(SDK_8_31)/source/ti/devices/$(DEVICE)
CC         := arm-none-eabi-gcc
OBJCOPY    := arm-none-eabi-objcopy

OUT_NAME   := cpe_patch_test

# Target board: catsniffer (default) or launchpad
BOARD      ?= catsniffer

ifeq ($(BOARD),catsniffer)
# CatSniffer v3 (CC1352P7): LED4 on DIO_24 (active high), UART0 RX=DIO_12/TX=DIO_13
# via RP2040 bridge. CCFG keeps the TI serial bootloader alive (backdoor: BOOT
# button on DIO_15, active low) so the board can always be reflashed over serial;
# crystal cap-array delta 0xC1 matches the CatSniffer syscfg.
CCFG_DEFS  := -DSET_CCFG_BL_CONFIG_BOOTLOADER_ENABLE=0xC5 \
              -DSET_CCFG_BL_CONFIG_BL_LEVEL=0x0 \
              -DSET_CCFG_BL_CONFIG_BL_PIN_NUMBER=0x0F \
              -DSET_CCFG_BL_CONFIG_BL_ENABLE=0xC5 \
              -DSET_CCFG_MODE_CONF_XOSC_CAP_MOD=0x0 \
              -DSET_CCFG_MODE_CONF_XOSC_CAPARRAY_DELTA=0xC1
BOARD_DEFS := -DPIN_LED_RED=IOID_24 -DCATSNIFFER $(CCFG_DEFS)
else
# LP-CC1352P7-4: red LED on DIO_6, same UART0 pins. TI default CCFG
# (bootloader disabled - XDS110 is always available for recovery).
BOARD_DEFS := -DPIN_LED_RED=IOID_6
endif

# Flashing via CCS Theia's DSLite (XDS110 on the LaunchPad)
DSLTE      := /Applications/ti/ccstheia151/ccs/ccs_base/debugserver/bin/DSLite

# UART console/stream baud rate (CatSniffer RP2040 bridge verified at 921600)
UART_BAUD  ?= 921600

CFLAGS     := -DUART_BAUD=$(UART_BAUD) -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 \
              -g3 -std=c11 -Os -Wall -Wextra -ffreestanding -fno-builtin \
              -DDeviceFamily_CC13X2X7 \
              -ffunction-sections -fdata-sections \
              $(BOARD_DEFS) \
              -I. \
              -I../cpe_patch_compiler/include \
              -I$(DEVDIR)/inc \
              -I$(DEVDIR)/driverlib \
              -I$(DEVDIR)/rf_patches \
              -I$(SDK_8_31)/source

LDFLAGS    := -nostdlib -nostartfiles \
              -Wl,--gc-sections,-zmax-page-size=4096 \
              -T cc13x2x7_cc26x2x7_nortos.lds

# SDK files: TI CCFG (bootloader config block) + the driverlib sources we use
# + TI's proprietary-mode CPE patch (required for any CMD_PROP_* operation)
# + TI's MCE IQ-dump patch (SWRA571B: raw I/Q into partial-read RX entries)
SDK_SRCS   := $(DEVDIR)/startup_files/ccfg.c \
              $(DEVDIR)/rf_patches/rf_patch_cpe_prop.c \
              $(DEVDIR)/rf_patches/rf_patch_mce_iqdump.c \
              $(DEVDIR)/rf_patches/rf_patch_mce_wb_dsss.c \
              $(DEVDIR)/driverlib/setup.c \
              $(DEVDIR)/driverlib/sys_ctrl.c \
              $(DEVDIR)/driverlib/cpu.c \
              $(DEVDIR)/driverlib/chipinfo.c \
              $(DEVDIR)/driverlib/aux_sysif.c \
              $(DEVDIR)/driverlib/prcm.c \
              $(DEVDIR)/driverlib/ioc.c \
              $(DEVDIR)/driverlib/uart.c \
              $(DEVDIR)/driverlib/gpio.c

OBJS       := startup.o main.o $(notdir $(SDK_SRCS:.c=.o))
VPATH      := $(dir $(SDK_SRCS))

all: $(OUT_NAME).out

# The patch header is a build output of ../cpe_patch_compiler
cpe_patch.h:
	$(MAKE) -C ../cpe_patch_compiler
	cp ../cpe_patch_compiler/cpe_patch.h .

$(OUT_NAME).out: $(OBJS) cpe_patch.h cc13x2x7_cc26x2x7_nortos.lds
	$(CC) $(CFLAGS) $(LDFLAGS) $(OBJS) -o $@
	$(OBJCOPY) -O ihex $@ $(OUT_NAME).hex
	@echo "== Built $(OUT_NAME).out ($(OUT_NAME).hex) =="

%.o: %.c cpe_patch.h
	$(CC) $(CFLAGS) -c $< -o $@

# Flash with DSLite (CCS Theia install) using the board's target config
# (LP-CC1352P7-4 only - CatSniffer uses flash-openocd)
flash: $(OUT_NAME).out
	$(DSLTE) -c CC1352P7.ccxml -f $(OUT_NAME).out

# Flash via the CatSniffer's onboard RP2040 running free_dap (CMSIS-DAP).
# Prerequisite (once): RP2040 in BOOTSEL mode with free_dap_catsniffer.uf2
# loaded - see README.md. free_dap keeps the CC1352 serial alive meanwhile.
# Uses the .hex (LMA addresses only) - the ELF's .data section lives in RAM
# and would confuse write_image.
OPENOCD       := openocd
flash-openocd: $(OUT_NAME).out
	$(OPENOCD) -f openocd_catsniffer.cfg -c "program $(OUT_NAME).hex verify reset exit"

# Open a GDB server on the CatSniffer (port 3333) for debugging
debug-openocd:
	$(OPENOCD) -f openocd_catsniffer.cfg

.PHONY: all flash flash-openocd debug-openocd clean
clean:
	rm -f *.o *.out *.hex cpe_patch.h
